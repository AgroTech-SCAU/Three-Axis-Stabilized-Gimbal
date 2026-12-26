"""用固定底座的阶跃前段辨识局部动态，主机闭环直接运行产品 C，仿真不注入周期信号"""

import argparse
import ctypes as ct
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.linalg import toeplitz
from scipy.optimize import least_squares
from scipy.signal import invresz, lfilter, residuez

from roll_mpc import ROOT, PERIOD, QUANTUM, STEP as MAX_STEP
from roll_oscillation import STEP, samples
from roll_trials import residual_motion

PROFILE = ("GIMBAL_MANUAL_BENCH", "GIMBAL_HT_FEEDBACK_PERIOD_MS=10u", "GIMBAL_HT_RESPONSE_BENCH",
           "GIMBAL_HT_SPEED_314_BENCH", "GIMBAL_YAW_DAMPING_BENCH", "GIMBAL_YAW_STIFFNESS_BENCH",
           "GIMBAL_ROLL_DAMPING_BENCH", "GIMBAL_ROLL_HOST")
CODE = np.rad2deg(QUANTUM)


def controller(directory, *defines):
    directory = directory.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    lib = directory / ("r26.dll" if sys.platform == "win32" else "r26.so")
    sources = ["tools/simulate_roll.c", "tools/simulate_gimbal.c", "src/product/domain/gimbal_control.c",
               "src/product/assemble/gimbal_config.c"]
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC",
                    *("-D"+s for s in (*PROFILE, *defines)), "-Isrc/product/assemble", "-Isrc/product/domain",
                    "-Isrc/product/service", "-Isrc/components/device", *sources, "-lm", "-o", lib],
                   check=True, cwd=ROOT)
    dll = ct.CDLL(str(lib))
    dll.roll_host_start.argtypes = [ct.c_int]
    dll.roll_host_step.argtypes = [ct.c_uint32, *([ct.c_float]*4), ct.c_int, ct.POINTER(ct.c_float)]
    return dll


def identify(end=1.25, taps=7):
    """离散输出误差法，三路增量共用两对稳定极点，稳态增益依次为 1、1、0"""
    a = samples(STEP)
    sel = np.flatnonzero((a["ref"][:-1] >= -.1) & (a["ref"][1:] < end))
    rows = a["rows"][sel[0]-1:sel[-1]+2]
    if (any(not r["accepted"] or r["previous_cancelled"] for r in rows) or
            any((b["rx_seq"]-r["rx_seq"]) % 2**32 != 1 for r, b in zip(rows, rows[1:]))):
        raise ValueError("辨识输入不连续")
    request = np.trunc(a["u"]/CODE)*CODE
    du = np.diff(request, prepend=request[0])[sel]
    v = a["v"]*PERIOD
    # u[k] 已在 q[k] 之后，最早影响 k+1，末通道为融合角增量与陀螺梯形积分之差
    output = np.column_stack((np.diff(a["q"]), v[1:], np.diff(a["y"])-.5*(v[:-1]+v[1:])))[sel]
    gains = np.array([1., 1., 0.])

    def solve(p, coefficients=False):
        pole = np.exp((2j*np.pi*p[::2] - p[1::2])*PERIOD)
        den = np.poly(np.r_[pole, pole.conj()]).real
        reg = toeplitz(lfilter([1.], den, du), np.zeros(taps))
        design = np.vstack((reg, .1*np.eye(taps)))
        target = np.vstack((output, np.zeros((taps, 3))))
        # 消掉最后一个分子项，避免仿真重复积分产生任意直流偏置
        total = den.sum()*gains
        coeff = np.linalg.lstsq(design[:, :-1]-design[:, -1:], target-design[:, -1:]*total, rcond=None)[0]
        num = np.vstack((coeff, total-coeff.sum(axis=0)))
        if coefficients:
            return num, den
        return ((design@num-target)*[1., 1., 2.]).ravel()

    result = least_squares(solve, [4., 6., 10., 26.], bounds=([.05, .01]*2, [45., 200.]*2))
    if not result.success:
        raise RuntimeError(result.message)
    return (*solve(result.x, True), result.x)


def shift_mode(plant, factor, damping=1.):
    """灵敏度检查，仅移动衰减最慢的共轭极点，每项保留其直流增益"""
    num, den, params = plant
    channels = []
    for channel in num.T:
        residue, poles, direct = residuez(channel, den)
        slow = np.isclose(abs(poles), max(abs(poles)))
        shifted = poles.copy()
        shifted[slow] = abs(poles[slow])**damping * np.exp(1j*np.angle(poles[slow])*factor)
        coeff, denominator = invresz(residue*(1-shifted)/(1-poles), shifted, direct)
        channels.append(coeff.real)
    updated = params.reshape(-1, 2).copy()
    updated[np.argmin(updated[:, 1])] *= [factor, damping]
    return np.array(channels).T, denominator.real, updated.ravel()


def closed_loop(dll, plant, *, step=5., seconds=6., fusion=1., rigid=False, delay=0, base=None, ablation=None,
                play_codes=0):
    """从静止起步，只把控制器自己的量化命令送入模型，角度单位为度"""
    num, den, _ = plant
    commands = np.zeros(len(num)+delay)
    history = np.zeros((len(den)-1, 3))
    q = g = y = rate = last = old_q = old_base = 0.
    if not dll.roll_host_start(0):
        raise RuntimeError("R26 未启动")
    if ablation is not None:
        dll.roll_host_ablate.argtypes = [ct.c_int, ct.c_int]
        dll.roll_host_ablate.restype = None
        dll.roll_host_ablate(*ablation)
    out = (ct.c_float*7)()
    rows = []
    for k in range(round(seconds/PERIOD)):
        b = base[k] if base is not None else 0.
        measured = (q if rigid else y)+b
        speed = ((q-old_q)/PERIOD if rigid else rate) + (b-old_base)/PERIOD
        encoder = round(q/CODE)*CODE
        if not dll.roll_host_step((k+1)*10000, *np.deg2rad([encoder, measured, speed, step]), 0, out):
            raise RuntimeError(f"主机闭环在第 {k} 拍中断")
        if not np.isfinite(out).all() or abs(out[0]-out[4]) > MAX_STEP+1e-6 or abs(out[0]) > np.pi/2:
            raise RuntimeError("输出非有限或越界")
        u = np.rad2deg(out[0])
        rows.append((k*PERIOD, measured, q, speed, u, g+b, b))
        wire = np.trunc(u/CODE)*CODE
        if play_codes:
            # 假设执行端存在有记忆的间隙，保持原位置直到请求越过边界，默认不注入
            width = play_codes * CODE
            wire = min(max(last, wire-width), wire+width)
        commands[1:] = commands[:-1]
        commands[0] = wire-last
        change = commands[delay:]@num - den[1:]@history
        history[1:] = history[:-1]
        history[0] = change
        old_q, old_base, last = q, b, wire
        dq, next_v, innovation = change
        q += dq
        dg = .5*(next_v + rate*PERIOD)
        g += dg
        y += dg + fusion*innovation
        rate = next_v/PERIOD
    return dict(zip(("t", "y", "q", "v", "u", "g", "base"), np.array(rows).T, strict=True))


def step_scores(data, target=5.):
    t, y, q, v = (data[key] for key in ("t", "y", "q", "v"))
    result = residual_motion(t, y, t, q, v)
    crossed = np.flatnonzero(y/target >= .9)
    first = int(crossed[0]) if len(crossed) else None
    result.update(t90_ms=None if first is None else 1000*np.interp(.9, y[first-1:first+1]/target, t[first-1:first+1]),
                  overshoot_deg=max(0., np.max(np.sign(target)*(y[t < .5]-target))),
                  holdout_pp_deg=np.ptp(y[(t >= 1.25) & (t <= 2.45)]),
                  last_second_pp_deg=np.ptp(y[t >= t[-1]-1+PERIOD]))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT/"build"/"roll-response")
    folder = parser.parse_args().out
    r26 = controller(folder/"r26", "GIMBAL_ROLL_BASELINE")
    current = controller(folder/"current")
    plant = identify()
    results = {"poles_hz_decay_per_s": plant[2].tolist()}
    cases = (("r26", r26, plant, {}), ("current", current, plant, {}),
             ("gyro_only", r26, plant, {"fusion": 0.}), ("rigid", r26, plant, {"rigid": True}),
             ("slow_mode_minus5", r26, shift_mode(plant, .95), {}),
             ("slow_mode_plus5", r26, shift_mode(plant, 1.05), {}))
    for name, dll, model, options in cases:
        series = closed_loop(dll, model, **options)
        results[name] = step_scores(series)
        np.savetxt(folder/(name+".csv"), np.column_stack(list(series.values())), delimiter=",",
                   header="t_s,load_deg,encoder_deg,rate_dps,command_deg,integral_deg,base_deg", comments="")
    text = json.dumps(results, indent=2, allow_nan=False)
    (folder/"response.json").write_text(text+"\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
