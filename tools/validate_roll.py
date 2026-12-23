"""用同一次构建比较 R26、MPC、LQR 和主机 LQG，全程不访问硬件"""

import argparse
import ctypes as ct
from concurrent.futures import ThreadPoolExecutor
import itertools
from pathlib import Path

import numpy as np
from scipy.signal import correlate

import gimbal_compare as gc
from compare_gimbal_references import scenarios, windows
from reproduce_gimbals import THESIS, pinned, write_rows
from roll_compare import closed_loop
from roll_lq import design
from roll_mpc import QUANTUM, STEP, RollQP, select_model

MODES = {"R26": 0, "MPC": 2, "LQR": 3, "LQG": 4}
COMBINED = ("turn", "circle", "swing", "brake", "fast", "fast400", "wide")


def lag_ms(base, trace, start, stop):
    """仅刚性模型计分，在 ±250 ms 内找与几何目标均方差最小的时移，不参与控制"""
    y = np.deg2rad(trace[start:stop, 3])
    r, p = base[start:stop, 1:].T
    # R_base Rz(qy) Rx(qr) Ry(qp) 的第 3 行第 2 列为 0 时载荷水平
    desired = -np.arctan2(np.sin(p)*np.sin(y) + np.cos(p)*np.sin(r)*np.cos(y), np.cos(p)*np.cos(r))
    if np.ptp(desired) < 1e-5:
        return None
    q = np.deg2rad(trace[start-250:stop+250, 4])
    sums = np.r_[0., np.cumsum(q*q)]
    cost = sums[len(desired):]-sums[:-len(desired)] - 2*correlate(q, desired, mode="valid", method="fft")
    return int(np.argmin(cost))-250


def cases(args, model):
    servo = np.array([model, gc.PITCH])
    for motion, _, _, base, start, stop in scenarios():
        for plant in ["nominal", "flex"]:
            yield dict(group=plant, motion=motion), (base, start, stop, servo, np.array(gc.PLANTS[plant]), 0, 0)
        if args.stress and motion in COMBINED:
            for label, coeff in gc.PLANTS.items():
                for side in (1, -1):
                    for kind, models in (("joint", servo), ("motion", np.array(gc.MOTION))):
                        for delay, gyro in ((0, 0), (1, 0), (0, 10), (1, 20)):
                            tag = dict(group="stress_"+label, motion=motion, side=side, servo=kind,
                                       delay=delay, gyro_ms=gyro)
                            yield tag, (base*[side, side, 1], start, stop, models, np.array(coeff), delay, gyro)
    for info, inputs in gc.disturbances(model, args.samples, args.seed):
        yield dict(group=info["motion"], **info), inputs
    if args.thesis:
        pinned(args.thesis, THESIS, ["simulator/js/core", "simulator/data", "simulator/tests"])
        for _, dataset, offset, base, start, stop in windows(args.thesis.resolve()):
            for plant in ("nominal", "flex"):
                tag = dict(group="record_"+plant, motion="record", dataset=dataset, start_s=offset)
                yield tag, (base, start, stop, servo, np.array(gc.PLANTS[plant]), 0, 0)


def trial(fn, folder, item):
    tag, inputs = item
    base, start, stop, _, plant, _, _ = inputs
    results = []
    reference = None
    for name, mode in MODES.items():
        scores, trace = gc.evaluate(fn, mode, *inputs)
        if trace is not None:
            if tag["motion"] in ("rest", "yaw", "pitch"):
                if mode == 0:
                    reference = trace[:, [6, 8]]
                np.testing.assert_array_equal(reference, trace[:, [6, 8]])
                if np.max(np.abs(trace[:, 1])) > .01:
                    raise ValueError("无横滚输入时出现非预期动作")
            scores["total_rms"] = float(np.linalg.norm([scores[axis+"_rms"] for axis in ("yaw","roll","pitch")]))
            if not plant[3] and tag["motion"] in (*COMBINED, "random_rigid"):
                scores["lag_ms"] = lag_ms(base, trace, start, stop)
            if tag["group"] in ("nominal", "flex") and tag["motion"] in COMBINED:
                np.savetxt(folder / f"{tag['group']}_{tag['motion']}_{name}.csv",
                           np.c_[np.arange(len(trace))-stop, np.rad2deg(base), trace][::10], delimiter=",",
                           fmt="%.7g", comments="",
                           header="ms_from_stop,by,br,bp,yaw,roll,pitch,qy,qr,qp,uy,ur,up,limited,status,stage,iter")
        results.append(dict(**tag, mode=name, **scores))
    return results


def summary(blocks):
    for group in dict.fromkeys(b[0]["group"] for b in blocks):
        subset = [b for b in blocks if b[0]["group"] == group and
                  (group not in ("nominal", "flex") or b[0]["motion"] in COMBINED)]
        good = [b for b in subset if all(not x["status"] and not x["fallback"] for x in b)]
        if not good:
            raise ValueError(f"没有可配对试次 {group}")
        for i, mode in enumerate(MODES):
            row = dict(group=group, mode=mode, total=len(subset), paired=len(good),
                       exits=sum(bool(b[i]["status"]) for b in subset),
                       new_exit=sum(bool(b[i]["status"]) and not b[0]["status"] for b in subset),
                       fallback=sum(b[i].get("fallback", 0) for b in subset))
            for key in ("roll_rms", "total_rms", "roll_peak", "roll_post", "roll_reverse", "roll_tail",
                        "roll_residual", "yaw_rms", "pitch_rms", "lag_ms"):
                if any(b[i].get(key) is None or b[0].get(key) is None for b in good):
                    continue
                values = np.array([b[i][key] for b in good])
                delta = values-np.array([b[0][key] for b in good])
                for q, statistic in [(50, "median"), (95, "p95"), (100, "max")]:
                    row[key+"_"+statistic] = float(np.percentile(values, q))
                row[key+"_lower"] = int(sum(delta < -1e-6))
                row[key+"_higher"] = int(sum(delta > 1e-6))
                row[key+"_extra"] = float(max(delta))
                if key == "roll_reverse":
                    row["extra_over_code"] = int(sum(delta > np.rad2deg(QUANTUM)))
            yield row


def single_axis(folder):
    import sys
    lib = ct.CDLL(str(folder / "host" / ("roll.dll" if sys.platform == "win32" else "roll.so")))
    lib.roll_host_start.argtypes = [ct.c_int]
    lib.roll_host_step.argtypes = [ct.c_uint32, *([ct.c_float]*4), ct.c_int, ct.POINTER(ct.c_float)]
    lib.roll_host_preview.argtypes = [ct.POINTER(ct.c_float)]
    lib.roll_host_preview.restype = None
    return lib


def check_steps(lib, model):
    """独立按输入重算两条控制律，同时检查取消、断续反馈、换目标和旁路"""
    feedback, _ = design(model)
    qp = RollQP(model, 15, iterations=1000, damping=60, offset=True, preview_steps=6)
    t = np.arange(900) * .01
    angle = .22*np.sin(7*t)*np.sin(1.7*t)**2
    encoder = QUANTUM*np.rint(.13*np.sin(7*t-.23)/QUANTUM)
    encoder[:2] = 0.
    for mode in (0, 1, 2, 3):
        if not lib.roll_host_start(mode):
            raise ValueError("主机入口启动失败")
        commands, errors = [], []
        us = 0
        out, preview = (ct.c_float*7)(), (ct.c_float*3)()
        for i, (q, y) in enumerate(zip(encoder, angle, strict=True)):
            us += 20000 if i == 202 else 10000
            if not lib.roll_host_step(us, q, y, 0., .01 if 525 <= i < 610 else 0., i == 184, out):
                raise ValueError("未提交测试样本")
            lib.roll_host_preview(preview)
            u, status, move, _, anchor, _, error = out
            commands.append(u)
            reset = i in (0, 184, 202, 525, 610)
            if status != int(bool(mode) and not reset) or (reset and any(preview)):
                raise ValueError(f"错误的求解状态或未清空预报 {mode} {i} {status}")
            if mode >= 2 and status:
                state = np.array([q-encoder[i-1], anchor-q, prev_move])
                if mode == 2:
                    expected, _ = qp.solve(state, error, q, anchor, drift=preview[0])
                else:
                    expected = np.clip(feedback @ np.r_[state, error + 5*preview[0]], -STEP, STEP)
                errors.append(abs(expected-move) / QUANTUM)
            prev_move = u-anchor
        if not mode:
            baseline = commands
        elif mode == 1:
            np.testing.assert_array_equal(baseline, commands)
        else:
            if not np.isfinite(errors).all() or max(errors) >= 1:
                raise ValueError(f"首拍偏差超过一个位置码 {mode} {max(errors)}")
            yield dict(mode="MPC" if mode == 2 else "LQR", steps=len(errors), max_diff_codes=max(errors))


def sweep(lib, model):
    """固定载荷角目标，单轴附加模态与三轴对照分开记录，停止后另观察 4.5 s"""
    x = np.minimum(1., np.arange(1, 331)/30)
    ramp = x**3 * (10 - 15*x + 6*x*x)
    frequencies = (2.3, 2.8, 3., 3.3, 3.6, 3.8, 4.3, 5., 6.)
    for hz, radius, delay, angle, kind, mode in itertools.product(
            frequencies, (.94, .963, .978), (0, 1), (1., 5., 15.), ("joint", "motion"), (0, 2, 3)):
        amp = np.deg2rad(angle)
        servo = model if kind == "joint" else gc.MOTION[0]
        scores, rows = closed_loop(lib, servo, (amp, len(x), 0), delay, mode, resonance=(hz, radius),
                                   profile=amp*ramp)
        error = np.asarray(rows)[29:, 1]
        yield dict(mode={0: "R26", 2: "MPC", 3: "LQR"}[mode], hz=hz, radius=radius, delay=delay, angle=angle,
                   servo=kind, peak=float(np.abs(error).max()), overshoot=max(0., float(error.max())),
                   tail_pp=float(np.ptp(error[-50:])), residual=float(np.abs(error[-50:]).max()),
                   failures=scores["failures"])


def recorded_tail(lib, model, path):
    """用第三版保留段的刚性单轴近似作额外模拟，不从峰值汇总补造缺失轨迹"""
    from replay_follow import read_window
    rows = read_window(path)
    ref = np.array([r["q_urad"] + r["error_urad"] for r in rows]) * 1e-6
    profile = ref[0] - ref
    for name in ("R26", "MPC", "LQR"):
        for delay in (0, 1):
            score, history = closed_loop(lib, model, (0., len(rows), 0), delay, MODES[name], profile=profile)
            if score["failures"]:
                raise ValueError(f"{name} 保留段求解失败")
            window = np.asarray(history)[:len(rows)]
            yield dict(mode=name, delay_ms=delay*10, samples=len(rows),
                       range_deg=np.rad2deg(np.ptp(profile)),
                       first100_rms_deg=np.sqrt(np.mean(window[:100, 1]**2)),
                       rms_deg=score["motion_rmse_deg"], peak_deg=max(abs(window[:, 1])))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--thesis", type=Path)
    p.add_argument("--trace", type=Path, help="可选的第三版双轴保留段")
    p.add_argument("--samples", type=int, default=300)
    p.add_argument("--seed", type=int, default=4865)
    p.add_argument("--stress", action="store_true")
    p.add_argument("--sweep", action="store_true")
    p.add_argument("--jobs", type=int, default=4)
    args = p.parse_args()
    args.out = args.out.resolve()
    model, label, offset = select_model(args.model, None)
    fn = gc.controller(args.out/"host", model, label, offset, compare=True)
    blocks = []
    # gimbal_host_run 的状态都在栈上，求解器使用只读矩阵，不并行调用单轴静态主机入口
    with ThreadPoolExecutor(args.jobs) as pool:
        for entry in pool.map(lambda case: trial(fn, args.out, case), cases(args, model)):
            blocks.append(entry)
    write_rows(args.out/"runs.csv", [r for block in blocks for r in block])
    write_rows(args.out/"fixed.csv", [r for block in blocks for r in block
                                      if r["group"] in ("nominal", "flex") and r["motion"] in COMBINED])
    rows = list(summary(blocks))
    write_rows(args.out/"summary.csv", rows)
    lib = single_axis(args.out)
    write_rows(args.out/"checks.csv", list(check_steps(lib, model)))
    if args.sweep:
        write_rows(args.out/"sweep.csv", list(sweep(lib, model)))
    if args.trace:
        write_rows(args.out/"tail.csv", list(recorded_tail(lib, model, args.trace)))
    for r in rows:
        if r["mode"] in ("MPC", "LQR"):
            print(r["group"], r["mode"], r["paired"], r["new_exit"], r["fallback"],
                  r["roll_rms_higher"], r["extra_over_code"],
                  *(round(r[k], 3) for k in ("roll_rms_median", "roll_reverse_p95", "roll_tail_max")))


if __name__ == "__main__":
    main()
