"""比较 RollTracking 和双轴前馈，直接调用产品 C，不打开串口或访问设备"""

import argparse
import ctypes as ct
import itertools
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline

from check_roll_blend import require
from check_roll_tracking import SEEDS, burst, check_history, tracking
from gimbal_compare import PLANTS, bind, disturbances, evaluate
from roll_mpc import identify as fit_servo, segments
from roll_oscillation import STEP
from roll_response import CODE, closed_loop, controller, identify, shift_mode
from roll_trials import table
from tilt_delay import AXES, analyze, lag, rms, segment

PROFILE = ("GIMBAL_ROLL_BLEND_BENCH", "GIMBAL_ROLL_TRACKING_BENCH", "GIMBAL_HOST_YAW_KD_CODE=40")
TILT = AXES[:2]


def replay(dll, origin):
    """合成同一条非零三轴观测，先进入持续运动，再注入取消、反馈老化和漏拍"""
    fn = dll.tilt_host_sample
    vector = ct.POINTER(ct.c_float)
    fn.argtypes = [ct.c_uint32, ct.c_uint32, ct.c_int, ct.c_int, vector, vector]
    out = (ct.c_float*8)()
    rows = []
    for k in range(420):
        stamp = origin + 10000*k + (10000 if k >= 310 else 0)
        load = min(k/15., 1.)
        q = .25*min(k, 100)-.25*max(0, k-100)
        sign = 1 if k <= 100 else -1
        values = [2*np.sin(k*.03), -sign*load, sign*load, np.cos(k*.04), q, -q, 0., 0., 3.]
        ok = fn(stamp, 3000 if k == 210 else 0, int(not k), 6 if k == 100 else 0,
                (ct.c_float*9)(*np.deg2rad(values)), out)
        require(ok, f"双轴回放第 {k} 拍中断")
        if k:
            rows.append(list(out))
    return np.array(rows)


def history(versions):
    for dll in versions.values():
        check_history(dll)
    a, b = [replay(dll, 0) for dll in versions.values()]
    np.testing.assert_array_equal(b, replay(versions["lead"], 2**32-955000))
    np.testing.assert_array_equal(a[:, [0, 3, 4, 5]], b[:, [0, 3, 4, 5]])
    np.testing.assert_array_equal(a[:75, :6], b[:75, :6])
    require(np.all(np.any(a[:99, 1:3] != b[:99, 1:3], axis=0)), "两轴必须实际改变过输出")
    for k in (100, 210, 310):
        require(np.all(b[k-2, 6:] > .75) and np.all(b[k-1, 6:] == 0), "无效观测没有清空运动历史")
    return len(b)


def reconstructed(versions, evidence, folder):
    """只从原记录提取所需关节运动，重建等效双轴底座输入，闭环中不再喂原编码器或姿态"""
    report, ti, angles = analyze(evidence/"first.log", evidence/"first-can.csv")
    servo = np.array([report[k]["model"]["servo"] for k in TILT])
    t = np.arange(0., ti[-1], .001)
    ideal = CubicSpline(ti, angles-angles[0])(np.maximum(t, ti[0]))
    base = np.zeros((len(t), 3))
    base[:, 1:] = -np.deg2rad(ideal)
    rows = []
    signals = {"t_s": t}
    for tag, dll in versions.items():
        for delay, gyro in ((0, 0), (0, 10), (1, 0)):
            result, data = evaluate(bind(dll), 0, base, 0, len(t)-1, servo, np.array(PLANTS["nominal"]), delay, gyro)
            require(result["status"] == 0, f"{tag} 双轴重建中断")
            for i, key in enumerate(TILT):
                q = data[:, 4+i]
                if not delay and not gyro:
                    signals[key+"_ideal"] = ideal[:, i]
                    signals[key+"_"+tag+"_joint"] = q
                    signals[key+"_"+tag+"_load"] = data[:, 1+i]
                for phase in (key, "MIX"):
                    mask = segment(t, phase)
                    fit = lag(t[mask], ideal[mask, i], np.c_[t, q])
                    y = data[mask, 1+i]
                    rows.append(dict(version=tag, axis=key, phase=phase, extra_ms=10*delay, gyro_ms=gyro,
                                     lag_ms=fit["ms"], rms_deg=rms(y), peak_deg=np.max(abs(y)),
                                     limited=int(np.count_nonzero(data[mask, 9].astype(int) & (2 << i)))))
    table(folder/"reconstructed.csv", rows)
    np.savetxt(folder/"signals.csv", np.column_stack(list(signals.values()))[::10], delimiter=",",
               header=",".join(signals), comments="", fmt="%.7f")
    return [r for r in rows if not r["extra_ms"] and not r["gyro_ms"]], servo


def stop_phase(versions, servo, folder):
    """分别在速度峰值、行程端点和中间相位停住，停后 3 秒统计反向峰值"""
    summary = {}
    for idx, key in enumerate(TILT, 1):
        rows = []
        for amp, hz, phase, delay in itertools.product((5., 12.), (.5, 1., 1.5, 2.), range(8), (0, 1)):
            stop = 6000
            time = np.minimum(np.arange(stop+3001), stop)*.001
            ramp = np.minimum(time*2, 1.)
            base = np.zeros((len(time), 3))
            base[:, idx] = np.deg2rad(amp)*np.sin(2*np.pi*hz*time + phase*np.pi/4)*ramp**3*(10-15*ramp+6*ramp*ramp)
            row = dict(amp=amp, hz=hz, phase_deg=45*phase, delay_ms=10*delay)
            for tag in ("stock", "lead"):
                score, out = evaluate(bind(versions[tag]), 0, base, 1000, stop, servo, np.array(PLANTS["nominal"]), delay, 0)
                require(score["status"] == 0, f"{key} 相位急停仿真退出")
                for metric in ("rms", "post", "reverse", "tail"):
                    row[tag+"_"+metric] = score[key.lower()+"_"+metric]
                row[tag+"_stop"] = out[stop, idx]
            rows.append(row)
        summary[key] = paired(rows, ("rms", "post", "reverse", "tail"))
        table(folder/("stop_"+key+".csv"), rows)
    return summary


def resonance(versions, folder):
    """分别从静止和持续侧倾切入激励，检查补偿启用后是否还会激发柔性模态"""
    plant = identify()
    tracking_rows = {}
    for tag, dll in versions.items():
        v = tracking(dll, plant, folder/tag)
        tracking_rows[tag] = {k: v[k] for k in ("lag_1hz_ms", "full_overshoot_deg", "t90_ms", "last_second_pp_deg")}
    rows = []
    for shift in (.9, .95, 1., 1.05, 1.1):
        model = shift_mode(plant, shift)
        for step, delay, gain in itertools.product((-5, -3, -1, 1, 3, 5), (0, 1), (.6, 1., 1.2)):
            row = dict(shift=shift, step=step, delay_ms=delay*10, fusion=gain)
            for tag, dll in versions.items():
                y = closed_loop(dll, model, step=step, delay=delay, fusion=gain)["y"]
                row[tag+"_over"] = max(0., np.max(np.sign(step)*(y-step)))
                row[tag+"_tail"] = np.ptp(y[-100:])
            rows.append(row)
    table(folder/"steps.csv", rows)
    result = dict(tracking=tracking_rows, steps=len(rows), worst_over_delta=max(r["lead_over"]-r["stock_over"] for r in rows),
                  worst_step_tail_delta=max(r["lead_tail"]-r["stock_tail"] for r in rows))
    t = np.arange(600)*.01
    x = np.minimum(t*2, 1.)
    warmup = 5*np.sin(t*2*np.pi)*x**3*(10-15*x+6*x*x)
    for warm in (False, True):
        rows = []
        for angle, hz in itertools.product((.5, 1., 3., 5.), (.5, 1., 2., 2.5, 3., 3.1, 3.2, 3.25, 3.3, 3.4, 3.5, 3.6, 4.)):
            motion = burst(angle, hz)
            if warm:
                motion = np.r_[warmup, motion]
            row = dict(angle=angle, hz=hz)
            for tag, dll in versions.items():
                y = closed_loop(dll, plant, step=0., base=motion, seconds=len(motion)*.01)["y"][-1000:]
                row[tag+"_during"] = np.ptp(y[:400])
                row[tag+"_first"] = np.ptp(y[400:500])
                row[tag+"_tail"] = np.ptp(y[-100:])
            rows.append(row)
        name = "warm" if warm else "cold"
        table(folder/(name+".csv"), rows)
        result[name] = paired(rows, ("during", "first", "tail"))
    return result


def paired(rows, keys):
    report = {"n": len(rows)}
    for key in keys:
        a, b = np.array([[r[tag+"_"+key] for r in rows] for tag in ("stock", "lead")])
        report[key] = dict(means=[a.mean(), b.mean()], maxima=[max(a), max(b)], worst_delta=max(b-a),
                           increased=int(sum(b > a)), over_code=int(sum(b-a > CODE)), reduced=int(sum(b < a)))
    return report


def combined(versions, folder):
    """沿用原四组种子，另留一组新轨迹，保留每一例而非只比较均值"""
    model, _ = fit_servo(block for path in (STEP, STEP.parent/"roll-joint-dev.log")
                         for block in segments(path, request_domain=True))
    keys = ("rms", "reverse", "post", "tail", "late_pp")
    summary = {}
    for name, seeds in (("original", SEEDS), ("additional", ((813750, 96),)), ("holdout", ((583042, 128),))):
        rows = []
        for seed, count in seeds:
            for case, inputs in disturbances(model, count, seed):
                base, start, stop, *args = inputs
                extended = np.concatenate([base, np.repeat(base[-1:], 9000, axis=0)])
                pair = {k: dict(case, axis=k) for k in TILT}
                for tag, dll in versions.items():
                    score, trace = evaluate(bind(dll), 0, extended, start, stop, *args)
                    require(score["status"] == 0, f"{tag} 闭环退出 {case} {score}")
                    for n, axis in enumerate(TILT, 1):
                        row = pair[axis]
                        for metric in keys[:-1]:
                            row[tag+"_"+metric] = score[axis.lower()+"_"+metric]
                        row[tag+"_late_pp"] = np.ptp(trace[stop+3000:, n])
                        row[tag+"_stop"] = trace[stop, n]
                rows.extend(pair.values())
            print(name, seed, count*2, flush=True)
        table(folder/(name+".csv"), rows)
        for axis, plant in itertools.product(TILT, ("rigid", "flex")):
            category = [r for r in rows if r["motion"] == "random_"+plant and r["axis"] == axis]
            summary["_".join((name, axis, plant))] = paired(category, keys)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--evidence", type=Path, help="包含第一轮 first.log 和 first-can.csv 的目录")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--quick", action="store_true", help="跳过组合运动压力测试")
    args = parser.parse_args()
    versions = {"stock": controller(args.out/"stock", *PROFILE),
                "lead": controller(args.out/"lead", *PROFILE, "GIMBAL_TILT_LEAD_BENCH")}
    report = dict(yaw_equal_frames=history(versions))
    if args.evidence:
        simple = controller(args.out/"short", *PROFILE, "GIMBAL_HOST_FILTER_MS=2")
        report["reconstruction"], servo = reconstructed(dict(versions, short=simple), args.evidence, args.out)
        report["phase_stops"] = stop_phase(versions, servo, args.out)
    report["resonance"] = resonance(versions, args.out)
    if not args.quick:
        report["combined"] = combined(versions, args.out)
    (args.out/"comparison.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()
