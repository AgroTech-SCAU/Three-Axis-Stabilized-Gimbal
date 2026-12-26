"""用相同输入比较 ROLL 闭环，所有试次只在主机内存中运行"""

import argparse
import csv
import ctypes as ct
import itertools
import json
from pathlib import Path

import numpy as np

from check_roll_blend import replay, require
from gimbal_compare import bind, disturbances, evaluate
from roll_mpc import PERIOD, ROOT, STEP as MAX_STEP, identify as fit_servo, segments
from roll_oscillation import FINAL, STEP, harmonic, samples, summary
from roll_response import closed_loop, controller, identify, shift_mode, step_scores
from roll_trials import table

SEEDS = ((20261227, 128), (46192, 128), (217803, 256), (748719, 128))


def replay_axes(controllers):
    """叠加非零 YAW 和 PITCH，同一传感器输入下逐拍核对旁轴指令及调度"""
    recorded = {}
    for path in (STEP, FINAL):
        data = samples(path)
        rows = data["rows"]
        times = [(r["ref_us"], r["imu_us"], r["rx_us"]) for r in rows]
        t = data["ref"]
        values = np.c_[data["q"], data["y"], data["v"], data["y"]+data["e"], data["u"],
                       4*np.sin(6*t), 3*np.cos(4*t)]
        first = None
        for dll in controllers.values():
            y = replay(dll, times, values)[:, [0, 2, 3, 4]]
            if first is None:
                first = y
            np.testing.assert_array_equal(y, first)
        # 原始横滚输入另算一次，避免混入上面人为叠加的旁轴角度
        n = int(np.searchsorted(t, 2.45))
        hz = summary(**data)["fitted_hz"]
        values[:n, 5:] = 0.
        q = harmonic(t[1:n], data["q"][1:n], hz)
        group = dict(hz=hz, rows=n-1)
        for tag, dll in controllers.items():
            out = replay(dll, times[:n], values[:n])
            require(np.all(out[:, 4] == 1), "记录窗口存在漏拍")
            if tag == "r26":
                group["command_error_deg"] = max(abs(out[:, 1]-data["u"][1:n]))
                require(group["command_error_deg"] < .001, "R26 记录未复现")
            u = harmonic(t[1:n], out[:, 1], hz)
            group[tag] = dict(amplitude_deg=abs(u), command_minus_encoder_deg=abs(u-q),
                              relative_phase_deg=np.angle(u/q, deg=True))
        recorded[path.name] = group
    return recorded


def check_history(dll):
    """接管时的非零初值、重复提交、时钟回绕、反馈缺口和连续取消"""
    stamps = [(t, t, t) for t in (0, 10000, 20000, 20000, 30000, 70000, 80000)]
    values = np.array([[17., 12., 0., 12., 17., 0., 0.]] * len(stamps))
    flat = replay(dll, stamps, values)
    np.testing.assert_allclose(flat[:, 1], 17., atol=1e-5)
    values[2:, 1] = [12.2, 12.2, 12.4, 13., 13.]
    values[1:5, 2] = 20.
    result = replay(dll, stamps, values)
    np.testing.assert_array_equal(result[:, 4], [1, 1, 0, 1, 1, 1])
    np.testing.assert_allclose(result[4:, 5], 13., atol=1e-5)
    shifted = [tuple(i+2**32-15000 for i in stamp) for stamp in stamps]
    np.testing.assert_array_equal(result, replay(dll, shifted, values))
    np.testing.assert_array_equal(np.delete(result, 2, axis=0),
                                  replay(dll, stamps[:3]+stamps[4:], np.delete(values, 3, axis=0)))
    require(dll.roll_host_start(0), "横滚接管失败")
    row = (ct.c_float*7)()
    previous = start = 0.
    for tick, cancel in enumerate([0, 1, 1, 0, 1, 0], 1):
        if not cancel:
            start = previous
        require(dll.roll_host_step(tick*10000, 0., 0., 0., .12, cancel, row), "取消回放失败")
        require(row[4] == start and abs(row[0]-start) <= MAX_STEP+1e-6, "取消后重复消耗位置步长")
        previous = row[0]


def motion(angle, ticks, abrupt):
    s = np.minimum(np.arange(600)/ticks, 1.)
    return angle*(s*(2-s) if abrupt else s**3*(10-15*s+6*s*s))


def burst(angle, hz):
    t = np.arange(1000)*PERIOD
    x = np.clip(np.minimum(t, 4-t)*2, 0., 1.)
    return angle*np.sin(2*np.pi*hz*t)*x**3*(10-15*x+6*x*x)


def tracking(dll, plant, folder):
    step = closed_loop(dll, plant)
    score = step_scores(step)
    # 工程对照沿用 ±0.5°，另算给定值的 2%，尾帧还在带外时无调节时间
    for key, width in (("settle_ms", .5), ("settle_2pct_ms", .1)):
        outside = np.flatnonzero(abs(step["y"]-5.) > width)
        first = int(outside[-1]+1) if len(outside) else 0
        score[key] = first*10 if first < len(step["y"]) else None
    first10 = np.interp(.5, np.maximum.accumulate(step["y"]), step["t"])
    score["rise_ms"] = None if score["t90_ms"] is None else score["t90_ms"]-1000*first10
    score["full_overshoot_deg"] = max(0., max(step["y"])-5.)
    score["min_100_to_200ms_deg"] = min(step["y"][10:21])
    score["iae_500ms_deg_s"] = float(np.sum(abs(step["y"][:50]-5.))*PERIOD)
    np.savetxt(folder/"step.csv", np.column_stack(list(step.values())), delimiter=",",
               header="t_s,load_deg,encoder_deg,rate_dps,command_deg,integral_deg,base_deg", comments="")
    sine = []
    t = step["t"]
    x = np.minimum(2*t, 1.)
    for hz in (.5, 1., 1.5, 2.):
        phase = 2*np.pi*hz*t
        base = 5*np.sin(phase)*x**3*(10-15*x+6*x*x)
        s = closed_loop(dll, plant, step=0., base=base)
        # 末四秒包含整数个周期，反向编码器位移相对底座的相位折算为时间
        fit = np.exp(-1j*phase[200:])
        response = (-s["q"][200:] @ fit)/(base[200:] @ fit)
        sine.append(dict(hz=hz, lag_ms=-1000*np.angle(response)/(2*np.pi*hz),
                         gain=abs(response), rms=np.sqrt(np.mean(s["y"][200:]**2)),
                         phase_deg=np.rad2deg(np.angle(response))))
    table(folder/"sine.csv", sine)
    score["lag_1hz_ms"] = sine[1]["lag_ms"]
    score["lag_2hz_ms"] = sine[-1]["lag_ms"]
    moves = []
    for abrupt, ticks in ((False, (10, 20, 30, 50)), (True, (4, 5, 6, 8, 10, 15, 20, 30, 40))):
        for a, n in itertools.product((-5, -3, -1, 1, 3, 5), ticks):
            y = closed_loop(dll, plant, step=0., base=motion(a, n, abrupt))["y"]
            moves.append(dict(abrupt=abrupt, angle=a, duration_ms=10*n,
                              rms=np.sqrt(np.mean(y[:n]**2)), reverse=max(0., -min(np.sign(a)*y[n:n+100])),
                              tail=np.ptp(y[-100:])))
    table(folder/"moves.csv", moves)
    for name, abrupt in (("smooth", False), ("fast", True)):
        group = [r for r in moves if r["abrupt"] == abrupt]
        score[name] = dict(n=len(group), rms=np.mean([r["rms"] for r in group]),
                           reverse=np.mean([r["reverse"] for r in group]), max_tail=max(r["tail"] for r in group))
    return score


def compare_moves(folder):
    def columns(tag):
        return np.loadtxt(folder/tag/"moves.csv", skiprows=1, delimiter=",", usecols=(1, 2, 3, 4, 5))
    before, after = columns("ac491eb"), columns("tracking")
    np.testing.assert_array_equal(before[:, :2], after[:, :2])
    return dict(count=len(before), rms_increased=int(sum(after[:, 2] > before[:, 2])),
                reverse_increased=int(sum(after[:, 3] > before[:, 3])),
                max_reverse_increase=float(max(after[:, 3]-before[:, 3])))


def restart(dll, plant, folder):
    """同一次接管内先扰动再静置 6 s，检查下一次跟随是否仍被抑振权重拖慢"""
    rows = []
    for amplitude, hz in ((0., 1.), (.5, 3.4), (1., 3.3), (5., 3.4), (5., 1.), (5., 1.5)):
        first = burst(amplitude, hz)
        for angle in (5., -5.):
            base = np.r_[first, motion(angle, 20, False)]
            s = closed_loop(dll, plant, step=0., base=base, seconds=len(base)*PERIOD)
            q = s["q"][len(first):]
            y = s["y"][len(first):]
            response = -(q-q[0])/angle
            require(max(response) >= .9, "再次动作没有到达 90%")
            rows.append(dict(first_deg=amplitude, hz=hz, angle=angle,
                             t90_ms=np.interp(.9, np.maximum.accumulate(response), np.arange(len(q))*10),
                             reverse=max(0., -min(np.sign(angle)*y[20:120])), tail=np.ptp(y[-100:])))
    table(folder/"restart.csv", rows)
    return dict(reference_ms=rows[0]["t90_ms"], max_ms=max(r["t90_ms"] for r in rows),
                max_reverse=max(r["reverse"] for r in rows), max_tail=max(r["tail"] for r in rows))


def sweeps(controllers, plant, folder):
    rows = []
    for factor in (.9, .95, 1., 1.05, 1.1):
        model = shift_mode(plant, factor)
        for a, delay, gain in itertools.product((-5, -3, -1, 1, 3, 5), (0, 1), (.6, 1., 1.2)):
            row = dict(factor=factor, angle=a, delay_ms=10*delay, fusion=gain)
            for tag, dll in controllers.items():
                y = closed_loop(dll, model, step=a, delay=delay, fusion=gain)["y"]
                row[tag+"_over"] = max(0., max(np.sign(a)*(y[:50]-a)))
                row[tag+"_full_over"] = max(0., max(np.sign(a)*(y-a)))
                row[tag+"_tail"] = np.ptp(y[-100:])
            rows.append(row)
    table(folder/"sensitivity.csv", rows)
    bursts = []
    for a, hz in itertools.product((.5, 1., 3., 5.), (.5, 1., 2., 2.5, 3., 3.1, 3.2, 3.25, 3.3, 3.4, 3.5, 3.6, 4.)):
        base = burst(a, hz)
        row = dict(angle=a, hz=hz)
        for tag, dll in controllers.items():
            y = closed_loop(dll, plant, step=0., base=base, seconds=10.)["y"]
            row[tag+"_first"] = np.ptp(y[400:500])
            row[tag+"_tail"] = np.ptp(y[-100:])
        bursts.append(row)
    table(folder/"bursts.csv", bursts)
    return {tag: dict(step_max_tail=max(r[tag+"_tail"] for r in rows),
                      max_over_increase=max(r[tag+"_over"]-r["ac491eb_over"] for r in rows),
                      max_full_over_increase=max(r[tag+"_full_over"]-r["ac491eb_full_over"] for r in rows),
                      burst_max_tail=max(r[tag+"_tail"] for r in bursts),
                      burst_above_half=sum(int(r[tag+"_tail"] > .5) for r in bursts)) for tag in controllers}


def refits(controllers, folder):
    """同一次事件的不同拟合窗，只检验模型敏感性，不当成独立实测"""
    rows = []
    for end, taps in itertools.product((1., 1.25, 1.5, 1.75, 2.), (5, 7, 9)):
        plant = identify(end, taps)
        row = dict(end_s=end, taps=taps)
        for tag, dll in controllers.items():
            out = closed_loop(dll, plant, step=0., base=burst(.5, 3.25), seconds=10.)
            row[tag+"_tail"] = np.ptp(out["y"][-100:])
        rows.append(row)
    table(folder/"refits.csv", rows)
    return {tag: max(r[tag+"_tail"] for r in rows) for tag in controllers}


def hold_sensitivity(before, after, plant, folder, holdout=False):
    """0 到 4 码仅为假设的执行端间隙，不能把四码跟踪差直接认作回差"""
    rows = []
    angles = (-4, -2, 2, 4) if holdout else (-5, -3, -1, 1, 3, 5)
    for angle in angles:
        if holdout:
            cases = [(f"ramp_{n}ticks", motion(angle, n, False), n) for n in (10, 30, 50)]
        else:
            cases = [("step", None, 0), ("ramp", motion(angle, 20, False), 20),
                     ("burst", burst(angle, 3.4), 400), ("sine", burst(angle, 1.), 400)]
        for name, base, stop in cases:
            target = angle if base is None else 0.
            seconds = 6. if base is None else len(base)*PERIOD
            for gap in range(5):
                row = dict(play_codes=gap, angle=angle, motion=name)
                for tag, dll in (("reference", before), ("candidate", after)):
                    y = closed_loop(dll, plant, step=target, base=base, seconds=seconds, play_codes=gap)["y"]
                    row[tag+"_error"] = np.abs(y[-200:]-target).max()
                    row[tag+"_pp"] = np.ptp(y[-100:])
                    if holdout:
                        row[tag+"_reverse"] = max(0., -np.min(np.sign(angle)*y[stop:stop+100]))
                rows.append(row)
    table(folder/("holdout.csv" if holdout else "hold.csv"), rows)
    summary = {}
    for key in (("error", "pp", "reverse") if holdout else ("error", "pp")):
        diff = np.array([r["candidate_"+key]-r["reference_"+key] for r in rows])
        summary[key] = dict(n=len(rows), better=int(sum(diff < -1e-6)), worse=int(sum(diff > 1e-6)),
                            max_increase=float(diff.max()), reference_max=max(r["reference_"+key] for r in rows),
                            candidate_max=max(r["candidate_"+key] for r in rows))
    return summary


def combined(controllers, folder, seed, count):
    model, _ = fit_servo(block for path in (STEP, STEP.parent/"roll-joint-dev.log")
                         for block in segments(path, request_domain=True))
    rows = []
    for case, inputs in disturbances(model, count, seed):
        row = dict(case)
        for tag, dll in controllers.items():
            score, _ = evaluate(bind(dll), 0, *inputs)
            row.update({tag+"_"+k: v for k, v in score.items() if k.startswith("roll_") or k in ("status", "exit_ms")})
        # 保留原来停后 3 s 的读数，延长到 12 s 并覆盖完整尾段，避免只在采样点看似平静
        base, *rest = inputs
        require(len(base)-1-inputs[2] == 3000, "组合仿真停后窗口已改变")
        extended = np.concatenate([base, np.repeat(base[-1:], 9000, axis=0)])
        late, trace = evaluate(bind(controllers["tracking"]), 0, extended, *rest)
        row["tracking_extended_status"] = late["status"]
        if not late["status"]:
            row["tracking_tail_6s"] = np.ptp(trace[len(base)+2500:len(base)+3000, 1])
            row["tracking_tail_12s"] = late["roll_tail"]
            row["tracking_pp_3_to_12s"] = np.ptp(trace[len(base)-1:, 1])
        rows.append(row)
    table(folder/f"combined-{seed}.csv", rows)
    results = {}
    for kind in ("random_rigid", "random_flex"):
        group = [r for r in rows if r["motion"] == kind]
        common = [r for r in group if all(not r[tag+"_status"] for tag in controllers)]
        stats = dict(count=len(group), common=len(common))
        late = [r for r in group if not r["tracking_extended_status"]]
        stats["tracking_extended_exits"] = len(group)-len(late)
        if late:
            for key in ("tail_6s", "tail_12s", "pp_3_to_12s"):
                stats["tracking_max_"+key] = max(r["tracking_"+key] for r in late)
        paired = [r for r in group if not r["tracking_status"] and not r["ac491eb_status"]]
        if paired:
            delta = np.array([r["tracking_roll_reverse"]-r["ac491eb_roll_reverse"] for r in paired])
            stats.update(paired=len(paired), reverse_increased=int(sum(delta > 0)),
                         worst_increase_deg=max(delta), worst_sample=paired[int(np.argmax(delta))]["sample"])
        for tag in controllers:
            stats[tag+"_exits"] = sum(int(r[tag+"_status"] != 0) for r in group)
            complete = [r for r in group if not r[tag+"_status"]]
            if complete:
                tail = [r[tag+"_roll_tail"] for r in complete]
                stats[tag+"_all_max_tail"] = max(tail)
                stats[tag+"_tail_above_half"] = sum(x > .5 for x in tail)
            if common:
                for metric in ("rms", "reverse", "tail"):
                    values = [r[tag+"_roll_"+metric] for r in common]
                    stats[tag+"_"+metric] = np.mean(values)
                    stats[tag+"_max_"+metric] = max(values)
        results[kind] = stats
    return results


def paired(reference, candidate):
    """仅比较同一工况，不允许某版中断后缩减分母"""
    summary = {}

    def compare(name, count, keys, fields):
        def read(folder):
            with (folder/name).open(encoding="utf-8-sig") as f:
                rows = list(csv.DictReader(f))
            index = {tuple(r[k] for k in keys.split()): r for r in rows}
            require(len(index) == len(rows) == count, f"{name} 样本数不符或重复")
            return index

        before, after = read(reference), read(candidate)
        require(before.keys() == after.keys(), f"{name} 输入条件不同")
        if name.startswith("combined-"):
            for row in (*before.values(), *after.values()):
                require(row["tracking_status"] == row["tracking_extended_status"] == "0",
                        f"{name} 存在中断 {row['motion']} {row['sample']}")
        stats = {}
        for field in fields.split():
            diff = np.array([float(after[k][field])-float(before[k][field]) for k in before])
            require(np.isfinite(diff).all(), f"{name} {field} 非有限")
            worst = int(diff.argmax())
            stats[field] = dict(worse=int(sum(diff > 1e-6)), better=int(sum(diff < -1e-6)),
                                max_delta=diff[worst], case=list(before)[worst])
        summary[name] = dict(n=count, changes=stats)

    compare("tracking/moves.csv", 78, "abrupt angle duration_ms", "rms reverse tail")
    compare("tracking/sine.csv", 4, "hz", "lag_ms rms")
    compare("sensitivity.csv", 180, "factor angle delay_ms fusion", "tracking_over tracking_full_over tracking_tail")
    compare("bursts.csv", 52, "angle hz", "tracking_tail")
    compare("refits.csv", 15, "end_s taps", "tracking_tail")
    compare("restart.csv", 12, "first_deg hz angle", "t90_ms reverse tail")
    for seed, count in SEEDS:
        compare(f"combined-{seed}.csv", 2*count, "motion sample seed abrupt hz radius delay gyro_ms",
                "tracking_roll_rms tracking_roll_reverse tracking_roll_tail tracking_pp_3_to_12s")
    return summary


def check_regression(scores):
    """标称和单轴逐项比较，三轴统计保留逐对反例，不以均值代替每例结果"""
    new, old = scores["tracking"], scores["ac491eb"]
    for key in ("t90_ms", "settle_ms", "full_overshoot_deg", "lag_1hz_ms", "lag_2hz_ms", "last_second_pp_deg"):
        require(new[key] is not None and new[key] <= old[key], f"标称退化 {key}")
    period_ms = 1000*PERIOD
    require(new["t90_ms"] <= scores["r26"]["t90_ms"]+period_ms, "阶跃比 R26 慢超过一拍")
    again = scores["restart"]
    require(again["max_ms"] <= again["reference_ms"]+period_ms, "再次跟随拖慢超过一拍")
    sweeps = scores["sweeps"]["tracking"]
    require(max(sweeps["max_over_increase"], sweeps["max_full_over_increase"]) <= 1e-6, "阶跃超调增加")
    require(not scores["moves"]["rms_increased"] and not scores["moves"]["reverse_increased"], "单轴跟随或停后反向峰值退化")
    require(max(sweeps["step_max_tail"], sweeps["burst_max_tail"], scores["refit_max_tail"]["tracking"]) < .5,
            "单轴残振峰峰值超出 0.5° 观察线")
    if "paired" in scores:
        for name, group in scores["paired"].items():
            for field, stats in group["changes"].items():
                require(not stats["worse"], f"相对实测版退化 {name} {field} {stats}")
        hold = scores["hold"]
        require(hold["error"]["better"] and not (hold["error"]["worse"] or hold["pp"]["worse"]),
                "保持偏差未改善或残振增加")
        holdout = scores["holdout"]
        require(not (holdout["error"]["worse"] or holdout["reverse"]["worse"]),
                "额外运动的保持偏差或停后反向峰值增加")
        if holdout["pp"]["worse"]:
            print("额外运动出现末秒峰峰值增加，保留反例并继续使用原默认配置", holdout["pp"])
    for seed, groups in scores.items():
        if not seed.isdigit():
            continue
        for name, group in groups.items():
            label = f"{seed} {name}"
            require(group["common"] and not group["tracking_exits"] and not group["tracking_extended_exits"],
                    f"组合仿真中断 {label}")
            require(group["tracking_max_pp_3_to_12s"] < .5, f"停后第 3 至 12 秒残振超出观察线 {label}")
            for metric in ("rms", "reverse", "max_reverse"):
                require(group["tracking_"+metric] <= group["ac491eb_"+metric], f"组合统计退化 {label} {metric}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT/"build"/"roll-tracking")
    parser.add_argument("--settle", action="store_true", help="单独评估横滚静态补偿，需指定独立输出目录")
    parser.add_argument("--reference", type=Path, help="未启用 --settle 时的 RollTracking 对照目录")
    args = parser.parse_args()
    # 只切横滚控制器，三轴仿真统一使用 ac491eb 的 YAW MIT 编码 Kp 16、Kd 40
    profiles = {"r26": ("GIMBAL_ROLL_BASELINE",), "ac491eb": (),
                "tracking": ("GIMBAL_ROLL_BLEND_BENCH", "GIMBAL_ROLL_TRACKING_BENCH")}
    if args.settle:
        if not args.reference or args.out.resolve() in (args.reference.resolve(), (ROOT/"build"/"roll-tracking").resolve()):
            parser.error("请用 --reference 和 --out 分开指定实测版与候选结果目录")
        prior = json.loads((args.reference/"metrics.json").read_text(encoding="utf-8"))
        if prior.get("profile") != "RollTracking":
            parser.error("请先用当前工具重新生成 RollTracking 对照")
        check_regression(prior)
        reference = controller(args.out/"reference", "GIMBAL_HOST_YAW_KD_CODE=40", *profiles["tracking"])
        profiles["tracking"] += ("GIMBAL_ROLL_SETTLE_BENCH",)
    elif args.reference:
        parser.error("--reference 只用于 --settle 对照")
    controllers = {tag: controller(args.out/tag, "GIMBAL_HOST_YAW_KD_CODE=40", *flags)
                   for tag, flags in profiles.items()}
    recorded = replay_axes(controllers)
    check_history(controllers["tracking"])
    plant = identify()
    scores = {name: tracking(dll, plant, args.out/name) for name, dll in controllers.items()}
    scores["profile"] = "RollSettle" if args.settle else "RollTracking"
    if args.settle:
        scores["hold"] = hold_sensitivity(reference, controllers["tracking"], plant, args.out)
        scores["holdout"] = hold_sensitivity(reference, controllers["tracking"], plant, args.out, holdout=True)
    scores["recorded"] = recorded
    scores["moves"] = compare_moves(args.out)
    scores["restart"] = restart(controllers["tracking"], plant, args.out)
    scores["sweeps"] = sweeps(controllers, plant, args.out)
    scores["refit_max_tail"] = refits(controllers, args.out)
    for seed, count in SEEDS:
        scores[str(seed)] = combined(controllers, args.out, seed, count)
    if args.settle:
        scores["paired"] = paired(args.reference, args.out)
    text = json.dumps(scores, indent=2, allow_nan=False)
    (args.out/"metrics.json").write_text(text+"\n", encoding="utf-8")
    print(text)
    check_regression(scores)


if __name__ == "__main__":
    main()
