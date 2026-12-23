"""用相同输入比较 ROLL 闭环，所有试次只在主机内存中运行"""

import argparse
import itertools
import json
from pathlib import Path

import numpy as np

from check_roll_blend import replay
from gimbal_compare import bind, disturbances, evaluate
from roll_mpc import PERIOD, ROOT, identify as fit_servo, segments
from roll_oscillation import FINAL, STEP, samples
from roll_response import closed_loop, controller, identify, shift_mode, step_scores
from roll_trials import table


def replay_axes(controllers):
    """叠加非零 YAW 和 PITCH，同一传感器输入下逐拍核对旁轴指令及调度"""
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
    outside = np.flatnonzero(abs(step["y"]-5.) > .5)
    score["settle_ms"] = int(outside[-1]+1)*10 if outside[-1] < 550 else None
    score["full_overshoot_deg"] = max(0., max(step["y"])-5.)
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
                         gain=abs(response), rms=np.sqrt(np.mean(s["y"][200:]**2))))
    table(folder/"sine.csv", sine)
    score["lag_1hz_ms"] = sine[1]["lag_ms"]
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


def sweeps(controllers, plant, folder):
    rows = []
    for factor in (.9, .95, 1., 1.05, 1.1):
        model = shift_mode(plant, factor)
        for a, delay, gain in itertools.product((-5, -3, -1, 1, 3, 5), (0, 1), (.6, 1., 1.2)):
            row = dict(factor=factor, angle=a, delay_ms=10*delay, fusion=gain)
            for tag, dll in controllers.items():
                y = closed_loop(dll, model, step=a, delay=delay, fusion=gain)["y"]
                row[tag+"_over"] = max(0., max(np.sign(a)*(y[:50]-a)))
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
                      burst_max_tail=max(r[tag+"_tail"] for r in bursts),
                      burst_above_half=sum(int(r[tag+"_tail"] > .5) for r in bursts)) for tag in controllers}


def combined(controllers, folder, seed, count):
    model, _ = fit_servo(block for path in (STEP, STEP.parent/"roll-joint-dev.log")
                         for block in segments(path, request_domain=True))
    rows = []
    for case, inputs in disturbances(model, count, seed):
        row = dict(case)
        for tag, dll in controllers.items():
            score, _ = evaluate(bind(dll), 0, *inputs)
            row.update({tag+"_"+k: v for k, v in score.items() if k.startswith("roll_") or k in ("status", "exit_ms")})
        rows.append(row)
    table(folder/f"combined-{seed}.csv", rows)
    results = {}
    for kind in ("random_rigid", "random_flex"):
        group = [r for r in rows if r["motion"] == kind]
        common = [r for r in group if all(not r[tag+"_status"] for tag in controllers)]
        stats = dict(count=len(group), common=len(common))
        for tag in controllers:
            stats[tag+"_exits"] = sum(int(r[tag+"_status"] != 0) for r in group)
            if common:
                for metric in ("rms", "reverse", "tail"):
                    values = [r[tag+"_roll_"+metric] for r in common]
                    stats[tag+"_"+metric] = np.mean(values)
                    stats[tag+"_max_"+metric] = max(values)
        results[kind] = stats
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT/"build"/"roll-tracking")
    args = parser.parse_args()
    # 只切横滚控制器，三轴仿真统一使用 ac491eb 的 YAW MIT 编码 Kp 16、Kd 40
    profiles = {"r26": ("GIMBAL_ROLL_BASELINE",), "ac491eb": (),
                "tracking": ("GIMBAL_ROLL_BLEND_BENCH", "GIMBAL_ROLL_TRACKING_BENCH")}
    controllers = {tag: controller(args.out/tag, "GIMBAL_HOST_YAW_KD_CODE=40", *flags)
                   for tag, flags in profiles.items()}
    replay_axes(controllers)
    plant = identify()
    scores = {name: tracking(dll, plant, args.out/name) for name, dll in controllers.items()}
    scores["sweeps"] = sweeps(controllers, plant, args.out)
    for seed in (20261227, 46192):
        scores[str(seed)] = combined(controllers, args.out, seed, 128)
    text = json.dumps(scores, indent=2, allow_nan=False)
    (args.out/"metrics.json").write_text(text+"\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
