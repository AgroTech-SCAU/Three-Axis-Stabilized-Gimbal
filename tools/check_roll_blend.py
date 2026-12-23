"""离线比较 R26 与 RollBlend，所有验收数字都来自仿真或固定输入回放"""

import argparse
import ctypes as ct
import itertools
import json
from pathlib import Path

import numpy as np

from gimbal_compare import bind, disturbances, evaluate
from roll_mpc import ROOT, identify as fit_servo, segments
from roll_oscillation import STEP, FINAL, harmonic, samples, summary
from roll_response import CODE, controller, identify, shift_mode, closed_loop, step_scores
from roll_trials import table


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def replay(dll, stamps, values):
    fn = dll.roll_host_replay
    vec = ct.POINTER(ct.c_float)
    fn.argtypes = [ct.c_uint32]*3 + [ct.c_int, vec, vec]
    out = (ct.c_float*6)()
    records = []
    for i, (times, row) in enumerate(zip(stamps, values, strict=True)):
        ok = fn(*times, int(i == 0), (ct.c_float*7)(*np.deg2rad(row)), out)
        require(ok == 1, f"回放在第 {i} 拍中断")
        if i:
            records.append(list(out))
    result = np.array(records)
    result[:, [0, 1, 2, 3, 5]] = np.rad2deg(result[:, [0, 1, 2, 3, 5]])
    return result


def check_samples(dlls):
    # 同样的非零三轴输入，跨过微秒计数回绕，中途重复 IMU，再跳过一次积分窗
    dt = np.array([0, 10000, 10000, 20000, 60000, 70000])
    stamps = [(int(t), int(t), int(t)) for t in dt+2**32-15000]
    values = np.array([[1., 0., 20., 0., 1., 0., 0.], [1., .2, 20., 0., 1., .8, -.6],
                       [1., .2, 20., 0., 1., .8, -.6], [1., 1.1, 20., 0., 1., 1., -1.],
                       [1., 2., 0., 0., 1., .6, .4], [1., 2., 0., 0., 1., .5, .2]])
    old, new = [replay(d, stamps, values) for d in dlls]
    require(np.array_equal(old[:, [0, 2, 3, 4]], new[:, [0, 2, 3, 4]]), "旁轴、原始误差或调度改变")
    require(np.array_equal(new[:, 4], [1, 0, 1, 1, 1]), "重复采样仍提交")
    require(np.allclose(new[:, 5], [.2, .2, 1.1-.7*300/310, 2., 2.], atol=1e-5), "积分、时钟回绕或断续恢复异常")
    require(np.array_equal(new, replay(dlls[1], stamps, values)), "再接管残留上轮状态")


def recorded(dlls, path, folder):
    a = samples(path)
    hz = summary(**a)["fitted_hz"]
    n = int(np.searchsorted(a["ref"], 2.45))
    times = [(r["ref_us"], r["imu_us"], r["rx_us"]) for r in a["rows"][:n]]
    t = a["ref"][:n]
    inputs = np.column_stack((a["q"], a["y"], a["v"], a["y"]+a["e"], a["u"]))[:n]
    old, new = [replay(d, times, np.c_[inputs, np.zeros((n, 2))]) for d in dlls]
    # 另一次输入叠加已知非零航向、俯仰，只比较相同传感器快照下的指令
    inputs = np.c_[inputs, 4*np.sin(6*t), 3*np.cos(4*t)]
    a1, b1 = [replay(d, times, inputs) for d in dlls]
    require(np.array_equal(a1[:, [0, 2, 3, 4]], b1[:, [0, 2, 3, 4]]), "旁轴指令或原始误差改变")
    require(np.all(old[:, 4] == 1) and np.all(new[:, 4] == 1), "原始调度未复现")
    predicted = np.max(abs(old[:, 1] - a["u"][1:n]))
    require(predicted < .001, "R26 命令回放偏差超过 0.001°")
    u0, u1 = [harmonic(t[1:], values[:, 1], hz) for values in (old, new)]
    require(abs(u1) < abs(u0), "回放命令的振荡频率分量未下降")
    label = "step" if path == STEP else "final"
    np.savetxt(folder/(label+"-replay.csv"), np.c_[t[1:], a["u"][1:n], old[:, 1], new[:, 1]], delimiter=",",
               header="time_s,logged_deg,r26_deg,blend_deg", comments="")
    return dict(rows=n-1, r26_max_error_deg=predicted, r26_cmd_amp_deg=abs(u0), blend_cmd_amp_deg=abs(u1),
                phase_change_deg=np.angle(u1/u0, deg=True))


def basic(dlls, plant, folder):
    scores = {}
    for name, dll in zip(("r26", "blend"), dlls, strict=True):
        x = closed_loop(dll, plant)
        scores[name] = step_scores(x)
        np.savetxt(folder/(name+".csv"), np.column_stack(list(x.values())), delimiter=",",
                   header="t_s,load_deg,encoder_deg,rate_dps,command_deg,integral_deg,base_deg", comments="")
    a, b = scores.values()
    require(3.1 < a["fitted_hz"] < 3.5 and 1.2 < a["holdout_pp_deg"] < 2., "原振荡未复现")
    for key in ("t90_ms", "overshoot_deg", "holdout_pp_deg", "last_second_pp_deg"):
        require(b[key] <= a[key], "标称模型退化 "+key)
    for name, flags in (("angle_only", (1, 0)), ("tuning_only", (0, 1))):
        scores[name] = step_scores(closed_loop(dlls[1], plant, ablation=flags))
    return scores


def refit(dlls, folder):
    rows = []
    for end, taps in itertools.product((1., 1.25, 1.5, 1.75, 2.), (5, 7, 9)):
        model = identify(end, taps)
        row = dict(end_s=end, taps=taps, slow_mode_hz=model[2][0])
        for tag, dll in zip(("r26", "blend"), dlls, strict=True):
            x = closed_loop(dll, model)
            y = x["y"]
            row[tag+"_pp"] = np.ptp(y[-100:])
            row[tag+"_over"] = max(0., max(y[:50])-5.)
            row[tag+"_t90_ms"] = 1000*np.interp(4.5, np.maximum.accumulate(y[:50]), x["t"][:50])
        rows.append(row)
    table(folder/"refit.csv", rows)
    return dict(count=len(rows), max_t90_increase_ms=max(r["blend_t90_ms"]-r["r26_t90_ms"] for r in rows),
                reduced_both=sum(int(r["blend_pp"] < r["r26_pp"] and r["blend_over"] < r["r26_over"]) for r in rows))


def local(dlls, plant, folder):
    rows = []
    for factor in (.9, .95, 1., 1.05, 1.1):
        model = shift_mode(plant, factor)
        for angle, delay, scale in itertools.product((-5, -3, -1, 1, 3, 5), (0, 1), (.6, 1., 1.2)):
            row = dict(factor=factor, angle=angle, delay=delay, fusion=scale)
            for tag, dll in zip(("r26", "blend"), dlls, strict=True):
                y = closed_loop(dll, model, step=angle, fusion=scale, delay=delay)["y"]
                row[tag+"_pp"] = np.ptp(y[-100:])
                row[tag+"_over"] = max(0., np.max(np.sign(angle)*(y[:50]-angle)))
            rows.append(row)
    table(folder/"sensitivity.csv", rows)
    require(max(r["blend_pp"] for r in rows) < .5, "局部模型仍有超过 0.5° 的末秒振荡")
    require(max(r["blend_over"]-r["r26_over"] for r in rows) <= CODE, "阶跃首峰增量超过一个编码器码距")
    return dict(count=len(rows), r26_above_half=sum(int(r["r26_pp"] > .5) for r in rows),
                blend_max_pp_deg=max(r["blend_pp"] for r in rows),
                worse_over=sum(int(r["blend_over"]-r["r26_over"] > CODE) for r in rows),
                max_over_increase_deg=max(r["blend_over"]-r["r26_over"] for r in rows))


def follow(dlls, plant, folder):
    rows = []
    for angle, ticks in itertools.product((-5, -3, -1, 1, 3, 5), (10, 20, 30, 50)):
        progress = np.minimum(np.arange(600)/ticks, 1.)
        base = angle*progress**3*(10-15*progress+6*progress**2)
        row = dict(angle=angle, duration_ms=10*ticks)
        for tag, dll in zip(("r26", "blend"), dlls, strict=True):
            y = closed_loop(dll, plant, step=0., base=base)["y"]
            row[tag+"_rms"] = np.sqrt(np.mean(y[:ticks]**2))
            row[tag+"_reverse"] = max(0., -min(np.sign(angle)*y[ticks:ticks+100]))
        rows.append(row)
    table(folder/"tilt.csv", rows)
    require(all(r["blend_rms"] <= r["r26_rms"] and r["blend_reverse"] <= r["r26_reverse"] for r in rows),
            "标称小幅侧倾的跟随或反向峰值退化")
    return dict(count=len(rows), **{key: np.mean([r[key] for r in rows]) for key in rows[0]
                                  if key.startswith(("blend_", "r26_"))})


def combined(dlls, folder, seed):
    coeff, _ = fit_servo(block for path in (STEP, STEP.parent/"roll-joint-dev.log")
                         for block in segments(path, request_domain=True))
    rows = []
    for case, inputs in disturbances(coeff, 128, seed):
        row = dict(case)
        for tag, dll in zip(("r26", "blend"), dlls, strict=True):
            score, _ = evaluate(bind(dll), 0, *inputs)
            row.update({tag+"_"+k: v for k, v in score.items() if k.startswith("roll_") or k in ("status", "exit_ms")})
        rows.append(row)
    table(folder/f"combined-{seed}.csv", rows)
    groups = {}
    for motion in ("random_rigid", "random_flex"):
        group = [r for r in rows if r["motion"] == motion]
        both = [r for r in group if not r["r26_status"] and not r["blend_status"]]
        stats = dict(seed=seed, count=len(group), complete_pairs=len(both))
        for tag in ("r26", "blend"):
            stats[tag+"_exits"] = sum(int(bool(r[tag+"_status"])) for r in group)
            for metric in ("rms", "peak", "reverse", "tail"):
                key = tag+"_roll_"+metric
                stats[key] = np.mean([r[key] for r in both])
        diff = [r["blend_roll_reverse"]-r["r26_roll_reverse"] for r in both]
        stats.update(worse_reverse=sum(int(d > CODE) for d in diff), worst_reverse_increase_deg=max(diff),
                     better_rms=sum(int(r["blend_roll_rms"] < r["r26_roll_rms"]) for r in both))
        groups[motion] = stats
    require(groups["random_rigid"]["complete_pairs"] == 128, "刚性模型出现提前退出")
    require(groups["random_rigid"]["blend_roll_rms"] <= groups["random_rigid"]["r26_roll_rms"],
            "组合扰动平均跟随退化")
    return groups


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT/"build"/"roll-blend-check")
    folder = parser.parse_args().out
    dlls = controller(folder/"r26", "GIMBAL_ROLL_BASELINE"), controller(folder/"blend", "GIMBAL_ROLL_BLEND_BENCH")
    check_samples(dlls)
    plant = identify()
    results = dict(step_trace=recorded(dlls, STEP, folder), final_trace=recorded(dlls, FINAL, folder),
                   step=basic(dlls, plant, folder), refit=refit(dlls, folder), tilt=follow(dlls, plant, folder),
                   local=local(dlls, plant, folder), combined=combined(dlls, folder, 20261227),
                   independent=combined(dlls, folder, 46192))
    text = json.dumps(results, indent=2, allow_nan=False)
    (folder/"metrics.json").write_text(text+"\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
