"""按同一零位分组，分析台架原始日志，输出板载相对姿态，绝对测角精度另测"""

import argparse
import csv
import json
from pathlib import Path
import re

import numpy as np

from analyze_ht import AXES, MASK, delta
from analyze_tilt import read_trace, degrees
from roll_compare import metrics
from summarize_yaw import summarize


def table(path, rows):
    if not rows:
        return
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        writer.writerows(rows)


def static_window(text):
    body, stop, _ = text.partition("RAW off")
    if body.count("RAW 10Hz 10s") != 1 or not stop:
        raise ValueError("需要一次完整 RAW 记录")
    rows = list(csv.DictReader(line for line in body.splitlines() if line.startswith("imu,")))
    if len(rows) < 2 or any(r["valid"] != "1" or r["calibrated"] != "1" for r in rows):
        raise ValueError("静止窗缺少有效姿态")
    times = [delta(int(r["gyro_us"]), int(rows[0]["gyro_us"])) / 1e6 for r in rows]
    dt = np.diff(times)
    angles = np.array([[float(r[a.lower()]) for a in AXES] for r in rows])
    if not np.all(np.isfinite(angles)) or np.any(dt <= 0):
        raise ValueError("原始时标或角度异常")
    deg = np.rad2deg(np.unwrap(angles, axis=0))
    timeline = [dict(time_s=t, **dict(zip(AXES, a, strict=True))) for t, a in zip(times, deg, strict=True)]
    stats = [dict(axis=axis, samples=len(rows), span_s=times[-1], max_gap_s=float(dt.max()),
                  quality="ok" if times[-1] >= 9.5 and dt.max() < .15 else "incomplete",
                  stationary=sum(r["stationary"] == "1" for r in rows),
                  mean_deg=float(x.mean()), std_deg=float(x.std()), pp_deg=float(np.ptp(x)),
                  drift_deg=float(x[-1]-x[0])) for axis, x in zip(AXES, deg.T, strict=True)]
    return stats, timeline


def marker(text):
    found = re.findall(r"^(joint_)?trial,(\d+),(\d+),(\d+),(-?\d+),(-?\d+),(-?\d+)$", text, re.M)
    if len(found) != 1 or text.count("TRACE end") != 1:
        raise ValueError("需要一次独立、有标记的完整导出")
    joint = bool(found[0][0])
    index, us, axis, initial, start, target = map(int, found[0][1:])
    if not 0 <= axis < len(AXES) or not 0 <= us <= MASK:
        raise ValueError("试次时标或轴号无效")
    ack = "TRACE YAW recording" if axis == 0 else "TRACE TILT recording"
    if text.count(ack) != 1 or not text.index(ack) < text.index("trial,") < text.index("TRACE count=") < text.index("TRACE end"):
        raise ValueError("启动回执、试次标记或导出顺序错误")
    if joint:
        if axis != 1:
            raise ValueError("仅支持 ROLL 关节辨识")
        return dict(trial=index, event_us=us, axis=AXES[axis], load_reference_deg=degrees(initial),
                    joint_from_deg=degrees(start), joint_to_deg=degrees(target), direction=1)
    return dict(trial=index, event_us=us, axis=AXES[axis], initial_deg=degrees(initial),
                start_deg=degrees(start), target_deg=degrees(target), direction=int(np.sign(target-start)))


def residual_motion(t, load, tq, encoder, rate):
    """各通道按自己的采样时刻拟合同一频率，去掉常量与线性漂移"""
    if any(np.count_nonzero((ts >= .35) & (ts <= 2.45)) < 150 for ts in (t, tq)):
        return {}

    def fit(freq, times, series):
        window = (times >= .35) & (times <= 2.45)
        x, y = times[window], series[window]
        phase = x*freq*2*np.pi
        design = np.column_stack([np.ones_like(x), x, np.cos(phase), -np.sin(phase)])
        c = np.linalg.lstsq(design, y, rcond=None)[0]
        return np.sum((y-design@c)**2), c[2]+1j*c[3]

    freq = min(np.arange(1., 15.01, .01), key=lambda f: fit(f, t, load)[0])
    fused = fit(freq, t, load)[1]
    joint = fit(freq, tq, encoder)[1]
    gyro = np.cumsum(np.r_[0., .5*(rate[1:]+rate[:-1])*np.diff(t)])
    integrated = fit(freq, t, gyro)[1]
    values = dict(load_tail_pp_deg=float(np.ptp(load[(t >= 1) & (t <= 2.45)])),
                  encoder_tail_pp_deg=float(np.ptp(encoder[(tq >= 1) & (tq <= 2.45)])),
                  imu_minus_encoder_us=float(np.mean(t-tq)*1e6))
    if min(abs(fused), abs(joint)) >= .036:
        values.update(fitted_hz=round(float(freq), 2), load_amp_deg=abs(fused), encoder_amp_deg=abs(joint),
                      load_relative_phase_deg=np.angle(fused/joint, deg=True),
                      gyro_integral_amp_deg=abs(integrated), fusion_difference_amp_deg=abs(fused-integrated))
        if abs(integrated) >= .036:
            values["gyro_relative_phase_deg"] = np.angle(integrated/joint, deg=True)
    return values


def trial(path, text, stop_us=None):
    meta = marker(text)
    rows, overwritten, totals = read_trace(path)
    axis = AXES.index(meta["axis"])
    if not axis:
        raise ValueError("YAW 只有分段极值，请用 summarize_yaw")
    part = [r for r in rows if r["axis"] == axis]
    if len(part) < 2:
        raise ValueError("缺少试验轴数据")
    origin = meta["event_us"]
    joint = "joint_from_deg" in meta
    points = []
    for r in part:
        # 参考值按控制时刻选择，姿态回到 IMU 采样时刻，二者可能跨过同一标记
        goal = (meta["load_reference_deg"] if joint else
                meta["target_deg"] if delta(r["ref_us"], origin) >= 0 else meta["start_deg"])
        load = goal - degrees(r["error_urad"])
        points.append(dict(**r, time_s=delta(r["imu_us"], origin)*1e-6, target_deg=goal,
                           load_deg=load, encoder_deg=degrees(r["q_urad"]), request_deg=degrees(r["cmd_urad"])))
    t = np.array([p["time_s"] for p in points])
    load = np.array([p["load_deg"] for p in points])
    skipped = sum(delta(b["rx_seq"], a["rx_seq"]) != 1 for a, b in zip(part, part[1:]))
    gaps = int(np.sum((np.diff(t) > .015) | (np.diff(t) <= 0)))
    stat = dict(meta, test="joint" if joint else "step" if meta["direction"] else "disturbance", samples=len(t),
                overwritten=overwritten, before_s=-t[0], after_s=t[-1], rejected=sum(not r["accepted"] for r in part),
                cancelled=sum(r["previous_cancelled"] for r in part), gaps=gaps, sequence_gaps=skipped,
                limited=sum(r["accepted"] and r["limited"] for r in part),
                run_waits=len(re.findall(r"\[WAIT\] reason=|state=RUN_WAIT\b", text)))
    for name, total in (totals or {}).items():
        stat[name.lower()+"_max_gap_us"] = total["max_gap_us"]
    # 试验前也可能读过计数，只使用冻结记录导出结束后的最终统计
    _, _, final = text.partition("TRACE end")
    for record in re.findall(r"(?:MPC mode=|peak_us loop=|irq_peak_us can_rx=|yaw_mit queued=)[^\n]+", final):
        for key, value in re.findall(r"(\w+)=(-?\d+)", record):
            stat["timing_"+key] = int(value)
    stat["quality"] = "ok"
    if "SAFE_STOP" in text or re.search(r"\bfault=(?!NONE)\w+", text):
        stat["quality"] = "fault"
    elif t[0] > -.2 or t[-1] < 2.45:
        stat["quality"] = "truncated"
    elif gaps or skipped:
        stat["quality"] = "gap"
    elif ("MPC mode=" in text or "BENCH selected=" in text) and not re.search(
            r"\bMPC mode=[012] n=\d+ [^\n]+ fail=\d+ [^\n]+ reject=\d+\b", final):
        stat["quality"] = "missing_stats"
    elif stat.get("timing_fail") or (stat.get("timing_mode") == 2 and not stat.get("timing_n")):
        stat["quality"] = "fallback"
    elif stat["rejected"] or stat["cancelled"] or stat["run_waits"]:
        stat["quality"] = "interrupted"
    if stat["quality"] in ("fault", "truncated", "gap"):
        return stat, points
    # 保持全部试次相同的观察时长，标记后最后 50 ms 留给传输和调度抖动
    span = (t >= 0.) & (t <= 2.45)
    ts = t[span]
    if joint:
        if stop_us is not None:
            raise ValueError("关节辨识不接受底座停止时刻")
        q = np.array([p["encoder_deg"] for p in points])
        before, end = (t >= -.2) & (t < 0), (t >= 2.25) & (t <= 2.45)
        tail = (t >= 1) & (t <= 2.45)
        stat.update(encoder_delta_deg=float(q[end].mean()-q[before].mean()),
                    load_delta_deg=float(load[end].mean()-load[before].mean()),
                    encoder_tail_pp_deg=float(np.ptp(q[tail])), load_tail_pp_deg=float(np.ptp(load[tail])))
        return stat, points
    e = meta["target_deg"]-load[span]
    if meta["direction"]:
        if stop_us is not None:
            raise ValueError("固定目标阶跃不接受底座停止时刻")
        start = 0.
        tq = np.array([delta(r["rx_us"], origin)*1e-6 for r in part])
        stat.update(residual_motion(t, load, tq, np.array([r["encoder_deg"] for r in points]),
                                    np.array([degrees(r["rate_urads"]) for r in part])))
    elif stop_us is not None:
        start = delta(stop_us, origin)*1e-6
        if not 0 <= start <= ts[-1]:
            raise ValueError("底座停止时标超出记录")
    else:
        start = None
    result = metrics(ts-(start or 0.), e, meta["direction"])
    # 1° 目标在触发时就可能位于原 ±1° 带内，另报同口径的窄带时间
    if meta["direction"]:
        tight = metrics(ts, e, meta["direction"], band=.2)
        stat.update(tight_ms=tight["settle_ms"], tight_reexit=tight["reexit"],
                    travel_deg=float(load[(t >= 2.25) & (t <= 2.45)].mean()-load[(t >= -.2) & (t < 0)].mean()))
    if start is None or ts[-1]-start < .5:
        result.update(settle_ms=None, reexit=None)
        stat["settling"] = "unknown_stop" if start is None else "short"
    else:
        stat["settling"] = "reexit" if result["reexit"] else "settled" if result["settle_ms"] is not None else "unsettled"
    stat.update(result)
    stat["final_minus_target_deg"] = -float(e[ts >= 2.25].mean())
    return stat, points


def repeatability(stats):
    # 同一组只接收同零位、同载荷、同一控制器的记录
    groups = {}
    for r in stats:
        if r.get("quality") == "ok" and r.get("test") == "step" and r.get("settling") == "settled" and not r.get("reexit"):
            key = r["axis"], round(r["target_deg"], 3)
            groups.setdefault(key, {-1: [], 1: []})[r["direction"]].append(r["final_minus_target_deg"])
    result = []
    for (axis, target), g in groups.items():
        neg, pos = g[-1], g[1]
        result.append(dict(axis=axis, target_deg=target, neg_n=len(neg), pos_n=len(pos),
                           neg_range_deg=float(np.ptp(neg)) if len(neg) >= 2 else None,
                           pos_range_deg=float(np.ptp(pos)) if len(pos) >= 2 else None,
                           mean_gap_deg=abs(float(np.mean(pos)-np.mean(neg))) if pos and neg else None,
                           sufficient=min(len(neg), len(pos)) >= 3))
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("logs", type=Path, nargs="+")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--group", required=True, help="同固件、载荷、零位和模式的标识")
    p.add_argument("--base-stop-us", type=int)
    args = p.parse_args()
    if args.base_stop_us is not None and len(args.logs) != 1:
        p.error("单个停止时标只能用于一个扰动窗口")
    if len({f.read_bytes() for f in args.logs}) != len(args.logs):
        p.error("不能重复统计同一份日志")
    stats, timeline = [], []
    for path in args.logs:
        data = path.read_text(encoding="utf-8-sig", errors="replace")
        if "BOOT gimbal-" in data:
            raise ValueError(f"{path} 有重启记录")
        if "RAW 10Hz 10s" in data:
            summaries, points = static_window(data)
        elif "TRACE YAW recording" in data:
            summary = summarize(path)
            points = summary.pop("rows")
            summaries = [dict(marker(data), **summary, quality="segments_only")]
        else:
            summary, points = trial(path, data, args.base_stop_us)
            summaries = [summary]
        source = dict(group=args.group, log=str(path))
        stats.extend([{**source, **s} for s in summaries])
        timeline.extend([{**source, **r} for r in points])
    args.out.mkdir(exist_ok=True, parents=True)
    table(args.out/"metrics.csv", stats)
    table(args.out/"timeline.csv", timeline)
    table(args.out/"repeatability.csv", repeatability(stats))
    print(json.dumps(stats, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
