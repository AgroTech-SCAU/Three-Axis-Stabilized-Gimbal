"""汇总同一工况下独立冻结的增稳窗口，禁止跨窗口计算间隔或位置差"""

import argparse
import contextlib
import io
import json
import math
from collections import Counter
from pathlib import Path

from analyze_ht import (AXES, YAW_LIMIT_DEG, add_yaw_limit_argument, analyze_axis, annotate_frames,
                        distribution, make_report, read_dump, yaw_near_limit_deg)


def window(path, yaw_limit_deg=YAW_LIMIT_DEG):
    summaries = []
    with contextlib.redirect_stdout(io.StringIO()):
        rows, bus, overwritten = read_dump(path, summaries)
        annotate_frames(rows)
        for axis in range(len(AXES)):
            analyze_axis(axis, [r for r in rows if r["axis"] == axis])
        report = make_report(rows, bus, overwritten, summaries, yaw_limit_deg)
    if bus.get("watch_release"):
        raise ValueError(f"{path} 为退出观测窗口，请单独分析")
    if not rows or not report["window_us"] or overwritten:
        raise ValueError(f"{path} 为空或已覆盖，转用 analyze_ht.py 核对保留段")
    if any(r.get("action") in ("enable", "disable", "stop", "special", "read_state") for r in rows):
        raise ValueError(f"{path} 含握手或释放请求，请单独分析")
    if not all(report["axes"][a]["window"]["samples"] for a in AXES):
        raise ValueError(f"{path} 缺少增稳样本")
    return report, rows


def rms_deg(stats, key):
    if any(s[key] is None for s in stats):
        return None
    squares = sum(s[key] ** 2 * s["samples"] for s in stats)
    return math.degrees(math.sqrt(squares / sum(s["samples"] for s in stats)) * 1e-6)


def summarize(paths, yaw_limit_deg=YAW_LIMIT_DEG):
    reports, rows = [], []
    seen = set()
    for path in paths:
        report, events = window(path, yaw_limit_deg)
        key = (report["bus"]["start_us"], report["bus"]["end_us"])
        if key in seen:
            raise ValueError(f"{path} 重复的起止时标，检查是否重读同一次冻结")
        seen.add(key)
        reports.append(report)
        rows.extend(events)

    duration = sum(r["window_us"] for r in reports)
    result = {
        "yaw_limit_deg": yaw_limit_deg,
        "windows": [str(p) for p in paths], "total_us": duration,
        "bus": {k: sum(r["bus"].get(k, 0) for r in reports) for k in
                ("queued", "confirmed", "cancelled", "dropped", "loss_events", "conflicts")},
        "unresolved_tx": sum(r["unresolved_tx"] for r in reports),
        "loop_gap_max_us": max(r["loop_us"]["gap"] for r in reports),
        "axes": {},
    }
    if all("stage_wall_time_pct" in r for r in reports):
        result["stage_wall_time_pct"] = {
            k: 100 * sum(r["loop_us"]["sum_" + k] for r in reports) / duration
            for k in ("imu", "bus", "control", "console")}
    for axis, name in enumerate(AXES):
        data = [row for row in rows if row["axis"] == axis]
        stats = [r["axes"][name]["window"] for r in reports]
        key = "dm_position_rad" if axis == 0 else "ht_position_rad"
        positions = [r[key] for r in data if key in r]
        info = result["axes"][name] = {
            "samples": sum(s["samples"] for s in stats),
            "error_rms_deg": rms_deg(stats, "error_rms_urad"),
            "gyro_rms_deg_s": rms_deg(stats, "gyro_rms_urads"),
            "error_peak_deg": math.degrees(max(s["error_peak_urad"] for s in stats) * 1e-6),
            "gyro_peak_deg_s": math.degrees(max(s["gyro_peak_urads"] for s in stats) * 1e-6),
            "encoder_pp_deg": math.degrees(max(positions) - min(positions)) if positions else None,
            "rx_count": len(positions),
            "actions": dict(Counter(r["action"] for r in data if r["event"] == 8)),
            "cancelled": dict(Counter(r["action"] for r in data if r["event"] == 13)),
        }
        if axis == 0:
            threshold = math.radians(yaw_near_limit_deg(yaw_limit_deg))
            info["mit_near_limit_confirmed"] = sum(
                abs(r["tx_position_rad"]) >= threshold for r in data if "tx_position_rad" in r)
        else:
            info["query_rejected"] = sum(s["rejected"] for s in stats)
            info["limited"] = sum(bool(r["limited"]) for r in data if r["event"] == 0)
        for k in ("tx_step_rad", "step_urad", "dv_rad_s", "ht_position_delta_rad", "ht_integral_residual_rad",
                  "dm_integral_residual_rad", "ht_speed_rad_s", "dm_speed_rad_s"):
            if any(k in r for r in data):
                info["abs_" + k] = distribution(abs(r[k]) for r in data if k in r)
        for k in ("rx_gap_us", "tx_to_rx_us", "queue_us", "age_us", "imu_age_us",
                  "command_gap_us", "query_tx_gap_us", "target_tx_gap_us", "mit_tx_gap_us",
                  "target_to_empty_us", "interposed_mit_us"):
            if any(k in r for r in data):
                info[k] = distribution(r[k] for r in data if k in r)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("logs", nargs="+", type=Path, help="同一镜像、同一工况下的完整 RUN 窗口")
    p.add_argument("--report", type=Path, help="输出 JSON，省略时输出到终端")
    add_yaw_limit_argument(p)
    args = p.parse_args()
    if args.report and any(x.resolve() == args.report.resolve() for x in args.logs):
        p.error("报告不能覆盖原始数据")
    try:
        text = json.dumps(summarize(args.logs, args.yaw_limit_deg), indent=2, ensure_ascii=False, allow_nan=False)
        if args.report:
            args.report.write_text(text + "\n", encoding="utf-8")
        else:
            print(text)
    except (ValueError, KeyError, IndexError, OSError) as exc:
        p.error(str(exc))


if __name__ == "__main__":
    main()
