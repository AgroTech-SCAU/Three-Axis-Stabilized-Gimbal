"""分析一次 trace ht 导出，保留 DWT 微秒与 HAL 毫秒两个时钟域"""

import argparse
import csv
import math
import re
import statistics
from collections import defaultdict
from pathlib import Path

AXES = ("YAW", "ROLL", "PITCH")
EVENTS = ("accepted", "rejected", "MIT", "busy", "query", "feedback",
          "status?", "other", "tx", "unknown", "dm_feedback", "dm_parameter", "dm_other", "cancelled")
MASK = (1 << 32) - 1
HT_PERIOD_US = 10000


def delta(new, old):
    return ((new - old + (1 << 31)) & MASK) - (1 << 31)


def read_dump(path):
    text = path.read_text(encoding="utf-8-sig", errors="replace")
    starts = list(re.finditer(r"TRACE count=(\d+) overwritten=(\d+)", text))
    if len(starts) != 1:
        raise ValueError("每个文件需要一段独立的 trace ht 导出")
    start = starts[0]
    body, end, _ = text[start.end():].partition("TRACE end")
    if not end:
        raise ValueError("缺少 TRACE end，导出未完成")
    lines = re.findall(r"(?:ht,|HT )[^\r\n]+", body)
    if not lines or not lines[0].startswith("ht,event_us,"):
        raise ValueError("缺少 trace ht 表头")
    header = lines[0].strip().split(",")[1:]
    summaries, rows = [], []
    for line in lines[1:]:
        if line.startswith("HT "):
            summaries.append(line)
            continue
        fields = line.strip().split(",")[1:]
        if len(fields) != len(header) or not re.fullmatch(r"[a-fA-F0-9]{16}", fields[-1]):
            raise ValueError("事件行截断或损坏")
        row = {k: v.upper() if k in ("id", "data") else int(v)
               for k, v in zip(header, fields)}
        if not (0 <= row["axis"] < 3 and 0 <= row["event"] < len(EVENTS)
                and 0 <= row["dlc"] <= 8 and 0 <= int(row["id"], 16) <= 0x1FFFFFFF):
            raise ValueError("帧字段超出范围")
        rows.append(row)
    if len(rows) != int(start[1]) or len(summaries) != 6 or not summaries[0].startswith("HT bus "):
        raise ValueError("记录数量与导出头不符或缺少统计行")
    bus = {k: int(v) for k, v in re.findall(r"(\w+)=(\d+)", summaries[0])}
    if delta(bus["end_us"], bus["start_us"]) < 0:
        raise ValueError("窗口过长，请分段采集")
    for row in rows:
        # 无法展开的事件只按收集时刻放置，不用于发帧间隔
        tick = row["ref_us"] if row["event"] == 9 else row["event_us"]
        if row["event"] == 13:
            tick = row["request_us"]
        row["t_us"] = delta(tick, bus["start_us"])
        row["kind"] = EVENTS[row["event"]]
        row["motor"] = AXES[row["axis"]]
    rows.sort(key=lambda r: r["t_us"])
    print(start[0], *summaries, sep="\n")
    return rows, bus, int(start[2])


def describe(name, values):
    if not values:
        return
    values.sort()
    p95 = values[math.ceil(0.95 * len(values)) - 1]
    print(f"  {name:<22} n={len(values):3} median={statistics.median(values):.4g}"
          f" p95={p95:.4g} max={values[-1]:.4g}")


def analyze_axis(axis, rows):
    metrics = defaultdict(list)
    previous = {}
    last_attempt = last_command = last_speed = None
    waiting = misses = accepted = rejected = 0
    rx = ("y_us", "r_us", "p_us")[axis]
    for r in rows:
        event, t = r["event"], r["t_us"]
        if event == 4:
            r["query_late_ms"] = delta(r["attempt_ms"], r["due_ms"])
            metrics["query_late_ms"].append(r["query_late_ms"])
            if r["result"]:
                rejected += 1
            else:
                accepted += 1
                misses += waiting
                waiting = 1
        if event in (5, 10):
            waiting = 0
            if "rx" in previous:
                r["rx_gap_us"] = t - previous["rx"]
                metrics["rx_gap_us"].append(r["rx_gap_us"])
            previous["rx"] = t
        if event in (0, 1):
            ref = r["ref_us"]
            r["age_us"] = delta(ref, r[rx])
            r["imu_age_us"] = delta(ref, r["imu_us"])
            r["roll_pitch_skew_us"] = delta(r["r_us"], r["p_us"])
            for key in ("age_us", "imu_age_us"):
                metrics[key].append(r[key])
            if last_attempt is not None:
                late = max(0, delta(ref, last_attempt) - HT_PERIOD_US)
                r["late_us"] = late
                r["ready_delay_us"] = max(0, min(late, r["age_us"], r["imu_age_us"]))
                for key in ("late_us", "ready_delay_us"):
                    metrics[key].append(r[key])
            last_attempt = ref
        if event == 0:
            if last_command is not None:
                dt = t - last_command["t_us"]
                step = r["target_urad"] - last_command["target_urad"]
                r["command_gap_us"], r["step_urad"] = dt, step
                metrics["command_gap_us"].append(dt)
                metrics["abs_step_urad"].append(abs(step))
                if dt > 0:
                    speed = step / dt
                    r["speed_rad_s"] = speed
                    metrics["abs_speed_rad_s"].append(abs(speed))
                    if last_speed is not None:
                        r["dv_rad_s"] = speed - last_speed
                        metrics["abs_dv_rad_s"].append(abs(speed - last_speed))
                    last_speed = speed
            last_command = r
        if event == 8:
            r["queue_us"] = delta(r["event_us"], r["request_us"])
            metrics["queue_us"].append(r["queue_us"])
            data = bytes.fromhex(r["data"])[:r["dlc"]]
            if axis == 0:
                group = "yaw"
            elif data.startswith(b"\x17\x01"):
                group = "query"
            elif data.startswith(b"\x07\x35") and len(data) == 8:
                group = "target"
                r["speed_code"] = int.from_bytes(data[2:4], "little", signed=True)
                r["position_code"] = int.from_bytes(data[6:], "little", signed=True)
            else:
                continue
            if group in previous:
                key = group + "_tx_gap_us"
                r[key] = t - previous[group]
                metrics[key].append(r[key])
            previous[group] = t
    print(f"{AXES[axis]} rows={len(rows)} queued_queries={accepted} rejected={rejected}"
          f" no_rx_before_next_query={misses} open_at_end={waiting}")
    for key, values in metrics.items():
        describe(key, values)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--timeline", type=Path, help="按事件时刻导出 CSV")
    args = parser.parse_args()
    try:
        rows, bus, overwritten = read_dump(args.log)
        print(f"unconfirmed={bus['queued'] - bus['confirmed']}")
        if overwritten or bus["dropped"] or bus["conflicts"] or bus["loss_events"]:
            print("记录有覆盖、丢失或配对冲突，以下仅统计保留行，不能据此断言电机缺帧")
        if not bus["stamps"] or (bus["queued"] and not bus["confirmed"]):
            print("硬件时标不可用，线上发帧时刻未知")
        if not rows:
            return
        # 经典 CAN 含帧间隔，不含填充位，去掉跨出右边界的末帧
        span = rows[-1]["t_us"] - rows[0]["t_us"]
        bits = sum((67 if r.get("extended", int(r["id"], 16) > 0x7FF) else 47) + 8 * r["dlc"]
                   for r in rows if r["event"] in (5, 6, 7, 8, 10, 11, 12) and r["t_us"] < rows[-1]["t_us"])
        if span and bits:
            print(f"retained_us={span} observed_load_estimate={100 * bits / span:.2f}%")
        for axis in range(3):
            analyze_axis(axis, [r for r in rows if r["axis"] == axis])
        if len(rows) <= 20:
            for row in rows:
                print(row["t_us"], row["motor"], row["kind"], row["id"], row["data"])
        if args.timeline:
            if args.timeline.resolve() == args.log.resolve():
                parser.error("导出文件与原始日志必须不同")
            keys = ["t_us", "motor", "kind"]
            keys.extend(sorted(set().union(*(r.keys() for r in rows)) - set(keys)))
            with args.timeline.open("w", newline="", encoding="utf-8-sig") as out:
                writer = csv.DictWriter(out, fieldnames=keys)
                writer.writeheader()
                writer.writerows(rows)
    except (ValueError, KeyError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
