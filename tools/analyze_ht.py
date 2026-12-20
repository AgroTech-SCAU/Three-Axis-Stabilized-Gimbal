"""分析一次 trace ht 导出，保留 DWT 微秒与 HAL 毫秒两个时钟域"""

import argparse
import csv
import json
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
HT_POSITION_RAD = math.tau / 10000
HT_SPEED_RAD_S = math.tau / 4000
YAW_LIMIT_DEG = 120
YAW_LIMITS = (45, YAW_LIMIT_DEG)


def add_yaw_limit_argument(parser):
    parser.add_argument("--yaw-limit-deg", type=int, choices=YAW_LIMITS, default=YAW_LIMIT_DEG,
                        help="本次固件的 YAW 关节限位绝对值，R21 及以前选 45，R22 起默认 120")


def yaw_near_limit_deg(limit_deg):
    if limit_deg not in YAW_LIMITS:
        raise ValueError("YAW 限位应为 45 或 120 度")
    return limit_deg - 0.05


def delta(new, old):
    return ((new - old + (1 << 31)) & MASK) - (1 << 31)


def dm_speed_code(data):
    return data[3] * 16 + (data[4] >> 4)


def dm_speed_rad_s(code):
    return code * 90 / 4095 - 45


def read_dump(path, summaries_out=None):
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
    if summaries_out is not None:
        summaries_out.extend(summaries)
    print(start[0], *summaries, sep="\n")
    return rows, bus, int(start[2])


def describe(name, values):
    if not values:
        return
    values.sort()
    p95 = values[math.ceil(0.95 * len(values)) - 1]
    print(f"  {name:<22} n={len(values):3} median={statistics.median(values):.4g}"
          f" p95={p95:.4g} max={values[-1]:.4g}")


def frame_action(row):
    """按项目实际帧头区分查询、位置请求和握手"""
    data = bytes.fromhex(row["data"])[:row["dlc"]]
    if row["axis"]:
        if data.startswith(b"\x17\x01"):
            return "query"
        if len(data) == 8 and data.startswith(b"\x07\x35"):
            return "target"
        if data == b"\x01\x00\x00":
            return "stop"
    elif int(row["id"], 16) == 1 and len(data) == 8:
        if data[:7] == b"\xff" * 7:
            return {0xFD: "disable", 0xFC: "enable"}.get(data[7], "special")
        return "mit"
    elif int(row["id"], 16) == 0x7FF and data == b"\x01\x00\xcc" + bytes(5):
        return "read_state"
    return "other"


def annotate_frames(rows):
    """只有相邻的同轴已确认传输和回包才计算时差，记录的是时间关联"""
    pending = {}
    previous_ht = {}
    previous_tx = {}
    target_tx = {}
    last_mit_us = None
    previous = None
    for r in rows:
        axis = r["axis"]
        if r["event"] in (8, 9, 13):
            action = r["action"] = frame_action(r)
            if action == "mit":
                r["mit_position_rad"] = int(r["data"][:4], 16) * 25 / 65535 - 12.5
            if r["event"] == 8 and action in ("query", "disable", "enable", "read_state", "mit"):
                pending[axis] = r
            else:
                pending.pop(axis, None)
        # 只匹配高擎目标后同轴紧邻的零长度帧，不推断它是驱动器执行确认
        if axis and r["event"] in (5, 6, 7, 8, 9, 13):
            start = target_tx.pop(axis, None)
            if (start is not None and r["event"] == 7 and r["dlc"] == 0
                    and int(r["id"], 16) == (0x800 if axis == 1 else 0x200)
                    and 0 < r["t_us"] - start < HT_PERIOD_US):
                r["target_to_empty_us"] = r["t_us"] - start
                if last_mit_us is not None and start < last_mit_us < r["t_us"]:
                    r["interposed_mit_us"] = last_mit_us - start
            if r["event"] == 8 and r["action"] == "target":
                target_tx[axis] = r["t_us"]
        if not axis and r["event"] == 8 and r["action"] == "mit":
            last_mit_us = r["t_us"]
        if r["event"] == 5:
            data = bytes.fromhex(r["data"])
            if not axis or r["dlc"] != 8 or data[:2] != b"\x27\x01":
                raise ValueError("高擎反馈帧头或轴号不符")
            r["ht_position_rad"] = int.from_bytes(data[2:4], "little", signed=True) * HT_POSITION_RAD
            r["ht_speed_rad_s"] = int.from_bytes(data[4:6], "little", signed=True) * HT_SPEED_RAD_S
            last = previous_ht.get(axis)
            if last and delta(r["rx_seq"], last["rx_seq"]) == 1:
                dt = r["t_us"] - last["t_us"]
                if dt > 0:
                    dq = r["ht_position_rad"] - last["ht_position_rad"]
                    r["ht_position_delta_rad"] = dq
                    r["ht_integral_residual_rad"] = dq - (
                        r["ht_speed_rad_s"] + last["ht_speed_rad_s"]) * dt * 0.5e-6
            previous_ht[axis] = r
        if r["event"] == 8 and r["action"] in ("target", "mit"):
            if axis:
                data = bytes.fromhex(r["data"])
                r["speed_code"] = int.from_bytes(data[2:4], "little", signed=True)
                r["position_code"] = int.from_bytes(data[6:], "little", signed=True)
                r["tx_position_rad"] = r["position_code"] * HT_POSITION_RAD
                r["tx_speed_rad_s"] = r["speed_code"] * HT_SPEED_RAD_S
            else:
                r["tx_position_rad"] = r["mit_position_rad"]
            last = previous_tx.get(axis)
            if last:
                r["tx_step_rad"] = r["tx_position_rad"] - last["tx_position_rad"]
            previous_tx[axis] = r
        elif r["event"] == 8 and r["action"] not in ("query", "read_state"):
            previous_tx.pop(axis, None)
        if r["event"] == 10:
            data = bytes.fromhex(r["data"])
            if r["dlc"] != 8 or axis != 0 or data[0] & 15 != 1:
                raise ValueError("达妙状态帧长度或电机 ID 不符")
            r["dm_status"] = data[0] >> 4
            r["dm_position_rad"] = int.from_bytes(data[1:3], "big") * 25 / 65535 - 12.5
            r["dm_speed_rad_s"] = dm_speed_rad_s(dm_speed_code(data))
            if previous and delta(r["rx_seq"], previous["rx_seq"]) == 1:
                dt = r["t_us"] - previous["t_us"]
                if dt > 0:
                    dq = r["dm_position_rad"] - previous["dm_position_rad"]
                    r["dm_position_delta_rad"] = dq
                    r["dm_integral_residual_rad"] = dq - (
                        r["dm_speed_rad_s"] + previous["dm_speed_rad_s"]) * dt * 0.5e-6
            previous = r
        if r["event"] in (5, 10):
            tx = pending.pop(axis, None)
            if tx and 0 < r["t_us"] - tx["t_us"] < (3000 if axis == 0 else HT_PERIOD_US):
                r["preceding_tx"] = tx["action"]
                r["tx_to_rx_us"] = r["t_us"] - tx["t_us"]
                r["tx_marker"] = tx["marker"]


def distribution(values):
    values = sorted(values)
    if not values:
        return {"n": 0}
    return {"n": len(values), "min": values[0], "median": statistics.median(values),
            "p95": values[math.ceil(len(values) * 0.95) - 1], "max": values[-1]}


def count_actions(rows, event):
    counts = defaultdict(int)
    for r in rows:
        if r["event"] == event:
            counts[r["action"]] += 1
    return counts


def parse_cancel(axis, text):
    """解码窗口中本轴最后一次取消的原请求，不补造线上事件"""
    match = re.fullmatch(r"(\d+)/(\d+)/([0-9A-Fa-f]{1,8})/([0-8])/([0-9A-Fa-f]{16})", text)
    if not match:
        raise ValueError("取消请求摘要截断或损坏")
    tick, marker, identifier, dlc, data = match.groups()
    if int(tick) > MASK or int(marker) > 255 or int(identifier, 16) > 0x1FFFFFFF:
        raise ValueError("取消请求字段超出范围")
    row = {"axis": axis, "request_us": int(tick), "marker": int(marker),
           "id": identifier.upper(), "dlc": int(dlc), "data": data.upper()}
    row["action"] = frame_action(row)
    return row


def cancellation_contexts(rows):
    """以被取消请求的入队前时标为零，列出同一保留段内前后 1 ms 的已知收发与取消"""
    frames = [r for r in rows if r["event"] in (5, 6, 7, 8, 10, 11, 12, 13)]
    contexts = []
    for r in frames:
        if r["event"] != 13:
            continue
        nearby = []
        for other in frames:
            dt = other["t_us"] - r["t_us"]
            if other is r or abs(dt) > 1000:
                continue
            nearby.append({"dt_us": dt, "kind": other["kind"], "motor": other["motor"],
                           "action": other.get("action"), "id": other["id"], "dlc": other["dlc"],
                           "data": other["data"]})
        contexts.append({"request_us": r["request_us"], "marker": r["marker"], "motor": r["motor"],
                         "action": r["action"], "id": r["id"], "dlc": r["dlc"], "data": r["data"],
                         "nearby": nearby})
    return contexts


def release_timeline(rows, bus, overwritten):
    """时差以退出请求为零，只检查已保留的帧顺序，无法从查询响应推断实际扭矩"""
    flags = ("release_seen", "manual_ready", "interrupted")
    if (bus["watch_release"] != 1 or bus.get("watch_cancel") != 0 or not bus["stamps"]
            or any(bus.get(k) not in (0, 1) for k in flags)
            or any(not 0 <= bus.get(k, -1) <= MASK for k in ("release_us", "manual_us"))):
        raise ValueError("退出触发摘要缺失或损坏")
    if not bus["release_seen"]:
        if any(bus[k] for k in (*flags, "release_us", "manual_us")):
            raise ValueError("未触发退出却记录了手动时标")
        return {"triggered": False}
    start = delta(bus["release_us"], bus["start_us"])
    span = delta(bus["end_us"], bus["start_us"])
    ready = delta(bus["manual_us"], bus["release_us"]) if bus["manual_ready"] else None
    if (not 0 <= start <= span or (ready is not None and not 0 <= ready <= span - start)
            or (ready is None and bus["manual_us"])):
        raise ValueError("退出或手动时标与采集窗口不符")
    timeline = {"triggered": True, "tail_us": span - start, "manual_after_us": ready,
                "interrupted": bool(bus["interrupted"]), "axes": {}}
    # 早于 PA15 请求的队列不能充当本次 STOP，帧起点时标与 ISR 读取时标分开列出
    tx = [r for r in rows if r["event"] in (8, 13)
          and 0 <= delta(r["request_us"], bus["release_us"]) <= r["t_us"] - start <= span - start]
    warnings = []
    if overwritten and (not rows or rows[0]["t_us"] >= start):
        warnings.append("request_not_covered")
    if span - start < 100000:
        warnings.append("short_tail")
    if ready is None or bus["interrupted"]:
        warnings.append("manual_missing_or_interrupted")
    if any(bus[k] for k in ("dropped", "conflicts", "loss_events")):
        warnings.append("capture_loss")
    if bus["queued"] != bus["confirmed"] + bus["cancelled"]:
        warnings.append("unresolved_tx")
    if any(r["event"] == 9 and r["t_us"] >= start for r in rows):
        warnings.append("unknown_tx")
    if any(r["action"] in ("target", "mit", "enable") for r in tx):
        warnings.append("control_requested")
    for axis, name in enumerate(AXES):
        command = "stop" if axis else "disable"
        motor = [r for r in tx if r["axis"] == axis and r["action"] == command
                 and int(r["id"], 16) == (1, 0x8008, 0x8002)[axis] and r["extended"] == int(axis != 0)]
        sent = [r["t_us"] - start for r in motor if r["event"] == 8]
        cancelled = [r["t_us"] - start for r in motor if r["event"] == 13]
        query = {r["t_us"] - start for r in tx if r["axis"] == axis and r["event"] == 8
                 and r["action"] == "query" and int(r["id"], 16) == (1, 0x8008, 0x8002)[axis]
                 and r["extended"] and r["dlc"] == 8}
        follow = None
        if sent:
            for r in rows:
                dt = r["t_us"] - start
                if r["axis"] != axis or not sent[0] < dt <= span - start:
                    continue
                if axis:
                    if (r.get("preceding_tx") != "query" or dt - r["tx_to_rx_us"] <= sent[0]
                            or dt - r["tx_to_rx_us"] not in query
                            or int(r["id"], 16) != (0, 0x800, 0x200)[axis]):
                        continue
                elif (r.get("preceding_tx") != "disable" or r.get("dm_status") != 0
                      or int(r["id"], 16) != 0 or r["extended"] or dt - r["tx_to_rx_us"] not in sent):
                    continue
                follow = dt
                break
        timeline["axes"][name] = {"action": command, "tx_us": sent, "cancel_us": cancelled,
                                  "feedback_us": follow}
        if not sent:
            warnings.append(name + "_no_confirmed_stop")
        elif follow is None or (ready is not None and follow > ready):
            warnings.append(name + "_feedback_not_seen_before_manual")
        if cancelled and (not sent or cancelled[-1] >= sent[-1]):
            warnings.append(name + "_cancel_without_later_tx")
        if axis and len(sent) < 2:
            warnings.append(name + "_repeat_not_seen")
    timeline["warnings"] = warnings
    return timeline


def make_report(rows, bus, overwritten, summaries, yaw_limit_deg=YAW_LIMIT_DEG):
    def numbers(line):
        return {k: int(v) for k, v in re.findall(r"(\w+)=(-?\d+)", line)}

    peak = numbers(summaries[1])
    span = delta(bus["end_us"], bus["start_us"])
    frame_bits = [(67 if r.get("extended", int(r["id"], 16) > 0x7FF) else 47) + 8 * r["dlc"]
                  for r in rows if r["event"] in (5, 6, 7, 8, 10, 11, 12)
                  and r["t_us"] < rows[-1]["t_us"]]
    retained = rows[-1]["t_us"] - rows[0]["t_us"] if rows else 0
    cancelled = bus.get("cancelled", 0)
    report = {"yaw_limit_deg": yaw_limit_deg, "window_us": span, "retained_us": retained,
              "overwritten": overwritten, "bus": bus,
              "unresolved_tx": bus["queued"] - bus["confirmed"] - cancelled,
              "loop_us": peak, "irq_service_us": numbers(summaries[2]), "axes": {}}
    if "watch_release" in bus:
        report["release"] = release_timeline(rows, bus, overwritten)
    if "cancelled" in bus:
        report["cancel_contexts"] = cancellation_contexts(rows)
        missing = cancelled - len(report["cancel_contexts"])
        if missing < 0 or (missing and (not overwritten or bus.get("watch_cancel"))):
            raise ValueError("取消事件与整窗计数不符，不能还原取消现场")
        report["cancel_rows_overwritten"] = missing
    if retained and frame_bits:
        # 仅统计已观测帧，经典 CAN 1 Mbit/s，含帧间隔，填充位给出保守上界
        report["observed_load_pct"] = 100 * sum(frame_bits) / retained
        report["observed_load_with_max_stuff_pct"] = 100 * sum(b + (b-14)//4 for b in frame_bits) / retained
    if span and peak.get("loops"):
        report["stage_wall_time_pct"] = {
            k: 100 * peak["sum_" + k] / span for k in ("imu", "bus", "control", "console")}
    for i, name in enumerate(AXES):
        data = [r for r in rows if r["axis"] == i]
        line, sep, detail = summaries[3+i].partition(" last_cancel=")
        stats = numbers(line)
        if stats.get("axis") != i:
            raise ValueError("统计轴顺序或编号不符")
        stats = {k: None if v == -2147483648 else v for k, v in stats.items()}
        info = report["axes"][name] = {"window": stats}
        for field in ("rx_gap_us", "tx_to_rx_us", "queue_us", "command_gap_us", "age_us", "imu_age_us",
                      "target_to_empty_us", "interposed_mit_us",
                      "step_urad", "dv_rad_s", "dm_position_rad", "dm_speed_rad_s", "dm_integral_residual_rad",
                      "mit_position_rad", "mit_tx_gap_us", "query_tx_gap_us", "target_tx_gap_us",
                      "ht_position_rad", "ht_speed_rad_s", "ht_position_delta_rad", "ht_integral_residual_rad",
                      "tx_position_rad", "tx_speed_rad_s", "tx_step_rad", "roll_pitch_skew_us", "ready_delay_us"):
            values = [r[field] for r in data if field in r]
            if values:
                info[field] = distribution(values)
        info["cancelled_actions"] = dict(count_actions(data, 13))
        info["confirmed_actions"] = dict(count_actions(data, 8))
        info["cancelled"] = sum(r["event"] == 13 for r in data)
        if bool(stats.get("cancel_count")) != bool(sep):
            raise ValueError("取消计数与原请求摘要不符")
        if sep:
            info["last_cancel"] = parse_cancel(i, detail)
        if "cancel_count" in stats and (stats["cancel_count"] < info["cancelled"] or
                                       (not overwritten and stats["cancel_count"] != info["cancelled"])):
            raise ValueError("分轴取消计数与保留事件不符")
        info["rx_count"] = sum(r["event"] in (5, 10) for r in data)
        if i == 0:
            threshold = math.radians(yaw_near_limit_deg(yaw_limit_deg))
            info["mit_near_limit"] = sum(abs(r["mit_position_rad"]) >= threshold
                                         for r in data if "mit_position_rad" in r)
            info["mit_requests"] = sum(r.get("action") == "mit" for r in data)
        else:
            info["max_abs_step_rad"] = max((abs(r["step_urad"]) / 1e6 for r in data if "step_urad" in r), default=None)
    counts = [info["window"].get("cancel_count") for info in report["axes"].values()]
    if any(n is not None for n in counts) and (None in counts or sum(counts) != cancelled):
        raise ValueError("分轴取消计数与总线统计不符")
    return report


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
        if "target_to_empty_us" in r:
            metrics["target_to_empty_us"].append(r["target_to_empty_us"])
            if "interposed_mit_us" in r:
                metrics["interposed_mit_us"].append(r["interposed_mit_us"])
        if event in (5, 10):
            if "tx_to_rx_us" in r:
                metrics["tx_to_rx_us"].append(r["tx_to_rx_us"])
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
                group = r["action"]
            elif data.startswith(b"\x17\x01"):
                group = "query"
            elif data.startswith(b"\x07\x35") and len(data) == 8:
                group = "target"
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


def summary_timing(rows, bus, summaries, path):
    """按同一查询的 HAL 毫秒和 DWT 微秒做近似对照，不将串口段耗时当作净 CPU 时间"""
    marks = [int(t) for t in re.findall(r"FRAME \d+ SUMMARY t=(\d+)ms", path.read_text(
        encoding="utf-8-sig", errors="replace"))]
    if not marks or any(m > MASK for m in marks) or any(delta(b, a) < 0 for a, b in zip(marks, marks[1:])):
        raise ValueError("摘要帧头缺失或时标倒退，请只提供同一次启动的串口记录")
    peaks = {k: (int(v), int(at)) for k, v, at in re.findall(r"(\w+)=(\d+)@(\d+)", summaries[1])}
    queries = [r for r in rows if r["event"] == 4]
    if not queries or any(k not in peaks for k in ("loop", "console", "gap")):
        raise ValueError("缺少高擎查询双时标或分段峰值时标")
    span = delta(bus["end_us"], bus["start_us"])
    console_us, end = peaks["console"]
    anchor = min(queries, key=lambda r: abs(delta(r["event_us"], end)))
    start = delta(anchor["event_us"], bus["start_us"])
    if not 0 <= start <= span:
        raise ValueError("查询时标在采集窗口外")
    # HAL 节拍量化会影响窗口边界，临界帧单列，不推断主机收到日志的时间
    relative = [(m, start + 1000 * delta(m, anchor["attempt_ms"])) for m in marks]
    inside = [m for m, t in relative if 1000 < t < span - 1000]
    boundary = [m for m, t in relative if -1000 <= t <= span + 1000 and m not in inside]
    point = delta(end, bus["start_us"])
    nearby = [m for m, t in relative if -1000 <= t <= span + 1000
              and point - console_us - 1000 <= t <= point + 1000]
    return {"anchor_ms": anchor["attempt_ms"], "anchor_us": anchor["event_us"],
            "summary_ms": inside, "boundary_ms": boundary, "near_console_peak_ms": nearby,
            "console_end_us": end, "loop_end_us": peaks["loop"][1],
            "gap_end_us": peaks["gap"][1], "gap_after_console_us": delta(peaks["gap"][1], end)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--timeline", type=Path, help="按事件时刻导出 CSV")
    parser.add_argument("--report", type=Path, help="导出窗口统计与保留段分位数 JSON")
    parser.add_argument("--summary-log", type=Path, help="同一次启动的串口日志或摘要帧头，近似对照耗时峰值")
    add_yaw_limit_argument(parser)
    args = parser.parse_args()
    paths = [p.resolve() for p in (args.log, args.timeline, args.report) if p]
    if args.summary_log:
        paths.append(args.summary_log.resolve())
    if len(set(paths)) != len(paths):
        parser.error("输入和导出文件必须互不相同")
    try:
        summaries = []
        rows, bus, overwritten = read_dump(args.log, summaries)
        annotate_frames(rows)
        print(f"unconfirmed={bus['queued'] - bus['confirmed']}")
        if overwritten or bus["dropped"] or bus["conflicts"] or bus["loss_events"]:
            print("记录有覆盖、丢失或配对冲突，以下仅统计保留行，不能据此断言电机缺帧")
        if not bus["stamps"] or (bus["queued"] and not bus["confirmed"]):
            print("硬件时标不可用，线上发帧时刻未知")
        for axis in range(3):
            analyze_axis(axis, [r for r in rows if r["axis"] == axis])
        report = make_report(rows, bus, overwritten, summaries, args.yaw_limit_deg)
        if args.summary_log:
            report["summary_timing"] = summary_timing(rows, bus, summaries, args.summary_log)
            print("摘要帧头与分段峰值的近似对照", report["summary_timing"])
        print(f"cancelled={bus.get('cancelled', 'unknown')} unresolved={report['unresolved_tx']}")
        for name, info in report["axes"].items():
            if "last_cancel" in info:
                last = info["last_cancel"]
                print(f"{name} window_cancelled={info['window']['cancel_count']} last={last['action']} "
                      f"request_us={last['request_us']} id=0x{last['id']} data={last['data']}")
        for ctx in report.get("cancel_contexts", []):
            print(f"取消 {ctx['motor']} {ctx['action']} request_us={ctx['request_us']}")
            for frame in ctx["nearby"]:
                print(f"  {frame['dt_us']:+5d} us {frame['motor']} {frame['kind']} "
                      f"{frame['action'] or ''} id=0x{frame['id']} dlc={frame['dlc']}")
        if "release" in report:
            print("退出记录仅核对发帧与反馈时序，不能证明实际卸力")
            print(json.dumps(report["release"], ensure_ascii=False, indent=2))
        if report.get("cancel_rows_overwritten"):
            print(f"已覆盖 {report['cancel_rows_overwritten']} 条取消记录，无法还原其相邻帧")
        if "observed_load_pct" in report:
            print(f"retained_us={report['retained_us']} observed_load_estimate={report['observed_load_pct']:.2f}%")
        if args.report:
            args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        if len(rows) <= 20:
            for row in rows:
                print(row["t_us"], row["motor"], row["kind"], row["id"], row["data"])
        if args.timeline:
            keys = ["t_us", "motor", "kind"]
            keys.extend(sorted(set().union(*(r.keys() for r in rows)) - set(keys)))
            with args.timeline.open("w", newline="", encoding="utf-8-sig") as out:
                writer = csv.DictWriter(out, fieldnames=keys)
                writer.writeheader()
                writer.writerows(rows)
    except (ValueError, KeyError, IndexError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
