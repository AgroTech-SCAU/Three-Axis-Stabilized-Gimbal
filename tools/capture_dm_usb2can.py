"""只读达妙 USB2CAN 经典 CAN 串口，按主机批次回放，不能测量总线帧起点时差"""

import argparse
import csv
import json
import math
import time
from collections import Counter
from pathlib import Path

from analyze_ht import AXES, HT_POSITION_RAD, frame_action
from analyze_yaw import MIT_SUFFIX, position_deg
from compare_can import RX, TX


def collect(port, duration_us):
    import serial

    raw = bytearray()
    batches = []
    device = serial.Serial(None, 921600, timeout=0.02)
    device.dtr = device.rts = False
    device.port = port
    with device:
        start = time.monotonic_ns()
        elapsed = 0
        while elapsed < duration_us:
            data = device.read(min(device.in_waiting or 1, 16384))
            elapsed = (time.monotonic_ns() - start) // 1000
            if data:
                batches.append((elapsed, len(raw), len(data)))
                raw.extend(data)
    return bytes(raw), {"elapsed_us": elapsed, "batches": batches}


def validate(raw, reads):
    end = last = 0
    if (not isinstance(reads, dict) or type(reads.get("elapsed_us")) is not int
            or not isinstance(reads.get("batches"), list)):
        raise ValueError("缺少采集时长或批次表")
    for batch in reads["batches"]:
        if not isinstance(batch, (list, tuple)) or len(batch) != 3 or any(type(v) is not int for v in batch):
            raise ValueError("批次必须包含整数时标、起点和字节数")
        stamp, offset, size = batch
        if stamp < last or offset != end or size <= 0:
            raise ValueError("读取批次不连续或时标倒退")
        last, end = stamp, offset + size
    if end != len(raw) or last > reads["elapsed_us"]:
        raise ValueError("读取批次与原始文件或采集时长不符")


def frames(raw, batches, stats):
    """从任意字节恢复 16 字节包，跨批次时按收到尾字节的时刻计入"""
    pos = batch = end = 0
    while pos + 16 <= len(raw):
        pos = raw.find(b"\xaa\x11", pos)
        if pos < 0 or pos + 16 > len(raw):
            break
        flags = raw[pos + 2]
        extended, dlc = (flags >> 6) & 1, flags & 15
        arb = int.from_bytes(raw[pos + 3:pos + 7], "little")
        if (raw[pos + 15] != 0x55 or flags & 0xB0 or dlc > 8
                or arb > (0x1FFFFFFF if extended else 0x7FF)):
            stats["invalid_candidates"] += 1
            pos += 1
            continue
        if end == 0:
            stats["prefix_bytes"] = pos
        else:
            stats["skipped_inside_bytes"] += pos - end
        end = pos + 16
        while batches[batch][1] + batches[batch][2] < end:
            batch += 1
        stats["frames"] += 1
        yield pos, batches[batch][0], (extended, arb), raw[pos + 7:pos + 7 + dlc]
        pos = end
    stats["suffix_bytes"] = len(raw) - end


def classify(key, payload):
    """CAN 方向基于本机完整的帧类型和 ID，DLC 之外的字节不能作反馈"""
    if key in TX:
        axis = TX[key]
        action = frame_action({"axis": axis, "id": f"{key[1]:X}", "dlc": len(payload), "data": payload.hex()})
        if action == "mit" and payload[2:] != MIT_SUFFIX:
            action = "other"
        if action == "query" and len(payload) != 8:
            action = "other"
        return AXES[axis], "tx_" + action, None, None
    if key not in RX:
        return "OTHER", "unknown", None, None
    axis = RX[key]
    if not payload:
        return AXES[axis], "rx_empty", None, None
    if len(payload) == 8:
        if axis and payload[:2] == b"\x27\x01":
            q = int.from_bytes(payload[2:4], "little", signed=True) * HT_POSITION_RAD
            return AXES[axis], "rx_feedback", math.degrees(q), None
        if not axis and payload[0] & 15 == 1:
            if payload[:2] == b"\x01\x00" and payload[2] in (0x33, 0x55):
                return AXES[axis], "rx_parameter", None, None
            return AXES[axis], "rx_feedback", position_deg(payload[1:3]), payload[0] >> 4
    return AXES[axis], "rx_other", None, None


def export(raw, reads, folder, start_us, stop_us):
    validate(raw, reads)
    if not 0 <= start_us < stop_us <= reads["elapsed_us"]:
        raise ValueError("所选时间窗超出实际采集范围")
    stats = {"frames": 0, "invalid_candidates": 0, "skipped_inside_bytes": 0}
    counts = {axis: Counter() for axis in (*AXES, "OTHER")}
    positions = {}
    statuses = Counter()
    adjacent = Counter()
    last_end = last_axis = last_kind = last_stamp = None
    total = 0
    with (folder / "frames.csv").open("x", encoding="utf-8", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(("offset", "host_read_us", "id", "extended", "dlc", "data",
                         "axis", "kind", "feedback_deg", "dm_status"))
        for offset, stamp, key, data in frames(raw, reads["batches"], stats):
            if not start_us <= stamp < stop_us:
                continue
            axis, kind, q, status = classify(key, data)
            counts[axis][kind] += 1
            total += 1
            # 只列出字节连续的同轴相邻帧，不作请求应答归因
            if (offset == last_end and axis == last_axis
                    and last_kind.startswith("tx_") and kind.startswith("rx_")):
                adjacent[f"{axis} {last_kind} {kind}"] += 1
                if stamp == last_stamp:
                    adjacent["same_host_stamp"] += 1
            last_end, last_axis, last_kind, last_stamp = offset + 16, axis, kind, stamp
            if status is not None:
                statuses[status] += 1
            if q is not None:
                span = positions.setdefault(axis, {"min": q, "max": q})
                span["min"], span["max"] = min(q, span["min"]), max(q, span["max"])
            writer.writerow((offset, stamp, f"{key[1]:X}", key[0], len(data), data.hex().upper(),
                             axis, kind, q, status))
    if not total:
        raise ValueError("所选窗口内没有完整的达妙 USB2CAN 数据帧")
    report = {"clock": "host_read_us", "raw_bytes": len(raw), "raw_parse": stats,
              "start_us": start_us, "stop_exclusive_us": stop_us, "frames": total,
              "counts": counts, "adjacent": adjacent, "feedback_deg": positions, "dm_status": statuses}
    (folder / "summary.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path, help="新的采集或回放输出目录")
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="达妙 USB2CAN 串口，只读，保持设备当前 CAN 配置")
    source.add_argument("--replay", type=Path, help="包含 raw.bin 和 reads.json 的原始采集目录")
    p.add_argument("--skip", type=float, default=1, help="跳过串口打开后最初的秒数，默认 1")
    p.add_argument("--seconds", type=float, default=7, help="跳过后的统计秒数，默认 7")
    args = p.parse_args()
    if not (args.skip >= 0 and args.seconds >= 1e-6 and math.isfinite((args.skip + args.seconds) * 1e6)):
        p.error("跳过时间须非负，窗口至少 1 微秒，时长须为有限数")
    start = round(args.skip * 1e6)
    stop = start + round(args.seconds * 1e6)
    try:
        args.output.mkdir(parents=True, exist_ok=False)
        if args.replay:
            raw = (args.replay / "raw.bin").read_bytes()
            reads = json.loads((args.replay / "reads.json").read_text(encoding="utf-8"))
        else:
            raw, reads = collect(args.port, stop)
            (args.output / "raw.bin").write_bytes(raw)
            (args.output / "reads.json").write_text(json.dumps(reads) + "\n", encoding="utf-8")
        result = export(raw, reads, args.output, start, stop)
    except (OSError, ValueError, ImportError) as error:
        p.error(str(error))
    print(f"主机窗口内共 {result['frames']} 帧，完整原始流解析统计 {result['raw_parse']}")
    for name, counts in result["counts"].items():
        if counts:
            print(name, dict(counts))
    print("host_read_us 是串口批次时标，不用于微秒对时或确认实际卸力")


if __name__ == "__main__":
    main()
