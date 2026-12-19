"""从独立的经典 CAN 记录分段比较 YAW 请求、回包与另外两轴的位移，仅支持本机 R6 的 MIT 编码"""

import argparse
import csv
import json
import math
from collections import Counter, defaultdict
from pathlib import Path

from analyze_ht import AXES, HT_POSITION_RAD
from compare_can import RX, read_wire


# 仅 P_des 变化，V_des、Kp、Kd、T_ff 固定，排除握手、参数和其他控制模式
MIT_SUFFIX = bytes.fromhex("7FF0100107FF")
FIELDS = ("mit", *AXES)


def position_deg(code):
    return math.degrees(int.from_bytes(code, "big") * 25 / 65535 - 12.5)


def movement(values):
    if not values:
        return {"n": 0}
    first, last = values[0][0], values[-1][0]
    low = min(x for _, x in values)
    high = max(x for _, x in values)
    gaps = [b[0] - a[0] for a, b in zip(values, values[1:])]
    return {"n": len(values), "first_us": first, "last_us": last,
            "max_gap_us": max(gaps, default=None), "min_deg": low, "max_deg": high,
            "peak_to_peak_deg": high - low if gaps else None}


def analyze(path, base_stop_us=None, until_us=None, bin_ms=250, timeline=None):
    frames = read_wire(path)
    start, end = frames[0][0], frames[-1][0]
    if bin_ms <= 0:
        raise ValueError("分段长度必须为正数")
    if until_us is not None and not start < until_us <= end + 1:
        raise ValueError("分析截止时刻应在抓包内，右端点不包含在分析中")
    cutoff = until_us if until_us is not None else end + 1
    if base_stop_us is not None and not start <= base_stop_us < cutoff:
        raise ValueError("底座停下的独立时标必须在分析区间内")
    anchor = start if base_stop_us is None else base_stop_us
    width = bin_ms * 1000
    bins = defaultdict(lambda: defaultdict(list))
    counts = Counter()
    pending = None
    segment = 0
    for t, (extended, arb, data) in frames:
        if t >= cutoff:
            break
        key = (extended, arb)
        index = (t - anchor) // width
        if key == (0, 1) and len(data) == 8 and data[2:] == MIT_SUFFIX:
            counts["mit"] += 1
            pending = t
            bins[segment, index]["mit"].append((t, position_deg(data[:2])))
        elif not extended and arb in (1, 0x101, 0x201, 0x301, 0x7FF):
            # 失能、查询和重接管不能与正在跟踪的位置段拼接
            pending = None
            segment += 1
            counts["mode_or_other_request"] += 1
        elif key == (0, 0):
            # 只接受紧随本机 MIT 的首条已使能响应，不能用查询或失能回包填空
            if len(data) != 8 or data[0] != 0x11:
                counts["other_response"] += 1
                segment += 1
            elif pending is None or not 0 < t - pending < 3000:
                counts["unmatched_enabled"] += 1
            else:
                counts["paired"] += 1
                bins[segment, index]["YAW"].append((t, position_deg(data[1:3])))
            pending = None
        elif key in RX and len(data) == 8 and data[:2] == b"\x27\x01":
            value = int.from_bytes(data[2:4], "little", signed=True) * HT_POSITION_RAD
            bins[segment, index][AXES[RX[key]]].append((t, math.degrees(value)))

    if not counts["mit"] or not counts["paired"]:
        raise ValueError("缺少本机 MIT 帧或相邻的已使能 YAW 回包")
    if timeline is not None:
        if timeline.resolve() == path.resolve():
            raise ValueError("时间线不能覆盖原始抓包")
        with timeline.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(("time_us", "from_stop_us", "segment", "index", "signal", "position_deg"))
            for (part, index), signals in sorted(bins.items()):
                for stamp, name, value in sorted((t, name, x) for name, points in signals.items() for t, x in points):
                    offset = stamp - anchor if base_stop_us is not None else ""
                    writer.writerow((stamp, offset, part, index, name, value))
    rows = []
    for (segment, index), values in sorted(bins.items()):
        if not values["mit"] and not values["YAW"]:
            continue
        left = anchor + width * index
        rows.append({"segment": segment, "index": index, "bin_start_us": max(start, left),
                     "bin_end_exclusive_us": min(left + width, cutoff),
                     "near_limit_requests": sum(abs(x) >= 44.95 for _, x in values["mit"]),
                     **{name: movement(values[name]) for name in FIELDS}})
    return {"source": path.name, "first_us": start, "last_us": end,
            "base_stop_us": base_stop_us, "until_exclusive_us": cutoff, "bin_ms": bin_ms,
            "counts": dict(counts), "mit_without_pair": counts["mit"] - counts["paired"], "bins": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wire", type=Path, help="独立单通道 CSV 或 candump 文件")
    parser.add_argument("--base-stop-us", type=int, help="独立记录的底座停止时刻，与抓包同一微秒时基")
    parser.add_argument("--until-us", type=int, help="干预等事件的起始时刻，不计入该时刻及以后的帧")
    parser.add_argument("--bin-ms", type=int, default=250)
    parser.add_argument("--timeline", type=Path, help="可选的逐帧位置时间线")
    parser.add_argument("--report", required=True, type=Path)
    args = parser.parse_args()
    if args.report.resolve() == args.wire.resolve():
        parser.error("报告不能覆盖原始抓包")
    try:
        if args.timeline and args.timeline.resolve() == args.report.resolve():
            raise ValueError("时间线与报告需要不同的文件名")
        result = analyze(args.wire, args.base_stop_us, args.until_us, args.bin_ms, args.timeline)
        args.report.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f"MIT {result['counts']['mit']} 条，相邻已使能回包 {result['counts']['paired']} 条")
    if args.base_stop_us is None:
        print("未提供底座停止时刻，不能判断停后振荡")
    elif not any(b["index"] >= 0 and b["YAW"]["n"] for b in result["bins"]):
        print("底座停下后无可匹配的 YAW 回包")
    else:
        print("分段 0 始于底座停止时刻，先核对覆盖与时标，再比较位移峰峰值")


if __name__ == "__main__":
    main()
