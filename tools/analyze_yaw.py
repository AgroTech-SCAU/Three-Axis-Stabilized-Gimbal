"""从独立的经典 CAN 记录分段比较 YAW 请求、回包与另外两轴的位移，仅支持本机 R6 的 MIT 编码"""

import argparse
import csv
import json
import math
from collections import Counter, defaultdict
from pathlib import Path
from typing import NamedTuple

from analyze_ht import (AXES, HT_POSITION_RAD, YAW_LIMIT_DEG, add_yaw_limit_argument,
                        dm_speed_code, dm_speed_rad_s, yaw_near_limit_deg)
from compare_can import RX, read_wire


# 仅 P_des 变化，V_des、Kp、Kd、T_ff 固定，排除握手、参数和其他控制模式
MIT_SUFFIX = bytes.fromhex("7FF0100107FF")
MIT_PERIOD_US = 3000
FIELDS = ("mit", *AXES)


class YawSample(NamedTuple):
    position_code: int
    speed_code: int
    request: int
    unmatched: int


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


def check_velocity(points, samples):
    """只比较分段内同一组回包，不向边界外推，不插值跨越可疑间隔"""
    breaks = 0
    twice_area = 0
    for (left, _), (right, _) in zip(points, points[1:]):
        a, b = samples[left], samples[right]
        dt = right - left
        if b.request != a.request + 1 or b.unmatched != a.unmatched or not 0 < dt < 2 * MIT_PERIOD_US:
            breaks += 1
            continue
        # 速度零点是 2047.5 码，先用整数累计两倍梯形面积，单位为码乘微秒
        twice_area += (a.speed_code + b.speed_code - 4095) * dt
    if breaks or len(points) < 2:
        return {"breaks": breaks, "delta_deg": None, "integral_deg": None,
                "residual_deg": None, "direction": None}
    first, last = points[0][0], points[-1][0]
    change = samples[last].position_code - samples[first].position_code
    displacement = math.degrees(change * 25 / 65535)
    integral = math.degrees(twice_area * 45 / 4095 * 1e-6)
    direction = "small"
    if abs(change) > 2 and abs(twice_area) > 2 * (last - first):
        direction = "same" if change * twice_area > 0 else "opposite"
    return {"breaks": 0, "delta_deg": displacement, "integral_deg": integral,
            "residual_deg": displacement - integral, "direction": direction}


def analyze(path, base_stop_us=None, until_us=None, bin_ms=250, timeline=None, check_speed=False,
            yaw_limit_deg=YAW_LIMIT_DEG):
    threshold = yaw_near_limit_deg(yaw_limit_deg)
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
    samples = {}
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
            elif pending is None or not 0 < t - pending < MIT_PERIOD_US:
                counts["unmatched_enabled"] += 1
            else:
                counts["paired"] += 1
                bins[segment, index]["YAW"].append((t, position_deg(data[1:3])))
                if check_speed:
                    # 成功配对须晚于请求，下一次配对必定有新的回包时标
                    samples[t] = YawSample(int.from_bytes(data[1:3], "big"), dm_speed_code(data),
                                           counts["mit"], counts["unmatched_enabled"])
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
            header = ("time_us", "from_stop_us", "segment", "index", "signal", "position_deg")
            writer.writerow(header + (("feedback_speed_deg_s",) if check_speed else ()))
            for (part, index), signals in sorted(bins.items()):
                for stamp, name, value in sorted((t, name, x) for name, points in signals.items() for t, x in points):
                    offset = stamp - anchor if base_stop_us is not None else ""
                    row = [stamp, offset, part, index, name, value]
                    if check_speed:
                        row.append(math.degrees(dm_speed_rad_s(samples[stamp].speed_code)) if name == "YAW" else "")
                    writer.writerow(row)
    rows = []
    for (segment, index), values in sorted(bins.items()):
        if not values["mit"] and not values["YAW"]:
            continue
        left = anchor + width * index
        rows.append({"segment": segment, "index": index, "bin_start_us": max(start, left),
                     "bin_end_exclusive_us": min(left + width, cutoff),
                     "near_limit_requests": sum(abs(x) >= threshold for _, x in values["mit"]),
                     **{name: movement(values[name]) for name in FIELDS}})
        if check_speed:
            rows[-1]["YAW"]["velocity_check"] = check_velocity(values["YAW"], samples)
    return {"source": path.name, "yaw_limit_deg": yaw_limit_deg, "first_us": start, "last_us": end,
            "base_stop_us": base_stop_us, "until_exclusive_us": cutoff, "bin_ms": bin_ms,
            "counts": dict(counts), "mit_without_pair": counts["mit"] - counts["paired"], "bins": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wire", type=Path, help="独立单通道 CSV 或 candump 文件")
    parser.add_argument("--base-stop-us", type=int, help="独立记录的底座停止时刻，与抓包同一微秒时基")
    parser.add_argument("--until-us", type=int, help="干预等事件的起始时刻，不计入该时刻及以后的帧")
    parser.add_argument("--bin-ms", type=int, default=250)
    parser.add_argument("--timeline", type=Path, help="可选的逐帧位置时间线")
    parser.add_argument("--check-speed", action="store_true", help="比较 YAW 回包位移与速度积分并在时间线补充速度")
    parser.add_argument("--report", required=True, type=Path)
    add_yaw_limit_argument(parser)
    args = parser.parse_args()
    if args.report.resolve() == args.wire.resolve():
        parser.error("报告不能覆盖原始抓包")
    try:
        if args.timeline and args.timeline.resolve() == args.report.resolve():
            raise ValueError("时间线与报告需要不同的文件名")
        result = analyze(args.wire, args.base_stop_us, args.until_us, args.bin_ms, args.timeline,
                         args.check_speed, args.yaw_limit_deg)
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
