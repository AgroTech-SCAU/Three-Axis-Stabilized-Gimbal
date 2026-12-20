"""分轴核对一次 trace tilt 中的速度、限速与过零过程，只读文件"""

import argparse
import csv
import json
import math
import re
from pathlib import Path

from analyze_ht import AXES, MASK, delta

HEADER = ("ref_us,event_us,axis,imu_us,imu_seq,rx_us,rx_seq,q_urad,v_urads,error_urad,rate_urads,"
          "filtered_urad,base_urad,cmd_urad,accepted,limited,previous_cancelled")
FIELDS = HEADER.split(",")
TOTAL_HEADER = ("axis,first_us,last_us,max_gap_us,attempts,accepted,limited_accepted,"
                "peak_error_us,peak_error_urad,peak_rate_urads")
TOTAL_FIELDS = TOTAL_HEADER.split(",")
MISSING = -(1 << 31)


def degrees(value):
    return math.degrees(value * 1e-6)


def read_trace(path):
    text = path.read_text(encoding="utf-8-sig", errors="replace")
    starts = list(re.finditer(r"TRACE count=(\d+) overwritten=(\d+)", text))
    if len(starts) != 1:
        raise ValueError("每个文件需要一次独立的 trace tilt 导出")
    start = starts[0]
    body, end, _ = text[start.end():].partition("TRACE end")
    lines = [s for s in body.splitlines() if s.startswith("tilt,")]
    if not end or not lines or lines[0] != "tilt," + HEADER:
        raise ValueError("缺少 tilt 表头或导出未完成")
    n, overwritten = int(start[1]), int(start[2])
    if not 0 < n <= 1024 or len(lines) != n + 1 or (overwritten and n != 1024):
        raise ValueError("记录为空、条数不符或覆盖计数异常")
    rows = []
    for line in lines[1:]:
        values = [int(x) for x in line.split(",")[1:]]
        r = dict(zip(FIELDS, values, strict=True))
        if (r["axis"] not in (1, 2) or any(not 0 <= v <= MASK for v in values[:7])
                or any(v not in (0, 1) for v in values[-3:])
                or any(not MISSING <= v < -MISSING or (v == MISSING and key != "v_urads")
                       for key, v in zip(FIELDS[7:14], values[7:14]))):
            raise ValueError("轴号、测量值或标志越界")
        if rows and delta(r["ref_us"], rows[-1]["ref_us"]) < 0:
            raise ValueError("控制时标倒退")
        if min(delta(r["event_us"], r["ref_us"]), delta(r["ref_us"], r["imu_us"]),
               delta(r["ref_us"], r["rx_us"])) < 0:
            raise ValueError("提交、IMU 或编码器时标不符")
        rows.append(r)
    totals = read_totals(body, rows, overwritten)
    return rows, overwritten, totals


def read_samples(path):
    rows, overwritten, _ = read_trace(path)
    return rows, overwritten


def read_totals(body, rows, overwritten):
    # R16 及更早记录只有末段，不从保留行外推全程
    marker = body.partition("\n")[0].strip()
    lines = [s for s in body.splitlines() if s.startswith("tilt_total,")]
    if not lines and not marker:
        return None
    if (marker != f"tilt_axes={len(AXES)}" or len(lines) != len(AXES) + 1
            or lines[0] != "tilt_total," + TOTAL_HEADER):
        raise ValueError("三轴累计表头或记录缺失")
    result = {}
    for axis, line in enumerate(lines[1:]):
        values = [int(v) for v in line.split(",")[1:]]
        r = dict(zip(TOTAL_FIELDS, values, strict=True))
        n, accepted, limited = r["attempts"], r["accepted"], r["limited_accepted"]
        if (r["axis"] != axis or any(not 0 <= v <= MASK for v in values) or not limited <= accepted <= n
                or max(values[-2:]) >= -MISSING or (not n and any(values[1:]))):
            raise ValueError("三轴累计值越界或轴号不符")
        span = (r["last_us"] - r["first_us"]) & MASK
        if ((r["peak_error_us"] - r["first_us"]) & MASK) > span or not (
                (n <= 1 and span == r["max_gap_us"] == 0)
                or (n > 1 and 0 < r["max_gap_us"] <= span <= (n - 1) * r["max_gap_us"])):
            raise ValueError("三轴累计时标不符")
        tail = [p for p in rows if p["axis"] == axis]
        if axis:
            check_total(r, tail)
        result[AXES[axis]] = {
            "attempts": n, "accepted": accepted, "rejected": n - accepted, "limited_accepted": limited,
            "limited_ratio": limited / accepted if accepted else None,
            "first_us": r["first_us"] if n else None, "last_us": r["last_us"] if n else None,
            "max_gap_us": r["max_gap_us"] if n > 1 else None,
            "peak_error_us": r["peak_error_us"] if n else None,
            "peak_abs_error_deg": degrees(r["peak_error_urad"]) if n else None,
            "peak_abs_rate_dps": degrees(r["peak_rate_urads"]) if n else None,
        }
    if sum(result[ax]["attempts"] for ax in AXES[1:]) != len(rows) + overwritten:
        raise ValueError("高擎累计次数与保留及覆盖行数不符")
    return result


def check_total(total, tail):
    if not tail:
        return
    accepted = sum(p["accepted"] for p in tail)
    limited = sum(p["accepted"] and p["limited"] for p in tail)
    earlier = total["attempts"] - len(tail)
    if (not 0 <= total["limited_accepted"] - limited <= total["accepted"] - accepted <= earlier
            or total["last_us"] != tail[-1]["ref_us"]):
        raise ValueError("高擎累计次数或结束时标与保留行不符")
    # 板端峰值覆盖全部提交尝试，拒绝行也包含在内
    peaks = {
        "max_gap_us": max((delta(b["ref_us"], a["ref_us"]) for a, b in zip(tail, tail[1:])), default=0),
        "peak_error_urad": max(abs(p["error_urad"]) for p in tail),
        "peak_rate_urads": max(abs(p["rate_urads"]) for p in tail),
    }
    if any(total[k] < v or (not earlier and total[k] != v) for k, v in peaks.items()):
        raise ValueError("高擎累计峰值与保留行不符")
    if not earlier and total["first_us"] != tail[0]["ref_us"]:
        raise ValueError("高擎累计起始时标与保留行不符")


def step_summary(points):
    # 同一轴按控制拍计数，不将软件提交当作硬件发送确认
    accepted = limited = run = 0
    first = previous = longest = None
    for p in points:
        if p["accepted"]:
            accepted += 1
            limited += p["limited"]
        if not (p["accepted"] and p["limited"] and p["step_deg"]):
            run = 0
            continue
        if (not run or p["previous_cancelled"] or delta(p["rx_seq"], previous["rx_seq"]) != 1
                or p["step_deg"] * previous["step_deg"] < 0):
            first = p
            run = 0
        previous = p
        run += 1
        if longest is None or run > longest["count"]:
            longest = {"count": run, "direction": 1 if p["step_deg"] > 0 else -1,
                       "first_ref_us": first["ref_us"], "last_ref_us": p["ref_us"],
                       "span_us": p["t_us"] - first["t_us"]}
    return {"attempts": len(points), "accepted": accepted, "limited_accepted": limited,
            "limited_ratio": limited / accepted if accepted else None,
            "longest_limited_run": longest}


def summarize(points):
    if not points:
        return step_summary(points)
    accepted = [p for p in points if p["accepted"]]
    speeds = [abs(p["encoder_dps"]) for p in points if p["encoder_dps"] is not None]
    return {
        **step_summary(points),
        "rejected": len(points) - len(accepted),
        "previous_cancelled_rows": sum(p["previous_cancelled"] for p in points),
        "max_gap_us": max((b["t_us"] - a["t_us"] for a, b in zip(points, points[1:])), default=None),
        "peak_abs_error_deg": max(abs(p["error_deg"]) for p in points),
        "peak_abs_rate_dps": max(abs(p["rate_dps"]) for p in points),
        "peak_abs_encoder_dps": max(speeds, default=None),
        "peak_abs_base_minus_q_deg": max(abs(p["base_deg"] - p["q_deg"]) for p in points),
        "peak_abs_filtered_minus_cmd_deg": max((abs(p["filtered_deg"] - p["cmd_deg"]) for p in accepted),
                                               default=None),
    }


def after_stop(points):
    # 只按同一时钟域的姿态采样时标切分，关节反馈时标单列
    tail = [p for p in points if p["imu_from_stop_us"] >= 0]
    if not tail:
        return step_summary(tail)
    initial = tail[0]["error_deg"]
    opposite = [p for p in tail if p["error_deg"] * initial < 0]
    return {**step_summary(tail), "first_error_deg": initial,
            "first_opposite_imu_us": opposite[0]["imu_us"] if opposite else None,
            "peak_opposite_abs_error_deg": max((abs(p["error_deg"]) for p in opposite), default=None)}


def analyze(path, base_stop_us=None, timeline=None):
    rows, overwritten, totals = read_trace(path)
    start, stop = rows[0]["ref_us"], rows[-1]["ref_us"]
    if base_stop_us is not None and (not 0 <= base_stop_us <= MASK
                                     or not 0 <= delta(base_stop_us, start) <= delta(stop, start)):
        raise ValueError("底座停止时标须在保留的主控时标范围内")
    points, previous = [], {}
    for r in rows:
        axis = AXES[r["axis"]]
        old = previous.get(axis)
        speed = None
        if old:
            dt = delta(r["rx_us"], old["rx_us"])
            frames = delta(r["rx_seq"], old["rx_seq"])
            if (delta(r["ref_us"], old["ref_us"]) <= 0 or delta(r["imu_us"], old["imu_us"]) <= 0
                    or frames < 0 or dt < 0 or (frames == 0) != (dt == 0)):
                raise ValueError("同轴时间或反馈序号异常")
            if frames == 1:
                speed = math.degrees((r["q_urad"] - old["q_urad"]) / dt)
        previous[axis] = r
        points.append({
            "t_us": delta(r["ref_us"], start), "axis": axis, "ref_us": r["ref_us"],
            "imu_us": r["imu_us"], "rx_us": r["rx_us"], "rx_seq": r["rx_seq"],
            "imu_from_stop_us": delta(r["imu_us"], base_stop_us) if base_stop_us is not None else None,
            "imu_age_us": delta(r["ref_us"], r["imu_us"]), "motor_age_us": delta(r["ref_us"], r["rx_us"]),
            "submit_us": delta(r["event_us"], r["ref_us"]),
            "q_deg": degrees(r["q_urad"]), "encoder_dps": speed,
            "reported_dps": degrees(r["v_urads"]) if r["v_urads"] != MISSING else None,
            "error_deg": degrees(r["error_urad"]), "rate_dps": degrees(r["rate_urads"]),
            "filtered_deg": degrees(r["filtered_urad"]), "base_deg": degrees(r["base_urad"]),
            "cmd_deg": degrees(r["cmd_urad"]), "accepted": r["accepted"],
            "limited": r["limited"], "previous_cancelled": r["previous_cancelled"],
            "step_deg": degrees(r["cmd_urad"] - r["base_urad"]),
            "filtered_minus_cmd_deg": degrees(r["filtered_urad"] - r["cmd_urad"]),
            "cmd_minus_q_deg": degrees(r["cmd_urad"] - r["q_urad"]),
        })
    report = {"source": path.name, "overwritten": overwritten, "first_us": start, "last_us": stop,
              "base_stop_us": base_stop_us, "axes": {}}
    if totals is not None:
        report["full_capture"] = totals
    for axis in AXES[1:]:
        subset = [p for p in points if p["axis"] == axis]
        report["axes"][axis] = summarize(subset)
        if base_stop_us is not None:
            before = [p for p in subset if p["imu_from_stop_us"] < 0]
            report["axes"][axis]["before_stop"] = step_summary(before)
            report["axes"][axis]["after_stop"] = after_stop(subset)
    if timeline:
        if timeline.resolve() == path.resolve():
            raise ValueError("时间线不能覆盖原始记录")
        with timeline.open("w", encoding="utf-8", newline="") as out:
            writer = csv.DictWriter(out, fieldnames=points[0])
            writer.writeheader()
            writer.writerows(points)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--base-stop-us", type=int, help="已对齐到主控微秒时钟的独立底座停止时标")
    parser.add_argument("--report", required=True, type=Path)
    parser.add_argument("--timeline", type=Path)
    args = parser.parse_args()
    if args.report.resolve() == args.trace.resolve() or (args.timeline and args.timeline.resolve() == args.report.resolve()):
        parser.error("原始记录、报告、时间线须使用不同文件名")
    try:
        report = analyze(args.trace, args.base_stop_us, args.timeline)
        args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    except (OSError, ValueError) as error:
        parser.error(str(error))
    for axis, data in report.get("full_capture", {}).items():
        print("全程", axis, "尝试", data["attempts"], "已接受且限步", data["limited_accepted"])
    for axis, data in report["axes"].items():
        print("保留段", axis, "尝试", data["attempts"], "已接受且限步", data.get("limited_accepted", 0))


if __name__ == "__main__":
    main()
