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
MISSING = -(1 << 31)


def degrees(value):
    return math.degrees(value * 1e-6)


def read_samples(path):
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
    return rows, overwritten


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
    rows, overwritten = read_samples(path)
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
    for axis, data in report["axes"].items():
        print(axis, "尝试", data["attempts"], "已接受且限步", data.get("limited_accepted", 0))


if __name__ == "__main__":
    main()
