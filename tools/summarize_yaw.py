"""汇总一次 trace yaw 的在线行与重读行，仅处理文件，不打开串口"""

import argparse
import csv
import json
import math
from pathlib import Path

from analyze_ht import MASK, delta


COLUMNS = ("index", "first_us", "last_us", "attempts", "rejected", "limited", "imu_age_us", "motor_age_us",
           "q_min", "q_max", "e_min", "e_max", "goal_min", "goal_max", "cmd_min", "cmd_max",
           "rate_peak", "roll_peak", "pitch_peak", "j00_min")


def decode(line):
    values = [int(item) for item in line.split(",")[1:]]
    if len(values) != len(COLUMNS) or any(not 0 <= x <= MASK for x in values[:8]):
        raise ValueError("YAW 字段数或无符号值无效")
    row = dict(zip(COLUMNS, values))
    if not 0 <= delta(row["last_us"], row["first_us"]) < 100000:
        raise ValueError("YAW 分段时长不符")
    if not 1 <= row["attempts"] <= 34 or max(row["limited"], row["rejected"]) > row["attempts"]:
        raise ValueError("YAW 计数与 3 ms 最小更新周期不符")
    if any(not -2147483648 < v <= 2147483647 for v in values[8:]) or min(values[16:19]) < 0:
        raise ValueError("YAW 量程或峰值无效")
    if any(row[k+"_max"] < row[k+"_min"] for k in ("q", "e", "goal", "cmd")):
        raise ValueError("YAW 极值顺序异常")
    return row


def summarize(path):
    records = {}
    sources = {"yaw": set(), "yaw_live": set()}
    started = False
    for line in path.read_text(encoding="utf-8-sig", errors="replace").splitlines(keepends=True):
        if "BOOT gimbal-" in line and (records or started):
            raise ValueError("检测到主控重启，请分开分析")
        if "TRACE YAW recording" in line:
            if started or records:
                raise ValueError("每个文件只接受一次 YAW 采集")
            started = True
        if not line.startswith(("yaw_live,", "yaw,")) or line.startswith("yaw,index,"):
            continue
        if not line.endswith("\n"):
            raise ValueError("末行截断，请单独保留完整行")
        tag = line.split(",", 1)[0]
        row = decode(line)
        i = row["index"]
        if records.setdefault(i, row) != row:
            raise ValueError(f"第 {i} 段同序号的内容冲突")
        sources[tag].add(i)
    if not records:
        raise ValueError("未找到完整的 YAW 记录")
    rows = []
    missing = elapsed = 0
    previous = None
    for i, row in sorted(records.items()):
        gap = delta(row["first_us"], previous["last_us"]) if previous else None
        if gap is not None and gap <= 0:
            raise ValueError("YAW 时标倒退或重叠")
        if previous:
            elapsed += gap + delta(previous["last_us"], previous["first_us"])
        lost = i - previous["index"] - 1 if previous else i
        missing += lost
        item = {**row, "from_first_us": elapsed, "gap_us": gap, "missing_before": lost,
                "live": i in sources["yaw_live"], "dump": i in sources["yaw"]}
        for key in ("q", "e", "goal", "cmd"):
            item[key+"_pp_deg"] = math.degrees((row[key+"_max"] - row[key+"_min"]) * 1e-6) if row["attempts"] > 1 else None
        item["rate_peak_dps"] = math.degrees(row["rate_peak"] * 1e-6)
        item["limited_ratio"] = row["limited"] / row["attempts"]
        rows.append(item)
        previous = row
    return {"source": path.name, "segments": len(rows), "live": len(sources["yaw_live"]),
            "dump": len(sources["yaw"]), "only_in_dump": len(sources["yaw"] - sources["yaw_live"]),
            "missing_through_last": missing, "span_us": elapsed + delta(previous["last_us"], previous["first_us"]),
            "attempts": sum(r["attempts"] for r in rows), "rejected": sum(r["rejected"] for r in rows),
            "limited": sum(r["limited"] for r in rows), "rows": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--report", required=True, type=Path)
    parser.add_argument("--timeline", type=Path)
    args = parser.parse_args()
    files = [p.resolve() for p in (args.log, args.report, args.timeline) if p]
    if len(set(files)) != len(files):
        parser.error("输入、报告及时间线需要不同文件名")
    try:
        result = summarize(args.log)
        args.report.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        if args.timeline:
            with args.timeline.open("w", encoding="utf-8", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=list(result["rows"][0]))
                writer.writeheader()
                writer.writerows(result["rows"])
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print(f"共 {result['segments']} 段，在线 {result['live']} 段，仅重读 {result['only_in_dump']} 段，"
          f"截至末段缺失 {result['missing_through_last']} 段，未推断末段以后的覆盖情况")


if __name__ == "__main__":
    main()
