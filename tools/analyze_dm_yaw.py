"""离线核对达妙 YAW 速度积分、编码器位移和力矩字段变化，仅读取本机 MIT 记录"""

import argparse
import contextlib
import csv
import io
import json
import math
from pathlib import Path
from typing import NamedTuple

import analyze_ht as ht
import capture_dm_usb2can as dm


class Sample(NamedTuple):
    us: int
    q: float
    speed: float
    torque: float
    offset: int


def sample(us, payload, offset):
    """按本机 12.5 rad、45 rad/s、10 N·m 量程提取同一个使能态回包"""
    if len(payload) != 8 or payload[0] != 0x11:
        raise ValueError("YAW 回包 ID、长度或状态错误")
    torque = ((payload[4] & 15) << 8) | payload[5]
    return Sample(us, int.from_bytes(payload[1:3], "big") * 25 / 65535 - 12.5,
                  ht.dm_speed_rad_s(ht.dm_speed_code(payload)), torque * 20 / 4095 - 10, offset)


def read_runs(folder, skip_us=1_000_000):
    """同轴相邻收发配对，握手、未配对、串口中断和不匹配帧均切段"""
    raw = (folder / "raw.bin").read_bytes()
    reads = json.loads((folder / "reads.json").read_bytes())
    dm.validate(raw, reads)
    stats = dict(frames=0, invalid_candidates=0, skipped_inside_bytes=0)
    runs, seq = [], []
    pending = False
    for off, t, key, data in dm.frames(raw, reads["batches"], stats):
        if t < skip_us or key[0] or key[1] not in (0, 1, 0x101, 0x201, 0x301, 0x7ff):
            continue
        if pending and key[1] == 0 and len(data) == 8 and data[0] == 0x11:
            if seq and t - seq[-1].us > 10000:
                runs.append(seq)
                seq = []
            seq.append(sample(t, data, off))
            pending = False
            continue
        request = key[1] == 1 and len(data) == 8 and data[2:] == dm.MIT_SUFFIX
        if seq and (not request or pending):
            runs.append(seq)
            seq = []
        pending = request
    if seq:
        runs.append(seq)
    if stats["invalid_candidates"] or stats["skipped_inside_bytes"]:
        raise ValueError("原始数据流中间有损坏，不能跨段统计")
    return runs


def historical(folder):
    """复核历史板载窗口，按两次请求划段，保留有右边界的回包"""
    result = []
    with (folder / "evidence/yaw-integral-intervals.csv").open(encoding="utf-8") as stream:
        for reference in csv.DictReader(stream):
            path = (folder / reference["source"]).resolve()
            if not path.is_relative_to(folder.resolve()):
                raise ValueError("历史索引路径超出目录")
            with contextlib.redirect_stdout(io.StringIO()):
                records, _, _ = ht.read_dump(path)
                ht.annotate_frames(records)
            yaw = [r for r in records if r["axis"] == 0]
            tx = [r for r in yaw if r["event"] in (8, 13) and r["action"] == "mit"]
            seq = []
            previous = None
            for left, right in zip(tx, tx[1:]):
                replies = [r for r in yaw if r["event"] == 10 and left["t_us"] < r["t_us"] < right["t_us"]]
                if left["event"] == 13 and not replies:
                    continue
                if len(replies) != 1 or left["event"] != 8 or bytes.fromhex(left["data"])[2:] != dm.MIT_SUFFIX:
                    raise ValueError(f"历史收发无法配对 {path}")
                row = replies[0]
                if previous is not None and ht.delta(row["rx_seq"], previous) != 1:
                    raise ValueError(f"历史回包序号中断 {path}")
                previous = row["rx_seq"]
                seq.append(sample(row["t_us"], bytes.fromhex(row["data"]), -1))
            win = window(seq, reference["source"], 0)
            if len(seq) != int(reference["n"]) or any(
                    abs(win[k] - float(reference[k])) > 1e-7 for k in ("integral_v_deg", "delta_q_deg")):
                raise ValueError(f"与存档窗口不符 {path}")
            result.append(win)
    return result


def window(s, source, start):
    """梯形积分，串口批次只给出窗口近似值，板载历史记录按各帧接收时间积分"""
    if len(s) < 2 or s[-1].us <= s[0].us:
        raise ValueError("积分窗口过短")
    area = sum((a.speed + b.speed) * (b.us - a.us) * 0.5e-6 for a, b in zip(s, s[1:]))
    return dict(source=source, index=start, rx_offset=s[0].offset, n=len(s), start_us=s[0].us,
                end_us=s[-1].us, delta_q_deg=math.degrees(s[-1].q - s[0].q),
                integral_v_deg=math.degrees(area), delta_torque_nm=s[-1].torque - s[0].torque)


def fit(windows):
    """零截距最小二乘，速度积分减位移，按力矩字段首尾差回归，单位 rad/(N·m)"""
    denom = sum(w["delta_torque_nm"] ** 2 for w in windows)
    if not denom:
        raise ValueError("首段缺少可用于拟合的力矩变化")
    return sum(w["delta_torque_nm"] * math.radians(w["integral_v_deg"] - w["delta_q_deg"])
               for w in windows) / denom


def evaluate(windows, coefficient):
    if not windows:
        raise ValueError("没有完整窗口")
    for w in windows:
        w["adjusted_deg"] = w["integral_v_deg"] - math.degrees(coefficient * w["delta_torque_nm"])
    large = [w for w in windows if abs(w["delta_q_deg"]) > 1]
    report = dict(windows=len(windows), over_1deg=len(large))
    for key in ("integral_v_deg", "adjusted_deg"):
        report[key] = dict(rmse_deg=math.sqrt(sum((w[key] - w["delta_q_deg"]) ** 2 for w in windows) / len(windows)),
                           opposite_over_1deg=sum(w[key] * w["delta_q_deg"] < 0 for w in large))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, help="含达妙 raw.bin 和 reads.json 的双路记录目录")
    parser.add_argument("--ht", type=Path, help="含 evidence/yaw-integral-intervals.csv 的板载历史记录目录")
    parser.add_argument("--intervals", type=int, default=44, help="每窗间隔数，相邻窗口仅共用边界回包")
    parser.add_argument("--output", required=True, type=Path, help="新建的报告目录")
    args = parser.parse_args()
    n = args.intervals
    if n < 2:
        parser.error("每窗至少两个间隔")
    try:
        runs = read_runs(args.capture)
        complete = [(i, r) for i, r in enumerate(runs, 1) if len(r) > n]
        if len(complete) < 2:
            raise ValueError("需要至少两段独立记录供拟合和复核")
        groups = {f"usb_{i}": [window(r[j:j + n + 1], f"usb_{i}", j) for j in range(0, len(r) - n, n)]
                  for i, r in complete}
        train = next(iter(groups))
        coefficient = fit(groups[train])
        if args.ht:
            groups["board"] = historical(args.ht)
        report = dict(fit_source=train, sample_counts=[len(r) for r in runs], usb_intervals=n,
                      rad_per_nm=coefficient, groups={k: evaluate(ws, coefficient) for k, ws in groups.items()})
        args.output.mkdir(parents=True, exist_ok=False)
        with (args.output / "windows.csv").open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=groups[train][0].keys())
            writer.writeheader()
            for group in groups.values():
                writer.writerows(group)
        text = json.dumps(report, indent=2, allow_nan=False)
        (args.output / "report.json").write_text(text + "\n", encoding="utf-8")
        print(text)
    except (OSError, ValueError, KeyError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
