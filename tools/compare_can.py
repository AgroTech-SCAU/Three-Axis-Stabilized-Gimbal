"""离线对照板载 trace ht 和独立总线帧起点，限单通道经典 CAN 数据帧"""

import argparse
import contextlib
import csv
import io
import json
import re
import statistics
from collections import Counter, defaultdict
from pathlib import Path

from analyze_ht import AXES, analyze_axis, annotate_frames, delta, distribution, make_report, read_dump


# 使用帧类型和完整 ID 区分本项目三个驱动器的收发方向
TX = {(0, 1): 0, (0, 0x7FF): 0, (1, 0x8008): 1, (1, 0x8002): 2}
RX = {(0, 0): 0, (1, 0x800): 1, (0, 0x200): 2}
STOP = (bytes.fromhex("FF FF FF FF FF FF FF FD"), b"\x01\0\0", b"\x01\0\0")
DUMP = re.compile(r"\((\d+)\.(\d{6})\)\s+(\S+)\s+([0-9A-Fa-f]{3}|[0-9A-Fa-f]{8})#([0-9a-fA-F]*)")


def read_wire(path):
    """CSV 的 time_us 为整数，id 为十六进制，extended 为 0/1，data 只含实际字节"""
    frames = []
    channel = None
    with path.open(encoding="utf-8-sig", newline="") as f:
        for n, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            if not frames and line == "time_us,id,extended,data":
                continue
            if line.startswith("("):
                match = DUMP.fullmatch(line)
                if not match:
                    raise ValueError(f"第 {n} 行不是 candump 经典数据帧")
                sec, frac, interface, identifier, data = match.groups()
                stamp = int(sec) * 1000000 + int(frac)
                extended = int(len(identifier) == 8)
            else:
                fields = next(csv.reader([line]))
                if len(fields) != 4:
                    raise ValueError(f"第 {n} 行需要 time_us,id,extended,data 四列")
                stamp, identifier, extended, data = map(str.strip, fields)
                stamp, extended, interface = int(stamp), int(extended), ""
            if channel is not None and channel != interface:
                raise ValueError("每个文件限一个通道和一种格式")
            channel = interface
            if stamp < 0 or (frames and stamp < frames[-1][0]):
                raise ValueError(f"第 {n} 行时间戳为负或倒退")
            arb, payload = int(identifier, 16), bytes.fromhex(data)
            if extended not in (0, 1) or not 0 <= arb <= (0x1FFFFFFF if extended else 0x7FF) or len(payload) > 8:
                raise ValueError(f"第 {n} 行的帧类型、ID 或数据长度不符")
            frames.append((stamp, (extended, arb, payload)))
    if not frames:
        raise ValueError("外部抓包为空")
    return frames


def frame_key(row):
    return row["extended"], int(row["id"], 16), bytes.fromhex(row["data"])[:row["dlc"]]


def unique_triples(frames):
    first = {}
    for i in range(len(frames) - 2):
        key = tuple(f[1] for f in frames[i:i+3])
        first[key] = None if key in first else i
    return {k: i for k, i in first.items() if i is not None}


def align(board, wire, tolerance):
    """用两边均唯一的连续三帧对时，保留实际时钟漂移，不拟合缩放"""
    left, right = unique_triples(board), unique_triples(wire)
    offsets = {}
    for key, i in left.items():
        if key not in right:
            continue
        j = right[key]
        for k in range(3):
            dt = wire[j+k][0] - board[i+k][0]
            if offsets.setdefault(i+k, dt) != dt:
                raise ValueError("相同板载帧对应多个外部时标")
    if len(offsets) < 6:
        raise ValueError("共同唯一序列覆盖不足 6 个发送帧，不能可靠对时")
    origin = round(statistics.median(offsets.values()))
    residual = max(abs(d - origin) for d in offsets.values())
    if residual > tolerance:
        raise ValueError(f"对时残差 {residual} µs 超出容差，请核对通道、时基和帧起点")
    return origin, len(offsets), residual


def compare(path, capture, tolerance):
    summaries = []
    with contextlib.redirect_stdout(io.StringIO()):
        rows, bus, overwritten = read_dump(path, summaries)
        annotate_frames(rows)
        for axis in range(len(AXES)):
            analyze_axis(axis, [r for r in rows if r["axis"] == axis])
        report = make_report(rows, bus, overwritten, summaries)
    if not bus["stamps"] or not rows or tolerance < 0:
        raise ValueError("需要有效的硬件发送时标、非空记录和非负容差")
    external = read_wire(capture)
    board = [(r["t_us"], frame_key(r)) for r in rows if r["event"] == 8 and frame_key(r)[:2] in TX]
    wire = [f for f in external if f[1][:2] in TX]
    zero, count, residual = align(board, wire, tolerance)
    entries = [(stamp-zero, key) for stamp, key in external]
    # 只比较窗口共同覆盖的发送序列，未决请求、其他节点和接收帧不用于对时
    times = defaultdict(list)
    for i, (t, key) in enumerate(entries):
        if key[:2] in TX and board[0][0] - tolerance <= t <= board[-1][0] + tolerance:
            times[key].append(i)
    candidates = [[i for i in times[key] if abs(entries[i][0] - t) <= tolerance] for t, key in board]
    use = Counter(i for group in candidates for i in group)
    match = {idx: group[0] for idx, group in enumerate(candidates) if len(group) == 1 and use[group[0]] == 1}
    if list(match.values()) != sorted(match.values()):
        raise ValueError("对应帧顺序冲突，无法交叉验证")
    offsets = [entries[j][0] - board[i][0] for i, j in match.items()]
    missing = [t for (t, _), group in zip(board, candidates) if not group]
    extras = [entries[i][0] for indices in times.values() for i in indices if not use[i]]
    result = {"board": path.name, "wire": capture.name, "wire_at_window_start_us": zero,
              "tolerance_us": tolerance, "anchor_count": count, "anchor_max_error_us": residual,
              "board_tx": len(board), "matched": len(match), "ambiguous": len(board)-len(match)-len(missing),
              "unmatched_board_us": missing, "unmatched_wire_us": sorted(extras),
              "tx_abs_error_us": distribution(abs(v) for v in offsets),
              "board_overwritten": overwritten, "board_dropped": bus["dropped"],
              "board_lost": bus["loss_events"], "board_conflicts": bus["conflicts"],
              "board_unresolved": report["unresolved_tx"], "cancelled": []}
    result["cancel_rows_overwritten"] = report.get("cancel_rows_overwritten")
    by_wire = {j: i for i, j in match.items()}
    for r in rows:
        if r["event"] != 13:
            continue
        t = r["t_us"]
        # 列出相邻证据，不把之后同内容的帧分配给被取消的请求
        nearby, later = [], []
        key = frame_key(r)
        for i, (stamp, frame) in enumerate(entries):
            dt = stamp - t
            if abs(dt) <= 1000:
                nearby.append({"dt_us": dt, "extended": frame[0], "id": f"{frame[1]:X}",
                               "data": frame[2].hex().upper()})
            if frame == key and -tolerance <= dt <= 150000:
                later.append({"dt_us": dt, "matched_board_tx_us": board[by_wire[i]][0] if i in by_wire else None})
        result["cancelled"].append({"request_us": r["request_us"], "motor": r["motor"], "action": r["action"],
                                    "wire_end_after_us": entries[-1][0]-t, "nearby": nearby,
                                    "same_payload": later})
    if report.get("release", {}).get("triggered"):
        start = delta(bus["release_us"], bus["start_us"])
        sequence = entries_after(entries, start)
        result["release"] = {"board": report["release"], "wire_end_after_us": entries[-1][0]-start,
                             "wire": {name: wire_axis(sequence, i) for i, name in enumerate(AXES)}}
    return result


def entries_after(entries, start):
    return [(t-start, frame) for t, frame in entries if 0 <= t-start <= 150000]


def wire_axis(sequence, axis):
    stops, feedback = [], []
    for t, (extended, identifier, data) in sequence:
        if (extended, identifier) == ((0, 1), (1, 0x8008), (1, 0x8002))[axis] and data == STOP[axis]:
            stops.append(t)
        if RX.get((extended, identifier)) == axis and len(data) == 8:
            valid = data.startswith(b"\x27\x01") if axis else data[0] == 1
            if valid:
                feedback.append(t)
    return {"stop_us": stops, "feedback_us": feedback}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("board", type=Path, help="单个完整的板载 trace ht、cancel 或 release 导出")
    p.add_argument("wire", type=Path, help="外部 CSV 或 candump -L 单通道数据")
    p.add_argument("--tolerance-us", type=int, default=50, help="对时与逐帧匹配容差，默认 50 µs")
    p.add_argument("--report", type=Path)
    args = p.parse_args()
    names = [path.resolve() for path in (args.board, args.wire, args.report) if path]
    if len(set(names)) != len(names):
        p.error("输入与导出文件必须互不相同")
    try:
        result = compare(args.board, args.wire, args.tolerance_us)
        text = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False)
        if args.report:
            args.report.write_text(text + "\n", encoding="utf-8")
        else:
            print(text)
    except (ValueError, OSError, KeyError, IndexError, csv.Error) as exc:
        p.error(str(exc))


if __name__ == "__main__":
    main()
