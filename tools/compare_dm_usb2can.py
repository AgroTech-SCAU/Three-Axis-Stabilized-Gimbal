"""按帧内容核对板载 trace release 与达妙 USB2CAN，不用主机收包时间推测总线延迟"""

import argparse
import contextlib
import io
import json
from pathlib import Path

from analyze_ht import annotate_frames, delta, make_report, read_dump
from capture_dm_usb2can import frames, validate
from compare_can import RX, TX, frame_key


def match_direction(board, wire, ids, label):
    """按扩展标志、完整 ID 和 DLC 内数据查找唯一连续子序列"""
    expected = [frame_key(r) for r in board]
    if not expected or any(ids.get(k[:2]) != r["axis"] for k, r in zip(expected, board)):
        raise ValueError(f"{label} 缺少记录或轴号与 ID 不符")
    positions = [i for i, k in enumerate(wire) if k[:2] in ids]
    actual = [wire[i] for i in positions]
    start = None
    for i in range(len(actual) - len(expected) + 1):
        if actual[i] != expected[0] or actual[i:i + len(expected)] != expected:
            continue
        if start is not None:
            raise ValueError(f"{label} 序列重复，无法唯一定位")
        start = i
    if start is None:
        raise ValueError(f"{label} 无完整匹配，检查缺帧、内容和记录范围")
    return positions[start:start + len(expected)]


def compare(log, capture):
    summaries = []
    with contextlib.redirect_stdout(io.StringIO()):
        rows, bus, overwritten = read_dump(log, summaries)
        annotate_frames(rows)
        report = make_report(rows, bus, overwritten, summaries)
    release = report.get("release", {})
    if not release.get("triggered") or "request_not_covered" in release["warnings"]:
        raise ValueError("板载窗口未覆盖退出请求")
    if any(r["event"] == 9 for r in rows):
        raise ValueError("保留段有未确认时标，不能确定发送顺序")

    raw = (capture / "raw.bin").read_bytes()
    reads = json.loads((capture / "reads.json").read_bytes())
    validate(raw, reads)
    stats = {"frames": 0, "invalid_candidates": 0, "skipped_inside_bytes": 0}
    offsets, wire = [], []
    for offset, _, (ext, arb), data in frames(raw, reads["batches"], stats):
        offsets.append(offset)
        wire.append((ext, arb, data))

    # TX 为硬件帧起点，RX 为软件读取时标，两种时标合并排序会使相邻收发次序颠倒
    board = [r for r in rows if r["event"] in (5, 6, 7, 8, 10, 11, 12)]
    tx = [r for r in board if r["event"] == 8]
    rx = [r for r in board if r["event"] != 8]
    sent = iter(match_direction(tx, wire, TX, "TX"))
    received = iter(match_direction(rx, wire, RX, "RX"))
    order = [next(sent if r["event"] == 8 else received) for r in board]
    lo, hi = min(order), max(order)
    if sorted(order) != list(range(lo, hi + 1)) or offsets[hi] - offsets[lo] != 16 * (hi - lo):
        raise ValueError("两方向无法对应同一段连续 USB2CAN 数据")

    origin = bus["release_us"]
    matches = []
    for i, r in sorted(zip(order, board)):
        ext, arb, payload = wire[i]
        matches.append({"offset": offsets[i], "board_after_us": delta(r["event_us"], origin),
                        "axis": r["motor"], "direction": "tx" if r["event"] == 8 else "rx",
                        "kind": r.get("action", r["kind"]), "extended": ext, "id": f"{arb:X}",
                        "dlc": len(payload), "data": payload.hex().upper()})
    # 取消帧无硬件发送起点，单独保留原请求和前台采集参考时刻
    cancelled = [{"axis": r["motor"], "kind": r["action"],
                  "request_after_us": delta(r["request_us"], origin),
                  "collection_ref_after_us": delta(r["ref_us"], origin)}
                 for r in rows if r["event"] == 13]
    return {"board": log.name, "capture": capture.name, "raw_parse": stats,
            "retained_tx": len(tx), "retained_rx": len(rx), "overwritten": overwritten,
            "board_bus": bus, "board_release": release, "retained_cancelled": cancelled,
            "adjacent_order_changes": sum(a > b for a, b in zip(order, order[1:])),
            "in_usb_order": matches}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path, help="包含单次 trace release 导出的主控日志")
    parser.add_argument("capture", type=Path, help="存放 raw.bin 和 reads.json 的目录")
    parser.add_argument("--report", required=True, type=Path, help="新建核对结果 JSON")
    args = parser.parse_args()
    try:
        result = compare(args.log, args.capture)
        with args.report.open("x", encoding="utf-8") as out:
            json.dump(result, out, ensure_ascii=False, indent=2)
            out.write("\n")
    except (OSError, ValueError, KeyError, IndexError) as err:
        parser.error(str(err))
    print(f"保留段匹配 TX {result['retained_tx']} 条，RX {result['retained_rx']} 条")
    print("时差只取板载时标，收发内容匹配不能证明实际卸力")
    print(json.dumps(result["board_release"], ensure_ascii=False))


if __name__ == "__main__":
    main()
