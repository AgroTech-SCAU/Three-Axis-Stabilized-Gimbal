"""采集一段云台 trace ht，串口只发送状态、计时、采集和冻结命令"""

import argparse
import contextlib
import io
import json
import re
import time
from pathlib import Path

from analyze_ht import (AXES, YAW_LIMIT_DEG, add_yaw_limit_argument, analyze_axis, annotate_frames,
                        make_report, read_dump)


def command(port, text):
    port.write((text + "\r\n").encode("ascii"))


def receive(port, seconds, until=None):
    end = time.monotonic() + seconds
    buf = bytearray()
    while time.monotonic() < end:
        buf.extend(port.read(port.in_waiting or 1))
        if until and until in buf:
            break
    return bytes(buf)


def capture(port, folder, state, seconds, watch_cancel=False, watch_release=False,
            yaw_limit_deg=YAW_LIMIT_DEG):
    if watch_release and (watch_cancel or state != "RUN"):
        raise ValueError("退出观测仅适用于 RUN，不能同时等待硬件取消")
    command(port, "status")
    before = receive(port, 1.4)
    (folder / "before.log").write_bytes(before)
    states = re.findall(rb"\[SYS\] state=(\w+)", before)
    if not states or any(x.decode() != state for x in states):
        raise ValueError("状态无回包或与预期不符，未开始采集")
    command(port, "timing")
    timings = receive(port, 0.25)
    mode = "release" if watch_release else "cancel" if watch_cancel else "ht"
    command(port, "trace " + mode)
    start = time.monotonic()
    expected = f"TRACE {mode.upper()} recording".encode("ascii")
    ack = receive(port, min(seconds, 0.35), expected)
    if expected not in ack:
        (folder / "start.log").write_bytes(timings + ack)
        raise ValueError("未收到本轮采集确认，不能沿用旧缓冲区")
    print(f"采集中，计划窗口 {seconds:g} s", flush=True)
    prefix = timings + ack + receive(port, max(0, seconds - (time.monotonic() - start)))
    if b"BOOT gimbal-" in prefix:
        raise ValueError("采集时主控重启，本轮无效")
    for attempt in range(1, 5):
        command(port, "trace dump")
        data = receive(port, 0.24, b"TRACE count=")
        if b"TRACE count=" in data and b"TRACE end" not in data:
            data += receive(port, 6.5, b"TRACE end")
        path = folder / f"dump-{attempt}.log"
        path.write_bytes(prefix + data)
        if b"BOOT gimbal-" in data:
            raise ValueError("导出时主控重启，本轮无效")
        try:
            summaries = []
            with contextlib.redirect_stdout(io.StringIO()):
                rows, bus, overwritten = read_dump(path, summaries)
                if (bus.get("watch_cancel", 0) != int(watch_cancel)
                        or bus.get("watch_release", 0) != int(watch_release)):
                    raise ValueError("冻结窗口的触发模式与请求不符")
                if watch_cancel and (not bus["stamps"] or "cancelled" not in bus):
                    raise ValueError("固件未提供硬件取消观测")
                if not rows:
                    raise ValueError("采集窗口为空")
                annotate_frames(rows)
                for axis in range(len(AXES)):
                    analyze_axis(axis, [r for r in rows if r["axis"] == axis])
                report = make_report(rows, bus, overwritten, summaries, yaw_limit_deg)
        except (ValueError, KeyError, IndexError) as exc:
            print(f"第 {attempt} 次导出不可用，{exc}")
            continue
        command(port, "status")
        after = receive(port, 1.3)
        (folder / "after.log").write_bytes(after)
        report["requested_us"] = int(seconds * 1e6)
        report["duration_error_us"] = report["window_us"] - report["requested_us"]
        report["source"] = path.name
        report["end_states"] = [x.decode() for x in re.findall(rb"\[SYS\] state=(\w+)", after)]
        return report
    raise ValueError("冻结窗口连续四次导出失败，保留原始记录")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path, help="本轮独立输出目录")
    p.add_argument("--port", required=True)
    p.add_argument("--state", required=True, choices=("MANUAL", "RUN"))
    p.add_argument("--case", required=True, choices=("still", "roll", "pitch", "yaw", "combined", "base", "mode"))
    p.add_argument("--build", required=True, help="操作者记录的固件标识")
    p.add_argument("--seconds", type=float, default=0.5)
    watch = p.add_mutually_exclusive_group()
    watch.add_argument("--watch-release", action="store_true", help="仅观察 RUN 下由 PA15 触发的退出，不切换模式")
    watch.add_argument("--watch-cancel", action="store_true", help="首次硬件取消后由主控自动停采，到计划时长再导出")
    add_yaw_limit_argument(p)
    args = p.parse_args()
    if args.watch_release and (args.state != "RUN" or args.case != "mode"):
        p.error("退出观测需要 --state RUN --case mode")
    if not 0.1 <= args.seconds <= 10:
        p.error("窗口应在 0.1 至 10 秒内，超过环形容量只保留末段")
    try:
        import serial
    except ImportError:
        p.error("串口采集需要 pyserial")
    try:
        args.folder.mkdir(parents=True, exist_ok=False)
        port = serial.Serial(None, 921600, timeout=0.025, write_timeout=0.3)
        port.dtr = port.rts = False
        port.port = args.port
        with port:
            report = capture(port, args.folder, args.state, args.seconds, args.watch_cancel,
                             args.watch_release, args.yaw_limit_deg)
        report.update(case=args.case, build=args.build, expected_state=args.state)
        (args.folder / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(args.folder / report["source"])
        print(f"窗口实际 {report['window_us']} µs，计划 {report['requested_us']} µs")
        print(f"帧时标 {report['bus']['confirmed']}/{report['bus']['queued']}，覆盖 {report['overwritten']} 条")
        if args.watch_cancel:
            hits = len(report["cancel_contexts"])
            print(f"保留 {hits} 条硬件取消及相邻帧" if hits else "本窗未观测到硬件取消")
        if args.watch_release:
            result = report["release"]
            if not result["triggered"]:
                print("本窗未观察到 PA15 退出，不能据此判定停止指令执行情况")
            else:
                print("仅核对命令与反馈时序，绿灯不能证明实际卸力")
                print(json.dumps(result, ensure_ascii=False, indent=2))
            if set(report["end_states"]) != {"MANUAL"}:
                print("结束时未能独立读到稳定 MANUAL，请核对现场状态")
        else:
            if report["overwritten"] or abs(report["duration_error_us"]) > 100000:
                print("窗口被覆盖或时长偏差超过 100 ms，请按记录的实际时段比较")
            if set(report["end_states"]) != {args.state}:
                print("结束状态有变化或缺失，不作为稳态工况")
    except (ValueError, OSError) as exc:
        p.error(str(exc))


if __name__ == "__main__":
    main()
