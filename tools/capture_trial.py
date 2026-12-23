"""采集手动启动台架的独立窗口，仅发诊断命令，不选择控制器或发送试验目标"""

import argparse
from pathlib import Path
import re
import time

from analyze_tilt import read_trace
from capture_ht import receive


def command(port, line):
    # 无线调试器在连续发送时出现过 CONSOLE RX reset，诊断行之间不拼包
    for byte in (line + "\r\n").encode("ascii"):
        port.write(bytes([byte]))
        time.sleep(.003)


def snapshot(port):
    command(port, "status")
    data = receive(port, 2.1)
    states = re.findall(rb"\[SYS\] state=(\w+).*?fault=(\w+)", data)
    if (not states or any(s != (b"MANUAL", b"NONE") for s in states)
            or b"READY samples=2000/2000" not in data or b"BOOT gimbal-" in data):
        raise ValueError("未确认手动、标定与无故障状态")
    return data


def follow_config(config, expected):
    """只核对已选模式，对照版的数字 2 同时用于两种闭环，单看数字不能区分"""
    if (not re.search(rb"FOLLOW steps=6 next=2 budget_us=[1-9]\d*", config)
            or b"BENCH manual preset_deg Y/R/P=0/0/0" not in config):
        raise ValueError("未确认已选六拍跟随台架，未开始采集")
    labels = re.findall(rb"COMPARE next=(\w+) last=\w+", config)
    version = re.findall(rb"FOLLOW steps=6 next=2 budget_us=\d+ revision=(\d+)", config)
    if expected:
        if version != [b"4"] or labels != [expected]:
            raise ValueError("对照版本或下次接管的控制器不匹配")
    elif labels or (version and version != [b"3"]):
        raise ValueError("对照版需要明确指定 compare-mpc 或 compare-lqr")


def follow(port, path, expected=None):
    """保持同一串口会话，退出后先取求解统计，再读冻结的逐拍记录"""
    if path.exists():
        raise ValueError("请为每个试次保留独立文件")
    data = bytearray()
    try:
        data.extend(snapshot(port))
        command(port, "bench")
        config = receive(port, .55)
        data.extend(config)
        follow_config(config, expected)
        command(port, "trace tilt")
        ack = receive(port, .55)
        data.extend(ack)
        if b"TRACE TILT recording" not in ack or b"RUN started" in data or b"BOOT " in data:
            raise ValueError("未确认本次手动状态下的采集回执")
        print("已开始采集，仅记录下一次接管和退出", flush=True)
        deadline = time.monotonic() + 180
        last = time.monotonic()
        while time.monotonic() < deadline:
            part = receive(port, .15)
            if part:
                last = time.monotonic()
                data.extend(part)
            if time.monotonic() - last > 3 or b"BOOT " in data or b"[WARN] FAULT" in data:
                raise ValueError("串口中断、重启或故障，停止采集")
            start = data.find(b"RUN started")
            if start < 0:
                continue
            if data.count(b"RUN started") != 1:
                raise ValueError("检测到再次接管，不能关联首次统计")
            if data.find(b"TARGET manual", start) >= 0 or data.find(b"[SYS] state=MANUAL ", start) >= 0:
                break
        else:
            raise ValueError("未记录到完整接管和退出，采集超时不会切换模式")
        command(port, "bench stats")
        stats = receive(port, .55)
        data.extend(stats)
        data.extend(snapshot(port))
        if data.count(b"RUN started") != 1 or b"BOOT " in data:
            raise ValueError("导出前发生再次接管或重启")
        command(port, "trace dump")
        data.extend(receive(port, 12., b"TRACE end"))
        data.extend(snapshot(port))
    finally:
        path.write_bytes(data)
    _, _, totals = read_trace(path)
    report = re.search(rb"MPC mode=2 n=(\d+) [^\r\n]+ fail=(\d+) status=-?\d+ skip=(\d+) cancel=\d+ reject=\d+", stats)
    counts = re.search(rb"FOLLOW steps=6 preview=(\d+) confirmed=(\d+) applied=(\d+)", stats)
    if (not totals or not report or not counts or data.count(b"RUN started") != 1 or b"BOOT " in data
            or int(counts[1]) > int(report[1]) or not int(counts[3]) <= int(counts[2]) <= int(report[1])
            or int(report[1]) + int(report[3]) != totals["ROLL"]["attempts"]):
        raise ValueError("无法将闭环统计与首次接管的 ROLL 记录对应")
    selected = re.findall(rb"COMPARE requested=(\w+) accepted=(\d+)", stats)
    if expected:
        if len(selected) != 1 or selected[0][0] != expected or not (
                int(counts[3]) <= int(selected[0][1]) <= int(report[1]) and int(selected[0][1]) > 0):
            raise ValueError("对照控制器不符或未确认闭环指令提交")
        print(expected.decode(), "accepted", selected[0][1].decode(), flush=True)
    elif selected:
        raise ValueError("不能按旧版 MPC 解释对照记录")
    print(path, report[0].decode(), counts[0].decode(), flush=True)
    if not int(report[1]) or int(report[2]):
        raise ValueError("本轮未求解或发生回退，不能认定为完整闭环")
    if not int(counts[1]):
        print("没有非零预报，不能评估预报对跟随的影响")


def capture(port, action, folder, solver=False):
    if action in ("compare-mpc", "compare-lqr"):
        return follow(port, folder / "follow.log", action.split("-")[1].upper().encode("ascii"))
    if action == "follow":
        return follow(port, folder / "follow.log")
    # start 与 dump 分开打开串口，操作者独立决定何时触发和退出
    data = bytearray()
    path = folder / ("start.log" if action in ("yaw", "tilt") else action + ".log")
    if action == "dump" and not (folder / "trial.log").exists():
        index = 0
        while path.exists():
            index += 1
            path = folder / f"dump-{index}.log"
    if path.exists() or (folder / "trial.log").exists():
        raise ValueError("请为每个试次保留独立文件")
    try:
        data.extend(snapshot(port))
        if action == "dump":
            start = (folder / "start.log").read_bytes()
            if b"TRACE TILT recording" not in start and b"TRACE YAW recording" not in start:
                raise ValueError("未找到本次采集回执")
            command(port, "trace dump")
            data.extend(receive(port, 10., b"TRACE end"))
            if b"TRACE end" not in data or b"trial," not in data:
                raise ValueError("未收到完整标记与结束帧")
            command(port, "timing")
            data.extend(receive(port, .45))
            if solver:
                command(port, "bench stats")
                stats = receive(port, .55)
                data.extend(stats)
                if not re.search(rb"\bMPC mode=[012] n=\d+ [^\r\n]+ fail=\d+ [^\r\n]+ reject=\d+\r?\n", stats):
                    raise ValueError("未收到本轮退出后的完整求解统计，保留导出记录供复核")
        else:
            command(port, "bench")
            data.extend(receive(port, .5))
            if b"BENCH manual preset_deg" not in data:
                raise ValueError("未确认台架固件")
            if action == "raw":
                command(port, "raw on")
                data.extend(receive(port, 11.2))
                if b"RAW 10Hz 10s" not in data or b"RAW off" not in data:
                    raise ValueError("静止窗口不完整")
            else:
                kind = "yaw" if action == "yaw" else "tilt"
                command(port, "trace " + kind)
                ack = receive(port, .65)
                data.extend(ack)
                if f"TRACE {kind.upper()} recording".encode() not in ack:
                    raise ValueError("没有本轮启动回执")
        if b"BOOT gimbal-" in data:
            raise ValueError("检测到重启")
        if action in ("raw", "dump"):
            data.extend(snapshot(port))
    finally:
        path.write_bytes(data)
    if action == "dump":
        path = folder / "trial.log"
        step = folder / "step.log"
        middle = step.read_bytes() if step.is_file() else b""
        path.write_bytes(b"\r\n".join([start, middle, data]))
    print(path, len(data), "bytes", flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=["raw", "tilt", "yaw", "dump", "follow", "compare-mpc", "compare-lqr"])
    p.add_argument("folder", type=Path)
    p.add_argument("--port", required=True)
    p.add_argument("--serial", required=True, help="匹配调试器序列号")
    p.add_argument("--solver", action="store_true", help="导出时附带求解统计")
    args = p.parse_args()
    import serial
    from serial.tools.list_ports import comports
    if not any(x.device == args.port and x.serial_number == args.serial for x in comports()):
        p.error("串口与调试器不匹配")
    if args.action != "dump":
        args.folder.mkdir(parents=True, exist_ok=False)
    with serial.Serial(None, 921600, timeout=.025, write_timeout=.3) as port:
        port.dtr = port.rts = False
        port.port = args.port
        port.open()
        capture(port, args.action, args.folder, args.solver)


if __name__ == "__main__":
    main()
