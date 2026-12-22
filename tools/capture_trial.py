"""采集手动启动台架的独立窗口，仅发诊断命令，不选择控制器或发送试验目标"""

import argparse
from pathlib import Path
import re
import time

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


def capture(port, action, folder, solver=False):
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
    p.add_argument("action", choices=["raw", "tilt", "yaw", "dump"])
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
