"""只读复核六拍台架小扰动记录的指令增量，不依据事后模式统计认定闭环性能"""

import argparse
import ctypes as ct
from pathlib import Path

import numpy as np

from analyze_tilt import delta, read_trace
from roll_compare import host
from roll_mpc import ROOT, RollQP, select_model


def replay(dll, rows, mode):
    # 记录从环形缓冲中途开始，平移到第一拍关节角，独立运行控制器，不回填板上指令
    if not dll.roll_host_start(mode):
        raise ValueError("主机控制器初始化失败")
    output, preview = (ct.c_float * 7)(), (ct.c_float * 3)()
    commands = []
    forecasts = 0
    for i, r in enumerate(rows):
        us = delta(r["rx_us"], rows[0]["rx_us"]) + 20000
        q = (r["q_urad"] - rows[0]["q_urad"]) * 1e-6
        if not dll.roll_host_step(us, q, -r["error_urad"] * 1e-6, r["rate_urads"] * 1e-6, 0, 0, output):
            raise ValueError(f"第 {i + 1} 拍未提交")
        if mode == 2 and i and output[1] != 1:
            raise ValueError(f"第 {i + 1} 拍求解未成功")
        dll.roll_host_preview(preview)
        forecasts += preview[0] != 0
        commands.append(output[0] * 1e6)
    # 让陷波和阻尼建立历史，比较余下样本内的相邻增量，排除未知的初始静态偏差
    recorded = np.array([r["cmd_urad"] for r in rows])
    error = np.diff(np.subtract(commands, recorded)[100:])
    return len(error), np.sqrt(np.mean(error ** 2)), np.max(np.abs(error)), forecasts


def read_window(path):
    rows = [r for r in read_trace(path)[0] if r["axis"] == 1]
    if len(rows) < 102 or any(not r["accepted"] or r["previous_cancelled"] or r["limited"] for r in rows):
        raise ValueError("需要至少 102 拍完整、无取消且未限步的 ROLL 记录")
    for a, b in zip(rows, rows[1:]):
        if (delta(b["rx_seq"], a["rx_seq"]) != 1 or not 9000 <= delta(b["rx_us"], a["rx_us"]) <= 15000
                or b["base_urad"] != a["cmd_urad"]):
            raise ValueError("反馈或位置指令不连续")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--model", type=Path, required=True)
    args = parser.parse_args()
    rows = read_window(args.trace)
    model, label, offset = select_model(args.model, None)
    if label != "identified" or not offset:
        parser.error("需要六拍台架实测模型和偏差估计参数")
    directory = ROOT / "build/roll_replay_host"
    RollQP(model, 15, damping=60, offset=offset, preview_steps=6).generate(directory, label, direct=True)
    dll = host(directory, damped=True, follow=True)
    for mode, name in ((0, "R26"), (2, "MPC")):
        count, rms, peak, forecasts = replay(dll, rows, mode)
        print(f"{name}  增量 {count}  均方根差 {rms:.3f} µrad  最大差 {peak:.3f} µrad  回放预报 {forecasts} 拍")


if __name__ == "__main__":
    main()
