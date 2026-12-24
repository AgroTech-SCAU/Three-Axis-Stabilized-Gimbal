"""从 check_roll_blend.py 的离线结果绘制对照图"""
import argparse
from pathlib import Path

import numpy as np

from r26_figures import plt, INK, MUTED, CYAN, RUST
from roll_oscillation import samples, STEP


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("figure", type=Path)
    args = parser.parse_args()
    raw = samples(STEP)
    fig = plt.figure(figsize=(14, 9), facecolor="white")
    grid = fig.add_gridspec(2, 2, width_ratios=(1, 2.36), left=.08, right=.965, top=.793, bottom=.14,
                            wspace=.19, hspace=.72)
    first, tail, commands = fig.add_subplot(grid[0, 0]), fig.add_subplot(grid[0, 1]), fig.add_subplot(grid[1, :])
    fig.text(.05, .927, "横滚振荡  /  R26 与修正版离线对照", fontsize=23, weight="bold")
    fig.text(.05, .868, "固定底座只给一次 +5° 阶跃，前 1.25 s 用于辨识，后段用于核对振荡", color=MUTED, fontsize=13)
    for ax in (first, tail, commands):
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#E2EAE6")
        ax.tick_params(length=0, pad=6)
    for ax in (first, tail):
        ax.axhline(5., color="#9AAFA7", lw=1.2, ls="--")
        ax.plot(raw["t"], raw["y"]-raw["y"][0]-raw["e"][0], color=INK, lw=1.5, ls=":", label="R26 实测")
        for tag, label, color in (("r26", "R26 仿真", RUST), ("blend", "RollBlend 仿真", CYAN)):
            x = np.genfromtxt(args.folder/(tag+".csv"), delimiter=",", names=True)
            ax.plot(x["t_s"], x["load_deg"], color=color, lw=2, label=label)
        ax.set_xlabel("阶跃后时间（s）")
    first.set_title("到位过程", loc="left", pad=12, weight="bold")
    first.set(xlim=(0, .25), ylim=(-.45, 6.55), ylabel="相对目标初值的横滚角（°）")
    tail.set_title("到位后的往返", loc="left", pad=12, weight="bold")
    tail.set(xlim=(.25, 2.45), ylim=(3.68, 6.23), yticks=[4, 4.5, 5, 5.5, 6])
    tail.axvspan(1.25, 2.45, color="#EFF6F4", zorder=-2)
    tail.text(1.28, 6.02, "留出段", color=MUTED, fontsize=11, va="center")
    tail.legend(loc="lower right", ncol=3, bbox_to_anchor=(1.01, 1.005), frameon=False, fontsize=11)
    rec = np.genfromtxt(args.folder/"final-replay.csv", delimiter=",", names=True)
    commands.set_title("三轴联测的 3.41 Hz 振荡段  /  固定传感器输入回放", loc="left", pad=12, weight="bold")
    commands.plot(74+rec["time_s"], rec["logged_deg"], color=RUST, lw=2, label="R26 实测指令")
    commands.plot(74+rec["time_s"], rec["blend_deg"], color=CYAN, lw=2, label="RollBlend 回放指令")
    commands.legend(loc="lower right", ncol=2, bbox_to_anchor=(1.005, 1.005), frameon=False, fontsize=11)
    commands.set(xlim=(74.35, 76.45), ylabel="位置指令（°）", xlabel="三轴联测时间（s）")
    fig.text(.05, .033, "下图只比较两版算出的位置指令，未模拟平台随新指令运动，人工止振后的变化不参与计算",
             fontsize=12, color=MUTED)
    args.figure.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.figure, dpi=135)
    plt.close(fig)


if __name__ == "__main__":
    main()
