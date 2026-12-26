"""绘制 check_roll_tracking.py 生成的标称阶跃和正弦底座对照图"""

import argparse
import json
from pathlib import Path

import numpy as np
from r26_figures import BLUE, CYAN, INK, MUTED, RUST, plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("figure", type=Path)
    args = parser.parse_args()
    scores = json.loads((args.folder/"metrics.json").read_text(encoding="utf-8"))
    profile = scores.get("profile", "RollTracking")
    fig, axes = plt.subplots(2, 2, figsize=(14, 8.6))
    fig.subplots_adjust(left=.082, right=.963, top=.773, bottom=.15, wspace=.23, hspace=.64)
    fig.text(.048, .924, "ROLL 跟随与停后回摆", fontsize=24, weight="bold")
    fig.text(.05, .865, "产品 C 闭环仿真   /   固定底座记录拟合的局部模型   /   三组共用相同的 PITCH 和 YAW 参数",
             fontsize=13, color=MUTED)
    start, tail, lag, rms = axes.flat
    for ax, title, unit in zip(axes.flat, ("5° 目标阶跃", "同一次阶跃的后半程", "反向关节补偿的相位延迟", "载荷偏离目标的均方根"),
                               ("载荷角 (°)", "载荷角 (°)", "延迟 (ms)", "偏差 (°)"), strict=True):
        ax.set_title(title, loc="left", fontsize=15, pad=11, weight="bold", color=INK)
        ax.set_ylabel(unit)
        ax.tick_params(length=0, pad=6)
        ax.grid(axis="y", color="#DFE8E5")
        ax.set_axisbelow(True)
    for ax in (start, tail):
        ax.axhspan(4.5, 5.5, color="#E9F4ED", zorder=-1)
        ax.axhline(5., lw=1, color=MUTED, ls=":")
        ax.set_xlabel("时间 (s)")
    start.set(xlim=(0., .5), ylim=(0., 6.1))
    tail.set(xlim=(.5, 6.), ylim=(1.8, 8.2))
    for ax in (lag, rms):
        ax.set_xlabel("底座正弦频率 (Hz)")
        ax.set_xticks([.5, 1., 1.5, 2.])
        ax.set_ylim(bottom=0.)
    for tag, label, color, style in (("r26", "R26", RUST, "--"), ("ac491eb", "ac491eb", BLUE, "-."),
                                      ("tracking", profile, CYAN, "-")):
        folder = args.folder/tag
        t, load = np.loadtxt(folder/"step.csv", delimiter=",", skiprows=1, usecols=(0, 1)).T
        hz, delay, error = np.loadtxt(folder/"sine.csv", delimiter=",", skiprows=1, usecols=(0, 1, 3)).T
        for ax in (start, tail):
            ax.plot(t, load, style, label=label, color=color, lw=2.1)
        for ax, values in ((lag, delay), (rms, error)):
            ax.plot(hz, values, style, marker="o", color=color, lw=2.)
            ax.set_ylim(0., max(ax.get_ylim()[1], 1.12*max(values)))
    fig.legend(*start.get_legend_handles_labels(), loc="upper right", ncol=3, bbox_to_anchor=(.974, .967),
               frameon=False, handlelength=2.6, columnspacing=1.8)
    note = "   /   ".join(f"{label}   {scores[key]['t90_ms']:.1f} ms"
                          for key, label in (("r26", "R26"), ("ac491eb", "ac491eb"), ("tracking", profile)))
    fig.text(.05, .043, "首次到达目标的 90%     " + note + "       绿色区间为目标 ±0.5°", color=MUTED)
    fig.savefig(args.figure, dpi=155, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    main()
