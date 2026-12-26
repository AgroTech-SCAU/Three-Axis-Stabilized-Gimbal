"""从双轴闭环对照结果绘制组合段的载荷误差，曲线与数字均为仿真值"""

import argparse
import json
from pathlib import Path

import numpy as np

from analyze_tracking import WINDOWS
from r26_figures import CYAN, INK, MUTED, RUST, plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    report = json.loads((args.folder/"comparison.json").read_text(encoding="utf-8"))
    rows = {(r["axis"], r["version"]): r for r in report["reconstruction"] if r["phase"] == "MIX"}
    raw = np.genfromtxt(args.folder/"signals.csv", names=True, delimiter=",")
    (lo, hi), = WINDOWS["MIX"]
    fig, panels = plt.subplots(2, 1, figsize=(14, 8), sharex=True)
    fig.subplots_adjust(left=.082, right=.955, top=.775, bottom=.154, hspace=.54)
    fig.text(.047, .915, "组合动作中的载荷偏差", size=23, weight="bold")
    fig.text(.049, .858, "离线闭环仿真    /    从第一轮记录重建等效底座运动    /    浅色区域为目标两侧 1°", color=MUTED)
    for ax, key, title in zip(panels, ("ROLL", "PITCH"), ("横滚", "俯仰"), strict=True):
        stock, lead = rows[key, "stock"], rows[key, "lead"]
        ax.set_title(title+"   "+key, loc="left", pad=10, fontsize=15, weight="bold", color=INK)
        ax.set_title(f'等效滞后  {stock["lag_ms"]} → {lead["lag_ms"]} ms       '
                     f'RMS  {stock["rms_deg"]:.2f}° → {lead["rms_deg"]:.2f}°', loc="right", pad=11,
                     color=MUTED, fontsize=12)
        ax.axhspan(-1., 1., facecolor="#EAF4F0")
        ax.axhline(0, color="#ADBFBB", lw=.85)
        ax.set(xlim=(lo, hi), ylim=(-5.15, 5.15), ylabel="载荷偏差 (°)", yticks=[-4, -2, 0, 2, 4])
        ax.set_axisbelow(True)
        ax.tick_params(length=0, pad=7)
        ax.grid(axis="y", color="#DDE8E4")
        for name, tag, color in (("RollTracking", "stock", RUST), ("TiltLead", "lead", CYAN)):
            ax.plot(raw["t_s"], raw[key+"_"+tag+"_load"], lw=1.65, c=color, label=name)
    panels[-1].set_xlabel("相对接管时间 (s)", labelpad=6)
    fig.legend(*panels[0].get_legend_handles_labels(), loc="upper right", frameon=False,
               bbox_to_anchor=(.955, .934), ncol=2, handlelength=2.5)
    fig.text(.048, .038, "原始输入来自约 10 Hz 的姿态快照和约 100 Hz 的两轴编码器反馈    /    仿真步长 1 ms    /    曲线每 10 ms 取一点",
             color=MUTED, fontsize=11)
    fig.savefig(args.output, dpi=125)
    plt.close(fig)


if __name__ == "__main__":
    main()
