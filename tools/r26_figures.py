"""从 r26_session.py 结果生成三张实测曲线，不访问硬件"""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator
import numpy as np

INK, MUTED, CYAN, RUST, BLUE = "#103E36", "#49625C", "#007D6C", "#BA471C", "#3469A0"
plt.rcParams.update({"font.sans-serif": ["Microsoft YaHei", "Noto Sans CJK SC", "SimHei", "DejaVu Sans"],
                     "axes.unicode_minus": False, "axes.edgecolor": "#CED8D4", "axes.spines.right": False,
                     "axes.spines.top": False, "axes.spines.left": False, "text.color": INK,
                     "xtick.color": MUTED, "ytick.color": MUTED, "font.size": 12, "axes.labelcolor": INK})


def table(path):
    with path.open(encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def col(data, field):
    return np.array([float(r[field]) for r in data])


def layout(title, note, ratios, limits, step):
    fig, axes = plt.subplots(len(ratios), 1, figsize=(14, 7.875), sharex=True,
                             gridspec_kw={"height_ratios": ratios})
    fig.subplots_adjust(left=.105, right=.955, top=.77, bottom=.156, hspace=.24)
    fig.text(.047, .904, title, fontsize=23, fontweight="bold")
    fig.text(.05, .843, note, color=MUTED, fontsize=13)
    for ax in axes:
        ax.grid(axis="y", color="#E2EAE6")
        ax.set_axisbelow(True)
        ax.axhline(0, color="#ABBCB6", lw=.85)
        ax.set_xlim(*limits)
        ax.xaxis.set_major_locator(MultipleLocator(step))
        ax.tick_params(axis="both", length=0, pad=5)
    axes[-1].set_xlabel("相对首条 YAW 提交的时间（s）", fontsize=12)
    return fig, axes


def save(fig, path, note):
    fig.text(.05, .024, note, fontsize=11, color=MUTED)
    fig.savefig(path, dpi=155, facecolor="white")
    plt.close(fig)


def overview(root):
    rows = table(root/"telemetry.csv")
    t = col(rows, "time_s")
    fig, axes = layout("R26 三轴增稳实测", "790 组三轴遥测，曲线以 1–5 s 的均值为零点，浅色区域标出组合运动和后段偏航事件",
                       [1, 1, 1], (0, 80), 5)
    for ax, name in zip(axes, ("PITCH", "ROLL", "YAW"), strict=True):
        q = col(rows, name+"_joint_deg")
        ax.axvspan(35, 56, color="#EDF4F1", zorder=-1)
        ax.axvspan(68.8, 71.7, color="#FCEFE4", zorder=-1)
        ax.plot(t, q-q[(t >= 1) & (t < 5)].mean(), color=BLUE, lw=1.3, label="关节编码器")
        ax.plot(t, col(rows, name+"_rel_deg"), color=RUST, lw=1.6, label="载荷姿态")
        ax.set_ylabel(name+"\n（°）", rotation=0, labelpad=30, va="center", fontweight="bold")
        ax.set_yticks([-30, 0, 30] if name == "YAW" else [-20, 0, 20])
        ax.set_ylim((-47, 43) if name == "YAW" else (-35, 35))
    axes[0].legend(ncol=2, loc="lower right", bbox_to_anchor=(1, 1.01), borderaxespad=0, frameon=False)
    save(fig, root/"overview.png", "编码器测量关节相对转角，不能直接当作底座角度    本轮包含人工干预，未使用独立测角设备")


def roll(root, metrics):
    both = table(root/"tilt.csv")
    data = [r for r in both if r["axis"] == "ROLL"]
    tm = lambda rows, key: (col(rows, key)-metrics["t0_us"])/1e6
    info = metrics["roll_motion"]
    fig, (ax, bx) = layout("横滚持续振荡，人工干预后幅度减小",
                           f"末段 512 拍，载荷横滚偏差峰峰值 {info['pp_deg']:.2f}°，阴影区拟合主频 {info['fitted_hz']:.2f} Hz",
                           [1, 1], (74.25, 79.39), .5)
    for axis in (ax, bx):
        axis.axvspan(info["fit_start_s"], info["fit_end_s"], color="#E9F2EF", zorder=-1)
    ax.plot(tm(data, "imu_us"), -col(data, "error_deg"), color=RUST, lw=2)
    ax.set_ylabel("载荷相对目标（°）")
    ax.set_ylim(-2.55, 2.55)
    bx.plot(tm(data, "rx_us"), col(data, "q_deg"), color=BLUE, lw=2.2, label="关节编码器")
    bx.plot(tm(data, "ref_us"), col(data, "cmd_deg"), color=CYAN, ls="--", lw=1.7, label="位置指令")
    bx.set_ylabel("关节角（°）")
    bx.set_ylim(1, 7.1)
    bx.legend(loc="upper right", frameon=False)
    save(fig, root/"roll.png", "底座停止和人工介入均无独立时标，末段不能用于计算自然恢复时间    该段 ROLL 无拒绝、限步或上一帧取消标记")


def yaw(root):
    data = table(root/"yaw.csv")
    t = col(data, "time_s")
    fig, (ax, bx) = layout("偏航事件的三组读数接近，实际朝向待核实",
                           "上图以事件起点为零点，下图保留电机坐标系下的绝对读数，竖线标出遥测中的航向最高点",
                           [1.12, 1], (69.8, 71.72), .2)
    for a in (ax, bx):
        a.axvline(t[col(data, "imu_deg").argmax()], ls=":", lw=1.1, color=MUTED)
    for key, label, color, marker in (("imu_deg", "融合航向", RUST, "o"),
                                      ("joint_deg", "编码器", BLUE, "s"),
                                      ("gyro_integral_deg", "陀螺积分", CYAN, "x")):
        ax.plot(t, col(data, key), linewidth=1.6, color=color, marker=marker, mfc="none", ms=6, label=label)
    ax.set_ylabel("角度变化（°）")
    ax.legend(loc="upper right", frameon=False)
    bx.plot(t, col(data, "joint_absolute_deg"), color=BLUE, lw=2, marker="s", ms=4, label="关节编码器")
    bx.plot(t, col(data, "cmd_absolute_deg"), color=CYAN, lw=1.8, ls="--", marker=".", label="位置指令")
    bx.set_ylabel("关节角（°）")
    bx.legend(loc="upper right", frameon=False)
    save(fig, root/"yaw.png", "融合航向和积分共用 BMI088，关节编码器也没有提供世界航向基准    现场反馈只动底座，目测平台保持朝向")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    folder = parser.parse_args().folder
    overview(folder)
    roll(folder, json.loads((folder/"metrics.json").read_text(encoding="utf-8")))
    yaw(folder)
