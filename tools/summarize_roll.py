"""核对四组同输入结果，报告 ROLL 时移、指令限步和停后反向峰值"""

import argparse
from pathlib import Path

import numpy as np

from reproduce_gimbals import write_rows
from roll_figures import BLUE, GREEN, RED, plt, read
from roll_mpc import PERIOD, QUANTUM, STEP

COLORS = {"R26": "#5B707D", "MPC": BLUE, "LQR": GREEN, "LQG": "#8361A8"}


def speed(folder, mode):
    """沿本次 YAW 轨迹求载荷水平所需的 ROLL 关节角，只用来计分"""
    table = np.genfromtxt(folder/f"nominal_fast400_{mode}.csv", names=True, delimiter=",")
    table = table[(table["ms_from_stop"] >= -10000) & (table["ms_from_stop"] <= 0)]
    t = (table["ms_from_stop"] + 10000) * .001
    if len(t) != 1001 or not np.allclose(np.diff(t), PERIOD):
        raise ValueError("缺少快速段的 10 ms 采样")
    y, r, p = np.deg2rad([table["qy"], table["br"], table["bp"]])
    desired = -np.arctan2(np.sin(p)*np.sin(y)+np.cos(p)*np.sin(r)*np.cos(y), np.cos(p)*np.cos(r))
    return t[1:], np.diff(np.unwrap(desired)) / PERIOD


def check(blocks):
    for block in blocks:
        if [x["mode"] for x in block] != list(COLORS):
            raise ValueError("四组试次不完整或顺序改变")
        for key in ("group", "motion", "sample", "side", "servo", "delay", "gyro_ms", "seed", "dataset", "start_s"):
            if len({x.get(key) for x in block}) != 1:
                raise ValueError(f"试次未配对 {key}")


def report(folder):
    rows = read(folder/"runs.csv")
    blocks = [rows[i:i+4] for i in range(0, len(rows), 4)]
    check(blocks)
    cases = [b for b in blocks if b[0]["group"] == "random_rigid" and all(
        x["status"] == "0" and x["fallback"] == "0" for x in b)]
    if not cases:
        raise ValueError("需要完整的刚性随机组合对照")
    result = []
    failures = []
    for i, name in enumerate(COLORS):
        lag, rms, reverse = (np.array([float(b[i][k])-float(b[0][k]) for b in cases])
                             for k in ("lag_ms", "roll_rms", "roll_reverse"))
        _, v = speed(folder, name)
        passes = (lag < 0) & (rms < 0) & (reverse <= 1e-6)
        for j in np.flatnonzero(~passes) if i else ():
            ref, row = cases[j][0], cases[j][i]
            failures.append(dict(mode=name, seed=row["seed"], sample=row["sample"], hz=row["hz"],
                                 delay=row["delay"], gyro_ms=row["gyro_ms"], abrupt=row["abrupt"],
                                 lag_delta_ms=lag[j], rms_delta_deg=rms[j], reverse_delta_deg=reverse[j],
                                 ref_reverse_deg=ref["roll_reverse"], reverse_deg=row["roll_reverse"],
                                 ref_post_deg=ref["roll_post"], post_deg=row["roll_post"]))
        worst = cases[np.argmax(reverse)][i]
        result.append(dict(mode=name, seed=worst["seed"], paired=len(cases),
                           faster=int(sum(lag < 0)), lower_rms=int(sum(rms < 0)),
                           reverse_higher=int(sum(reverse > 1e-6)),
                           reverse_over_code=int(sum(reverse > np.rad2deg(QUANTUM))),
                           worst_sample=worst["sample"] if i else "", max_extra_deg=max(reverse),
                           faster_lower_no_extra=int(sum(passes)), fast400_max_rad_s=max(abs(v)),
                           fast400_above_limit=int(sum(abs(v) > STEP/PERIOD))))
    write_rows(folder/"comparison.csv", result)
    write_rows(folder/"counterexamples.csv", failures)
    return result


def figure(folder, comparison):
    summary = {r["mode"]: r for r in read(folder/"summary.csv") if r["group"] == "random_rigid"}
    n = comparison[0]["paired"]
    fig = plt.figure(figsize=(14, 8.6))
    fig.text(.061, .921, "三轴组合扰动下的 ROLL 跟随与回摆", fontsize=23, weight="bold")
    fig.text(.062, .865, f"刚性模型仿真    /    {n} 组配对随机轨迹    /    YAW 和 PITCH 沿用 R26    /    LQG 只在主机运行",
             fontsize=12, color="#46616D")
    for j, (key, title, fmt) in enumerate([
            ("lag_ms_median", "跟随时移中位数  (ms)", ".0f"),
            ("roll_rms_median", "运动期间的横滚均方根误差  (°)", ".2f"),
            ("reverse_higher", "停后反向峰值高于 R26  (组)", "d")]):
        ax = fig.add_axes([.117+.321*j, .563, .198, .195])
        values = [comparison[i][key] if j == 2 else float(summary[m][key]) for i, m in enumerate(COLORS)]
        for i, (name, color) in enumerate(COLORS.items()):
            if j == 2 and i == 0:
                ax.text(0, 3, "参照", va="center", color=color, fontsize=11)
            else:
                ax.barh(3-i, values[i], .55, color=color)
                ax.text(values[i]+.034*max(values), 3-i, format(values[i], fmt), va="center", fontsize=11)
        ax.set(xlim=(0, 1.24*max(max(values), 1)), ylim=(-.55, 3.55), xticks=[], yticks=range(4),
               yticklabels=list(COLORS)[::-1])
        ax.spines["bottom"].set_visible(False)
        ax.tick_params(length=0, pad=10)
        ax.set_title(title, loc="left", fontsize=12.3, pad=13)
    ax = fig.add_axes([.105, .167, .84, .25])
    t, v = speed(folder, "MPC")
    ax.plot(t, v, color=BLUE, lw=1.75)
    for sign in (1, -1):
        ax.axhline(sign*STEP/PERIOD, color=RED, lw=1.3, ls="--")
    ax.fill_between(t, np.clip(v, -STEP/PERIOD, STEP/PERIOD), v, color=RED, alpha=.2)
    ax.set(xlim=(0, 10), ylabel="rad/s", xlabel="时间 (s)", xticks=range(11))
    ax.grid(axis="y", alpha=.2)
    ax.set_title("固定快速工况    /    按 MPC 组的偏航轨迹反算维持水平所需的关节角速度", loc="left", fontsize=13, pad=12)
    fig.text(.064, .039, f"红色虚线为位置指令的变化率上限 ±{STEP/PERIOD:.2f} rad/s    ·    需要超过该值的区间占 {comparison[1]['fast400_above_limit']/10:.1f}%    ·    阴影表示几何需求与限步之差",
             fontsize=11, color="#46616D")
    fig.savefig(folder/"comparison.png", dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    figure(args.folder, report(args.folder))
