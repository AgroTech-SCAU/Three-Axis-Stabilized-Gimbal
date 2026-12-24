"""汇总相同片段、完整运行的三轴对照，分开列出退出和回退"""

import argparse
import csv
from pathlib import Path

import numpy as np

from reproduce_gimbals import write_rows
from roll_figures import BLUE, GREEN, RED, plt


def read(path):
    with path.open(encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def summarize(data, group, key):
    modes = list(dict.fromkeys(row["mode"] for row in data))
    paired = {}
    for row in data:
        case = tuple(row[k] for k in key)
        entry = paired.setdefault(case, {})
        if row["mode"] in entry:
            raise ValueError(f"重复试次 {case}")
        entry[row["mode"]] = row
    if any(block.keys() != set(modes) for block in paired.values()):
        raise ValueError("同一输入下的对照组不完整")
    valid = [block for block in paired.values() if all(r["status"] == "0" and r["fallback"] == "0"
                                                       for r in block.values())]
    def values(mode, name):
        return np.array([float(b[mode][name]) for b in valid])
    for mode in modes:
        own = [b[mode] for b in paired.values()]
        result = dict(group=group, mode=mode, total=len(own), paired=len(valid),
                      exits=sum(r["status"] != "0" for r in own),
                      fallback=sum(int(r["fallback"] or 0) for r in own),
                      active_cases=int(np.sum(values(mode, "confirmed") > 0)))
        for metric in ("roll_rms", "roll_peak", "roll_reverse", "roll_residual", "yaw_rms", "pitch_rms"):
            a = values(mode, metric)
            for label, q in (("median", 50), ("p95", 95), ("max", 100)):
                result[metric+"_"+label] = float(np.percentile(a, q))
        for other in ("R26", "V3"):
            change = values(mode, "roll_rms") - values(other, "roll_rms")
            reverse = values(mode, "roll_reverse") - values(other, "roll_reverse")
            result["lower_rms_vs_"+other] = int((change < -1e-6).sum())
            result["higher_rms_vs_"+other] = int((change > 1e-6).sum())
            result["larger_reverse_vs_"+other] = int((reverse > 1e-6).sum())
            result["max_reverse_delta_vs_"+other] = float(reverse.max())
        yield result


def figure(folder, summary):
    fig = plt.figure(figsize=(13.6, 7.5))
    fig.text(.055, .916, "ROLL 跟随对照    |    快速起步与日常扰动", fontsize=22, weight="bold")
    fig.text(.056, .856, "本机三轴闭环仿真    /    刚性标称模型    /    YAW 与 PITCH 沿用 R26    /    越接近零，姿态偏差越小",
             fontsize=12, color="#46616D")
    top = fig.add_axes([.097, .516, .855, .238])
    styles = [("R26", BLUE, "R26"), ("V3", RED, "第三版"), ("rising", GREEN, "有条件重试")]
    for mode, color, name in styles:
        data = np.genfromtxt(folder / f"fast400_nominal_{mode}.csv", delimiter=",", names=True)
        top.plot(data["ms"]*.001, data["roll"], lw=1.7, color=color, label=name)
    top.set(xlim=(0, 4), ylabel="载荷偏差 (°)", xlabel="距运动开始 (s)")
    top.set_title("0.90 Hz 三轴往返，0.4 s 起步    /    前 4 s 的横滚偏差", loc="left", fontsize=13)
    top.legend(loc="upper right", ncol=3, frameon=False, fontsize=10)
    top.set_ylim(-44, 34)
    top.grid(axis="y", alpha=.2)
    fixed = read(folder / "fixed.csv")
    motion = {r["mode"]: float(r["roll_rms"]) for r in fixed if r["plant"] == "nominal" and r["motion"] == "fast400"}
    group = {r["mode"]: r for r in summary if r["group"] == "nominal"}
    n = group["R26"]["paired"]
    for j, (title, values) in enumerate([
        ("快速往返    /    全 10 s 误差均方根", motion),
        (f"实录扰动    /    {n} 段误差均方根的 P95", {k: r["roll_rms_p95"] for k, r in group.items()})
    ]):
        ax = fig.add_axes([.12 + j*.478, .126, .344, .197])
        for i, (key, color, name) in enumerate(styles):
            v = values[key]
            ax.barh(2-i, v, height=.48, color=color)
            ax.text(v + .025*max(values.values()), 2-i, (f"{v:.2f}°" if j == 0 else f"{v:.3f}°"), va="center", fontsize=11)
        ax.set(yticks=[2,1,0], yticklabels=[s[2] for s in styles], xticks=[], xlim=(0, max(values.values())*1.23))
        ax.set_title(title, loc="left", fontsize=12.5, pad=10)
        ax.spines["bottom"].set_visible(False)
        ax.tick_params(axis="y", length=0, labelsize=11)
    fig.text(.055, .036, "实录来自上游 MATLAB Mobile 数据，按 6 s 分段后输入本机模型    /    图中曲线与指标均为仿真输出",
             size=11, color="#465E6A")
    fig.savefig(folder / "comparison.png", dpi=150)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    folder = p.parse_args().folder
    summary = []
    for file, group_key, case_keys in (("segments.csv", "plant", ["dataset", "start_s"]),
                                       ("random.csv", "motion", ["sample", "seed"])):
        if file == "random.csv" and not (folder/file).exists():
            continue
        rows = read(folder/file)
        for group in dict.fromkeys(r[group_key] for r in rows):
            subset = [r for r in rows if r[group_key] == group]
            summary.extend(summarize(subset, group, case_keys))
    write_rows(folder/"summary.csv", summary)
    figure(folder, summary)


if __name__ == "__main__":
    main()
