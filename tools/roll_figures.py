"""只读 roll_compare 或 roll_trials 输出，分别绘制仿真和台架测量图"""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

plt.rcParams.update({"font.sans-serif": ["Microsoft YaHei", "Noto Sans CJK SC", "SimHei", "DejaVu Sans"],
                     "axes.unicode_minus": False, "font.size": 12, "text.color": "#172F3F",
                     "axes.labelcolor": "#334957", "xtick.color": "#405663", "ytick.color": "#405663",
                     "axes.spines.top": False, "axes.spines.right": False, "axes.edgecolor": "#BFCCCE"})
BLUE, RED, GREEN = "#1A61AD", "#C3441D", "#097E6B"


def read(path):
    with path.open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def layout(title, subtitle, count=2):
    fig, axes = plt.subplots(1, count, figsize=(13.5, 6.7), squeeze=False)
    fig.subplots_adjust(left=.083, right=.97, bottom=.175, top=.72, wspace=.24)
    fig.text(.055, .88, title, fontsize=23, weight="bold")
    fig.text(.056, .805, subtitle, fontsize=13, color="#46616D")
    for ax in axes[0]:
        ax.grid(True, axis="y", alpha=.19)
        ax.set_axisbelow(True)
    return fig, axes[0]


def save(fig, name, note):
    fig.text(.054, .035, note, fontsize=11, color="#44616B")
    fig.savefig(name, dpi=160, facecolor="white")
    plt.close(fig)


def tracking(root, timeline, cfg, baseline):
    """左侧给出确定的一例，右侧使用全部扰动，避免用单一轨迹代替分布"""
    if cfg.get("cycles"):
        shape, angle, ms, ramp = "四次往返", 15, 1600, 0
    elif cfg.get("smooth"):
        shape, angle, ms, ramp = "五次曲线", 16, 240, 0
    elif cfg.get("holdout"):
        shape, angle, ms, ramp = "梯形速度", 12, 250, 20
    else:
        shape, angle, ms, ramp = "梯形速度", 15, 190, 20
    plant = "holdout" if cfg.get("holdout") else cfg["nominal"]
    if cfg.get("moving_resonance"):
        plant = "3.3Hz_0.963"
    stats = read(root/"metrics.csv")
    series = []
    if not cfg.get("moving_resonance"):
        series.append(("R26", BLUE, "A", timeline, stats))
    if baseline:
        ref = json.loads((baseline/"summary.json").read_text(encoding="utf-8"))
        if (not ref.get("damped") or ref.get("preview_steps") or ref.get("isolate") or
                any(cfg.get(k, False) != ref.get(k, False) for k in
                    ("plants", "model", "weight", "damping", "end_weight", "offset", "solver", "period_s",
                     "cycles", "smooth", "moving_resonance", "gyro_delay_ms"))):
            raise ValueError("需要同一模型、权重和运动工况下的原阻尼版结果")
        series.append(("原 MPC", RED, "B", read(baseline/"timeline.csv"), read(baseline/"metrics.csv")))
    steps = cfg.get("preview_steps")
    label = f"预报 {steps} 拍" if steps else "MPC"
    series.append((label, GREEN, "B", timeline, stats))
    n = cfg["disturbance_B"]["n"]
    model = {"identified": "新机构辨识", "holdout": "独立留出"}.get(plant, plant)
    delay = f"，角速率延迟 {cfg['gyro_delay_ms']} ms" if cfg.get("gyro_delay_ms") else ""
    fig, (ax, dist) = layout(f"ROLL  运动底座跟随   /   {shape}",
                             f"闭环仿真     ·     左图用{model}模型，附加指令延迟 10 ms{delay}     ·     右图统计全部 {n} 组扰动")
    ax.set_title(f"底座行程 {angle}°   /   {ms} ms", loc="left", pad=10)
    dist.set_title("运动段误差分布", loc="left", pad=10)
    ax.axvspan(0, ms, color=BLUE, alpha=.045)
    ax.axvline(ms, color="#70838A", ls=":", lw=1.2)
    ax.axhline(0, color="#70838A", lw=.9)
    for name, color, mode, rows, scores in series:
        sample = [r for r in rows if r["plant"] == plant and r["mode"] == mode and r["delay_ms"] == "10"
                  and (int(r["angle_deg"]), int(r["move_ms"]), int(r["ramp_ms"])) == (angle, ms, ramp)]
        values = sorted(float(r["motion_rmse_deg"]) for r in scores if r["mode"] == mode and r["test"] == "disturbance")
        if not sample or len(values) != n:
            raise ValueError("扰动样本缺失或对照组数不符")
        ax.plot([0., *(ms+1000*float(r["time_s"]) for r in sample)], [0., *(float(r["roll_deg"]) for r in sample)],
                color=color, lw=2.1, label=name)
        dist.plot(np.linspace(0, 100, n), values, color=color, lw=2.3,
                  label=f"{name}   中位数 {np.median(values):.2f}°")
    ax.set(xlabel="时间 (ms)", ylabel="载荷横滚角 (°)", xlim=(0, ms+450))
    dist.set(xlabel="分位数 (%)", ylabel="运动段 RMSE (°)", xlim=(0, 100), ylim=(0, None))
    ax.legend(loc="lower right" if cfg.get("cycles") else "upper right", frameon=False, fontsize=10)
    dist.legend(loc="upper left", frameon=False, fontsize=10)
    save(fig, root/"tracking.png", "浅蓝区域为底座运动时段，虚线为停止时刻     ·     每组控制器独立闭环，分位数按各自的误差从小到大排列")


def simulation(root, timeline, baseline=None):
    cfg = json.loads((root/"summary.json").read_text(encoding="utf-8"))
    if cfg.get("small"):
        fig, (ax,) = layout("ROLL  1° 定位   /   迟滞与延迟仿真",
                            "MPC 正向算例     ·     1 个刚性模型和 9 个附加二阶环节，叠加位置迟滞、指令和陀螺延迟", 1)
        cases = {}
        for row in timeline:
            if row["mode"] != "B" or int(row["angle_deg"]) != 1:
                continue
            key = tuple(row[k] for k in ("plant", "delay_ms", "play_deg", "gyro_delay_ms"))
            cases.setdefault(key, []).append(float(row["roll_deg"]))
        curves = np.array(list(cases.values()))
        t = np.arange(curves.shape[1])*cfg["period_s"]
        ax.axhspan(.8, 1.2, color=GREEN, alpha=.09, label="±0.2° 误差带")
        ax.fill_between(t, curves.min(axis=0), curves.max(axis=0), alpha=.22, color=BLUE, label="最小值至最大值")
        ax.plot(t, np.median(curves, axis=0), color=BLUE, lw=2.4, label="中位数")
        ax.axhline(1, color=GREEN, lw=1, ls="--")
        ax.set(xlim=(0, t[-1]), xlabel="时间 (s)", ylabel="模拟载荷横滚角 (°)")
        ax.legend(loc="lower right", frameon=False)
        save(fig, root/"small.png", f"图中共 {len(curves)} 个正向算例     ·     假设的迟滞和附加环节只用于灵敏度分析")
        return
    if cfg.get("sensitivity"):
        fig, (ax,) = layout("ROLL  5° 定位   /   附加二阶响应的仿真",
                            "仅 MPC     ·     2.9、3.3、3.8 Hz 各取三组极点半径，分别附加 0 或 10 ms 指令延迟", 1)
        cases = {}
        for row in timeline:
            if row["angle_deg"] == "5":
                cases.setdefault((row["plant"], row["delay_ms"]), []).append(row)
        for (name, delay), g in cases.items():
            selected = (name, delay) == ("3.3Hz_0.963", "0")
            ax.plot([float(r["time_s"])*1000 for r in g], [float(r["roll_deg"]) for r in g],
                    color=RED if selected else BLUE, lw=2.3 if selected else 1, alpha=1 if selected else .24,
                    zorder=3 if selected else 1, label="3.3 Hz，半径 0.963，无附加延迟" if selected else None)
        ax.axhline(5, ls="--", color="#52787B", lw=1)
        ax.set(xlim=(0, 1000), xlabel="时间 (ms)", ylabel="载荷横滚角 (°)")
        ax.legend(frameon=False, loc="lower right")
        save(fig, root/"sensitivity.png", "图中为 18 个正向算例，另有 18 个反向算例     ·     附加环节用于压力测试，尚未通过独立实测辨识")
        return
    if baseline or any(cfg.get(key) for key in ("preview_steps", "smooth", "cycles", "moving_resonance", "gyro_delay_ms")):
        tracking(root, timeline, cfg, baseline)
        return
    case = "独立留出模型" if cfg["holdout"] else cfg["nominal"]
    for test in ("step", "disturbance"):
        step = test == "step"
        title = "ROLL  5° 定位响应" if step else "ROLL  底座转动时的载荷误差"
        note = "固定底座，目标从 0° 切到 +5°" if step else "底座在 240 ms 内转过 +5°，加减速各 60 ms，零时刻为底座停止"
        fig, axes = layout(title+"   /   闭环仿真", case+"     ·     "+note)
        for delay, ax in zip([0, 10], axes, strict=True):
            ax.set_title(f"附加延迟 {delay} ms", loc="left", pad=10)
            ax.axhline(5 if step else 0, color="#53737B", lw=1.2, ls="--")
            if step:
                ax.axhspan(4, 6, alpha=.07, color=GREEN)
            else:
                ax.axvline(0, ls=":", lw=1.3, color="#53737B")
            for mode, color, label in [("A", BLUE, "R26"), ("B", RED, "ROLL MPC")]:
                rows = [r for r in timeline if r["mode"] == mode and r["test"] == test and
                        int(r["delay_ms"]) == delay and int(r["angle_deg"]) == 5 and
                        (step or (r["move_ms"] == "240" and r["ramp_ms"] == "60"))]
                ax.plot([float(x["time_s"])*1000 for x in rows],
                        [float(x["roll_deg" if step else "error_deg"]) for x in rows],
                        lw=2.5, label=label, color=color)
            ax.set(xlim=(0, 350) if step else (-240, 210), xlabel="时间 (ms)",
                   ylabel="载荷横滚角 (°)" if step else "目标角减载荷角 (°)")
            if step:
                ax.set_ylim(-.12, 6.2)
            ax.legend(frameon=False, loc="lower right")
        if not step:
            lim = np.array([a.get_ylim() for a in axes])
            for ax in axes:
                ax.set_ylim(lim[:, 0].min(), lim[:, 1].max())
        save(fig, root/(test+".png"), "两组分别闭环推进，10 ms 采样，编码器量化 0.036°     ·     仿真未计入实机求解耗时和 IMU 测量误差")


def measured(root, rows):
    if "YAW" in rows[0]:
        fig, (ax,) = layout("三轴静止波动   /   板载 IMU", rows[0]["group"]+"     ·     各轴分别减去本窗口均值", 1)
        for key, color in zip(("ROLL", "PITCH", "YAW"), (BLUE, GREEN, RED), strict=True):
            y = np.array([float(r[key]) for r in rows])
            ax.plot([float(r["time_s"]) for r in rows], y-y.mean(), color=color, lw=1.6,
                    label=f"{key}    σ = {y.std():.4f}°")
        ax.set(xlabel="时间 (s)", ylabel="角度偏差 (°)")
        ax.legend(loc="upper center", frameon=False, ncol=3)
        ax.margins(y=.23)
        save(fig, root/"static.png", "约 10 Hz 同窗姿态估计     ·     仅反映窗口内波动，不评价绝对精度")
        return
    if "load_deg" not in rows[0]:
        raise ValueError("YAW 分段极值不能恢复逐拍响应")
    stats = read(root/"metrics.csv")
    if any(r["test"] == "joint" for r in stats):
        if not all(r["test"] == "joint" for r in stats):
            raise ValueError("关节辨识与载荷定位需分别绘图")
        fig, (ax,) = layout("ROLL  关节辨识   /   固定底座实测",
                            rows[0]["group"]+"     ·     各通道减去触发前 200 ms 的均值", 1)
        for i, trial in enumerate(stats):
            part = [x for x in rows if x["log"] == trial["log"]]
            t = np.array([float(x["time_s"]) for x in part])
            for key, name, color in [("request_deg", "位置请求", GREEN), ("encoder_deg", "编码器", RED),
                                     ("load_deg", "载荷 IMU", BLUE)]:
                y = np.array([float(r[key]) for r in part])
                ax.plot(t, y-y[(t >= -.2) & (t < 0)].mean(), color=color, lw=1.8, ls="--" if i else "-",
                        label=name if not i else None)
        ax.set(xlim=(-.2, 2.45), xlabel="相对触发时间 (s)", ylabel="角度变化 (°)")
        ax.legend(loc="lower right", frameon=False, ncol=3)
        save(fig, root/"joint.png", "本轮给定编码器位置，MPC 未输出位置请求     ·     本图不评价载荷绝对定位精度")
        return
    if len(stats) == 1 and stats[0]["test"] == "step":
        r = stats[0]
        t = np.array([float(x["time_s"]) for x in rows])
        imu, joint, goal = [np.array([float(x[k]) for x in rows]) for k in ("load_deg", "encoder_deg", "target_deg")]
        mask = (t > -.2) & (t < 0)
        if not mask.any() or t[-1] < 2.45:
            raise ValueError("阶跃前后覆盖不足")
        subtitle = rows[0]["group"]+"     ·     左图按目标生效时刻对齐，右图分别减去各自的阶跃前均值"
        if r.get("tight_ms") and r["tight_reexit"] == "False":
            subtitle = (f'{rows[0]["group"]}     ·     ±0.2° 调节时间 {float(r["tight_ms"]):.0f} ms'
                        f'     ·     超调 {float(r["overshoot_deg"]):.3f}°'
                        f'     ·     末段峰峰值 {float(r["load_tail_pp_deg"]):.3f}°')
        fig, axes = layout(r["axis"]+"  定位响应   /   实机记录", subtitle)
        for ax, left, right in [(axes[0], -.1, 2.45), (axes[1], .35, 2.45)]:
            ax.set(xlim=(left, right), xlabel="时间 (s)", ylabel="载荷角 (°)" if left < 0 else "角度变化 (°)")
        axes[0].plot(t, goal, color=GREEN, lw=1.7, ls="--", label="目标")
        if r.get("tight_ms") and r["tight_reexit"] == "False":
            axes[0].fill_between(t, goal-.2, goal+.2, where=t >= 0, color=GREEN, alpha=.07)
            axes[0].axvline(float(r["tight_ms"])/1000, color=GREEN, lw=1.2, ls=":")
        axes[0].plot(t, imu, color=BLUE, lw=1.8, label="IMU")
        axes[1].plot(t, imu-imu[mask].mean(), color=BLUE, lw=1.8, label="IMU")
        axes[1].plot(t, joint-joint[mask].mean(), color=RED, lw=1.8, label="关节编码器")
        late = (t >= .35) & (t <= 2.45)
        values = np.r_[imu[late]-imu[mask].mean(), joint[late]-joint[mask].mean()]
        margin = max(.08, np.ptp(values)*.2)
        axes[1].set_ylim(values.min()-margin, values.max()+2*margin)
        axes[0].legend(frameon=False, loc="lower right")
        axes[1].legend(frameon=False, loc="upper right", ncol=2)
        save(fig, root/"response.png", "右图各通道减去触发前 200 ms 的均值     ·     IMU 为板载姿态估计，编码器为关节相对角，未接入独立测角设备")
        return
    fig, (ax,) = layout("载荷姿态与目标   /   板载 IMU", rows[0]["group"]+"     ·     以每次标记前的目标为零点", 1)
    for i, m in enumerate(stats):
        g = [p for p in rows if p["log"] == m["log"] and -.15 <= float(p["time_s"]) <= 2.45]
        ts = [1000*float(p["time_s"]) for p in g]
        color = (BLUE, RED, GREEN)[i % 3]
        for key, style in (("target_deg", "--"), ("load_deg", "-")):
            ax.plot(ts, [float(p[key])-float(m["start_deg"]) for p in g], style, color=color,
                    label=f'{m["axis"]}  #{m["trial"]}  {m["quality"]}' if style == "-" else None)
    ax.set(xlabel="相对标记时间 (ms)", ylabel="载荷角变化 (°)")
    ax.legend(frameon=False, ncol=3)
    save(fig, root/"response.png", "虚线为目标，实线由目标和控制误差还原     ·     各次时间独立对齐")
    group = [x for x in stats if x["quality"] == "ok" and x.get("settling") == "settled" and x["reexit"] == "False"]
    targets = sorted({(r["axis"], round(float(r["target_deg"]), 3)) for r in group})
    for axis, target in targets:
        g = [r for r in group if (r["axis"], round(float(r["target_deg"]), 3)) == (axis, target)]
        if {r["direction"] for r in g} != {"-1", "1"}:
            continue
        fig, (ax,) = layout(axis+" 双向重复定位   /   板载 IMU", f'同一目标 {target:g}°     ·     {rows[0]["group"]}', 1)
        for direction, color in [("-1", BLUE), ("1", RED)]:
            ys = [float(r["final_minus_target_deg"]) for r in g if r["direction"] == direction]
            ax.scatter(range(1, len(ys)+1), ys, color=color, label="负向接近" if direction == "-1" else "正向接近")
        ax.set(xlabel="同方向试次", ylabel="末段均值减目标 (°)")
        ax.legend(frameon=False)
        save(fig, root/f"repeat-{axis}-{target:g}.png", "按接近方向分组，保留每次结果，读数来自同一零位下的板载估计")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", nargs="+", type=Path)
    parser.add_argument("--baseline", type=Path, help="同一批底座扰动的原阻尼版仿真目录")
    args = parser.parse_args()
    for folder in args.folders:
        timeline = read(folder/"timeline.csv")
        if timeline[0].get("source") == "simulation":
            simulation(folder, timeline, args.baseline)
        else:
            measured(folder, timeline)
