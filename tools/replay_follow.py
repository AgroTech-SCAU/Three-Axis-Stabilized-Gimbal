"""用同一组反馈复核六拍台架指令增量，按记录分解载荷误差"""

import argparse
import ctypes as ct
from pathlib import Path

import numpy as np

from analyze_tilt import delta, read_trace
from roll_compare import closed_loop, host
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


def motion(rows, path):
    """仅按同拍记录分解误差，参考是控制器输入，不能代替独立底座测角"""
    from roll_figures import BLUE, GREEN, RED, layout, save

    def angle(key):
        return np.rad2deg([r[key] * 1e-6 for r in rows])

    t = np.array([delta(r["ref_us"], rows[0]["ref_us"]) * 1e-6 for r in rows])
    q, u, error = map(angle, ("q_urad", "cmd_urad", "error_urad"))
    ref = q + error
    peak = np.argmax(np.abs(error))
    # 在同一段样本上找最接近的平移量，结果随轨迹变化，不当作固定传输延迟
    def shift(source, response):
        idx = min(range(31), key=lambda k: np.mean((source[:100] - response[k:k+100]) ** 2))
        return np.median(t[idx:idx+100] - t[:100]) * 1000

    if len(rows) < 130 or np.ptp(ref[:100]) < 1:
        raise ValueError("运动图要求至少 130 拍且起始 100 拍参考跨度达到 1°")
    print(f"起始 100 拍曲线平移量  参考到指令 {shift(ref, u):.1f} ms  指令到反馈 {shift(u, q):.1f} ms")
    print(f"保留段峰值时刻 {t[peak]:.3f} s  误差 {error[peak]:+.3f}°  "
          f"参考减指令 {ref[peak]-u[peak]:+.3f}°  指令减反馈 {u[peak]-q[peak]:+.3f}°")
    # 记录开始前的活动量未知，从零递推给出偏低估计，只检查预报从关闭到起步的必要条件
    dt = np.array([delta(b["rx_us"], a["rx_us"]) * 1e-6 for a, b in zip(rows, rows[1:])])
    scale = .010 / dt
    speed = np.abs(np.diff(ref)) * scale
    activity = np.zeros_like(speed)
    inputs = (np.abs(u[:-1] - angle("base_urad")[:-1]) + np.abs(np.diff(q))) * scale
    inputs += .010 * np.abs(angle("rate_urads")[1:])
    for i in range(1, len(speed)):
        alpha = dt[i-1] / (.090 + dt[i-1])
        activity[i] = activity[i-1] + alpha * (inputs[i-1] - activity[i-1])
    moving = (speed > np.degrees(5 * .000628319)) & (np.arange(len(speed)) >= 10)
    print(f"跳过开头 10 个间隔，参考变化超过起步阈值 {moving.sum()} 拍，"
          f"其中活动量满足起步条件 {(moving & (activity < .5 * speed)).sum()} 拍")
    fig, (ax, bx) = layout("ROLL 跟随滞后   /   实机记录",
        f"保留窗口 {t[-1]:.2f} s     ·     误差峰值时，参考与指令相差 {abs(ref[peak]-u[peak]):.2f}°，"
        f"指令与编码器相差 {abs(u[peak]-q[peak]):.2f}°")
    ax.plot(t, ref, color=GREEN, label="关节参考", lw=2.2)
    ax.plot(t, q, color=BLUE, label="编码器", lw=2.8)
    ax.plot(t, u, color=RED, label="位置指令", lw=1.9, ls="--")
    ax.set(xlim=(0, min(t[-1], max(1.5, t[peak] + .5))), ylabel="关节角 (°)")
    bx.plot(t, ref-u, color=RED, label="参考减指令", lw=1.8)
    bx.plot(t, u-q, color=BLUE, label="指令减编码器", lw=1.6)
    bx.set(xlim=(0, t[-1]), ylabel="误差分量 (°)")
    for panel in (ax, bx):
        panel.axvline(t[peak], color="#637685", ls=":", lw=1.3)
        panel.set_xlabel("距保留窗口起点 (s)")
        panel.legend(frameon=False, loc="upper right")
    save(fig, path, "关节参考为编码器角加板载姿态误差，竖线标记保留段最大绝对误差，未独立测量底座角")


def compare(rows, model, label, directory, follow):
    """从单轴刚性近似提取一条扰动，所有控制器从静止开始重新闭环，不沿用实测指令"""
    ref = np.array([r["q_urad"] + r["error_urad"] for r in rows]) * 1e-6
    profile = ref[0] - ref
    for name, mode, isolate in (("R26", 0, None), ("六拍", 2, None), ("原阻尼版", 2, "both"),
                                ("仅阻尼", 2, "rate"), ("仅陷波", 2, "notch")):
        dll = follow
        if isolate:
            folder = directory / isolate
            RollQP(model, 15, damping=60, offset=True).generate(folder, label, direct=True)
            dll = host(folder, damped=True, isolate=None if isolate == "both" else isolate)
        results = []
        for delay in (0, 1):
            score, timeline = closed_loop(dll, model, (0., len(profile), 0), delay, mode, profile=profile)
            if score["failures"]:
                raise ValueError(f"{name} 在仿真中发生求解失败")
            error = np.array([r[1] for r in timeline[:100]])
            results.append(f"{delay * 10} ms  {np.sqrt(np.mean(error**2)):.3f}°")
        print(f"{name}  仿真前 100 拍误差均方根，附加延迟  " + "    ".join(results))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--figure", type=Path, help="另绘运动窗口实测图，输出 PNG")
    parser.add_argument("--compare", action="store_true", help="以单轴近似推算的相对底座运动做闭环仿真")
    args = parser.parse_args()
    if args.figure and (args.figure.suffix.lower() != ".png" or
                        args.figure.resolve() in (args.trace.resolve(), args.model.resolve())):
        parser.error("请使用独立的 PNG 输出路径")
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
    if args.figure:
        motion(rows, args.figure)
    if args.compare:
        compare(rows, model, label, directory, dll)


if __name__ == "__main__":
    main()
