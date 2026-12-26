"""复算单次底座运动或平台受力记录，分开统计 RAW 相对姿态与控制器锁定误差"""

import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from analyze_tilt import degrees, delta, read_trace
from r26_session import IDS, raw_frames

# 仅对这一份原始记录使用人工标注的动作边界，时标从三轴首次提交算起
FIRST = "1730e420fe8a0618b854f66630256d3b96986e34e987fc8901f9f230bca9b3fc"
WINDOWS = {"ROLL": [(23.3, 34.8)], "PITCH": [(3.5, 23.), (35., 43.)],
           "YAW": [(43., 50.)], "MIX": [(52., 68.)]}


def rms(values):
    return float(np.sqrt(np.mean(values**2)))


def load_run(path):
    rows, _, totals = read_trace(path)
    text = path.read_text(encoding="utf-8-sig", errors="replace")
    if not totals or not all(t["attempts"] for t in totals.values()) or text.count("RUN started") != 1:
        raise ValueError("需要一次完整接管与三轴统计")
    body, end, after = text.split("RUN started")[1].partition("[INFO] TARGET manual")
    if not end or "TRACE end" not in after or "state=MANUAL " not in after:
        raise ValueError("缺少退出请求、完整导出或手动状态")
    # 用有符号时差处理 MCU 微秒计数回绕
    anchor = totals["YAW"]["first_us"]
    start = min((t["first_us"] for t in totals.values()), key=lambda us: delta(us, anchor))
    duration = max(delta(t["last_us"], start) for t in totals.values()) * 1e-6
    frames = list(raw_frames(body))
    if len(frames) < 2:
        raise ValueError("缺少运行中的 RAW 记录")
    imu, motors = zip(*frames)
    imu = np.array(imu)
    t = np.array([delta(int(now), start) for now in imu[:, 0]]) * 1e-6
    if np.any(np.diff(t) <= 0) or duration <= 3:
        raise ValueError("时标倒退或接管时间不足")
    return rows, totals, sha256(text.encode()).hexdigest(), duration, t, imu, motors


def lock_summary(rows, axis, imu, angles, reference):
    """仅在同一 IMU 样本上用姿态加控制误差还原目标，不用近邻插值猜测"""
    lookup = {(int(r[1]), int(r[3])): a for r, a in zip(imu, angles)}
    target = []
    for r in rows:
        key = (r["imu_us"], r["imu_seq"])
        if key in lookup:
            target.append(lookup[key] + degrees(r["error_urad"]))
    end = rows[-1]["imu_us"]
    tail = [degrees(r["error_urad"]) for r in rows if delta(end, r["imu_us"]) < 2_000_000]
    # 两个量分别以小数点后六位和整数微弧度传输
    if target and np.ptp(target) > degrees(4):
        raise ValueError(f"{axis} 在同一接管内的锁定参考不一致")
    lock = float(np.median(target)) if target else None
    return dict(matches=len(target), lock_deg=lock, lock_minus_reference_deg=None if lock is None else lock-reference,
                retained=len(rows), tail_n=len(tail), tail_peak_deg=max(map(abs, tail)),
                tail_mean_error_deg=float(np.mean(tail)), tail_pp_deg=float(np.ptp(tail)),
                cancelled=sum(r["previous_cancelled"] for r in rows))


def analyze(path, windows=None):
    rows, totals, digest, duration, t, imu, motors = load_run(path)
    if windows is None:
        windows = WINDOWS if digest == FIRST else {}
    initial = (t >= 1) & (t < 3)
    tail = (t >= duration-2) & (t < duration)
    if min(initial.sum(), tail.sum()) < 2:
        raise ValueError("初始或末段缺少 RAW 样本")
    report = dict(sha256_text=digest, seconds=duration, raw_n=len(t), max_gap_s=float(np.max(np.diff(t))),
                  reference_n=int(initial.sum()), tail_n=int(tail.sum()), axes={})
    for k, (axis, motor_id) in enumerate(IDS.items()):
        angle = np.rad2deg(np.unwrap(imu[:, 17+k]))
        reference = float(angle[initial].mean())
        error = angle - reference
        motor = np.array([r[motor_id] for r in motors])
        joint = np.rad2deg(motor[:, 8])
        qt = t - motor[:, 4]*.001
        if np.any(np.diff(qt) <= 0):
            raise ValueError(f"{axis} 反馈时标倒退或重复")
        result = dict(reference_deg=reference, raw_tail_peak_deg=float(np.abs(error[tail]).max()),
                      board=totals[axis], motion={})
        if axis != "YAW":
            retained = [r for r in rows if r["axis"] == k+1]
            if retained:
                result["control"] = lock_summary(retained, axis, imu, angle, reference)
        for name, ranges in windows.items():
            mask = np.logical_or.reduce([(t >= lo) & (t < hi) for lo, hi in ranges])
            adjacent = mask[1:] & mask[:-1]
            if not adjacent.any() or any(not 0 <= lo < hi <= duration for lo, hi in ranges):
                raise ValueError(f"动作段超出记录或缺少连续样本 {name}")
            speed = (np.diff(joint)/np.diff(qt))[adjacent]
            peak = np.flatnonzero(mask)[np.argmax(abs(error[mask]))]
            result["motion"][name] = dict(ranges_s=ranges, n=int(mask.sum()), rms_deg=rms(error[mask]),
                                          peak_deg=float(abs(error[peak])), peak_s=float(t[peak]),
                                          joint_rms_dps=rms(speed))
        report["axes"][axis] = result
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--window", nargs=3, action="append", metavar=("NAME", "START", "END"),
                        help="按接管后秒数分段，同名可重复，历史窗口仅自动用于对应记录")
    parser.add_argument("--report", type=Path, help="另存到新文件，默认打印 JSON")
    args = parser.parse_args()
    try:
        windows = {}
        for name, lo, hi in args.window or []:
            windows.setdefault(name, []).append((float(lo), float(hi)))
        text = json.dumps(analyze(args.log, windows or None), ensure_ascii=False, allow_nan=False, indent=2)
        if args.report:
            with args.report.open("x", encoding="utf-8") as out:
                print(text, file=out)
        else:
            print(text)
    except (ValueError, OSError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
