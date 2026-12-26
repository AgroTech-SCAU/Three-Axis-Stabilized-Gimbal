"""复算单次底座运动或平台受力记录，分开统计 RAW 相对姿态与控制器锁定误差"""

import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from analyze_ht import HT_POSITION_RAD
from analyze_tilt import degrees, delta, read_trace
from capture_dm_usb2can import classify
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
    if not end or "TRACE end" not in after or "state=MANUAL " not in after.partition("TRACE end")[2]:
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
    if np.any(np.diff(t) <= 0) or duration <= 3 or np.any(np.diff(np.unwrap(imu[:, 1], period=2**32)) <= 0):
        raise ValueError("时标倒退或接管时间不足")
    return rows, totals, sha256(text.encode()).hexdigest(), start, duration, t, imu, motors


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


def roll_wire(rows, path, first_us_offset, t, motors):
    """分别按各自的末段核对，不用 USB 批量读取时间臆造逐帧对应关系"""
    tail = [r for r in rows if r["axis"] == 1]
    tx, rx = [], []
    commands, stops = {}, {}
    yaw_disabled = False
    last_offset = last_us = -1
    with path.open(encoding="utf-8-sig", newline="") as source:
        for r in csv.DictReader(source):
            offset, stamp = int(r["offset"]), int(r["host_read_us"])
            if offset <= last_offset or stamp < last_us:
                raise ValueError("CAN 记录倒序或重复")
            last_offset, last_us = offset, stamp
            key = int(r["extended"]), int(r["id"], 16)
            data = bytes.fromhex(r["data"])
            if len(data) != int(r["dlc"]):
                raise ValueError("CAN 帧长度不符")
            axis, kind, _, status = classify(key, data)
            if kind in ("tx_target", "tx_mit", "tx_enable"):
                if axis in stops:
                    raise ValueError("CAN 停止后再次接管，须拆分试次")
                commands[axis] = offset
            if kind in ("tx_stop", "tx_disable") and axis in commands:
                stops[axis] = offset
            if axis == "YAW" and kind == "rx_feedback":
                yaw_disabled = axis in stops and status == 0
            if axis != "ROLL":
                continue
            if kind == "tx_target":
                tx.append((offset, int.from_bytes(data[6:8], "little", signed=True), stamp))
            elif kind == "rx_feedback":
                rx.append((offset, int.from_bytes(data[2:4], "little", signed=True), stamp))
    if not tail or len(tx) < len(tail) or stops.get("ROLL", -1) <= tx[-1][0]:
        raise ValueError("缺少 ROLL 停止请求或末段记录")
    last = tx[-len(tail):]
    feedback = [q for pos, q, _ in rx if last[0][0] <= pos <= last[-1][0]]
    if not feedback or len(rx) < 2:
        raise ValueError("末段没有独立 ROLL 反馈")
    command = [degrees(r["cmd_urad"]) for r in tail]
    wire = [code for _, code, _ in last]
    # 以首个横滚请求为粗对齐点，独立报告相邻反馈是否吻合，不据此测量总线时延
    rx_s = (np.array([r[2] for r in rx])-tx[0][2]+first_us_offset)*1e-6
    at = t - np.array([m[IDS["ROLL"]][4] for m in motors])*.001
    idx = np.searchsorted(rx_s, at).clip(1, len(rx)-1)
    idx -= abs(at-rx_s[idx-1]) < abs(at-rx_s[idx])
    measured = np.rint([m[IDS["ROLL"]][8]/HT_POSITION_RAD for m in motors])
    inside = (rx_s[0] <= at) & (at <= rx_s[-1])
    matched = inside & (np.array([rx[i][1] for i in idx]) == measured)
    if not matched.any():
        raise ValueError("没有匹配的横滚反馈，核对主控与 CAN 试次")
    release = {axis: axis in stops for axis in IDS}
    release["yaw_disabled_feedback"] = release["YAW"] and yaw_disabled
    return dict(targets=len(tx), tail_targets=len(last), tail_feedback=len(feedback),
                tail_accepted=sum(r["accepted"] for r in tail), tail_limited=sum(r["limited"] for r in tail),
                code_deg=float(np.rad2deg(HT_POSITION_RAD)), command_range_deg=[min(command), max(command)],
                wire_code_range=[min(wire), max(wire)], feedback_code_range=[min(feedback), max(feedback)],
                raw_matched=int(matched.sum()), raw_count=len(t), max_nearest_ms=float(1000*max(abs(at-rx_s[idx]))),
                release=release)


def speed_model(data, masks, error, motor, tau_ms):
    """用高擎反馈速度拟合等效延迟，只在侧倾段辨识，其他段固定系数"""
    velocity = np.rad2deg(motor[:, 6])
    valid = motor[:, 3] == 1
    if tau_ms is None:
        if "ROLL" not in masks:
            return
        train = masks["ROLL"] & valid
        power = velocity[train] @ velocity[train]
        if not power:
            return
        tau_ms = -1000 * (error[train] @ velocity[train]) / power
        source = "ROLL"
    else:
        source = "external"
    windows = {}
    for name, mask in masks.items():
        sel = mask & valid
        if sel.any():
            windows[name] = dict(n=int(sel.sum()), invalid=int((mask & ~valid).sum()), rms_deg=rms(error[sel]),
                                 residual_rms_deg=rms(error[sel] + tau_ms*.001*velocity[sel]))
    data["speed_model"] = dict(fit=source, tau_ms=float(tau_ms), windows=windows)


def speed_groups(mask, rate, error):
    """沿用两轮数据的分组边界，速度来自关节角差分，没有底座独立测速"""
    speed = np.abs(rate[mask])
    deviation = error[mask]
    groups = []
    for low in (0, 20, 40, 60, 80):
        high = low + 20 if low < 80 else None
        sel = speed >= low
        if high is not None:
            sel &= speed < high
        if sel.any():
            groups.append(dict(low_dps=low, high_dps=high, n=int(sel.sum()),
                               mean_dps=float(speed[sel].mean()), rms_deg=rms(deviation[sel])))
    return groups


def analyze(path, windows=None, can=None, tau_ms=None):
    rows, totals, digest, start, duration, t, imu, motors = load_run(path)
    if windows is None:
        windows = WINDOWS if digest == FIRST else {}
    initial = (t >= 1) & (t < 3)
    tail = (t >= duration-2) & (t < duration)
    if min(initial.sum(), tail.sum()) < 2:
        raise ValueError("初始或末段缺少 RAW 样本")
    report = dict(sha256_text=digest, seconds=duration, raw_n=len(t), max_gap_s=float(np.max(np.diff(t))),
                  reference_n=int(initial.sum()), tail_n=int(tail.sum()), axes={})
    if can is not None:
        report["roll_wire"] = roll_wire(rows, can, delta(totals["ROLL"]["first_us"], start), t, motors)
    masks = {}
    for name, ranges in windows.items():
        if name == "TAIL" or not ranges or any(not 0 <= lo < hi <= duration for lo, hi in ranges):
            raise ValueError(f"无效动作段 {name}")
        mask = np.logical_or.reduce([(t >= lo) & (t < hi) for lo, hi in ranges])
        if not (mask[1:] & mask[:-1]).any():
            raise ValueError(f"缺少连续样本 {name}")
        masks[name] = mask
    for k, (axis, motor_id) in enumerate(IDS.items()):
        angle = np.rad2deg(np.unwrap(imu[:, 17+k]))
        reference = float(angle[initial].mean())
        error = angle - reference
        motor = np.array([r[motor_id] for r in motors])
        joint = np.rad2deg(motor[:, 8])
        qt = t - motor[:, 4]*.001
        if np.any(np.diff(qt) <= 0):
            raise ValueError(f"{axis} 反馈时标倒退或重复")
        rate = np.gradient(joint, qt)
        result = dict(reference_deg=reference, raw_tail_peak_deg=float(np.abs(error[tail]).max()),
                      board=totals[axis], motion={})
        if axis != "YAW":
            retained = [r for r in rows if r["axis"] == k+1]
            if retained:
                result["control"] = lock_summary(retained, axis, imu, angle, reference)
        if axis == "ROLL":
            speed_model(result, {**masks, "TAIL": tail}, error, motor, tau_ms)
        for name, mask in masks.items():
            adjacent = mask[1:] & mask[:-1]
            speed = (np.diff(joint)/np.diff(qt))[adjacent]
            peak = np.flatnonzero(mask)[np.argmax(abs(error[mask]))]
            result["motion"][name] = dict(ranges_s=windows[name], n=int(mask.sum()), rms_deg=rms(error[mask]),
                                          peak_deg=float(abs(error[peak])), peak_s=float(t[peak]),
                                          peak_joint_dps=float(rate[peak]), speed_groups=speed_groups(mask, rate, error),
                                          joint_rms_dps=rms(speed))
        report["axes"][axis] = result
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--can", type=Path, help="同次 capture_dm_usb2can.py 导出的帧 CSV")
    parser.add_argument("--tau-ms", type=float, help="固定侧倾拟合系数，跨试次验证时不重新拟合")
    parser.add_argument("--window", nargs=3, action="append", metavar=("NAME", "START", "END"),
                        help="按接管后秒数分段，同名可重复，历史窗口仅自动用于对应记录")
    parser.add_argument("--report", type=Path, help="另存到新文件，默认打印 JSON")
    args = parser.parse_args()
    try:
        windows = {}
        for name, lo, hi in args.window or []:
            windows.setdefault(name, []).append((float(lo), float(hi)))
        result = analyze(args.log, windows or None, args.can, args.tau_ms)
        text = json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2)
        if args.report:
            with args.report.open("x", encoding="utf-8") as out:
                print(text, file=out)
        else:
            print(text)
    except (ValueError, OSError, KeyError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
