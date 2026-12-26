"""从 RollTracking 第一轮双路记录分解等效滞后，关节模型只用各自的分轴段辨识"""

import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.signal import lfilter
from scipy.spatial.transform import Rotation

from analyze_tracking import FIRST, WINDOWS, delta, load_run, rms
from capture_dm_usb2can import classify
from r26_session import IDS

FIRST_CAN = "7b30b7937e0cefe56557eaf63864a567191157316791b3522e0ebe97b8fbecbf"
AXES = ("ROLL", "PITCH", "YAW")
FILTER_MS = (11.7, 20.)


def segment(t, name):
    return np.logical_or.reduce([(lo <= t) & (t < hi) for lo, hi in WINDOWS[name]])


def lag(t, x, curve):
    """在同一组参考时刻搜索输出平移量，去均值只用于估时，不抹掉原始 RMS"""
    at, y = curve.T
    if t[0]-.100 < at[0] or t[-1]+.150 > at[-1] or np.std(x) < .1:
        raise ValueError("时移窗口被截断或参考变化不足")
    residual, ms = min((np.std(np.interp(t+k*.001, at, y)-x), k) for k in range(-100, 151))
    if ms in (-100, 150):
        raise ValueError("最小时移位于搜索边界")
    return dict(ms=ms, before_deg=rms(np.interp(t, at, y)-x), shifted_std_deg=residual)


def read_can(path, offset):
    # 此处使用指定试次的段落、协议和滤波系数，禁止把平台受力或其他固件的数据套入
    if sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest() != FIRST_CAN:
        raise ValueError("需要第一轮底座扰动的原始 CAN 文件")
    rx, tx = {k: [] for k in AXES}, {k: [] for k in AXES[:2]}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            time = int(row["host_read_us"])
            data = bytes.fromhex(row["data"])
            axis, kind, pos, state = classify((int(row["extended"]), int(row["id"], 16)), data)
            if kind == "rx_feedback" and (axis != "YAW" or state == 1):
                rx[axis].append((time, pos))
            if axis in tx and kind == "tx_target":
                tx[axis].append((time, int.from_bytes(data[6:8], "little", signed=True)*.036))
    origin = tx["ROLL"][0][0] - offset
    for record in (rx, tx):
        for key in record:
            curve = np.array(record[key], dtype=float)
            curve[:, 0] = (curve[:, 0] - origin)*1e-6
            # 偏航同一 USB 批次可能返回多帧，几何重建只取该批的最后一次观测
            if key == "YAW":
                curve = curve[np.r_[np.diff(curve[:, 0]) != 0, True]]
            if np.any(np.diff(curve[:, 0]) <= 0):
                raise ValueError("无法对齐重复或倒序的 USB 读取时标")
            record[key] = curve
    return rx, tx


def fit_joint(axis, rx, tx):
    """反馈 n 后提交 u[n]，按同轴上次指令保持缺拍，使用 simulate_gimbal.c 的四参数结构"""
    idx = np.searchsorted(rx[:, 0], tx[:, 0], side="right")-1
    if idx[0] < 0 or idx[-1]+1 >= len(rx) or np.any(np.diff(idx) < 1):
        raise ValueError("指令与新反馈无法一一配对")
    times, q = rx[idx[0]:idx[-1]+2].T
    u = tx[np.searchsorted(idx, np.arange(idx[0], idx[-1]+2), side="right")-1, 1]
    du, dq = np.diff(u, prepend=u[0]), np.diff(q, prepend=q[0])
    X = np.column_stack((dq, u-q, du, np.roll(du, 1)))
    train = segment(times, axis) & segment(times+.010, axis)
    test = segment(times, "MIX")
    y = np.roll(dq, -1)

    def predict(params):
        a, b, c, d = params
        return lfilter([0, b+c, d-c, -d], [1, b-a-1, a], u-u[0])+q[0]

    # 兼顾每拍增量和连续递推的位置，避免单独优化位置时拟合出高频伪极点
    def loss(params):
        return np.r_[10*(X[train]@params-y[train]), (predict(params)-q)[train]]

    initial = np.linalg.lstsq(X[train], y[train], rcond=None)[0]
    fit = least_squares(loss, initial, bounds=([-.4, .0001, -1, -1], [.995, 1.1, 1.5, 1.5]))
    a, b, _, _ = fit.x
    if not fit.success or np.max(abs(np.roots([1, b-a-1, a]))) >= 1.:
        raise ValueError("关节模型未收敛或离散极点不稳定")
    prediction = predict(fit.x)
    return dict(servo=fit.x.tolist(), train_n=int(train.sum()), test_n=int(test.sum()),
                mix_rms_deg=rms((prediction-q)[test]),
                mix_lag_ms=lag(times[test], u[test], np.c_[times, prediction])["ms"])


def analyze(path, can):
    rows, stats, digest, start, _, t, imu, motors = load_run(path)
    if digest != FIRST:
        raise ValueError("需要第一轮 RollTracking 底座运动记录")
    rx, tx = read_can(can, delta(stats["ROLL"]["first_us"], start))
    ti = np.array([delta(int(stamp), start) for stamp in imu[:, 1]])*1e-6
    angles = imu[:, [19, 18, 17]]
    target = Rotation.from_euler("ZYX", angles[(1 <= t) & (t < 3)].mean(axis=0))

    def compensate(shift):
        joint = np.column_stack([np.interp(ti-shift, *rx[key].T) for key in ("YAW", "ROLL", "PITCH")])
        base = Rotation.from_euler("ZYX", angles)*Rotation.from_euler("ZXY", joint, degrees=True).inv()
        return (base.inv()*target).as_euler("ZXY", degrees=True)[:, 1:]

    ideal = compensate(0.)
    offsets = {s: compensate(s) for s in (-.003, .003)}
    results = {}
    for i, key in enumerate(AXES[:2]):
        feedback, command = rx[key], tx[key]
        snapshots = np.array([m[IDS[key]] for m in motors])
        at = t-snapshots[:, 4]*.001
        indices = np.searchsorted(feedback[:, 0], at).clip(1, len(feedback)-1)
        indices -= abs(at-feedback[indices-1, 0]) < abs(at-feedback[indices, 0])
        if np.max(abs(feedback[indices, 1]-np.rad2deg(snapshots[:, 8]))) > .001:
            raise ValueError(f"{key} 编码器位置与 RAW 记录不符")
        tail = [r for r in rows if r["axis"] == i+1]
        ages = [[delta(r["ref_us"], r[k]) for k in ("imu_us", "rx_us")] for r in tail]
        result = dict(submitted=stats[key]["accepted"], limited=stats[key]["limited_accepted"],
                      wire=len(command), matched=len(at), tail_count=len(tail),
                      tail_imu_rx_median_us=np.median(ages, axis=0).tolist(),
                      tail_imu_rx_max_us=np.max(ages, axis=0).tolist(),
                      model=fit_joint(key, feedback, command))
        # 从量化命令近似逆推目标，不能当作板上未记录的原始值
        raw = command.copy()
        raw[1:, 1] += FILTER_MS[i]/10*np.diff(command[:, 1])
        upstream = raw.copy()
        if key == "ROLL":
            # RollTracking 在目标低通前按当前 64% 和上一拍 36% 加权，逆推只用于解释
            upstream[:, 1] = raw[0, 1] + lfilter([1/.64], [1., .36/.64], raw[:, 1]-raw[0, 1])
            stage = "before_two_tap"
        else:
            # 俯仰近零姿态时对角 Jacobian 近 1，按修正方向补回死区，未剥离速率项与量化误差
            q = feedback[np.searchsorted(feedback[:, 0], command[:, 0], side="right")-1, 1]
            upstream[:, 1] += .2*np.sign(raw[:, 1]-q)
            stage = "approx_without_deadband"
        for phase in (key, "MIX"):
            mask = segment(t, phase)
            tm, ref = ti[mask], ideal[mask, i]
            u = np.interp(tm, *command.T)
            parts = np.array_split(np.arange(len(tm)), 2)
            result[phase] = dict(n=len(tm), total=lag(tm, ref, feedback), control=lag(tm, ref, command),
                                 before_filter=lag(tm, ref, raw), actuator=lag(tm, u, feedback),
                                 halves_ms=[lag(tm[j], ref[j], feedback)["ms"] for j in parts])
            result[phase][stage] = lag(tm, ref, upstream)
            # 移动整个 CAN 时轴，重算理想关节角，不能只移动待比较的编码器曲线
            result[phase]["can_shift_ms"] = {
                str(round(s*1000)): lag(tm, shifted[mask, i], feedback+[s, 0.])["ms"]
                for s, shifted in offsets.items()
            }
        results[key] = result
    return results, ti, ideal


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("can", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    result, t, ideal = analyze(args.log, args.can)
    args.out.mkdir(exist_ok=True, parents=True)
    (args.out/"delay.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    np.savetxt(args.out/"ideal.csv", np.c_[t, ideal], delimiter=",", header="imu_s,roll_deg,pitch_deg", comments="")
    for axis, data in result.items():
        for phase in (axis, "MIX"):
            v = data[phase]
            print(axis, phase, {k: fit["ms"] for k, fit in v.items() if isinstance(fit, dict) and "ms" in fit},
                  v["can_shift_ms"])
        print(data["model"])


if __name__ == "__main__":
    main()
