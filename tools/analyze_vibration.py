"""分析 trace vib 的校正角速度、编码器位置与外环指令，需要 NumPy"""

import argparse
import json
import math
import re
from pathlib import Path

import numpy as np

AXES = ("YAW", "ROLL", "PITCH")
MASK = 0xffffffff
MISSING = -2147483648
HEADER = "vib,imu_us,imu_seq,running,gx_urads,gy_urads,gz_urads,y_urad,r_urad,p_urad,cy_urad,cr_urad,cp_urad"


def read_samples(path):
    text = path.read_text(encoding="utf-8-sig", errors="replace")
    starts = list(re.finditer(r"TRACE count=(\d+) overwritten=(\d+)", text))
    if len(starts) != 1:
        raise ValueError("每个文件只接受一段独立导出")
    match = starts[0]
    body, end, _ = text[match.end():].partition("TRACE end")
    lines = [s.strip() for s in body.splitlines() if s.startswith("vib,")]
    if not end or not lines or lines[0] != HEADER or len(lines) != int(match[1]) + 1:
        raise ValueError("导出未完成、表头不匹配或记录数错误")
    if not 128 <= int(match[1]) <= 1024:
        raise ValueError("频谱分析需要 128 至 1024 个样本")
    raw = np.array([list(map(int, line.split(",")[1:])) for line in lines[1:]], dtype=np.int64)
    if raw.shape[1] != 12 or not np.isin(raw[:, 2], [0, 1]).all():
        raise ValueError("振动记录字段或模式错误")
    if (raw[:, :2] < 0).any() or (raw[:, :2] > MASK).any() or (raw[:, 3:6] == MISSING).any():
        raise ValueError("时标、序号或角速度无效")
    if np.any((np.diff(raw[:, 1]) & MASK) != 1):
        raise ValueError("样本序号不连续，不能跨缺口计算频谱")
    dt = np.diff(raw[:, 0]) & MASK
    if dt.min() <= 0 or dt.max() > 1.5 * np.median(dt):
        raise ValueError("陀螺时标不递增或存在采样空档")
    time = np.r_[0, np.cumsum(dt)] * 1e-6
    return time, raw, int(match[2])


def gyro_bands(time, values):
    """在同窗均匀时标上线性重采样，去首阶趋势后按 Hann 窗能量归一化"""
    n = len(values)
    uniform = np.linspace(time[0], time[-1], n)
    gyro = np.interp(uniform, time, values)
    gyro -= np.polyval(np.polyfit(uniform, gyro, 1), uniform)
    weights = np.hanning(n)
    power = np.abs(np.fft.rfft(gyro * weights)) ** 2 / (n * np.dot(weights, weights))
    power[1:(-1 if n % 2 == 0 else None)] *= 2
    freq = np.fft.rfftfreq(n, uniform[1] - uniform[0])
    band = (freq >= 25) & (freq <= 116)
    if not band.any() or freq[-1] < 116:
        raise ValueError("当前采样率无法覆盖分析频带")
    peak = np.argmax(power[band])
    return {
        "rms_1_25_dps": math.sqrt(power[(freq >= 1) & (freq < 25)].sum()),
        "rms_25_116_dps": math.sqrt(power[band].sum()),
        "peak_25_116_hz": float(freq[band][peak]) if power[band].max() > 1e-18 else None,
    }


def command_cycles(time, raw, column, period_ms):
    """按外环指令变化切分相邻周期，在同一相位网格比较正向与反向的陀螺基波"""
    if np.any(raw[:, column] == MISSING):
        return None
    steps = np.diff(raw[:, column])
    edges = np.flatnonzero(steps) + 1
    starts, ends = edges[:-1], edges[1:]
    duration_us = np.rint(1e6 * (time[ends] - time[starts]))
    # 只取起始变化至少一个高擎位置码、间距接近名义周期的区间
    keep = ((np.abs(steps[starts - 1]) >= math.tau * 1e6 / 10000)
            & (np.abs(duration_us - period_ms * 1000) <= period_ms * 200))
    positive = steps[starts[keep] - 1] > 0
    info = {"intervals": len(starts), "used": len(positive), "positive": int(positive.sum()),
            "negative": int((~positive).sum())}
    if not len(positive):
        return info
    phase = np.arange(period_ms) / period_ms
    grid = time[starts[keep], None] + (time[ends[keep]] - time[starts[keep]])[:, None] * phase
    basis = np.exp(-2j * math.pi * phase)
    for col, key in enumerate(("gyro_x", "gyro_y", "gyro_z"), start=3):
        values = np.interp(grid, time, np.degrees(raw[:, col] * 1e-6))
        values -= values.mean(axis=1, keepdims=True)
        harmonic = math.sqrt(2) * (values @ basis) / period_ms
        signed = harmonic * np.where(positive, 1, -1)
        separation = None
        if positive.any() and (~positive).any():
            a, b = harmonic[positive].mean(), harmonic[~positive].mean()
            if min(abs(a), abs(b)) > 1e-9:
                separation = float(abs(np.angle(a * b.conjugate(), deg=True)))
        info[key] = {"mean_rms_dps": float(abs(harmonic.mean())),
                     "signed_mean_rms_dps": float(abs(signed.mean())),
                     "direction_phase_deg": separation}
    return info


def analyze(path, ht_period_ms=None):
    time, raw, overwritten = read_samples(path)
    run = raw[:, 2]
    if not np.all(run == run[0]):
        raise ValueError("含控制切换，请单独保留原始数据，不并入稳态")
    result = {"n": len(time), "overwritten": overwritten, "running": bool(run[0]),
              "first_us": int(raw[0, 0]), "last_us": int(raw[-1, 0]),
              "rate_hz": float((len(time) - 1) / time[-1]), "resolution_hz": float((len(time) - 1) / time[-1] / len(time)),
              "max_gap_us": round(float(np.diff(time).max()) * 1e6), "axes": {}}
    for i, name in enumerate(AXES):
        gyro = np.degrees(raw[:, (5, 3, 4)[i]] * 1e-6)
        info = result["axes"][name] = gyro_bands(time, gyro)
        info["gyro_peak_dps"] = float(abs(gyro).max())
        for key, col in (("encoder", 6+i), ("command", 9+i)):
            if not np.any(raw[:, col] == MISSING):
                value = np.degrees(raw[:, col] * 1e-6)
                info[key + "_pp_deg"] = float(np.ptp(value))
                info[key + "_max_step_deg"] = float(abs(np.diff(value)).max())
        if run[0] and not np.any(raw[:, 9+i] == MISSING):
            changes = np.diff(raw[:, 9+i])
            signs = np.sign(changes[changes != 0])
            info["command_changes"] = len(signs)
            info["sign_reversals"] = int(np.count_nonzero(np.diff(signs)))
    if ht_period_ms is not None:
        if ht_period_ms not in (10, 20):
            raise ValueError("高擎名义周期仅支持 10 或 20 ms")
        result["ht_period_ms"] = ht_period_ms
        result["command_cycles"] = {AXES[i]: command_cycles(time, raw, 9+i, ht_period_ms)
                                    for i in (1, 2)} if run[0] else None
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--report", type=Path)
    parser.add_argument("--ht-period-ms", type=int, choices=(10, 20), help="按高擎名义周期比较指令正反向的陀螺波形")
    args = parser.parse_args()
    if args.report and args.report.resolve() == args.log.resolve():
        parser.error("输出不能覆盖原始记录")
    try:
        data = json.dumps(analyze(args.log, args.ht_period_ms), indent=2, allow_nan=False)
        if args.report:
            args.report.write_text(data + "\n", encoding="utf-8")
        print(data)
    except (ValueError, IndexError, OverflowError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
