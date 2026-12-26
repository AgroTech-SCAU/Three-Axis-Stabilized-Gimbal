"""离线复算 2026-12-23 的 R26 定稿试次，分段只适用于这一段实录"""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import re

import numpy as np

from analyze_tilt import analyze, delta, read_trace
from roll_trials import residual_motion

SOURCE = Path(__file__).resolve().parents[1] / "docs/data/r26-final/session.log"
DIGEST = "3ece18f06480e0a1ba9d9663b56c0bc93d6e34690d7516ab8ab82510e2187bbc"
IDS = {"ROLL": 8, "PITCH": 2, "YAW": 1}
# 按编码器主运动分段，边界取整用于描述，不假设有外部触发信号
PERIODS = [(0, 1, "接管"), (1, 5, "初始静止"), (5, 7, "过渡"),
           (7, 18, "俯仰为主"), (18, 27, "横滚为主"), (27, 35, "偏航为主"),
           (35, 56, "组合运动"), (56, 68.8, "后段一"), (68.8, 71.7, "偏航事件"),
           (71.7, 80, "后段二")]


def write_table(path, rows):
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        out = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        out.writeheader()
        out.writerows(rows)


def read_run(text, origin):
    if sha256(text.encode()).hexdigest() != DIGEST:
        raise ValueError("原始记录不符，不能套用本轮时间窗")
    before, rest = text.split("[INFO] RUN started")
    body, after = rest.split("[INFO] TARGET manual")
    if not ("COMPARE next=R26" in before and "TRACE TILT recording" in before and
            "COMPARE requested=R26" in after and "MPC mode=0 n=0 " in after and
            "COMPARE next=R26 last=R26" in after and "state=MANUAL " in after.split("TRACE end")[1]):
        raise ValueError("缺少 R26 和退出回执")
    data = []
    for imu, motor in raw_frames(body):
        time_s = delta(int(imu[0]), origin) / 1e6
        entry = dict(time_s=time_s, now_us=int(imu[0]), gyro_us=int(imu[1]), imu_seq=int(imu[3]),
                     segment=next(name for a, b, name in PERIODS if a <= time_s < b))
        roll, pitch = imu[17:19]
        # 与控制器相同的姿态角速度变换，校正后的陀螺读数为机体系角速度
        entry["yaw_rate_dps"] = np.rad2deg((np.sin(roll)*imu[15] + np.cos(roll)*imu[16])/np.cos(pitch))
        for axis, angle in zip(IDS, imu[17:20], strict=True):
            m = motor[IDS[axis]]
            entry[axis+"_imu_deg"] = np.rad2deg(angle)
            entry[axis+"_joint_deg"] = np.rad2deg(m[8])
            entry[axis+"_cmd_deg"] = np.rad2deg(m[7])
            entry[axis+"_age_ms"] = int(m[4])
        data.append(entry)
    if len(data) != 790:
        raise ValueError("运行样本缺失")
    return data


def raw_frames(body):
    """按同一采集时标配对 IMU 和三台电机，各次试验单独确定时间窗"""
    count = 0
    for frame in body.split("================ END FRAME"):
        lines = [x for x in frame.splitlines() if re.match(r"^(imu|motor),\d+,", x)]
        if not lines:
            continue
        if [line.partition(",")[0] for line in lines] != ["imu", "motor", "motor", "motor"]:
            raise ValueError("每帧需要一条 IMU 和三条电机反馈")
        imu, *motors = [list(map(float, x.split(",")[1:])) for x in lines]
        if (len(imu) != 23 or imu[4:6] != [1, 1]
                or any(len(v) != 10 or v[0] != imu[0] or v[2] != 1 for v in motors)
                or {v[1] for v in motors} != set(IDS.values())
                or not np.isfinite(imu + sum(motors, [])).all()):
            raise ValueError("IMU 或三轴反馈不完整")
        count += 1
        yield imu, {int(v[1]): v for v in motors}
    if count != body.count(" RAW t="):
        raise ValueError("运行样本缺失")


def column(rows, name):
    return np.array([row[name] for row in rows])


def summarize(data, totals, origin):
    t = column(data, "time_s")
    if np.any(np.diff(t) <= 0):
        raise ValueError("运行时间倒退")
    board, ranges = [], []
    for axis in IDS:
        angle = np.unwrap(column(data, axis+"_imu_deg"), period=360)
        joint = column(data, axis+"_joint_deg")
        ref = np.mean(angle[(1 <= t) & (t < 5)])
        rel = angle-ref
        for row, x in zip(data, rel, strict=True):
            row[axis+"_rel_deg"] = x
        s = totals[axis]
        span = delta(s["last_us"], s["first_us"])/1e6
        board.append(dict(axis=axis, first_us=s["first_us"], last_us=s["last_us"], span_s=span,
                          submission_hz=(s["attempts"]-1)/span, max_gap_ms=s["max_gap_us"]/1000,
                          attempts=s["attempts"], accepted=s["accepted"], limited=s["limited_accepted"],
                          peak_error_deg=s["peak_abs_error_deg"], peak_time_s=delta(s["peak_error_us"], origin)/1e6,
                          peak_rate_dps=s["peak_abs_rate_dps"], raw_reference_deg=ref))
        for left, right, name in [*PERIODS, (0, 80, "全程")]:
            mask = (left <= t) & (t < right)
            x, q = rel[mask], joint[mask]
            ranges.append(dict(segment=name, axis=axis, n=len(x), first_s=t[mask][0], last_s=t[mask][-1],
                               mean_deg=x.mean(), std_deg=x.std(), rms_deg=np.sqrt(np.mean(x*x)),
                               max_abs_deg=np.max(abs(x)), imu_pp_deg=np.ptp(x), joint_pp_deg=np.ptp(q),
                               within_1deg_samples=int(np.sum(abs(x) <= 1))))
    return board, ranges


def heading(data):
    # 事件起点取偏航第二次快速变化前的一个样本，以实测采样间隔积分
    window = [p for p in data if 69.85 <= p["time_s"] < 71.7]
    dt = np.diff(column(window, "gyro_us"))/1e6
    rate = column(window, "yaw_rate_dps")
    integrated = np.cumsum(np.r_[0., .5*(rate[:-1]+rate[1:])*dt])
    rows = []
    for row, value in zip(window, integrated, strict=True):
        diff = {k: row["YAW_"+k]-window[0]["YAW_"+k] for k in ("imu_deg", "joint_deg")}
        rows.append(dict(time_s=row["time_s"], **diff, gyro_integral_deg=value,
                         rate_dps=row["yaw_rate_dps"], joint_absolute_deg=row["YAW_joint_deg"],
                         cmd_absolute_deg=row["YAW_cmd_deg"]))
    return rows


def tail_motion(rows, origin):
    tilt = [r for r in rows if r["axis"] == 1]
    t = (column(tilt, "imu_us")-origin)*1e-6
    tq = (column(tilt, "rx_us")-origin)*1e-6
    load = -np.rad2deg(column(tilt, "error_urad")*1e-6)
    q = np.rad2deg(column(tilt, "q_urad")*1e-6)
    rate = np.rad2deg(column(tilt, "rate_urads")*1e-6)
    # 复用 +5° 记录的 2.10 秒拟合方法，将相对 0.35~2.45 秒平移到 74.35~76.45 秒
    fit = residual_motion(t-74, load, tq-74, q, rate)
    mask = (t >= 74.35) & (t <= 76.45)
    return dict(first_imu_s=t[0], last_imu_s=t[-1], samples=len(t), pp_deg=np.ptp(load),
                same_window_pp_deg=np.ptp(load[mask]), fit_start_s=74.35, fit_end_s=76.45,
                rx_seq_gaps=int(np.sum(np.diff(column(tilt, "rx_seq")) != 1)),
                **{key: val for key, val in fit.items() if not key.endswith("_tail_pp_deg")})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    out = parser.parse_args().out
    out.mkdir(parents=True, exist_ok=True)
    text = SOURCE.read_text(encoding="ascii")
    rows, _, totals = read_trace(SOURCE)
    origin = totals["YAW"]["first_us"]
    data = read_run(text, origin)
    board, ranges = summarize(data, totals, origin)
    yaw = heading(data)
    report = analyze(SOURCE, None, out/"tilt.csv")
    report["t0_us"] = origin
    report["raw_samples"] = len(data)
    report["max_raw_gap_s"] = np.diff(column(data, "time_s")).max()
    counters = [list(map(int, r)) for r in re.findall(r"imu_err=(\d+) run_wait=(\d+) log_drop=(\d+)", text)]
    report["counter_delta"] = dict(zip(("imu_err", "run_wait", "log_drop"),
                                       [b-a for a, b in zip(counters[0], counters[-1], strict=True)], strict=True))
    report["roll_cancel_flags"] = int(re.search(r"MPC mode=0 n=0 .*? cancel=(\d+)", text)[1])
    report["roll_motion"] = tail_motion(rows, origin)
    report["yaw_change_at_raw_peak"] = max(yaw, key=lambda p: p["imu_deg"])
    for name, table in (("telemetry", data), ("board", board), ("windows", ranges), ("yaw", yaw)):
        write_table(out/(name+".csv"), table)
    (out/"metrics.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    print("R26", len(data), "RAW,", len(rows), "tilt,", report["roll_motion"]["fitted_hz"], "Hz")


if __name__ == "__main__":
    main()
