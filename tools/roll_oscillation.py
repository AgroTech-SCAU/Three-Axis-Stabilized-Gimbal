"""从两次独立的 R26 记录分解横滚振荡，角度用度，按设备时标计算"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.integrate import cumulative_trapezoid

from analyze_tilt import delta, read_trace
from roll_trials import marker, residual_motion

DATA = Path(__file__).resolve().parents[1] / "docs/data"
STEP = DATA / "roll-r26-plus5.log"
FINAL = DATA / "r26-final/session.log"


def samples(path):
    rows, _, totals = read_trace(path)
    roll = [r for r in rows if r["axis"] == 1]
    if path == FINAL:
        # 只取人工压住前已观察到的持续振荡，接管角为相对零位
        origin = totals["YAW"]["first_us"] + 74_000_000
        goal = np.zeros(len(roll))
    else:
        meta = marker(path.read_text(encoding="utf-8-sig"))
        origin = meta["event_us"]
        goal = np.array([meta["target_deg"] if delta(r["ref_us"], origin) >= 0
                         else meta["start_deg"] for r in roll])

    def time(key):
        return np.array([delta(r[key + "_us"], origin) for r in roll]) * 1e-6

    def deg(key):
        return np.rad2deg(np.array([r[key] for r in roll]) * 1e-6)

    t, tq, ref = time("imu"), time("rx"), time("ref")
    err = deg("error_urad")
    return dict(t=t, tq=tq, ref=ref, q=deg("q_urad"), y=goal-err, v=deg("rate_urads"),
                u=deg("cmd_urad"), e=err, rows=roll)


def harmonic(t, x, hz):
    sel = (t >= .35) & (t <= 2.45)
    phase = t[sel]*2*np.pi*hz
    design = np.column_stack((np.ones_like(phase), t[sel], np.cos(phase), -np.sin(phase)))
    c = np.linalg.lstsq(design, x[sel], rcond=None)[0]
    return c[2] + 1j*c[3]


def acceleration_check():
    """联测的低频原始帧只作方向核对，不能重建每一次 Mahony 更新"""
    data = samples(FINAL)
    t = data["t"]
    origin = data["rows"][0]["imu_us"] - round(t[0]*1e6)
    with FINAL.open(encoding="utf-8-sig") as stream:
        raw = csv.DictReader(line for line in stream if line.startswith("imu,"))
        rows = [r for r in raw if r["valid"] == r["calibrated"] == "1"
                and 350000 <= delta(int(r["gyro_us"]), origin) <= 2450000]
    ts = np.array([delta(int(r["gyro_us"]), origin) for r in rows])*1e-6
    age = np.array([delta(int(r["gyro_us"]), int(r["acc_us"])) for r in rows])
    ax, ay, az, roll, pitch = np.array([[float(r[k]) for k in ("ax", "ay", "az", "roll", "pitch")]
                                        for r in rows]).T
    norm = np.sqrt(ax*ax + ay*ay + az*az)
    trusted = (abs(norm-9.80665) <= 1.5) & (age >= 0) & (age <= 20000)
    # 将加速度方向与重力预测的叉积映射到横滚欧拉角速率，使用固件默认比例增益 2
    correction = 2*np.rad2deg((ay*np.cos(roll)-az*np.sin(roll))/(norm*np.cos(pitch)))
    observed = np.interp(ts, t, np.gradient(data["y"], t)-data["v"])
    return dict(samples=len(rows), norm_min_mps2=norm.min(), norm_max_mps2=norm.max(),
                within_window=int(trusted.sum()), correlation=np.corrcoef(trusted*correction, observed)[0, 1])


def summary(t, tq, ref, q, y, v, u, e, rows):
    first, last = np.flatnonzero((t >= .35) & (t <= 2.45))[[0, -1]]
    part = rows[first-1:last+1]
    if first < 1 or any(not r["accepted"] or r["limited"] or r["previous_cancelled"] for r in part):
        raise ValueError("拟合窗含拒绝、限步或取消，不能使用未饱和外环公式")
    if any(delta(b["rx_seq"], a["rx_seq"]) != 1 for a, b in zip(part, part[1:])):
        raise ValueError("拟合窗内缺反馈")
    result = residual_motion(t, y, tq, q, v)
    hz = result["fitted_hz"]
    g = cumulative_trapezoid(v, t, initial=0.)
    dead = np.sign(e)*np.maximum(np.abs(e)-.2, 0.)
    # 小倾角时取 ROLL 对角雅可比为 1，用实际提交间隔和前一拍命令逐点校核
    alpha = np.diff(ref)/(.020 + np.diff(ref))
    replay = u[:-1] + alpha*(q[1:] + dead[1:] - .012*v[1:] - u[:-1])
    win = slice(first-1, last)
    diff = (replay-u[1:])[win]
    Q, Y, V, G, U, E = (harmonic(ts, series, hz) for ts, series in
                        [(tq, q), (t, y), (t, v), (t, g), (ref, u), (t, dead)])
    # 这是同一记录的谐波平衡核对，不能把闭环通道比当成独立测得的开环传递函数
    filt = 1/(3 - 2*np.exp(-2j*np.pi*hz*.01))
    inner = filt*(Q/U)/(1-filt*(Q/U))
    loop = inner*(-E + .012*V)/Q
    gyro_only = inner*(-E/Y*G + .012*V)/Q
    result.update(samples=int(last-first+1), max_gap_ms=np.diff(ref)[win].max()*1000,
                  max_abs_skew_ms=np.abs(t-tq)[first:last+1].max()*1000,
                  command_rmse_deg=np.sqrt(np.mean(diff**2)), command_max_deg=np.max(abs(diff)),
                  encoder_vs_cmd_deg=np.angle(Q/U, deg=True), fusion_vs_gyro_deg=np.angle(Y/G, deg=True),
                  goal_filter_deg=np.angle(filt, deg=True), loop_gain=abs(loop), loop_deg=np.angle(loop, deg=True),
                  gyro_only_gain=abs(gyro_only), gyro_only_deg=np.angle(gyro_only, deg=True))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    results = {p.relative_to(DATA).as_posix(): summary(**samples(p)) for p in (STEP, FINAL)}
    results["acceleration_check"] = acceleration_check()
    text = json.dumps(results, ensure_ascii=False, indent=2, allow_nan=False)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text+"\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
