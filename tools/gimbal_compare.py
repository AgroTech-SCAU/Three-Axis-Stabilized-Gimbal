"""三轴闭环对照，调用产品 C 控制器，全部轨迹和故障仅在主机内存中生成"""

import argparse
import csv
import ctypes as ct
from pathlib import Path

import numpy as np

from roll_compare import host
from roll_mpc import RollQP, select_model

# PITCH 取历史 R26 第一段 USB-CAN 拟合，另一组用六拍首版动态记录检查模型依赖
PITCH = [.55557954, .00808275, .23583162, .19078859]
MOTION = [[.28440669, .01454132, .67556418, .01929422],
          [.53322422, .01236493, .18941045, .19044690]]
# 偏航惯量、摩擦、时滞和横滚附加结构极点半径，非本机辨识值
PLANTS = {"nominal": [.065, .045, 12.5, 0.], "light": [.045, .015, 0., 0.],
          "heavy": [.090, .075, 12.5, 0.], "flex": [.065, .045, 12.5, .963]}


def trajectories():
    """所有输入均从静止开始，末端定住 3 s，停止时刻只用于评分"""
    for name, angles, hz, duration in (
        ("rest", (0, 0, 0), 0, 1.),
        ("yaw", (60, 0, 0), .85, 10.),
        ("pitch", (0, 35, 0), .60, 8.),
        ("roll", (0, 0, 35), .60, 8.),
        ("turn", (30, 15, 25), 0, .70),
        ("circle", (35, 18, 25), .45, 10.),
        ("swing", (60, 22, 35), .60, 10.),
        ("brake", (45, 20, 30), .78, 8.),
        ("fast", (60, 26, 40), .90, 10.),
        ("wide", (85, 30, 55), .52, 10.),
    ):
        start = 500
        stop = start + round(duration * 1000)
        t = np.clip((np.arange(stop + 3001)-start)*.001, 0, duration)
        if hz:
            # 三个方向错相，急停组在有速度时定住，其他组在 0.5 s 内平滑减速
            phase = 2*np.pi*hz*t[:, None] + [0, np.pi/2, np.pi/6]
            envelope = np.minimum(1, t/.5)
            if name != "brake":
                envelope = np.minimum(envelope, (duration-t)/.5)
            shape = (.5-.5*np.cos(np.pi*envelope[:, None]))*np.sin(phase)
        else:
            s = t[:, None]/duration
            shape = s**3*(10-15*s+6*s**2)
        # 表中角度按 YAW、PITCH、ROLL 给定，主机接口按电机轴编号传递
        base = np.deg2rad(shape * angles)[:, [0, 2, 1]].copy()
        yield name, base, start, stop


def controller(folder, model, label, offset, **host_options):
    folder.mkdir(parents=True, exist_ok=True)
    if host_options.get("compare"):
        from roll_lq import generate
        generate(folder, model, label, offset)
    else:
        RollQP(model, 15, damping=60, offset=offset, preview_steps=6).generate(folder, label, direct=True)
    dll = host(folder, damped=True, follow=True, gimbal=True, **host_options)
    return bind(dll)


def bind(dll):
    matrix = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS", ndim=2)
    servo = np.ctypeslib.ndpointer(dtype=np.float64, shape=(2, 4), flags="C_CONTIGUOUS")
    plant = np.ctypeslib.ndpointer(dtype=np.float64, shape=(4,), flags="C_CONTIGUOUS")
    fn = dll.gimbal_host_run
    fn.argtypes = [ct.c_int, ct.c_int, matrix, servo, plant, ct.c_int, ct.c_int, matrix]
    fn.restype = ct.c_int
    return fn


def evaluate(fn, mode, base, start, stop, servo, plant, delay, gyro_ms):
    if base.shape[1:] != (3,) or delay not in (0, 1) or not 0 <= gyro_ms <= 20:
        raise ValueError("底座输入或时延超出主机模型范围")
    out = np.zeros((len(base), 13))
    status = fn(mode, len(base), base, servo, plant, delay, gyro_ms, out)
    if status < 0 or not np.isfinite(out).all():
        raise RuntimeError(f"控制器启动失败、非有限数或命令越界 {status}")
    if status:
        return dict(status=status, exit_ms=int(out[0, 0]), **dict(zip(
            ("exit_yaw", "exit_roll", "exit_pitch"), np.rad2deg(out[0, 3:6])))), None
    out[:, :9] = np.rad2deg(out[:, :9])
    active = out[:, 10] == 1
    record = dict(status=0, solves=int(active.sum()), fallback=int((out[:, 10] > 1).sum()),
                  confirmed=int(((out[:, 11] == 4) & active).sum()), max_iter=int(out[:, 12].max()))
    if mode in (2, 3, 4) and not record["fallback"] and record["solves"] != (len(base)-1)//10 - 1:
        raise RuntimeError("六拍版未按每帧新反馈求解，检查调度或模式")
    for i, axis in enumerate(("yaw", "roll", "pitch")):
        error = out[:, i]
        post = error[stop:]
        # 停后峰值包含尚未补完的跟随误差，反向峰值单独按停下时误差的对侧计
        record.update({axis+"_rms": float(np.sqrt(np.mean(error[start:stop]**2))),
                       axis+"_peak": float(np.abs(error[start:stop]).max()),
                       axis+"_post": float(np.abs(post).max()),
                       axis+"_reverse": max(0., float(np.max(-np.sign(post[0])*post))),
                       axis+"_tail": float(np.ptp(post[-500:])),
                       axis+"_residual": float(np.abs(post[-500:]).max()),
                       axis+"_joint": float(np.abs(out[:, 3+i]).max()),
                       axis+"_limited": int(((out[:, 9].astype(int) >> i) & 1).sum())})
    return record, out


def suite(fn, model, folder):
    for name, base, start, stop in trajectories():
        for side in ([1] if name == "rest" else [-1, 1]):
            # 关于纵向竖直平面镜像，保持 PITCH 方向
            path = base * [side, side, 1]
            for label, coeff in PLANTS.items():
                for motors, servo in (("joint", [model, PITCH]), ("motion", MOTION)):
                    for delay, gyro in ((0, 0), (1, 0), (0, 10), (1, 20)):
                        trace = []
                        for mode in (0, 2):
                            score, data = evaluate(fn, mode, path, start, stop, np.array(servo),
                                                   np.array(coeff), delay, gyro)
                            if name == "rest" and (data is None or score["confirmed"] or score["roll_peak"] > .01):
                                raise RuntimeError("静止误触发或漂移")
                            if name in ("yaw", "pitch") and data is not None and mode == 2 and trace[0] is not None:
                                if not np.array_equal(trace[0][:, [6, 8]], data[:, [6, 8]]):
                                    raise RuntimeError("无横滚输入时另两轴指令不一致")
                            trace.append(data)
                            yield dict(motion=name, side=side, plant=label, motors=motors, delay=delay,
                                       gyro_ms=gyro, mode="A" if mode == 0 else "B", **score)
                        if (label, motors, side, delay, gyro) == ("nominal", "joint", 1, 0, 0) and all(t is not None for t in trace):
                            columns = "yaw,roll,pitch,qy,qr,qp,uy,ur,up,limited,status,stage,iter".split(",")
                            header = ["ms", "base_yaw", "base_roll", "base_pitch"]
                            header.extend(m+"_"+k for m in ("A", "B") for k in columns)
                            np.savetxt(folder/(name+".csv"), np.c_[np.arange(len(base))-stop,
                                       np.rad2deg(path), *trace][::5], fmt="%.6f", delimiter=",",
                                       header=",".join(header), comments="")


def disturbances(model, count, seed):
    """固定随机种子重放六秒组合运动，四分之一的轨迹在仍有速度时定住"""
    rng = np.random.default_rng(seed)
    t = np.clip((np.arange(9501)-500)*.001, 0, 6)
    for i in range(count):
        hz = rng.uniform(.3, 1.05)
        amp = np.deg2rad([rng.uniform(15, 60), rng.uniform(15, 40), rng.uniform(10, 26)])
        phase = rng.uniform(-1, 1, 3)
        ramp = rng.uniform(.25, .8)
        envelope = np.minimum(1, t/ramp)
        if i % 4:
            envelope = np.minimum(envelope, (6-t)/ramp)
        base = amp*(.5-.5*np.cos(np.pi*envelope[:, None]))*np.sin(2*np.pi*hz*t[:, None]+phase)
        plant = np.array([rng.uniform(.045, .09), rng.uniform(.015, .075), rng.uniform(0, 12.5), 0.])
        delay = int(rng.integers(0, 2))
        gyro = int(rng.integers(0, 21))
        ratio = rng.uniform()
        servo = ratio*np.array([model, PITCH]) + (1-ratio)*np.array(MOTION)
        for kind, radius in (("rigid", 0.), ("flex", rng.uniform(.94, .978))):
            plant[3] = radius
            case = dict(motion="random_" + kind, sample=i, seed=seed, abrupt=int(i % 4 == 0),
                        hz=hz, radius=radius, delay=delay, gyro_ms=gyro)
            yield case, (base, 500, 6500, servo, plant.copy(), delay, gyro)


def randomized(fn, model, count, seed):
    for case, inputs in disturbances(model, count, seed):
        for mode in (0, 2):
            score, _ = evaluate(fn, mode, *inputs)
            yield dict(**case, mode="A" if mode == 0 else "B", **score)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--samples", type=int, default=0, help="附加的随机三轴轨迹数量")
    p.add_argument("--seed", type=int, default=724)
    args = p.parse_args()
    model, label, offset = select_model(args.model, None)
    run = controller(args.out.resolve() / "solver", model, label, offset)
    rows = list(suite(run, model, args.out))
    rows.extend(randomized(run, model, args.samples, args.seed))
    with (args.out/"metrics.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        writer.writerows(rows)
    for name in dict.fromkeys(x["motion"] for x in rows):
        pairs = [(a, b) for a, b in zip(rows[::2], rows[1::2]) if a["motion"] == name]
        for group, data in zip(("A", "B"), zip(*pairs)):
            failed = [r["status"] for r in data if r["status"]]
            if failed:
                print(name, group, "提前退出", {s: failed.count(s) for s in set(failed)})
        if any(b.get("fallback") for _, b in pairs):
            print(name, "MPC 回退", sum(b.get("fallback", 0) for _, b in pairs))
        valid = [(a, b) for a, b in pairs if not a["status"] and not b["status"] and not b["fallback"]]
        if valid:
            m = np.array([[a["roll_rms"], b["roll_rms"], b["roll_reverse"]-a["roll_reverse"],
                           b["roll_tail"], b["confirmed"]] for a, b in valid])
            print(f"{name} {len(valid)}/{len(pairs)}  ROLL RMSE {np.median(m[:,0]):.3f} -> {np.median(m[:,1]):.3f}  "
                  f"lower {sum(m[:,1]<m[:,0])}  max extra reverse {m[:,2].max():.3f}  max tail {m[:,3].max():.3f}  "
                  f"confirmed {sum(m[:,4]>0)}")
        else:
            print(name, "0 complete pairs", len(pairs))


if __name__ == "__main__":
    main()
