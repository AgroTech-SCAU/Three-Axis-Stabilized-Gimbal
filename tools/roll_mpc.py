"""ROLL 10 ms 位置伺服辨识、增量 MPC 与 OSQP 生成，无设备访问"""

import argparse
import csv
import json
import math
from pathlib import Path
import re

import numpy as np
import osqp
from scipy import sparse

from analyze_tilt import delta, read_trace

PERIOD = 0.010
STEP = 3.14 * PERIOD
QUANTUM = math.tau / 10000
LIMIT = math.pi / 2
OFFSET_GAIN = 0.02
OFFSET_LIMIT = math.radians(.2)
N, M = 10, 3
ROOT = Path(__file__).resolve().parents[1]


def historical():
    src = (ROOT / "tools/simulate_roll.c").read_text(encoding="utf-8")
    return {name: np.fromstring(values, sep=",") for name, values in
            re.findall(r'\{"(r2\w+)",\s*([0-9., \t\-]+)\}', src)}


def segments(path, request_domain=False):
    """每行用提交前的反馈 q 与随后请求 u 配对，取消使前一拍也失效"""
    if path.suffix.lower() == ".csv":
        # 仅用于历史 USB-CAN 交叉验证，host_s 是主机批次时间
        with path.open(encoding="utf-8-sig") as f:
            records = list(csv.DictReader(f))
        t, q, u = np.array([[float(r[k]) for k in ("host_s", "encoder_deg", "command_deg")]
                            for r in records]).T
        for block in np.split(np.deg2rad(np.c_[q, u]), np.where((np.diff(t) < 0) | (np.diff(t) > 0.015))[0]+1):
            if len(block) >= 4:
                yield block
        return
    rows, _, _ = read_trace(path)
    block, last = [], None
    for r in rows:
        if r["axis"] != 1:
            continue
        gap = last is not None and (delta(r["rx_seq"], last["rx_seq"]) != 1 or
                                    not 5000 <= delta(r["rx_us"], last["rx_us"]) <= 15000)
        if r["previous_cancelled"] and block:
            block.pop()
        if r["previous_cancelled"] or not r["accepted"] or gap:
            if len(block) >= 4:
                yield np.array(block)
            block = []
        if r["accepted"]:
            # 偏差模型与板端历史一致，保留提交前的连续请求，截码误差计入偏差
            u = r["cmd_urad"] * 1e-6
            if not request_domain:
                u = math.trunc(u / QUANTUM) * QUANTUM
            block.append((r["q_urad"] * 1e-6, u))
        last = r
    if len(block) >= 4:
        yield np.array(block)


def identify(blocks):
    rows = []
    for block in blocks:
        q, u = block.T
        dq, du = np.diff(q), np.diff(u)
        rows.append(np.c_[dq[1:-1], (u-q)[2:-1], du[1:-1], du[:-2], dq[2:]])
    if not rows:
        raise ValueError("没有连续的辨识数据")
    data = np.vstack(rows)
    coeff, _, rank, s = np.linalg.lstsq(data[:, :4], data[:, 4], rcond=None)
    if rank != 4 or not np.isfinite(coeff).all():
        raise ValueError(f"设计矩阵秩 {rank}/4，检查目标变化、反馈和指令配对")
    return coeff, dict(samples=len(data), rank=int(rank), condition=float(s[0]/s[-1]))


def estimate_offset(previous, command, position):
    """只用上次请求和本次反馈估计慢变偏差，预测窗内保持该值"""
    return min(OFFSET_LIMIT, max(-OFFSET_LIMIT, previous + OFFSET_GAIN*(command-position-previous)))


def validate(blocks, coeff, horizon, offset=False):
    """仅用窗口前两个历史请求和当前反馈初始化，随后递推，不注入未来测量"""
    a, b, c, d = coeff
    errors = []
    for block in blocks:
        q, u = block.T
        idx = np.arange(2, len(q)-horizon)
        if not len(idx):
            continue
        z = q[idx]
        dz = z - q[idx-1]
        bias = np.zeros_like(q)
        if offset:
            for i in range(1, len(q)):
                bias[i] = estimate_offset(bias[i-1], u[i-1], q[i])
        held = bias[idx]
        for k in range(horizon):
            i = idx + k
            dz = a*dz + b*(u[i]-z-held) + c*(u[i]-u[i-1]) + d*(u[i-1]-u[i-2])
            z = z + dz
        errors.extend(np.rad2deg(z-q[idx+horizon]))
    if not errors or not np.isfinite(errors).all():
        raise ValueError("留出数据不足或模型递推发散")
    return dict(windows=len(errors), rmse_deg=float(np.sqrt(np.mean(np.square(errors)))),
                p95_deg=float(np.percentile(np.abs(errors), 95)))


def fit(train, check, dest, offset=False):
    # 直接核对反馈和请求序列，不受回执、状态打印或导出文件名影响
    seen = set()
    marked = True
    groups = []
    for path in train + check:
        data = path.read_text(encoding="utf-8-sig", errors="replace")
        if "BOOT gimbal-" in data or "SAFE_STOP" in data or re.search(r"\bfault=(?!NONE)\w+", data):
            raise ValueError("试次中出现重启或故障，请拆分并核对有效窗口")
        blocks = list(segments(path, request_domain=offset))
        if not blocks:
            raise ValueError(f"{path} 没有连续的反馈与请求")
        signature = tuple(b.tobytes() for b in blocks)
        if signature in seen:
            raise ValueError("辨识和验证必须使用不同试次")
        seen.add(signature)
        groups.append(blocks)
        marks = re.findall(r"^(?:joint_)?trial,\d+,(\d+),1,-?\d+,-?\d+,-?\d+$", data, re.M)
        if len(marks) != 1 or data.count("TRACE TILT recording") != 1 or path.suffix.lower() == ".csv":
            marked = False
        else:
            samples = [r for r in read_trace(path)[0] if r["axis"] == 1]
            event = int(marks[0])
            marked &= bool(data.count("TRACE end") == 1 and
                           data.index("TRACE TILT recording") < data.index("trial,") < data.index("TRACE count=") and
                           len(blocks) == 1 and len(blocks[0]) == len(samples) and
                           delta(samples[0]["imu_us"], event) <= -200000 and
                           delta(samples[-1]["imu_us"], event) >= 2450000 and
                           all(0 < delta(b["imu_us"], a["imu_us"]) <= 15000
                               for a, b in zip(samples, samples[1:])))
    x, design = identify(block for group in groups[:len(train)] for block in group)
    validation = groups[len(train):]
    blocks = [b for group in validation for b in group]
    cases = dict(new=x, hold=np.zeros(4), **historical())
    if offset:
        cases["uncorrected"] = x
    scores = {str(n*10): {name: validate(blocks, v, n, offset and name == "new")
                          for name, v in cases.items()} for n in (5, 10)}
    poles = np.roots([1, -(1+x[0]-x[1]), x[0]])
    # 每个留出试次都要胜过保持当前位置，避免长记录掩盖某个方向失效
    individual = [{str(n*10): {k: validate(group, cases[k], n, offset and k == "new") for k in ("new", "hold")}
                   for n in (5, 10)} for group in validation]
    useful = max(abs(poles)) < 1 and all(
        s["new"]["rmse_deg"] < s["hold"]["rmse_deg"] for trial in individual for s in trial.values())
    result = dict(model=x.tolist(), train=list(map(str, train)), check=list(map(str, check)),
                  design=design, scores_ms=scores, trials_ms=individual, max_pole=float(max(abs(poles))),
                  predictive=bool(useful), marked=marked, offset=offset,
                  offset_gain=OFFSET_GAIN if offset else 0., offset_limit_rad=OFFSET_LIMIT if offset else 0.,
                  wire_only=any(p.suffix.lower() == ".csv" for p in train+check))
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(dict(design=design, predictive=bool(useful), score100=scores["100"]["new"])))


def preview(path, dest):
    """单次响应按事件后 1.25 s 分开，避免拆分窗口泄漏，仅供仿真和影子求解"""
    rows, _, _ = read_trace(path)
    text = path.read_text(encoding="utf-8-sig")
    markers = re.findall(r"^trial,\d+,(\d+),1,-?\d+,-?\d+,-?\d+$", text, re.M)
    if len(markers) != 1 or "BOOT gimbal-" in text or "SAFE_STOP" in text:
        raise ValueError("需要完整的单次 ROLL 试验")
    ts = np.array([delta(r["ref_us"], int(markers[0])) for r in rows if r["axis"] == 1])
    blocks = list(segments(path))
    if len(blocks) != 1 or len(blocks[0]) != len(ts) or ts[0] > -200000 or ts[-1] < 2450000:
        raise ValueError("试次不连续或未覆盖预期窗口")
    x, design = identify([blocks[0][ts < 1250000]])
    tail = [blocks[0][ts >= 1250000]]
    scores = {str(n*10): {k: validate(tail, coeff, n) for k, coeff in
              dict(new=x, hold=np.zeros(4), **historical()).items()} for n in (5, 10)}
    pole = max(abs(np.roots([1, x[1]-1-x[0], x[0]])))
    useful = pole < 1 and all(s["new"]["rmse_deg"] < s["hold"]["rmse_deg"] for s in scores.values())
    result = dict(model=x.tolist(), design=design, scores_ms=scores, max_pole=float(pole),
                  predictive=bool(useful), marked=False, wire_only=False, preview=str(path), split_us=1250000)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    print(x, "preview", useful, scores["100"]["new"])


def prediction(model):
    """状态 [Δq, u_prev−q, Δu_prev]，把未来角度变化分解为 F x + G ΔU"""
    a, b, c, d = model
    dq, residual, du = np.eye(3+M)[:3]
    q = np.zeros(3+M)
    y = []
    for k in range(N):
        move = np.eye(3+M)[3+k] if k < M else np.zeros_like(q)
        dq = a*dq + b*(residual+move) + c*move + d*du
        residual += move-dq
        du = move
        q = q + dq
        y.append(q)
    y = np.array(y)
    return y[:, :3], y[:, 3:]


class RollQP:
    """增量按标称周期允许的最大步长归一化，板端复用相同常数矩阵"""
    def __init__(self, model, weight, iterations=100, damping=10.0, end_weight=6.0, offset=False, preview_steps=0):
        if not math.isfinite(weight) or weight <= 0:
            raise ValueError("增量权重必须为正")
        self.f, self.g = prediction(model)
        self.offset = offset
        if not math.isfinite(damping) or damping < 0 or not math.isfinite(end_weight) or end_weight <= 0:
            raise ValueError("预测角增量权重或末端误差权重无效")
        # 末段逐渐加重，惩罚预测关节位移的逐拍差，抑制滞后一拍时刹车过晚
        weights = np.linspace(1, end_weight, N)[:, None]
        dg = np.diff(self.g, axis=0, prepend=np.zeros((1, M)))
        df = np.diff(self.f, axis=0, prepend=np.zeros((1, 3)))
        h = self.g.T @ (weights*self.g) + weight*np.eye(M) + damping*dg.T@dg
        self.h = h
        self.linear = self.g.T @ (weights*np.c_[self.f, -np.ones(N)]) + damping*dg.T@np.c_[df, np.zeros(N)]
        if not 0 <= preview_steps <= N:
            raise ValueError("扰动外推步数超出预测时域")
        self.preview_steps = preview_steps
        if preview_steps:
            # 仅改变未来参考，惯性与幅值约束仍在关节坐标下计算
            horizon = np.minimum(np.arange(1, N+1), preview_steps)
            self.linear = np.c_[self.linear, -self.g.T @ (weights[:, 0]*horizon)]
            self.weights = weights[:, 0]
            self.rate_cost = damping*dg.T@df
        a = np.vstack((np.eye(M), np.tril(np.ones((M, M))), self.g))
        self.solver = osqp.OSQP()
        self.solver.setup(P=sparse.csc_matrix(np.triu(h)), q=np.zeros(M), A=sparse.csc_matrix(a),
                          l=-np.ones(len(a)), u=np.ones(len(a)), verbose=False, adaptive_rho=False,
                          warm_starting=False, polishing=False, max_iter=iterations, check_termination=5,
                          eps_abs=1e-4, eps_rel=1e-4)

    def solve(self, x, error, q, base, step=STEP, drift=0.):
        free = self.f @ x + q
        if self.preview_steps:
            # 双精度对照直接构造各拍参考，独立于写给 C 的合并代价矩阵
            target = np.full(N, error, dtype=float)
            target[:self.preview_steps] += np.arange(1, self.preview_steps+1)*drift
            target[self.preview_steps:] = target[self.preview_steps-1]
            linear = (self.g.T @ (self.weights*(self.f @ x-target)) + self.rate_cost @ x) / STEP
        else:
            linear = self.linear @ np.r_[x, error] / STEP
        radius = np.r_[step, np.full(M-1, STEP), np.full(M, LIMIT), np.full(N, LIMIT)]
        centers = np.r_[np.zeros(M), np.full(M, base), free]
        lo, hi = -radius-centers, radius-centers
        lo[M] = max(lo[M], q-3.0-base)
        hi[M] = min(hi[M], q+3.0-base)
        if np.any(lo > hi) or not np.isfinite(np.r_[lo, hi, linear]).all():
            raise ValueError("求解输入非有限或上下限冲突")
        self.solver.update(q=linear, l=lo/STEP, u=hi/STEP)
        sol = self.solver.solve(raise_error=False)
        if sol.info.status_val != 1 or not np.isfinite(sol.x).all():
            raise RuntimeError(sol.info.status)
        return float(sol.x[0]*STEP), sol.info.iter

    def generate(self, directory, tag, direct=False):
        directory.mkdir(parents=True, exist_ok=True)
        # 生成前只使用初始工作区，避免把某次运行的输入带入固件
        if not direct:
            self.solver.codegen(str(directory), parameters="vectors", use_float=True,
                                extension_name=None, force_rewrite=True)
        def matrix(name, values):
            rows = ["    {" + ", ".join(f"{v:.9e}f" for v in row) + "}," for row in values]
            return (f"static const float {name}[{len(values)}][{values.shape[1]}] = {{\n"
                    + "\n".join(rows) + "\n};\n")
        data = ("/* Generated by tools/roll_mpc.py */\n#pragma once\n"
                f'#define ROLL_MODEL_TAG "{tag}"\n#define ROLL_N {N}\n#define ROLL_M {M}\n'
                f'#define ROLL_OFFSET_GAIN {OFFSET_GAIN if self.offset else 0.:.9e}f\n'
                f'#define ROLL_OFFSET_LIMIT {OFFSET_LIMIT:.9e}f\n'
                f'#define ROLL_STEP {STEP:.9e}f\n' + matrix("roll_free", self.f) + matrix("roll_cost", self.linear))
        if self.preview_steps:
            data += f"#define ROLL_PREVIEW_STEPS {self.preview_steps}\n"
        if direct:
            # 预先求出每种自由变量组合的逆，固定分量对应的行列为零
            inverse = []
            for mask in range(1 << M):
                free = [i for i in range(M) if not (mask >> i) & 1]
                h = np.zeros_like(self.h)
                if free:
                    h[np.ix_(free, free)] = np.linalg.inv(self.h[np.ix_(free, free)])
                inverse.extend(h)
            data += "#define ROLL_DIRECT 1\n" + matrix("roll_h", self.h) + matrix("roll_gain", np.array(inverse))
            data += matrix("roll_response", self.g)
        (directory / "roll_model.h").write_text(data, encoding="ascii")


def select_model(path, old):
    if path is None:
        return historical()[old], old, False
    result = json.loads(path.read_text(encoding="utf-8"))
    if not result["predictive"]:
        raise ValueError("模型未优于保持预测或极点不稳定")
    if result.get("offset") and (result["offset_gain"], result["offset_limit_rad"]) != (OFFSET_GAIN, OFFSET_LIMIT):
        raise ValueError("偏差估计参数已改变，请重新进行留出验证")
    label = "wire" if result["wire_only"] else "identified" if result.get("marked") else "archive"
    return np.asarray(result["model"]), "preview" if "preview" in result else label, result.get("offset", False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    fit_p = sub.add_parser("fit")
    fit_p.add_argument("--train", type=Path, nargs="+", required=True)
    fit_p.add_argument("--check", type=Path, nargs="+", required=True)
    fit_p.add_argument("--offset", action="store_true", help="估计并冻结关节请求与反馈间的慢变偏差")
    fit_p.add_argument("--out", type=Path, required=True)
    preview_p = sub.add_parser("preview")
    preview_p.add_argument("log", type=Path)
    preview_p.add_argument("--out", type=Path, required=True)
    gen = sub.add_parser("generate")
    gen.add_argument("--model", type=Path)
    gen.add_argument("--old", choices=historical(), default="r25_d")
    gen.add_argument("--weight", type=float, required=True)
    gen.add_argument("--damping", type=float, default=10.)
    gen.add_argument("--end-weight", type=float, default=6.)
    gen.add_argument("--direct", action="store_true", help="只生成三变量活动集法所需的常数矩阵")
    gen.add_argument("--iterations", type=int, default=100)
    gen.add_argument("--follow", type=int, choices=[6], help="生成独立台架用的六拍参考预报矩阵")
    gen.add_argument("--out", type=Path)
    args = parser.parse_args()
    if args.action == "fit":
        if args.out.resolve() in {p.resolve() for p in args.train + args.check}:
            parser.error("输出不能覆盖原始日志")
        fit(args.train, args.check, args.out, args.offset)
    elif args.action == "preview":
        if args.out.resolve() == args.log.resolve():
            parser.error("输出不能覆盖原始日志")
        preview(args.log, args.out)
    else:
        model, tag, offset = select_model(args.model, args.old)
        if args.follow and not args.direct:
            parser.error("六拍台架使用三变量活动集法，请指定 --direct")
        dest = args.out or ROOT / ("build/roll_follow_qp" if args.follow else "build/roll_qp")
        qp = RollQP(model, args.weight, args.iterations, args.damping, args.end_weight, offset, args.follow or 0)
        qp.generate(dest, tag, args.direct)
        print(tag, model, dest)


if __name__ == "__main__":
    main()
