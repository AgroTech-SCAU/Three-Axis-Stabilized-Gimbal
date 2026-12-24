"""分别复核 GimbalSim 的 LQG 和本机 10 ms 增量模型的离散最优反馈"""

import argparse
import json
from pathlib import Path
import subprocess

import numpy as np
from scipy.linalg import expm, solve_discrete_are

from reproduce_gimbals import THESIS, pinned
from roll_mpc import RollQP, select_model


def regulator(a, b, q, r):
    p = solve_discrete_are(a, b, q, r)
    k = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)
    assert np.max(np.abs(np.linalg.eigvals(a - b @ k))) < 1
    return k


def estimator(a, c, q, r):
    p = solve_discrete_are(a.T, c.T, q, r)
    gain = np.linalg.solve(r + c @ p @ c.T, c @ p).T
    assert np.max(np.abs(np.linalg.eigvals(a - gain @ c @ a))) < 1
    return gain


def upstream(thesis):
    """固定相同的参考与测量，独立离散化和求解，两套配置逐拍比对原版 JS"""
    pinned(thesis, THESIS, ["simulator/js/core", "simulator/tests"])
    script = """
    const GS = require(process.argv[1])([]);
    const cases = ['thesis', 'simulink'].map(profile => {
      const cfg = GS.defaultConfig();
      GS.applyProfile(cfg, profile);
      const ctrl = GS.CONTROLLERS.lqg.create(cfg.params.lqg, {
        dt: cfg.dt, motorCfg: cfg.motor, limit: .78, rateMax: 18.5
      });
      const rows = Array.from({length: 4096}, (_, i) => {
        const r = .91*Math.sin(i*.009) + .07*Math.cos(i*.12);
        const y = .71*Math.sin((i-24)*.009) + .001*Math.sin(1.23*i);
        return [r, y, ctrl.step(r,y), ...ctrl.xh];
      });
      return {profile, rows, k:ctrl.design.K, gain:ctrl.design.L};
    });
    process.stdout.write(JSON.stringify(cases));
    """
    records = json.loads(subprocess.check_output(["node", "-e", script, thesis.resolve()/"simulator/tests/load.js"]))
    t1, t2 = .002, .0015
    a0 = 1 / (t1*t2)
    flow = expm(.001 * np.array([[-(t1+t2)*a0, -a0/512, 32], [512, 0, 0], [0, 0, 0]]))
    a, b = flow[:2, :2], flow[:2, 2:]
    c = np.array([[0., a0/(512*32)]])
    gain = estimator(a, c, 30000*b@b.T + np.eye(2)*1e-12, np.array([[.01]]))
    results = {}
    for rec in records:
        k = (regulator(a, b, np.eye(2)*1e4, np.array([[1e4]])) if rec["profile"] == "thesis"
             else np.array([[.0045, .0102]]))
        np.testing.assert_allclose(k[0], rec["k"], atol=1e-9, rtol=0)
        np.testing.assert_allclose(gain[:, 0], rec["gain"], atol=1e-9, rtol=0)
        feed = 1 + k[0, 1]/c[0, 1]
        x = np.zeros(2)
        u = limited = 0.
        errors = []
        for ref, y, expected, *state in rec["rows"]:
            limited += min(.0185, max(-.0185, u-limited))
            x = a@x + b[:, 0]*limited
            x += gain[:, 0]*(y-(c@x)[0])
            u = min(.78, max(-.78, feed*ref-(k@x)[0]))
            errors.append([abs(expected-u), np.max(np.abs(x-state))])
        mx = np.max(errors, axis=0)
        np.testing.assert_array_less(mx, 1e-8)
        results[rec["profile"]] = dict(k=k[0].tolist(), gain=gain[:, 0].tolist(), samples=len(errors),
                                       max_command_rad=mx[0], max_state=mx[1])
    return results


def design(model, effort=24., damping=80., tracking=4.):
    """位置增量模型 [Δq, u上拍−q, Δu上拍, 目标−q]，Δu 为决策量"""
    a, b, c, d = model
    v = np.array([a, b, d, 0.])
    system = np.array([v, np.eye(4)[1]-v, np.zeros(4), np.eye(4)[3]-v])
    control = np.array([[b+c], [1-b-c], [1], [-b-c]])
    k = regulator(system, control, np.diag([damping, 0, 0, tracking]), np.array([[effort]]))
    # 以编码器码宽为单位，观测为关节位置，状态为关节位置与单拍位移
    obs_a = np.array([[1-b, a], [-b, a]])
    gain = estimator(obs_a, np.array([[1., 0.]]), np.diag([.02, 1.]), np.array([[1./12]]))
    return -k[0], gain[:, 0]


def generate(folder, model, label, offset):
    """两个控制器共用同一模型和约束，卡尔曼对照仅供主机使用"""
    RollQP(model, 15, damping=60, offset=offset, preview_steps=6).generate(folder, label, direct=True)
    feedback, observer = design(model)

    def vector(name, values):
        terms = ", ".join(f"{x:.9e}f" for x in values)
        return f"static const float {name}[] = {{{terms}}};\n"

    with (folder/"roll_model.h").open("a", encoding="ascii") as out:
        out.write("#define ROLL_COMPARE_REVISION 4\n")
        # 五拍等速参考前馈与 MPC 的无约束首步预报长度相近
        out.write(vector("roll_feedback", [*feedback, 5*feedback[-1]]))
        out.write("#ifdef GIMBAL_ROLL_HOST\n")
        out.write(vector("roll_observer", observer))
        out.write(vector("roll_servo", model))
        out.write("#endif\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--thesis", type=Path, required=True)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--generate", type=Path, help="同时生成台架头文件")
    args = parser.parse_args()
    result = upstream(args.thesis)
    model, label, offset = select_model(args.model, None)
    if args.generate:
        generate(args.generate, model, label, offset)
    k, gain = design(model)
    result["local"] = dict(model=model.tolist(), feedback=k.tolist(), observer=gain.tolist())
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2)+"\n", encoding="utf8")
    print(json.dumps(result, indent=2))
