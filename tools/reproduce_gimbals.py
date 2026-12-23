"""复现上游三轴仿真与几何计算，只编译主机程序，不读写串口和开发板"""

import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys

import ctypes as ct
import numpy as np
from scipy.spatial.transform import Rotation as Rot

ROOT = Path(__file__).resolve().parents[1]
HOST = ROOT / "tools/gimbal_reference"
THESIS = "ae7a5fb1fed587af8c1e98b2ff26554061d4fff2"
OPENBGC = "524a773bdca5dee63e0fee4a3a7c7e4926ca748d"


def pinned(path, commit, paths):
    def git(*args):
        return subprocess.check_output(["git", "-C", path, *args], text=True).strip()
    if git("rev-parse", "HEAD") != commit or git("diff", "--name-only", commit, "--", *paths):
        raise ValueError(f"核对上游版本及文件 {path} @ {commit}")


def verify(sources):
    pinned(sources / "thesis", THESIS, ["simulator/js/core", "simulator/data", "simulator/tests"])
    pinned(sources / "openbgc", OPENBGC, ["src"])


def node_table(thesis, out):
    """沿用上游脚本和控制参数，保留原始文本中每个指标的精度"""
    tests = thesis / "simulator/tests"
    with (out / "test.txt").open("w", encoding="utf8") as stream:
        subprocess.run(["node", tests / "run.js"], stdout=stream, check=True)
    with (out / "repro.txt").open("w", encoding="utf8") as stream:
        subprocess.run(["node", tests / "reproduce.js", "1,2,3,4,5,6,7,8,9,10", "lqg,pid,nlpid,mpc"],
                       stdout=stream, check=True)


def parse_table(table):
    rows = []
    for line in table.read_text(encoding="utf8").splitlines()[1:]:
        fields = line.split("|")
        name, index = fields[0].rsplit(None, 1)
        row = dict(controller=name.strip(), dataset=int(index))
        for key, raw in zip(("mAh", "yaw_mAh", "pitch_mAh", "roll_mAh", "yaw_J", "pitch_J", "roll_J"),
                            fields[1:], strict=True):
            value, reference = map(float, raw.split()[:2])
            row[key] = value
            row[key + "_table"] = reference
        rows.append(row)
    expected = {(name, i) for i in range(1, 11) for name in ("PID", "NL PID", "MPC", "LQG")}
    if len(rows) != 40 or {(r["controller"], r["dataset"]) for r in rows} != expected:
        raise ValueError("原表应包含四种控制器和十组扰动")
    return rows


def write_rows(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        w = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for row in rows for k in row)), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def geometry_lib(src, out):
    lib = out / ("geometry.dll" if sys.platform == "win32" else "geometry.so")
    subprocess.run(["gcc", "-std=gnu11", "-O2", "-shared", "-fPIC", "-I"+str(HOST), "-I"+str(src),
                    HOST/"openbgc_host.c", src/"axes.c", "-lm", "-o", lib], check=True)
    return lib


def check_geometry(dll, count=4096):
    """以独立的旋转矩阵回代检验 ZXY 轴序，分别调用原工程的两个求解分支"""
    fn = ct.CDLL(str(dll.resolve())).openbgc_reference
    ptr = np.ctypeslib.ndpointer(np.float32, flags="C_CONTIGUOUS")
    fn.argtypes = [ptr] * 5 + [ct.c_int]
    fn.restype = None
    rng = np.random.default_rng(1223)
    base = Rot.random(count, random_state=rng)
    joint, goal = np.deg2rad(rng.uniform(-1, 1, (2, count, 3)) * np.array([115, 75, 75]))
    # 三个正向单轴样本单列报告，不计入随机误差
    goal = np.vstack((goal, np.eye(3) * np.deg2rad(25)))
    joint = np.vstack((joint, np.zeros((3, 3))))
    base = Rot.concatenate([base, Rot.identity(3)])
    q = (base * Rot.from_euler("ZXY", joint)).as_quat(scalar_first=True).astype("f")
    goalref = base * Rot.from_euler("ZXY", goal)
    ref = goalref.as_quat(scalar_first=True).astype("f")
    fb = joint.astype("f")
    result = {}
    for k, name in enumerate(["orthogonal", "universal"]):
        frame, angles = np.empty_like(q), np.empty_like(fb)
        for i in range(len(goal)):
            fn(q[i], fb[i], ref[i], frame[i], angles[i], k)
        reconstructed = Rot.from_quat(frame, scalar_first=True)
        estimate = base * Rot.from_euler("ZXY", angles)
        e = np.rad2deg((estimate.inv() * goalref).magnitude())[:count]
        f = np.rad2deg((base.inv() * reconstructed).magnitude())[:count]
        if not (np.isfinite(e).all() and np.isfinite(f).all()):
            raise ValueError(name)
        result[name] = dict(count=count, max_frame_deg=float(f.max()), max_goal_deg=float(e.max()),
                            median_deg=float(np.median(e)), over_0p001=int((e > .001).sum()),
                            isolated_deg=np.rad2deg(angles[-3:]).astype(float).round(4).tolist())
        print(name, result[name])
    if result["universal"]["over_0p001"] or result["universal"]["max_frame_deg"] > .001:
        raise ValueError("通用解未通过姿态回代")
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--sources", type=Path, required=True, help="含 thesis 与 openbgc 两个检出目录")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--reuse-table", action="store_true", help="使用本次已完成的上游 Node 输出")
    args = p.parse_args()
    verify(args.sources)
    args.out.mkdir(exist_ok=True, parents=True)
    if not args.reuse_table:
        node_table(args.sources / "thesis", args.out)
    if "10 tests passed" not in (args.out / "test.txt").read_text(encoding="utf8"):
        raise ValueError("缺少上游测试通过记录")
    write_rows(args.out / "original.csv", parse_table(args.out / "repro.txt"))
    geo = check_geometry(geometry_lib(args.sources / "openbgc/src", args.out))
    (args.out / "geometry.json").write_text(json.dumps(geo, indent=2)+"\n", encoding="utf8")


if __name__ == "__main__":
    main()
