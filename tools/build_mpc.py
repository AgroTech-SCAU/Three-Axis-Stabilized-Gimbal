"""从 EIDE 的 R26 参数派生独立台架构建，只构建，不连接设备"""

import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def build():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", choices=("Debug", "Release"), default="Release")
    for axis in ("roll", "pitch", "yaw"):
        parser.add_argument(f"--{axis}-deg", type=int, choices=(0, 3, 5), default=0, help="台架预设幅值，0 禁止位置预设")
    parser.add_argument("--builder", type=Path)
    args = parser.parse_args()
    os.chdir(ROOT)
    cfg = json.loads((Path("build") / args.source / "builder.params").read_text(encoding="utf-8-sig"))
    required = {"GIMBAL_MANUAL_BENCH", "GIMBAL_HT_FEEDBACK_PERIOD_MS=10u", "GIMBAL_ROLL_DAMPING_BENCH",
                "GIMBAL_YAW_STIFFNESS_BENCH", "GIMBAL_HT_SPEED_314_BENCH", "GIMBAL_YAW_DAMPING_BENCH",
                "GIMBAL_HT_RESPONSE_BENCH", "STM32H723xx"}
    if (Path(cfg["rootDir"]).resolve() != ROOT or not required.issubset(cfg["defines"]) or
            any(x.startswith(("GIMBAL_MPC_", "GIMBAL_BENCH_", "GIMBAL_ROLL_BUDGET_US")) for x in cfg["defines"])):
        raise ValueError("需要本仓库的 R26 手动启动 EIDE 参数，先重新构建所选配置")
    out = Path("build/MpcBench")
    out.mkdir(exist_ok=True)
    cfg.update(target=out.name, outDir=str(out), dumpPath=str(out), buildMode="multhread")
    cfg["env"].update(ConfigName=out.name, OutDir=str(out.resolve()), OutDirBase=str(out),
                      ExecutableName=str(out.resolve() / cfg["name"]))
    cfg["options"].update(beforeBuildTasks=[], afterBuildTasks=[])
    cfg["defines"].extend(["GIMBAL_MPC_BENCH", f"GIMBAL_BENCH_ROLL_DEG={args.roll_deg}",
                           f"GIMBAL_BENCH_PITCH_DEG={args.pitch_deg}", f"GIMBAL_BENCH_YAW_DEG={args.yaw_deg}"])
    sources = {Path(s).as_posix() for s in cfg["sourceList"]}
    for path in sorted(Path("src/product").rglob("*.c")):
        if path.as_posix() not in sources:
            cfg["sourceList"].append(path.as_posix())
    compiler = Path(cfg["toolchainLocation"]) / "bin"
    os.environ["PATH"] = str(compiler) + os.pathsep + os.environ["PATH"]
    builder = args.builder or shutil.which("unify_builder") or (
        Path(cfg["toolchainCfgFile"]).parents[2] / "tools/win32/unify_builder/unify_builder.exe")
    params = out / "builder.params"
    params.write_text(json.dumps(cfg, ensure_ascii=False, indent=2), encoding="utf-8")
    subprocess.run([str(builder), "-p", str(params.resolve())], check=True)


if __name__ == "__main__":
    build()
