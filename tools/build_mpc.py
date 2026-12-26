"""从 EIDE 手动启动参数派生独立台架构建，只构建，不连接设备"""

import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
ROLL_BLEND = "GIMBAL_ROLL_BLEND_BENCH"
ROLL_TRACKING = "GIMBAL_ROLL_TRACKING_BENCH"
TILT_LEAD = "GIMBAL_TILT_LEAD_BENCH"


def build():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", choices=("Debug", "Release"), default="Release")
    for axis in ("roll", "pitch", "yaw"):
        parser.add_argument(f"--{axis}-deg", type=int, choices=(0, 1, 3, 5) if axis == "roll" else (0, 3, 5),
                            default=0, help="台架预设幅值，0 禁止位置预设")
    parser.add_argument("--solver", action="store_true", help="编入由 roll_mpc.py 生成的求解器")
    parser.add_argument("--budget-us", type=int, default=0, help="实测预算，0 只允许旁路")
    shaping = parser.add_mutually_exclusive_group()
    shaping.add_argument("--notch", action="store_true", help="复现原 3.3 Hz 宽陷波")
    shaping.add_argument("--damped", action="store_true", help="MPC 内采用窄一些的陷波和双速率阻尼")
    shaping.add_argument("--follow", type=int, choices=[6], help="独立 MpcFollow 台架，保留阻尼并外推六拍")
    shaping.add_argument("--roll-blend", action="store_true", help="独立 RollBlend 手动版，不编入求解器和预设")
    shaping.add_argument("--roll-tracking", action="store_true", help="独立 RollTracking 手动版，横滚超前和带内抑振")
    shaping.add_argument("--tilt-lead", action="store_true", help="独立 TiltLead 手动版，横滚和俯仰持续运动补偿")
    parser.add_argument("--compare", action="store_true", help="单独构建可选 MPC 或 LQR 的 ROLL 跟随台架")
    parser.add_argument("--identify-roll", action="store_true", help="固定底座关节辨识，ROLL 保持接管角，仅允许一次 +1° 平滑预设")
    parser.add_argument("--builder", type=Path)
    args = parser.parse_args()
    standalone = args.roll_blend or args.roll_tracking or args.tilt_lead
    if standalone and any((args.solver, args.identify_roll, args.roll_deg, args.pitch_deg, args.yaw_deg)):
        parser.error("独立跟随版只使用手动启动配置，不能混入求解器、关节辨识或预设")
    if args.compare and not args.follow:
        parser.error("--compare 需要 --solver --follow 6 和 roll_lq.py 生成的同版增益")
    if (args.budget_us or args.notch or args.damped or args.follow) and not args.solver:
        parser.error("时间预算和陷波需要 --solver")
    if args.follow and (args.identify_roll or args.roll_deg or args.pitch_deg or args.yaw_deg):
        parser.error("跟随台架不使用定位预设或关节辨识")
    if args.identify_roll and any((args.roll_deg, args.pitch_deg, args.yaw_deg, args.budget_us)):
        parser.error("关节辨识版不能同时启用载荷角预设或 MPC 输出")
    os.chdir(ROOT)
    cfg = json.loads((Path("build") / args.source / "builder.params").read_text(encoding="utf-8-sig"))
    # 先还原共用的手动启动配置，再按命令行选择横滚控制器，缺一项或重复的配置仍由下方校验拒绝
    if ROLL_BLEND in cfg["defines"] and ROLL_TRACKING in cfg["defines"]:
        cfg["defines"].remove(ROLL_BLEND)
        cfg["defines"].remove(ROLL_TRACKING)
    required = {"GIMBAL_MANUAL_BENCH", "GIMBAL_HT_FEEDBACK_PERIOD_MS=10u", "GIMBAL_ROLL_DAMPING_BENCH",
                "GIMBAL_YAW_STIFFNESS_BENCH", "GIMBAL_HT_SPEED_314_BENCH", "GIMBAL_YAW_DAMPING_BENCH",
                "GIMBAL_HT_RESPONSE_BENCH", "STM32H723xx"}
    if (Path(cfg["rootDir"]).resolve() != ROOT or not required.issubset(cfg["defines"]) or
            any(x.startswith(("GIMBAL_MPC_", "GIMBAL_BENCH_", "GIMBAL_ROLL_BUDGET_US",
                              "GIMBAL_ROLL_NOTCH", "GIMBAL_ROLL_RATE_DAMPING", "GIMBAL_ROLL_IDENTIFY",
                              "GIMBAL_ROLL_FOLLOW", "GIMBAL_ROLL_COMPARE", ROLL_BLEND, ROLL_TRACKING,
                              "GIMBAL_ROLL_BASELINE", "GIMBAL_ROLL_HOST", TILT_LEAD, "GIMBAL_ROLL_SETTLE_BENCH"))
                for x in cfg["defines"])):
        raise ValueError("需要本仓库的手动启动 EIDE 参数，先重新构建所选配置")
    out = Path("build") / ("RollCompare" if args.compare else "MpcFollow" if args.follow else "MpcBench")
    if standalone:
        profile = "TiltLead" if args.tilt_lead else "RollTracking" if args.roll_tracking else "RollBlend"
        out = Path("build") / (profile + args.source)
    out.mkdir(exist_ok=True)
    cfg.update(target=out.name, outDir=str(out), dumpPath=str(out), buildMode="multhread")
    cfg["env"].update(ConfigName=out.name, OutDir=str(out.resolve()), OutDirBase=str(out),
                      ExecutableName=str(out.resolve() / cfg["name"]))
    cfg["options"].update(beforeBuildTasks=[], afterBuildTasks=[])
    if standalone:
        cfg["defines"].append(ROLL_BLEND)
        if args.roll_tracking or args.tilt_lead:
            cfg["defines"].append(ROLL_TRACKING)
        if args.tilt_lead:
            cfg["defines"].append(TILT_LEAD)
    else:
        cfg["defines"].extend(["GIMBAL_MPC_BENCH", f"GIMBAL_BENCH_ROLL_DEG={args.roll_deg}",
                               f"GIMBAL_BENCH_PITCH_DEG={args.pitch_deg}", f"GIMBAL_BENCH_YAW_DEG={args.yaw_deg}"])
    if args.identify_roll:
        cfg["defines"].append("GIMBAL_ROLL_IDENTIFY")
    sources = {Path(s).as_posix() for s in cfg["sourceList"]}
    for path in sorted(Path("src/product").rglob("*.c")):
        if path.as_posix() not in sources:
            cfg["sourceList"].append(path.as_posix())
    if args.solver:
        gen = Path("build") / ("roll_compare_qp" if args.compare else "roll_follow_qp" if args.follow else "roll_qp")
        if not (gen / "roll_model.h").is_file():
            raise ValueError("缺少模型或求解器")
        header = (gen / "roll_model.h").read_text(encoding="ascii")
        if args.compare:
            if "#define ROLL_COMPARE_REVISION 4" not in header.splitlines():
                raise ValueError("对照台架需要 roll_lq.py 生成的同版增益")
            cfg["defines"].append("GIMBAL_ROLL_COMPARE")
        elif "ROLL_COMPARE_REVISION" in header:
            raise ValueError("对照台架矩阵不能混入原构建")
        if "#define ROLL_OFFSET_GAIN " not in header:
            raise ValueError("旧版模型头缺少偏差参数，请用 roll_mpc.py 重新生成")
        if args.follow:
            if (f"#define ROLL_PREVIEW_STEPS {args.follow}" not in header.splitlines()
                    or "#define ROLL_DIRECT 1" not in header.splitlines()):
                raise ValueError("跟随版需要匹配的六拍活动集矩阵")
            cfg["defines"].append(f"GIMBAL_ROLL_FOLLOW={args.follow}")
        elif "#define ROLL_PREVIEW_STEPS " in header:
            raise ValueError("普通台架不能使用跟随版矩阵")
        if args.budget_us < 0 or (args.budget_us and '#define ROLL_MODEL_TAG "identified"' not in header):
            raise ValueError("实机闭环需要通过留出验证的新机构板载模型和实际预算")
        cfg["defines"].extend(["GIMBAL_MPC_SOLVER", f"GIMBAL_ROLL_BUDGET_US={args.budget_us}u"])
        if args.notch or args.damped or args.follow:
            cfg["defines"].append("GIMBAL_ROLL_NOTCH")
        if args.damped or args.follow:
            cfg["defines"].append("GIMBAL_ROLL_RATE_DAMPING")
        cfg["incDirs"].append(gen.as_posix())
        if "#define ROLL_DIRECT " not in header:
            cfg["incDirs"].extend(p.as_posix() for p in (gen / "inc/public", gen / "inc/private"))
            cfg["sourceList"].extend(p.as_posix() for p in [gen / "workspace.c", *sorted((gen / "src").glob("*.c"))])
    compiler = Path(cfg["toolchainLocation"]) / "bin"
    os.environ["PATH"] = str(compiler) + os.pathsep + os.environ["PATH"]
    builder = args.builder or shutil.which("unify_builder") or (
        Path(cfg["toolchainCfgFile"]).parents[2] / "tools/win32/unify_builder/unify_builder.exe")
    params = out / "builder.params"
    params.write_text(json.dumps(cfg, ensure_ascii=False, indent=2), encoding="utf-8")
    subprocess.run([str(builder), "-p", str(params.resolve())], check=True)


if __name__ == "__main__":
    build()
