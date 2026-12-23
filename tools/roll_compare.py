"""同一机械模型和底座轨迹下闭环运行 R26 与生成的 C 求解器，全程不访问硬件"""

import argparse
import csv
import ctypes as ct
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np

from roll_mpc import ROOT, PERIOD, STEP, QUANTUM, LIMIT, N, RollQP, historical, select_model, estimate_offset


def host(directory, notch=False, damped=False, isolate=None, follow=False, *, gimbal=False, compare=False,
         control="src/product/domain/gimbal_control.c", extra_sources=(), extra_includes=()):
    lib = directory / ("roll.dll" if sys.platform == "win32" else "roll.so")
    defines = ("GIMBAL_MANUAL_BENCH GIMBAL_HT_FEEDBACK_PERIOD_MS=10u GIMBAL_HT_RESPONSE_BENCH "
               "GIMBAL_HT_SPEED_314_BENCH GIMBAL_YAW_DAMPING_BENCH GIMBAL_YAW_STIFFNESS_BENCH "
               "GIMBAL_ROLL_DAMPING_BENCH GIMBAL_MPC_SOLVER GIMBAL_ROLL_HOST GIMBAL_ROLL_BUDGET_US=0")
    if notch or damped:
        defines += " GIMBAL_ROLL_NOTCH"
    if damped:
        defines += " GIMBAL_ROLL_RATE_DAMPING"
    if isolate:
        defines += " GIMBAL_ROLL_ONLY_" + isolate.upper()
    if follow:
        defines += " GIMBAL_ROLL_FOLLOW"
    if compare:
        defines += " GIMBAL_ROLL_COMPARE"
    includes = ["src/product/assemble", "src/product/domain", "src/product/service",
                "src/components/device", directory, directory / "inc/public", directory / "inc/private"]
    generated = [] if "#define ROLL_DIRECT " in (directory/"roll_model.h").read_text() else [
        directory/"workspace.c", *sorted((directory/"src").glob("*.c"))]
    sources = ["tools/simulate_roll.c"]
    if gimbal:
        sources.append("tools/simulate_gimbal.c")
    subprocess.run(["gcc", "-std=c11", "-O2", "-shared", "-fPIC", *("-D"+s for s in defines.split()),
                    *("-I"+str(i) for i in [*includes, *extra_includes]), *sources, control, *extra_sources,
                    "src/product/assemble/gimbal_config.c", "src/product/assemble/assemble_roll_mpc.c",
                    *generated, "-lm", "-o", lib],
                   cwd=ROOT, check=True)
    dll = ct.CDLL(str(lib))
    dll.roll_host_start.argtypes = [ct.c_int]
    dll.roll_host_step.argtypes = [ct.c_uint32, *([ct.c_float]*4), ct.c_int, ct.POINTER(ct.c_float)]
    dll.roll_host_base.argtypes = [ct.c_double, ct.c_int, ct.c_int, ct.c_int]
    dll.roll_host_base.restype = ct.c_double
    if follow:
        dll.roll_host_preview.argtypes = [ct.POINTER(ct.c_float)]
        dll.roll_host_preview.restype = None
    return dll


def metrics(t, error, direction, duration=0.5, band=1.0):
    """t 从阶跃或已知底座停止时刻起，误差为目标减实测，单位 s 和度"""
    t, e = np.asarray(t), np.asarray(error)
    if len(t) < 2 or not np.isfinite(e).all() or not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
        raise ValueError("缺少有效时间序列")
    first, settle, reexit = None, None, False
    for ti, ei in zip(t, e, strict=True):
        if ti < 0:
            continue
        if abs(ei) > band:
            first = None
            reexit |= settle is not None
        elif first is None:
            first = ti
        elif ti-first >= duration-1e-9 and settle is None:
            settle = round(float(first)*1000, 3)
    post = e[t >= 0]
    if not len(post):
        raise ValueError("未覆盖事件后观测窗")
    return dict(rmse_deg=float(np.sqrt(np.mean(e**2))), peak_deg=float(np.abs(e).max()),
                overshoot_deg=max(0., float(np.max(-direction*post))) if direction else None,
                settle_ms=settle, reexit=bool(reexit), end_error_deg=float(e[t >= t[-1]-0.2].mean()))


def closed_loop(dll, plant, move, delay, mode, reference=None, resonance=None, small=None, cycles=False, gyro_delay=0,
                profile=None):
    angle, ticks, ramp = move
    if profile is not None and (not ticks or len(profile) != ticks or not np.isfinite(profile).all()):
        raise ValueError("扰动序列与给定拍数不符或包含非有限值")
    a, b, c, d = plant
    q = dq = u = du = last = prev = prev_q = prev_move = 0.
    response = past = 0.
    play = 0.
    rate_history = [0., 0., 0.]
    out = (ct.c_float*7)()
    preview = (ct.c_float*3)() if hasattr(dll, "roll_host_preview") else None
    if not dll.roll_host_start(mode):
        raise ValueError("控制器启动失败")
    # 台架只允许静止 300 ms 后触发，提前建立反馈历史，阶跃首拍也由所选控制器计算
    for i in range(1, 31):
        if (not dll.roll_host_step(i*10000, 0., 0., 0., 0., 0, out) or out[0] != 0.
                  or out[1] != int(mode in (2, 3) and i > 1)):
            raise ValueError("静止预备段异常")
    rows = []
    peak_diff = 0.
    offset = 0.
    for k in range(1, ticks+(247 if small else 151)):
        if profile is not None:
            # 逐拍给仿真对象施加相对底座角，控制器只收到当前反馈
            base = profile[min(k, ticks)-1]
        elif cycles:
            # 从零向负方向出发，整四周期后回零，最后半程方向与 angle 一致
            base = angle*.5*(math.cos(8*math.pi*k/ticks)-1.) if k < ticks else 0.
        elif ticks and not ramp:
            # 五次曲线与原梯形速度的起停不同，控制器看不到轨迹类型和停止时刻
            t = min(1., k/ticks)
            base = angle*t**3*(10.-15.*t+6.*t**2)
        else:
            base = dll.roll_host_base(angle, ticks, ramp, k) if ticks else 0.
        if resonance:
            # 只做灵敏度分析，附加直流增益为 1 的二阶环节，不作为已辨识的结构模型
            freq, rho = resonance
            a1 = 2*rho*math.cos(math.tau*freq*PERIOD)
            past, response = response, a1*response - rho**2*past + (1-a1+rho**2)*q
        else:
            response = q
        roll, target = base+response, 0. if ticks else angle
        encoder = round(q/QUANTUM)*QUANTUM
        rate_history = [(roll-prev)/PERIOD, *rate_history[:2]]
        rate = rate_history[small[1] if small else gyro_delay]
        if not dll.roll_host_step((k+30)*10000, encoder, roll, rate, target, 0, out):
            raise ValueError("控制器未提交")
        request, status, change, iterations, anchor, limited, error_in = out
        drift, stage, freeze = 0., 0, False
        if preview is not None:
            dll.roll_host_preview(preview)
            drift, stage, freeze = preview
        if not math.isfinite(request) or abs(request) > LIMIT+1e-6 or abs(request-anchor) > STEP+1e-6:
            raise ValueError("位置或步幅越界")
        if reference is not None and status == 1:
            if reference.offset and not freeze:
                offset = estimate_offset(offset, anchor, encoder)
            x = np.array([encoder-prev_q, anchor-encoder-offset, prev_move])
            move_py, _ = reference.solve(x, error_in, encoder, anchor, drift=drift)
            peak_diff = max(peak_diff, abs(move_py-change))
        prev, prev_q, prev_move = roll, encoder, request-anchor
        rows.append(((k-ticks if ticks else k-1)*PERIOD, math.degrees(target-roll), math.degrees(roll),
                     math.degrees(request), int(status), int(iterations), int(limited)))
        if preview is not None:
            rows[-1] += (math.degrees(drift), int(stage), int(freeze))
        wire = math.trunc(request/QUANTUM)*QUANTUM
        applied = last if delay else wire
        last = wire
        if small:
            # 迟滞宽度只用于灵敏度分析，保留前一有效位置，不能当成摩擦辨识
            radius = math.radians(small[0])
            play = min(applied+radius, max(applied-radius, play))
            applied = play
        delta_u = applied-u
        dq = a*dq + b*(applied-q) + c*delta_u + d*du
        q += dq
        u, du = applied, delta_u
    z = np.array(rows)
    score = metrics(z[:, 0], z[:, 1], 0 if profile is not None else np.sign(-angle if ticks else angle))
    if small:
        strict = metrics(z[:, 0], z[:, 1], np.sign(angle), band=.2)
        score.update(tight_ms=strict["settle_ms"], tight_reexit=strict["reexit"])
    score["tail_pp_deg"] = float(np.ptp(z[-50:, 2]))
    if preview is not None:
        score.update(preview_ticks=int(sum(z[:, 8] > 0)), follow_ticks=int(sum(z[:, 8] == 4)))
    score.update(max_iter=int(z[:, 5].max()), failures=int(sum(z[:, 4] > 1)), solves=int(sum(z[:, 4] == 1)),
                 limited=int(z[:, 6].sum()), max_diff_codes=peak_diff/QUANTUM if reference is not None else None)
    if ticks:
        score["motion_rmse_deg"] = float(np.sqrt(np.mean(z[:ticks, 1]**2)))
        if cycles:
            score["repeat_rmse_deg"] = float(np.sqrt(np.mean(z[ticks//4:ticks, 1]**2)))
    else:
        score["motion_rmse_deg"] = None
    return score, rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path)
    parser.add_argument("--holdout", type=Path, help="只用单独拟合的留出对象和另一批扰动，不替换控制器模型")
    parser.add_argument("--old", choices=historical(), default="r25_d")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--weight", type=float, required=True)
    parser.add_argument("--damping", type=float, default=10.)
    parser.add_argument("--end-weight", type=float, default=6.)
    parser.add_argument("--iterations", type=int, default=100)
    parser.add_argument("--direct", action="store_true")
    shaping = parser.add_mutually_exclusive_group()
    shaping.add_argument("--notch", action="store_true")
    shaping.add_argument("--damped", action="store_true")
    shaping.add_argument("--isolate", choices=["notch", "rate"], help="单独保留原阻尼版的 Q=0.50 陷波或速率阻尼")
    shaping.add_argument("--follow", type=int, choices=range(1, N+1), help="仅主机验证，外推关节参考的步数")
    suite = parser.add_mutually_exclusive_group()
    suite.add_argument("--sensitivity", action="store_true", help="附加 2.9–3.8 Hz 二阶响应，仅测试新模型的固定底座定位")
    suite.add_argument("--small", action="store_true", help="±1° 定位，扫描指令迟滞与陀螺延迟，另计 ±0.2° 调节时间")
    suite.add_argument("--moving-resonance", action="store_true", help="在运动底座下扫描同一组二阶响应")
    motion = parser.add_mutually_exclusive_group()
    motion.add_argument("--smooth", action="store_true", help="仅比较底座五次曲线，使用另一批幅度和时长")
    motion.add_argument("--cycles", action="store_true", help="连续四次余弦往返，另计后三周期跟随误差")
    parser.add_argument("--gyro-delay-ms", type=int, choices=(0, 10, 20), default=0, help="单独延迟载荷角速率，角度与编码器时标不变")
    parser.add_argument("--cross-check", action="store_true", help="逐拍对比 Python 双精度与 C 单精度首步")
    args = parser.parse_args()
    if (args.smooth or args.cycles) and (args.sensitivity or args.small):
        parser.error("--smooth 和 --cycles 只适用于底座扰动")
    if args.gyro_delay_ms and args.small:
        parser.error("--small 已扫描全部陀螺延迟")
    out = args.out.resolve()
    out.mkdir(exist_ok=True, parents=True)
    model, label, offset = select_model(args.model, args.old)
    damped = args.damped or bool(args.follow)
    qp = RollQP(model, args.weight, args.iterations, args.damping, args.end_weight, offset, args.follow or 0)
    qp.generate(out / "solver", label, args.direct)
    if args.cross_check and args.direct:
        # 限步活跃时双精度参考可能需要更多迭代，仅收紧主机参考，不改变生成的 C 求解器
        qp.solver.update_settings(max_iter=max(1000, args.iterations), eps_abs=1e-7, eps_rel=1e-7)
    dll = host(out / "solver", args.notch, damped or args.isolate, args.isolate, args.follow)
    plants = historical()
    if args.model:
        plants[label] = model
    conditions = [(5, 24), (15, 30), (15, 19), (20, 20), (25, 20), (20, 16)]
    if args.holdout:
        held, _, _ = select_model(args.holdout, None)
        if np.allclose(held, model):
            parser.error("留出对象与控制器模型相同")
        plants = {"holdout": held}
        conditions = [(3, 32), (5, 24), (8, 27), (12, 25), (18, 23), (23, 17)]
    moves = [(math.radians(amp*sign), n, r) for amp, n in
             conditions
             for sign in (-1, 1) for r in (2, 6)]
    moves += [(math.radians(angle), 0, 0) for angle in (-5, 5, 0)]
    if args.smooth:
        moves = [(math.radians(amp*sign), n, 0) for sign in (-1, 1) for amp, n in
                 [(4, 36), (9, 31), (13, 29), (16, 24), (19, 22), (22, 27)]]
    if args.cycles:
        moves = [(math.radians(amp*sign), 4*n, 0) for sign in (-1, 1) for amp, n in
                 [(5, 100), (10, 80), (10, 50), (15, 40), (20, 50), (15, 30)]]
    scores, curves = [], []
    if args.sensitivity or args.small or args.moving_resonance:
        if args.holdout or not args.model:
            parser.error("灵敏度分析需要指定单一 --model，不能用 --holdout")
        plants = {f"{f:.1f}Hz_{r}": model for f in [2.9, 3.3, 3.8] for r in [.94, .963, .978]}
        moves = [m for m in moves if bool(m[1]) == args.moving_resonance and m[0]]
    if args.small:
        plants = {label: model, **plants}
        moves = [(math.radians(angle), 0, 0) for angle in (-1, 1)]
    for name, plant in plants.items():
        resonance = tuple(map(float, name.split("Hz_"))) if "Hz_" in name else None
        for move in moves:
            angle, ticks, ramp = move
            for lag in (0, 1):
                profiles = [(w, n) for w in (0., .2, .3) for n in (0, 1, 2)] if args.small else [None]
                modes = [(2, "B")] if resonance else [(0, "A"), (2, "B")]
                for mode, variant, profile in ((i, v, p) for i, v in modes for p in profiles):
                    check = qp if mode and args.cross_check else None
                    score, trace = closed_loop(dll, plant, move, lag, mode, check, resonance, profile, args.cycles,
                                               args.gyro_delay_ms//10)
                    test = "disturbance" if ticks else "step" if angle else "static"
                    info = dict(source="simulation", plant=name, mode=variant, test=test,
                                angle_deg=round(math.degrees(angle)), move_ms=ticks*10,
                                ramp_ms=ramp*10, delay_ms=lag*10)
                    if profile:
                        info.update(play_deg=profile[0], gyro_delay_ms=profile[1]*10)
                    elif args.gyro_delay_ms:
                        info.update(gyro_delay_ms=args.gyro_delay_ms)
                    scores.append({**info, **score})
                    if name == label or args.holdout or resonance:
                        curves.extend([(*info.values(), *row) for row in trace])
    with (out/"metrics.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=scores[0])
        w.writeheader()
        w.writerows(scores)
    with (out/"timeline.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        extra = ["drift_deg", "preview_stage", "freeze_offset"] if args.follow else []
        w.writerow([*info, "time_s", "error_deg", "roll_deg", "cmd_deg", "status", "iterations", "limited", *extra])
        w.writerows(curves)
    report = dict(source="simulation", nominal=label, model=model.tolist(), weight=args.weight, offset=offset,
                  solver="active-set" if args.direct else "OSQP", notch=args.notch or damped or args.isolate == "notch",
                  damped=damped or args.isolate == "rate", sensitivity=args.sensitivity, small=args.small,
                  preview_steps=qp.preview_steps,
                  moving_resonance=args.moving_resonance, smooth=args.smooth, cycles=args.cycles, isolate=args.isolate,
                  gyro_delay_ms=None if args.small else args.gyro_delay_ms,
                  plants={k: v.tolist() for k, v in plants.items()}, period_s=PERIOD,
                  holdout=str(args.holdout) if args.holdout else None,
                  damping=args.damping, end_weight=args.end_weight,
                  reference_max_iter=qp.solver.settings.max_iter if args.cross_check else None,
                  max_iter=args.iterations, failures=sum(s["failures"] for s in scores),
                  peak_codes=max((s["max_diff_codes"] for s in scores if s["max_diff_codes"] is not None), default=None))
    for test in ("disturbance", "step", "static"):
        for mode in ("A", "B"):
            g = [s for s in scores if s["test"] == test and s["mode"] == mode]
            result = dict(n=len(g), unsettled=sum(s["settle_ms"] is None for s in g),
                          failed=sum(s["failures"] for s in g), reexit=sum(s["reexit"] for s in g))
            if args.small:
                result.update(tight_unsettled=sum(s["tight_ms"] is None for s in g),
                              tight_reexit=sum(s["tight_reexit"] for s in g))
            for field in ("motion_rmse_deg", "repeat_rmse_deg", "rmse_deg", "overshoot_deg", "settle_ms",
                          "peak_deg", "tail_pp_deg", "max_iter", "tight_ms"):
                values = [s[field] for s in g if s.get(field) is not None]
                if values:
                    result[field] = dict(zip(("median", "p95", "worst"), np.percentile(values, [50, 95, 100]).tolist()))
            report[f"{test}_{mode}"] = result
    (out/"summary.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    suite = f"{len(scores)} sensitivity cases" if args.sensitivity or args.small or args.moving_resonance else f"{len(scores)//2} paired cases"
    print(f"{suite}, failures={report['failures']}, max_diff_codes={report['peak_codes']}")
    if report["failures"] or (report["peak_codes"] or 0) > 1:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
