"""先复现上游，再在现有三轴模型上隔离关节参考和重新判断的影响，不生成板载固件"""

import argparse
from pathlib import Path
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation

import gimbal_compare as gc
from reproduce_gimbals import ROOT, HOST, verify, check_geometry, geometry_lib, write_rows
from roll_mpc import select_model


# 在独立主机副本的 ROLL 求解入口替换关节误差，恢复原误差后再计分
# 其他两轴继续使用 R26，三个编码器各自使用上一次实际可用的反馈
GEOMETRY = """
            float previous_error = axis->error;
            const float ypr[] = {measurement->yaw, measurement->pitch, measurement->roll};
            const float goal[] = {state->axis[0].target, state->axis[2].target, state->axis[1].target};
            const float enc[] = {motor[0].position, motor[1].position, motor[2].position};
            float load_q[4], target_q[4], frame_q[4], joint_ref[3];
            quaternion_from_euler(ypr, load_q);
            quaternion_from_euler(goal, target_q);
            openbgc_reference(load_q, enc, target_q, frame_q, joint_ref, 1);
            axis->error = gimbal_wrap(joint_ref[1] - motor[i].position);
            gimbal_prepare_roll(state, config, &motor[i], lower, upper, step);
            axis->error = previous_error;"""


def exactly_once(source, old, new):
    if source.count(old) != 1:
        raise ValueError("产品源码已改变，请核对主机对照位置")
    return source.replace(old, new)


def build(sources, out, model_info):
    base = gc.controller(out / "baseline", *model_info)
    yield "R26", base, 0
    yield "V3", base, 2
    original = (ROOT/"src/product/domain/gimbal_control.c").read_text(encoding="utf8")
    ob = sources / "openbgc/src"
    for name in ("IK", "retry", "IK_retry", "rising"):
        folder = out / name
        folder.mkdir(exist_ok=True, parents=True)
        src = original
        options = {}
        if "IK" in name:
            src = exactly_once(src, "            gimbal_prepare_roll(state, config, &motor[i], lower, upper, step);",
                               GEOMETRY)
            src = '#include <Arduino.h>\n#include "moremath.h"\n#include "openbgc_host.h"\n' + src
            options = dict(extra_sources=[HOST/"openbgc_host.c", ob/"axes.c"], extra_includes=[HOST, ob])
        if "retry" in name:
            src = exactly_once(src, "!f->freeze_offset && steady", "steady")
        if name == "rising":
            # 只在同向加速且外部运动显著时重判，继续冻结偏差估计，不强制进入跟随
            src = exactly_once(src, "!f->freeze_offset && steady",
                               "(!f->freeze_offset || (speed >= 15.0f * code && drift * f->previous > 0.0f && "
                               "growth > 0 && f->activity < 0.35f * speed)) && steady")
        copy = folder/"variant.c"
        copy.write_text(src, encoding="utf8")
        yield name, gc.controller(folder, *model_info, control=copy, **options), 2


def recordings(thesis):
    # 调用作者的 100 Hz 解码器，按 thesis 的轴序 X/Y/Z 对应 YAW/PITCH/ROLL
    js = """
    const ids = Array.from({length:10}, (_,i)=>i+1);
    const GS = require(process.argv[1])(ids);
    const opt = GS.applyProfile(GS.defaultConfig(), 'thesis');
    for (const id of ids) {
      const src = new GS.Disturbance.DatasetSource(GS.Disturbance.decodeDataset(id), opt);
      if (src.fs !== 100) throw Error('dataset rate');
      const a = new Float64Array([src.ds.n]);
      process.stdout.write(Buffer.from(a.buffer));
      for (const ch of src.series) process.stdout.write(Buffer.from(ch.buffer));
    }"""
    buf = subprocess.check_output(["node", "-e", js, thesis/"simulator/tests/load.js"])
    data = np.frombuffer(buf, dtype=np.float64)
    for i in range(1, 11):
        n = int(data[0])
        yield i, data[1:1+3*n].reshape(3, n).T
        data = data[1+3*n:]
    if data.size:
        raise ValueError("上游数据长度不一致")


def windows(thesis):
    # 每段起始设为静止零姿态，末端固定三秒，按时间顺序取全部完整六秒窗
    # 仅扰动生成器使用插值，控制器只能看到仿真的本拍观测
    target_ms = np.arange(6001)
    stamps = np.arange(601)*10
    for dataset, ypr in recordings(thesis):
        rotation = Rotation.from_euler("ZYX", ypr)
        for start in range(0, len(ypr)-600, 600):
            rel = rotation[start].inv() * rotation[start:start+601]
            angles = np.unwrap(rel.as_euler("ZYX"), axis=0)
            path = np.column_stack([np.interp(target_ms, stamps, angles[:, i]) for i in (0, 2, 1)])
            base = np.pad(path, ((500, 3000), (0, 0)), mode="edge")
            yield "record", dataset, start//100, np.ascontiguousarray(base), 500, 6500


def scenarios():
    for label, base, start, stop in gc.trajectories():
        yield label, 0, 0, base, start, stop
        if label == "fast":
            altered = base.copy()
            t = np.arange(1, 500)
            altered[start+t] *= ((1-np.cos(np.pi*np.minimum(t/400, 1))) / (1-np.cos(np.pi*t/500)))[:, None]
            yield "fast400", 0, 0, altered, start, stop


def experiment(out, controllers, servo, inputs, plants):
    for label, dataset, offset, base, start, stop in inputs:
        for plant in plants:
            for name, fn, mode in controllers:
                metrics, trace = gc.evaluate(fn, mode, base, start, stop, servo, np.array(gc.PLANTS[plant]), 0, 0)
                if label in ("fast400", "fast") and trace is not None:
                    np.savetxt(out / f"{label}_{plant}_{name}.csv",
                               np.c_[np.arange(len(base))-start, np.rad2deg(base), trace[:, :3], trace[:, 11]][::10],
                               fmt="%.6f", delimiter=",", comments="",
                               header="ms,base_yaw,base_roll,base_pitch,yaw,roll,pitch,stage")
                yield dict(motion=label, dataset=dataset, start_s=offset, plant=plant, mode=name, **metrics)


def randomized(controllers, model, samples, seed):
    """按相同随机种子，对照原 R26、第三版和有条件重判，结果沿用现有三轴模型的口径"""
    for name, fn, _ in controllers:
        if name not in ("V3", "rising"):
            continue
        for row in gc.randomized(fn, model, samples, seed):
            if row["mode"] == "A" and name == "rising":
                continue
            row["mode"] = "R26" if row["mode"] == "A" else name
            yield row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--sources", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--model", type=Path, required=True)
    p.add_argument("--skip-records", action="store_true")
    p.add_argument("--samples", type=int, default=0)
    p.add_argument("--seed", type=int, default=4865)
    args = p.parse_args()
    sources, out = args.sources.resolve(), args.out.resolve()
    verify(sources)
    out.mkdir(exist_ok=True, parents=True)
    check_geometry(geometry_lib(sources / "openbgc/src", out))
    model_info = select_model(args.model, None)
    controllers = list(build(sources, out, model_info))
    servo = np.array([model_info[0], gc.PITCH])
    fixed = list(experiment(out, controllers, servo, scenarios(), ["nominal", "flex"]))
    write_rows(out / "fixed.csv", fixed)
    for row in fixed:
        if row["motion"] == "fast400" and row["plant"] == "nominal":
            print(row["mode"], row.get("roll_rms"), row.get("confirmed"))
    if not args.skip_records:
        rows = list(experiment(out, controllers, servo, windows(sources/"thesis"), ["nominal", "flex"]))
        write_rows(out / "segments.csv", rows)
        print("运动段对照", len(rows))
    if args.samples:
        stress = list(randomized(controllers, model_info[0], args.samples, args.seed))
        write_rows(out / "random.csv", stress)
        print("随机对照", len(stress))


if __name__ == "__main__":
    main()
