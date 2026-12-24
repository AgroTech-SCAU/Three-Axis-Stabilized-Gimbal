# 三轴增稳开源方案复现与本机对照

[后续的 LQG 复核和四组对照](roll-compare.md) 分开报告上游算法的数值一致性和本机模型的跟随表现

**保留 R26 作为日常版本，六拍 MPC 的有条件重试只在主机验证**　它能改善部分起步失败，实录扰动中误差较大的片段仍落后于 R26，个别附加结构响应的工况还会增加回摆

[上游仿真表](data/open-gimbal/original.csv) · [实录与随机对照汇总](data/open-gimbal/summary.csv) · [固定工况明细](data/open-gimbal/fixed.csv) · [第三版实机记录](mpc.md#第三版动态实测)

## 上游复现

| 项目与固定版本 | 本轮实际执行 | 迁移限制 |
| --- | --- | --- |
| [三轴相机稳定器论文与 GimbalSim](https://github.com/ptymek/3-Axis-Camera-Gimbal-Thesis/tree/ae7a5fb1fed587af8c1e98b2ff26554061d4fff2) | 上游 10 项测试，4 种控制器各跑完 10 组实录扰动，另运行 3 个原生 Simulink 模型的短窗 | 直接使用底座姿态，控制周期和电机模型均与本机不同 |
| [OpenBGC](https://github.com/balrog-kun/openbgc/tree/524a773bdca5dee63e0fee4a3a7c7e4926ca748d) | 编译原始 [axes.c](https://github.com/balrog-kun/openbgc/blob/524a773bdca5dee63e0fee4a3a7c7e4926ca748d/src/axes.c#L369-L405)，用单个载荷 IMU 和三轴编码器推算底座，回代两种关节逆解 | 仅复现几何部分，原电机驱动和整套闭环均未移植 |
| [YunTai Project](https://github.com/Aoaoyuan/YunTai_Project/tree/17907a29c220a16feab082dd6ddeafa1a6919e91) | 主机编译[原控制函数](https://github.com/Aoaoyuan/YunTai_Project/blob/17907a29c220a16feab082dd6ddeafa1a6919e91/Applications/Src/motor_control.c#L478-L627)，核对 6 组静态输入输出 | 2 ms 速度控制，任务层再做[限位和速度下发](https://github.com/Aoaoyuan/YunTai_Project/blob/17907a29c220a16feab082dd6ddeafa1a6919e91/Core/Src/app_freertos.c#L454-L463)，本机高擎使用 10 ms 位置接口 |

另查阅 [EvvGC](https://github.com/EvvGC/Firmware/tree/7096831fe6df17de17e4be25b39decd531292781)、[ESP32-Gimbal](https://github.com/Visaging/ESP32-Gimbal/blob/26f2d3f4020e9408b065b66954b9f42f5902f8f8/Firmware/main_ino/main_ino.ino) 和 [Airborne Gimbal MPC-DS](https://github.com/Awilonk/airborne-gimbal-mpc-ds)，前两项的无刷驱动方式与本机有差异，最后一项实验控制器为双轴，未计入三轴复现结果

### 原控制器对照

[原始复现脚本](https://github.com/ptymek/3-Axis-Camera-Gimbal-Thesis/blob/ae7a5fb1fed587af8c1e98b2ff26554061d4fff2/simulator/tests/reproduce.js) 使用 `simulink` 配置，三轴按 ZYX 转换，X 为横滚，Y 为俯仰，Z 为偏航，目标俯仰 −45°，底座数据以 100 Hz 保持，电机速度上限 18.5 rad/s，MPC 的采样周期为 2 ms，预测 20 步、控制 3 步

下表为 10 个数据集各自运行后取中位数，J 是目标关节角与模拟关节角之差的平方时间积分，单位 rad²·s，受片段时长和机械限幅影响，电荷量为模型估算

| GimbalSim 控制器 | YAW J | PITCH J | ROLL J | 电荷量 mAh |
| --- | ---: | ---: | ---: | ---: |
| PID | 0.00490 | 0.00926 | 485.114 | 234.08 |
| 非线性 PID | 0.00544 | 0.00965 | 484.946 | 246.02 |
| LQG | 0.00212 | 0.00800 | 295.097 | 235.28 |
| MPC | 0.00231 | 0.00847 | 295.211 | 239.91 |

按脚本输出精度，MPC 的 ROLL J 在 10 组中有 9 组小于 PID，未出现小于 LQG 的一组，不能由此推断更换控制器就能解决本机的跟随问题

[原生短窗结果](data/open-gimbal/native.csv) 来自 MATLAB R2024b，直接运行作者的 `MPC.slx`、`PID.slx` 和 `LQR.slx`，读取第 1 组扰动前 2 s，三项均运行到终点，完整首组的 LQR 批处理耗时较长，已停止且未采用其部分结果

上游有四套 MPC Designer 会话，本次选用 [MPCDesignerSession_020220.mat](https://github.com/ptymek/3-Axis-Camera-Gimbal-Thesis/tree/ae7a5fb1fed587af8c1e98b2ff26554061d4fff2/src/data/mpc_sessions)，采样周期 1 ms，预测 10 步、控制 2 步，未确认它是论文最终定稿所用会话，不能将 GimbalSim 的 40 组输出当作原生模型的长时结果

### 单 IMU 与编码器

使用独立的 SciPy 旋转计算生成 4096 组可达姿态，底座任意，当前与目标关节分别在 ±115°、±75°、±75° 内随机取值，采用理想同轴安装、同步无噪声输入

- [几何复核](data/open-gimbal/geometry.json) 中底座反算的最大角差为 0.000019°，通用关节逆解回代的最大姿态角差为 0.000087°，仅代表数值精度
- 对本机外 Z、中 X、内 Y 的正方向定义，OpenBGC 的[正交快捷分支](https://github.com/balrog-kun/openbgc/blob/524a773bdca5dee63e0fee4a3a7c7e4926ca748d/src/axes.c#L631-L682) 将单独的内轴 +25° 目标算为 −25°，通用分支返回 +25°，后续仅采用通用分支
- [YunTai 函数复核](data/open-gimbal/yuntai.csv) 中连续两拍保持 +1° 误差，第二拍 YAW、ROLL、PITCH 速度分别为 0.489、0.524、0.698 rad/s，±15° 静止零误差输出均为零，该版本的重力转速度系数为零，不能直接用来支撑偏载

## 本机对照

![快速往返与实录扰动下的横滚表现](data/open-gimbal/comparison.png)

以下结果均为本机模型仿真，以载荷相对接管姿态的横滚误差计分，不与上游关节误差积分混用

- [三轴模型](../tools/simulate_gimbal.c) 每 1 ms 递推载荷姿态和陀螺，YAW 约 300 Hz，ROLL 和 PITCH 各 100 Hz 且错开 5 ms，保留编码器与指令量化、速度限制、限位和几何保护
- 只改变主机副本的 ROLL 参考或预报重试判定，YAW 和 PITCH 使用原控制，控制器只能读取仿真中的载荷测量与已到达的编码器反馈，底座真值只供物理模型生成扰动
- GimbalSim 有两套[输入约定](https://github.com/ptymek/3-Axis-Camera-Gimbal-Thesis/blob/ae7a5fb1fed587af8c1e98b2ff26554061d4fff2/simulator/js/core/engine.js#L102-L116)，本机试验沿用其 `thesis` 轴映射，将 X、Y、Z 分别映射为偏航、俯仰、横滚，按时间顺序每 6 s 取一窗，邻窗共用边界点，丢弃不满 6 s 的尾段
- 每窗用起点旋转的逆消除初始朝向，展开角度后线性插值至 1 ms，前置 0.5 s 静止，末端保持 3 s，截窗停止是人为构造，停后反向峰值表示停止时误差符号对侧的最大偏差
- 每套模型各跑 679 个实录窗口，其中第 3 组 486 s 和第 8 组 606 s 触发几何保护，第 6 组 588 s 触发限位，按共同完整的 676 窗计算，窗口来自 10 条原始记录，不能当作独立实机试验

### 跟随与回摆

固定的快速往返为三轴错相 0.9 Hz，角幅按 YAW、ROLL、PITCH 为 60°、40°、26°，起步 0.4 s，运动 10 s，仅作仿真输入

| ROLL 方案 | 快速往返 RMS | 实录刚性模型 RMS 中位数 | 实录刚性模型 RMS 第 95 百分位 | 实录附加结构响应最大反向峰值 |
| --- | ---: | ---: | ---: | ---: |
| R26 | 12.07° | 0.204° | 0.395° | 27.249° |
| 第三版 V3 | 18.13° | 0.127° | 0.566° | 0.278° |
| OpenBGC 通用逆解接入 V3 | 19.12° | 0.127° | 0.573° | 10.634° |
| 偏差冻结时允许重新判断 | 10.30° | 0.127° | 0.558° | 0.884° |
| 有条件重试 | 10.30° | 0.127° | 0.566° | 0.278° |

`IK` 将完整三轴逆解的 ROLL 分量交给现有控制器，其他轴仍独立控制，纯横滚时与第三版相近，组合运动下完整目标关节角与另外两轴当前实际能补偿的姿态不一定一致，静态逆解精确不保证动态闭环更快

`rising` 保留偏差冻结，仅在参考同向加速、每 10 ms 增量至少约 0.54°、近期关节和指令活动量低于该拍参考增量的 35% 时允许再次尝试，仍需通过原有角速度一致性、关节和载荷响应判定，未修改陷波系数、关节限速或控制器权重

快速起步例中持续跟随由 0 拍恢复至 1002 拍，实录刚性组中候选有 542 / 676 窗的 RMS 低于 R26，但第 95 百分位仍高于 R26

与第三版相比，实录刚性组仅 2 窗 RMS 降低，674 窗在 0.000001° 比较容差内相同，实录附加结构响应组仍有 3 窗 RMS 增大，不能认为快速跟随已经解决

### 独立随机对照

在候选条件确定后，使用种子 4865，随机改变运动频率、角幅、起步、急停、偏航模型、关节模型、陀螺延迟和执行时延，刚性与附加 3.3 Hz 响应模型各 300 组，附加响应是灵敏度假设，未经本机辨识

| 工况 | 对照结果 |
| --- | --- |
| 随机刚性 | 有条件重试在 298 / 300 组的 ROLL RMS 低于 R26，第三版为 292 / 300，相对第三版有 6 组改善，最大反向峰值增量 0.0075° |
| 随机附加结构响应 | R26 有 4 组触发几何保护，余下 296 组中，候选相对第三版有 219 组 RMS 降低，1 组增大，56 组反向峰值增大 |
| [反例 232 的急停前后记录](data/open-gimbal/case232.csv) | 底座停止后 10 ms 才确认持续跟随，20 ms 时已经退出，150 ms 时出现反向峰值 0.607°，第三版的反向峰值为 0.090° |

反例记录取急停前 50 ms 至停后 400 ms，时间为相对急停的毫秒数，角度单位为度，`stage` 为预报阶段，4 表示持续跟随，0 表示未激活

候选在停止后 10 ms 的 ROLL 关节指令为 −10.11°，第三版为 −13.69°，此时两者的载荷偏差仍接近 −4.15°，说明预测补偿在停止后仍有明显差异，需进一步分离延迟观测、预报解除和陷波恢复各自的影响，暂不改变本机固件

## 复现步骤

依赖 Git、Node.js 22、GCC 及[现有 Python 环境](mpc.md#离线复现)，以下在仓库根目录执行，使用空的上游检出目录，第三方源码和生成库均留在忽略的 build 下

```powershell
$py = "build/mpc_env/Scripts/python.exe"
$out = "build/open-gimbal"
$refs = "$out/upstream"
function Get-GimbalReference($name, $repo, $rev) {
    $path = "$refs/$name"
    git init -q $path
    git -C $path fetch --depth=1 "https://github.com/$repo.git" $rev
    git -C $path checkout --detach FETCH_HEAD
}
Get-GimbalReference thesis ptymek/3-Axis-Camera-Gimbal-Thesis ae7a5fb1fed587af8c1e98b2ff26554061d4fff2
Get-GimbalReference openbgc balrog-kun/openbgc 524a773bdca5dee63e0fee4a3a7c7e4926ca748d
Get-GimbalReference yuntai Aoaoyuan/YunTai_Project 17907a29c220a16feab082dd6ddeafa1a6919e91
& $py tools/reproduce_gimbals.py --sources $refs --out $out --yuntai
& $py tools/roll_mpc.py fit --train docs/data/roll-r26-plus5.log docs/data/roll-joint-dev.log --check docs/data/roll-joint-check.log --offset --out "$out/local_model.json"
& $py tools/compare_gimbal_references.py --sources $refs --out "$out/compare" --model "$out/local_model.json" --samples 300 --seed 4865
& $py tools/summarize_gimbal_references.py "$out/compare"
```

原生模型另需 MATLAB、Simulink、Control System Toolbox、MPC Toolbox 及模型依赖的机器人坐标变换模块

```powershell
$env:GIMBAL_THESIS = (Resolve-Path "$refs/thesis").Path
$env:GIMBAL_MATLAB_TOOLS = (Resolve-Path "tools/gimbal_reference").Path
Push-Location $out
try {
    matlab -wait -batch "addpath(getenv('GIMBAL_MATLAB_TOOLS')), short_models"
} finally {
    Pop-Location
}
```

完整记录为 `compare/segments.csv` 和 `compare/random.csv`，每行含退出状态、确认拍数、三轴误差、限步与停后反向峰值，提前退出保留原状态码，空白误差不参与排序
