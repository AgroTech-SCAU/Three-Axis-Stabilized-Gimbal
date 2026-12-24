# R26 实测与验证

[返回首页](../README.md) · [串口与采集](diagnostics.md) · [轴参数](../src/product/assemble/gimbal_config.c) · [外环实现](../src/product/domain/gimbal_control.c)

[新机构三轴实测](r26-final.md)记录了 ROLL 持续振荡和待核实的 YAW 峰值，以下第一阶段结论仅对应当时的机械配置和试验工况

第一阶段采用 R26 手动启动版，现场反馈 ROLL 跟随快、就位无明显超调，YAW 和 PITCH 保留 R25 的控制参数，未独立测量停后超调角或实际卸力

## 执行链路

- **姿态与反馈**　BMI088 按陀螺采样时标更新姿态，电机接收回调记录微秒时标和序号，外环只在有新 IMU 样本和本轴新反馈时推进，任一轴反馈失效仍受保护逻辑约束
- **YAW**　外环按 3 ms 最小间隔生成目标，周期 MIT 帧发送与外环计算分开，速度字段为零，位置增益 2.85、角速度阻尼 0.33、压缩尺度 33°，台架原始反馈中出现过速度积分与编码器位移反向的片段，保持关闭速度扰动前馈
- **ROLL 和 PITCH**　各轴查询周期 10 ms，双轴就绪时错开约 5 ms，队列满且未入队时最多补试一次，目标速度上限 3.14 rad/s，长间隔后单步仍不超过 0.0314 rad
- **退出与恢复**　YAW 要求收到失能回包，高擎分别检查 STOP 发送结果与随后反馈，明确取消或结果不明时重试，锁存故障确认后请求回到手动，重新接管需要单独按键

[查询调度](../src/product/domain/ht_query_schedule.c) · [接管与退出](../src/product/service/gimbal.c) · [发送事件](../src/platform/stm32_hal_can_trace.c)

## 台架记录

实测固件来自 [479767b](https://github.com/AgroTech-SCAU/Three-Axis-Stabilized-Gimbal/commit/479767bf8ba55ae8925a4809b210ea925cf9a02c)，OpenOCD 写入、校验成功，复位后短暂出现 `MOTOR_RELEASE` 并自动清除，接管前确认 `MANUAL`、IMU 2000/2000 和 `TRACE TILT recording`

主控串口与达妙 USB2CAN 同步记录，解出 175584 帧，未发现非法候选或中间跳字节，表中时长按主机收到 YAW 使能至首次失能的批次时间计算

| 接管 | 时长 | YAW 请求匹配使能反馈 | ROLL 位置请求 | PITCH 位置请求 | ROLL 编码器范围 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 第一次 | 77.742 s | 23323 | 7774 | 7774 | −19.512° 至 +26.784° |
| 第二次 | 23.816 s | 7143 | 2380 | 2381 | −17.856° 至 +19.800° |

- 第一次三轴提交数与总线位置请求数一致，无拒绝和限步，ROLL 最大提交间隔 11554 µs，逐拍核对末段双轴各 512 拍，编码器差小于 0.00006°，位置请求差小于 0.036°
- 第二次 ROLL 的 2381 条反馈中有一拍在下一次查询前未见位置请求，该次未重新开启逐拍姿态采集
- 两次均记录到退出，第二次退出后约 18.35 s 内收到 918 条 YAW 状态 0 回包，ROLL 和 PITCH 各有 184 条 STOP，未再出现使能或位置请求，最后为 `MANUAL`、`fault=NONE`、`hold=OFF`
- 两次接管均有 IMU 等待记录，末次摘要为 `run_wait=49`、`imu_err=0`、`log_drop=0`，首条等待诊断不足以解释全部等待

两段都有多轴运动，第一次的板载缓冲主要保留了接近静止的尾段，没有独立底座停止时标，不能据此给出实机零超调结论

## ROLL 阻尼对照

R26 只将 ROLL 外环角速度阻尼从 0.001 调到 0.012，保留双轴速度、位置滤波和电机内部参数，以下数据来自主机仿真

[ROLL 模型](../tools/simulate_roll.c) 用 R22、R25 的闭环请求和编码器记录拟合 7 组模型，对 6 组运动、正反两个方向、两种加减速时间和两种延迟组合，共比较 336 组输入

| 仿真指标 | R25 | R26 |
| --- | ---: | ---: |
| 停止后反向峰值中位数 | 0.464° | 0.062° |
| 反向峰值 P95 | 0.979° | 0.386° |
| 进入 ±0.5° 并保持的时间中位数 | 50 ms | 50 ms |
| 停止 1 s 后绝对误差中位数 | 0.091° | 0.170° |

反向峰值下降，停止 1 s 后残差中位数有所增加，模型没有独立标定结构弹性、电机内环和三轴耦合，结果只用于同输入参数比较

### 离线复现

在仓库根目录用 PowerShell 与主机 GCC 执行，程序直接调用产品外环，不访问串口、调试器或电机

```powershell
New-Item -ItemType Directory -Force -Path build | Out-Null
$common = @(
    '-std=c11', '-O2', '-Isrc/product/assemble', '-Isrc/product/domain',
    '-Isrc/product/service', '-Isrc/components/device',
    '-DGIMBAL_MANUAL_BENCH', '-DGIMBAL_HT_FEEDBACK_PERIOD_MS=10u',
    '-DGIMBAL_HT_RESPONSE_BENCH', '-DGIMBAL_HT_SPEED_314_BENCH',
    '-DGIMBAL_YAW_DAMPING_BENCH', '-DGIMBAL_YAW_STIFFNESS_BENCH',
    'src/product/domain/gimbal_control.c', 'src/product/assemble/gimbal_config.c'
)
gcc @common tools/simulate_roll.c -lm -o build/roll-r25.exe
gcc @common -DGIMBAL_ROLL_DAMPING_BENCH -DGIMBAL_ROLL_BASELINE tools/simulate_roll.c -lm -o build/roll-r26.exe
gcc @common -DGIMBAL_ROLL_DAMPING_BENCH -DGIMBAL_ROLL_BASELINE tools/simulate_yaw.c -lm -o build/yaw-r26.exe
./build/roll-r25.exe
./build/roll-r26.exe
./build/yaw-r26.exe
./build/yaw-r26.exe load
```

ROLL 加 `timeline` 输出逐拍时序，YAW 默认输出响应工况，`load` 输出恒载与卸载工况

`GIMBAL_ROLL_BASELINE` 同时还原历史 R26 横滚外环的 `Kp = 1.0` 和 `Kd = 0.012`，运行 `python tools/roll_response.py` 可在同一辨识模型上比较 `r26` 和低增益版 `current`，默认抑振版的对照使用 `python tools/check_roll_tracking.py`

## 构建核对与验证边界

- 第一阶段的 EIDE 两个目标均启用上例中的 7 个 R26 宏，Debug 另有 `DEBUG`，当时两者均通过 76 个 C 文件和 1 个汇编文件的全量构建与增量构建，生成的 HEX 相同，当前默认配置见 [RollTracking](roll-tracking.md)
- 台架固件和 EIDE 产物的链接顺序不同，用 EIDE 的目标文件按台架顺序重新链接后，137912 字节可加载内容与上板版本逐字节一致，调整 EIDE 配置后未再次烧录
- 实际卸力、失联及故障注入恢复、同输入下的动态误差与声响、CPU 净占用和中断入口延迟仍需独立验证

详细过程保留在文档整理前的[执行层实测记录](https://github.com/AgroTech-SCAU/Three-Axis-Stabilized-Gimbal/blob/d69f0596c692477461f4beb062700eb0d2df71b9/%E6%89%A7%E8%A1%8C%E5%B1%82%E5%AE%9E%E6%B5%8B.md)与[分步计划](https://github.com/AgroTech-SCAU/Three-Axis-Stabilized-Gimbal/blob/d69f0596c692477461f4beb062700eb0d2df71b9/%E6%AD%A5%E9%AA%A4.md)，其中早期固件的上电行为、限位和测试步骤仅供追溯
