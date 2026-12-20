# Three-Axis Stabilized Gimbal Retarget Simple Fix

STM32H723 三轴增稳云台，达妙与高擎共用 FDCAN1

## 使用

**第一阶段定版为 [R26 手动启动版](执行层实测.md#r26-双路实机验证)**　高擎 10 ms，双轴 3.14 rad/s，ROLL 指数 1.0、外环 Kd 0.012，YAW 外环 Kp 2.85、Kd 0.33、压缩尺度 33°

**实测进展** R25 的 YAW 跟随更稳，R26 保留 YAW 和 PITCH，现场反馈 ROLL 跟随快、无明显就位超调，两次接管均记录到退出，未独立测量底座停止时标与实际卸力

**EIDE 的 Debug 和 Release 均为 R26 手动启动**，标定完成后等 PA15 接管，只有去掉全部台架宏的普通版会在标定后自动接管，禁止手推平台、手持底座重现或用手制动，异常时从安全位置切断动力，绿灯和复位均不能代替动力隔离

| 构建配置 | 启动与接管行为 |
|---|---|
| 不加台架宏 | 标定并自动进入增稳，沿用下列 PA15 流程 |
| `GIMBAL_MANUAL_BENCH` | 先进入手动并完成静止标定，现场按 PA15 后才请求接管 |
| `GIMBAL_MANUAL_BENCH` 加 `GIMBAL_YAW_UNITY_BENCH` | 兼容 R12 手动构建，旧宏仍要求手动启动，当前不再切换增益，R12 实测同时使用 `GIMBAL_HT_FEEDBACK_PERIOD_MS=10u` |
| `GIMBAL_MANUAL_BENCH` 加 `GIMBAL_HT_FEEDBACK_PERIOD_MS=10u` 和 `GIMBAL_HT_RESPONSE_BENCH` | R15 手动启动，按 PA15 接管，两台高擎每拍最多推进 0.020 rad，准备保持速度和机械限位均不变，组合对照不能分离两项改动的贡献 |
| R15 三项宏再加 `GIMBAL_HT_SPEED_314_BENCH` | R16 手动启动，保留 ROLL 指数 1.0 和 YAW 外环 Kp 1，两台高擎的 `max_speed` 与 `command_speed` 同步为 3.14 rad/s，10 ms 最多推进 0.0314 rad |
| R16 四项宏再加 `GIMBAL_YAW_KP_110_BENCH` | [R20 台架对照](执行层实测.md#r20-yaw-外环响应对照)，仅 YAW 外环 Kp 从 1.0 改为 1.10，不允许与自动、只读或旧单位增益宏并用，保持为台架参数 |
| R16 四项宏再加 `GIMBAL_YAW_DAMPING_BENCH` | [R24 YAW 外环](执行层实测.md#r24-yaw-响应与阻尼离线对照)，替换 R22 的 `GIMBAL_YAW_KP_110_BENCH`，手动启动，已上板 |
| R24 五项宏再加 `GIMBAL_YAW_STIFFNESS_BENCH` | [R25 手动启动](执行层实测.md#r25-yaw-刚性与超调离线对照)，依赖 R24 阻尼配置，保留高擎两轴参数，移除本宏即可回到 R24 |
| R25 六项宏再加 `GIMBAL_ROLL_DAMPING_BENCH` | R26 手动启动，ROLL 外环 Kd 为 0.012，依赖高擎 3.14 rad/s 台架配置，移除本宏即可回到 R25 |
| `GIMBAL_PASSIVE_BENCH` | PA15 接管无效，发送端仅放行达妙失能、高擎停止和查询 |

手动启动和只读台架构建使用台架已切入的达妙 MIT 模式，均会发送 CAN 帧，不能用来被动监听另一台主控

1. 上电放稳，等待 IMU 标定和电机反馈就绪
2. 普通版自动接管，手动启动版需按一次 PA15 才请求接管，成功后以当前姿态增稳，蓝灯常亮
3. 按 PA15 请求三轴失能，按现场流程独立确认三轴已释放后再手动瞄准
4. 再按 PA15，黄色慢闪等待输入与握手，接管成功后蓝灯常亮，以当前姿态增稳

切换只更新增稳目标，不改机械零位，不重新标定 IMU

初始化期间按键不会跳过标定，长按只触发一次

旧版 R20 进入 `SAFE_STOP` 后，YAW 可能保持最近反馈位置，确认故障后条件满足即可再次进入 RUN，红灯与绿灯均不能证明已卸力

R22 已包含 [R21 的手动启动版改动](执行层实测.md#r21-手动启动版故障确认回手动)，按 PA15 确认锁存故障时仅请求三轴释放，等待进入手动，不自动恢复增稳，重新接管需要独立的第二次按键，普通启动版的故障恢复流程不变

启动标识为 `BOOT gimbal-execution-20261201`

## RGB

| 状态 | RGB |
|---|---|
| 初始化、标定、反馈等待、切换准备 | 黄色慢闪，亮 500 ms、灭 500 ms |
| 增稳 | 蓝色常亮 |
| 手动瞄准 | 绿色常亮 |
| 实际故障、安全停止 | 红色快闪，亮 125 ms、灭 125 ms |

故障优先显示，运行中短暂等待输入时显示黄色慢闪

当前源码中，绿灯要求达妙回报失能状态，两台高擎各自的首次 STOP 经发送控制器确认发出后再取得本轴有效反馈，取消或发送结果不明时需要重试

高擎反馈没有独立的失能确认位，绿灯不能替代实机检查，R6 曾在 STOP 取消后亮绿灯，R12 已包含 R7 至 R11 改动并实测手动维护帧，退出瞬间的取消补发和实际卸力尚未独立验证，详见[执行层实测](执行层实测.md)

## 切换

- 手动模式持续读取 IMU 与编码器，冻结零偏学习，禁止保持指令和自动使能
- 手动模式跨 CAN 恢复保留，反馈恢复不会自行回到增稳
- 重新接管前检查反馈时效、现有机械限位和姿态可控性
- 短暂缺少新鲜输入时保留恢复请求，持续黄色慢闪，数据齐备后自动继续
- 机械条件不满足时保持黄色等待，不发使能指令，再按 PA15 可取消并调整姿态
- 重新接管时清除旧目标、滤波状态和待重发指令，从当前编码器位置开始控制
- 达妙模式确认后重新查询位置，收到新的失能反馈后才预置当前位置并使能
- 预置位置仍要求 20 ms 内的新鲜反馈，发送忙时限频重试，不使用握手前的旧位置
- 等待与握手全程黄色慢闪，普通通信延迟不会导致自动退出
- 若达妙握手失败并重新失能，上层仅对该轴限频重试，不要求重复按键
- 只有再次按 PA15 才回到绿色手动，机械条件异常只阻止使能而不自动退绿
- 日志保留取消原因和单轴重新使能请求
- 握手期间再次按 PA15 可取消恢复

本机达妙 ID 1 的 `0xCC` 状态查询与 MIT 失能反馈位置反号，释放期间每 20 ms 仅发 `0xFD` 并取其回包

PA15 请求接管后依次确认模式、失能位置、MIT 预置后的新失能反馈和使能后的新使能反馈，未确认时不进入增稳

重复失能和接管预置、使能会等共享总线上一次电机请求入队满 650 µs，首次停止与故障失能不等这个间隔

[R17 时序修订](执行层实测.md#r17-错开手动维护失能与高擎查询)在达妙周期失能成功入队后，为回包留出 350 µs，再放行高擎双轴就绪后的周期查询，R20 已包含此项

轴向映射为达妙 YAW 1、高擎 ROLL 8（5047_36）和 PITCH 2（6056_36），PITCH 力矩换算系数待标定，保留原始码值并清除力矩有效标志

协议参考 [motor-sdk DM_CAN.py](https://github.com/dmBots/motor-sdk/blob/main/Python%E4%BE%8B%E7%A8%8B/u2can/DM_CAN.py)

## 坐标

- IMU 为 X 前、Y 左、Z 上
- 机构顺序为外 Yaw 绕 Z、中 Roll 绕 X、内 Pitch 绕 Y
- 三轴右手正方向，机械中位为 0，比例为 1
- [R22 源码](执行层实测.md#r22-三轴关节工作范围)的 YAW 为 ±120°，ROLL 与 PITCH 各 ±90°，本轮已写入手动版，原 R20 为三轴 ±45°
- 内部角度 rad，摘要同时显示 rad 与 deg

手动拖动不受软件工作范围约束，范围外禁止重新接管，不会自动拉回限位内，关节在范围内仍需通过 IMU 姿态和各轴响应检查

## 串口

USART1 使用 921600 baud、8N1，命令以 LF 或 CRLF 结束

| 命令 | 功能 |
|---|---|
| `status` | 输出当前状态 |
| `timing` | 输出本次上电的前台分段峰值、两次主循环入口的最大间隔，以及达妙周期帧入队成功和失败次数 |
| `trace ht` | 采集高擎查询和目标提交、三轴原始回包、共享总线发送与取消事件，使用 `trace dump` 冻结和导出 |
| `trace cancel` | 使用同一缓冲等待首次硬件取消，收集相邻事件后自动停采，仅收到 `trace dump` 才导出 |
| `trace release` | 在 RUN 期间等待 PA15 请求退出，覆盖停止和维护重发，`trace dump` 读取，不切换模式 |
| `trace yaw` | R10 按约 100 ms 汇总 YAW 外环，在线输出 `yaw_live`，`trace dump` 冻结并读取最近 512 段，不切换模式 |
| `trace tilt` | R13 逐次记录 ROLL 和 PITCH 外环尝试与带符号的误差及反馈，合计保留 1024 行，R12 不支持，R15 已包含 |
| `trace vib` | 按 IMU 序号记录最近 1024 组三轴校正角速度、反馈和外环指令，由 `trace dump` 冻结和导出 |
| `trace on` / `trace dump` | 开始记录最近 512 个控制提交和周期 MIT 发送事件，冻结记录后按时间顺序导出 CSV |
| `log on` / `log off` | 开关 1 Hz 摘要 |
| `raw on` / `raw off` | 开关 10 Hz 原始数据，10 秒自动结束 |
| `help` | 列出命令 |

日志整帧输出，首尾帧号一致，空间不足时整帧丢弃并计数

R9 在提交本轮控制后，分 7 轮格式化同一拍的 1 Hz 周期摘要，帧头是快照时刻，显式 `status`、`timing`、WAIT 和 FAULT 仍立即处理，遇到抢占、日志切换或手动与故障状态变化时，未发送的旧摘要整帧丢弃一次，计入 `log_drop`，RAW 路径保持原样

[R18 首次等待诊断](执行层实测.md#r18-首次-imu-等待诊断)仅在一次 RUN 的第一条 WAIT 由 IMU 触发时附加 `[WAIT_IMU]`，按同一拍的 `ref_us` 核对 `gyro_age_us` 和 `acc_age_us`，比较 `limit_us`，查看 `raw_ok`、`snapshot_valid`、`calibrated` 和 `finite`，R20 已读到此行

状态包括 `STARTING`、`RUN`、`RUN_WAIT`、`MANUAL_WAIT`、`MANUAL`、`REARMING`、`SAFE_STOP`

手动模式的 RAW 目标显示 `nan`，表示没有位置目标

## 达妙 USB2CAN 只读采集

[独立采集工具](tools/capture_dm_usb2can.py)按本机达妙 USB2CAN 的 16 字节上行格式读取，在线使用 pyserial 和已配置的适配器，保持当前 CAN 参数，不写串口，不控制 PA15，未设置适配器的硬件静默模式

```powershell
python -B tools/capture_dm_usb2can.py build/dm-01 --port COM23 --skip 1 --seconds 7
python -B tools/capture_dm_usb2can.py build/dm-01-replay --replay build/dm-01 --skip 1 --seconds 7
```

使用新目录，实采保存 `raw.bin` 和 `reads.json`，实采与回放都生成 `frames.csv` 和 `summary.json`，`host_read_us` 为读完包尾的主机时间，不能用作 `compare_can.py` 的帧起点时标，见[手动模式实测](执行层实测.md#达妙-usb2can-手动模式实测)

[YAW 速度核对](tools/analyze_dm_yaw.py)需要两段以上 R22 同参数的连续收发，自动剔除开头一秒，只用首个完整段拟合，其余段独立复核，`--ht` 可选，指向带 `evidence/yaw-integral-intervals.csv` 及原始日志的历史目录

```powershell
python -B tools/analyze_dm_yaw.py build/dm-motion --output build/dm-yaw-check --intervals 44
```

报告量程和[力矩字段变化的统计关系](执行层实测.md#r23-达妙速度与编码器反向核对)仅适用于本机记录，未写回控制器

同一轮有 `trace release` 导出和达妙原始记录时，用[分方向核对工具](tools/compare_dm_usb2can.py)比对板上实际保留的帧，报告文件须为新文件

```powershell
python -B tools/compare_dm_usb2can.py COM10.log build/dm-01 --report matched.json
```

按帧类型、完整 ID、DLC 和有效字节分别查找唯一连续的收发序列，两组必须覆盖同一段连续原包，`in_usb_order` 的 `offset` 为 `raw.bin` 字节偏移，`board_after_us` 始终使用板载时标，取消请求另列，不能由空回包或内容匹配判断实际卸力

## 执行时序

两台高擎在就绪阶段按配置查询，EIDE 的 R26 为 10 ms，未定义 `GIMBAL_HT_FEEDBACK_PERIOD_MS` 时为 20 ms，进入双轴就绪时将 PITCH 和 ROLL 错开约 5 ms

- [查询调度](src/product/domain/ht_query_schedule.c) 每轮最多选一个请求，正常到期优先，两轴同时逾期先服务等待更久的一轴
- 仅在发送队列满且确认未入队时等待至少 1 ms 补试一次，补试成功后从本轴成功时刻重新计时，另一轴排期不变，实际相位差可随补试改变
- 已入队但没有回包时不补发，补试再次被拒后等下一正常时隙，释放、总线恢复和退出双轴就绪均清除旧补试

两台高擎的外环名义周期均为 10 ms，新 IMU 样本和本轴新编码器反馈到齐才推进位置修正，按 20 ms 查询时保留 10 ms 最小间隔

10 ms 查询对照版首次跟随各轴接管后的第一帧，限速从接管时刻起算，上次提交成功时允许下一次新反馈提前最多 1 ms，提交失败时仍等满 10 ms 再试，避免旧反馈被重复采用

高擎周期查询入队后，达妙周期 MIT 至少让出 650 µs，反向至少让出 350 µs，高擎外环位置指令入队后也让达妙周期 MIT 等待至少 500 µs，未到时保留调度机会，主循环继续执行，首次停止和故障处理不等待该间隔

高擎从本轴上次成功提交开始计时，滤波计算间隔最多 30 ms，限速计算间隔最多一个查询周期，1.5 rad/s 在 20 ms 和 10 ms 下分别对应 0.030 rad 和 0.015 rad 的软件单步上限，长间隔后可能需要更多次提交才能追上目标

R11 为每台高擎单独保留最近一次外环位置发送的回执，未决时跳过本轴提交，明确取消后仍从该帧之前的起点限速，用新反馈和当前滤波目标重新算位置，不重发过期目标，结果未知时沿用入队基准，位置回执与 STOP 回执分开，详见[取消回放](执行层实测.md#r11-高擎位置帧取消与步长)

YAW 按 3 ms 最小间隔，在 IMU 和本轴反馈更新后独立生成位置目标，先处理反馈和握手，再计算目标，最后由一个发送入口提交到期的 MIT 帧，速度字段为零

正常外部目标的每个 MIT 位置步长按最近一次成功入队的位置、原有速度上限及最多一个发帧周期约束，队列阻塞期间连续写入的新目标在恢复后逐帧追上

本机振荡时 YAW 反馈速度的积分与位置变化严重不符，默认关闭速度扰动前馈，几何映射仍使用三轴位置，任一轴反馈失效仍受原有保护约束

保留可选前馈的 10 ms 观测对齐窗口和独立的 20 ms 保持时间，比较电机接收与陀螺 DRDY 的 MCU 微秒时标

抓突变时先发 `trace on`，完成单轴或组合动作后发 `trace dump`

- 事件 0/1 分别表示目标被驱动接受/拒绝，YAW 接受表示写入缓存，事件 2/3 表示周期 MIT 帧成功入 CAN 发送队列/本次未能入队
- 轴号 0/1/2 对应 YAW/ROLL/PITCH，目标与实测位置的导出单位为 µrad，`-2147483648` 表示无有效角度
- `ref_us` 是本轮控制读取快照的时刻，`event_us` 是提交返回后读取的时刻，均用可回绕的微秒计数，每一行附本轮可见的 IMU 和三轴反馈序号、时标、前馈与对齐标志
- `overwritten` 是被环形缓冲覆盖的早期事件数，`TRACE end` 表示本批导出结束，重复 `trace dump` 可重读，重新 `trace on` 开始新一批

`timing` 的 `loop` 是云台服务一次执行的最大时长，`start_gap` 包含两次服务调用之间的其它工作，分段时间包含期间发生的中断

高擎突变定位可单独使用 `trace ht`，会重置同一个 512 行环形缓冲，保留高擎事件 0/1 和以下事件

- 4 为查询尝试，`due_ms` 和 `attempt_ms` 使用 HAL 毫秒计数，`result=0` 表示成功入队
- 5 为驱动解析成功的反馈，`event_us` 和 `rx_seq` 来自接收回调，6 为疑似状态帧，7 为其他帧，均保留原始字节，只有前 `dlc` 字节有效
- 8 为 FDCAN1 的发送事件，`event_us` 为 1 Mbit/s 经典 CAN 的硬件帧起点换算值，`request_us` 为提交给 HAL 前的时刻，9 为时标或配对未知，不能拿来计算间隔
- 10、11、12 分别为达妙状态反馈、参数应答和其他回包，13 为硬件确认的发送取消，仅用请求时刻排序
- 事件 4–13 的姿态与编码器列是前台收集时可见的快照，核对实际控制输入请看 0/1，事件 8 同时覆盖 YAW 发送
- `HT axis` 按窗口内 RUN 状态的新 IMU 样本统计，角速度单位为 µrad/s，姿态误差单位为 µrad，峰值取绝对值，`HT peak_us` 与 `HT irq_us` 使用耗时@发生时刻
- `HT axis` 的 `cancel_count` 统计该轴整窗硬件取消次数，非零时 `last_cancel` 按请求微秒时标、标记、十六进制 ID、DLC、八字节数据的顺序用斜线分隔，早期事件被覆盖后仍保留，旧版无此字段
- `HT bus` 中 `queued - confirmed - cancelled` 为未决数，旧记录缺少 `cancelled` 时无法区分取消和其他未决请求，`loss_events` 包含恢复时作废的批次，`dropped` 统计未进入前台的三轴采集事件，错误计数和 FIFO 余量取冻结时的快照

`trace cancel` 在主循环首次读到事件 13 后，以该轮快照时刻为起点，再保留 20 ms 或 64 条后续事件，任一条件达到后在当轮结束时停采，后续取消不延长窗口，停止采集不改变电机模式

`HT bus` 中 `watch_cancel=1` 表示取消触发模式，`cancelled=0` 时导出的是等待期间保留的最近记录，若提前发 `trace dump` 则立即冻结，重读同一批数据不会重新启动触发

`trace release` 为 R8 增加的可选采集，`watch_release=1` 时，`release_seen` 和 `release_us` 标记首次退出请求，`manual_ready` 和 `manual_us` 标记首次满足手动绿灯逻辑条件的时刻，`interrupted` 记录退出后又离开手动或已经满足的条件中断，时间为板上 32 位微秒值，零值本身不代表缺失

退出后继续记录 150 ms 或 448 条事件，在先到的条件处完成当轮再停采，期间其他取消不会截短这一窗口，提前导出会立即停采，遇到突发流量时以实际时长和首条停止记录为准

板载时标需要用外部抓包交叉核对，未确认不等于没有发出，电机内部采样延迟还需设备侧证据

### 实验室采集与离线对照

[台架记录与验收条件](执行层实测.md)区分静止、单轴、组合、底座扰动和模式切换

`capture_ht.py`、`analyze_ht.py`、`summarize_ht.py` 和 `analyze_yaw.py` 共用 `--yaw-limit-deg`，记录 `yaw_limit_deg` 并按距边界 0.05° 统计近限位请求，R22 起默认 120，R20 等历史记录指定 45，不能按文件名推断限位

安装 pyserial 后可让 [采集脚本](tools/capture_ht.py) 核对指定模式、开窗和冻结，目录必须未使用过，`--build` 是操作者填写的镜像标识，脚本不切换模式

```powershell
python -B tools/capture_ht.py build/bench-logs/still-01 --port COM10 --state MANUAL --case still --build manual-20ms --seconds 0.45
```

使用 `--watch-cancel` 时要求固件支持 `trace cancel`，`--seconds` 指主机从发出开窗命令到请求导出的时间，若已触发，板上实际统计区间可以更短，触发窗口用于定位，不用它估算连续全程发送成功率

```powershell
python -B tools/capture_ht.py build/bench-logs/observe-01 --port COM10 --state RUN --case still --build manual-10ms-r6 --yaw-limit-deg 45 --seconds 8 --watch-cancel
```

`--watch-release` 只与 `--case mode --state RUN` 搭配使用，和 `--watch-cancel` 互斥，需已通过隔离验证并获准上板的诊断版，由现场操作者切换，脚本只记录

```powershell
python -B tools/capture_ht.py build/bench-logs/exit-01 --port COM10 --state RUN --case mode --build manual-10ms-r8 --yaw-limit-deg 45 --seconds 8 --watch-release
```

`release.triggered=false` 表示未捕获退出，已触发时 `manual_after_us` 为首次满足手动条件的时差，`axes` 按轴给出硬件确认的帧起点 `tx_us`、被取消请求的时刻 `cancel_us` 和后续反馈 `feedback_us`，均以退出请求为零

达妙要求失能后的状态为零，高擎只列出 STOP 发出后再查询的对应反馈，缺失用 `null` 表示，`warnings` 标记覆盖不足、未决、取消后未见补发和反馈晚于手动等情况，空列表也不能证明卸力

手工采集使用 USART1 的 921600、8N1，进入 RUN 后逐行发送下列命令，发送 `trace ht` 后做一次短动作，在突变附近立即发送 `trace dump`，等 `TRACE end` 出现再读 `timing` 和 `status`

```text
log off
timing
trace ht
trace dump
timing
status
```

每个工况、每版固件单独保存一份含完整导出的日志，分别覆盖静止、ROLL、PITCH、带 YAW 的组合扰动，在仓库根目录用 Python 3 标准库运行

```powershell
python tools/analyze_ht.py A.log --yaw-limit-deg 45 --timeline A.csv --report A.json
python tools/analyze_ht.py B.log --yaw-limit-deg 45 --timeline B.csv --report B.json
python -B tools/analyze_ht.py A.log --yaw-limit-deg 45 --summary-log live.log --report timing.json
```

- `--summary-log` 使用同一次启动的完整串口记录或其摘要帧头，`summary_timing` 以距离串口段峰值最近的高擎查询关联 HAL 毫秒和 DWT 微秒，窗口边缘 ±1 ms 的摘要单列为 `boundary_ms`，峰值区间两端各放宽 1 ms 只用来筛选相邻帧，避免跨复位或跨多圈拼接
- `HT axis` 是从启动采集到冻结的统计，后面的分布只统计保留行，P95 使用最近秩法，比较时保持输入和窗口长度一致
- `t_us` 相对启动采集的时刻，未知发帧事件仅按前台收集时刻排序，单次记录建议控制在一秒以内
- JSON 的 `cancel_contexts` 按取消请求的 `request_us` 列出保留段前后 1 ms 的已知收发与取消，`nearby[].dt_us` 为相对偏移，发送取硬件帧起点，接收取 FIFO 读取时标，取消取请求时标，未知配对不参与
- `cancel_rows_overwritten` 只统计整窗取消数中已无事件行的数量，不从摘要还原相邻帧，旧固件无硬件取消计数时不输出这两个字段
- JSON 的 `axes.*.window.cancel_count` 和 `last_cancel` 属于整窗，`cancelled_actions` 只统计保留的事件行，最后一条不重复计数
- `target_to_empty_us` 从高擎位置帧起点计到随后同轴零长度帧被读取，限 10 ms 内且没有同轴其他收发打断，`interposed_mit_us` 为其间最后一条达妙 MIT 的起点相对位置帧起点的时差，二者都不证明驱动器执行结果
- `late_us` 是两次高擎控制尝试间隔超过名义 10 ms 的部分，包含等反馈的时间，`ready_delay_us` 只计本拍 IMU 和编码器两者都可见后的超期部分，不能直接当 CPU 阻塞时间
- `no_rx_before_next_query` 只数两次成功查询间未观察到反馈的区间，`open_at_end` 另列窗口末尾未决项，存在主动上报时不能据此配对往返延迟
- `observed_load_estimate` 按保留时段内的已确认发送和已记录接收帧估算，使用 `extended` 区分格式，旧记录按 ID 推定，JSON 分列不计填充和最大填充估算，未涵盖未观测流量，不能替代全总线抓包
- `step_urad`、`speed_rad_s` 和 `dv_rad_s` 按成功提交的目标与真实时间差计算，`speed_code` 和 `position_code` 从已配对的 07 35 帧读取，`tx_step_rad` 为相邻已确认位置帧之差，`ht_position_rad` 和 `ht_speed_rad_s` 来自 27 01 回包，速度积分残差只取同轴连续序号，以上均不能替代载荷独立测量

`irq_peak_us` 分别报告 FDCAN1 RX FIFO0 接收回调、BMI088 SPI2 DMA 完成回调和 BMI088 最外层采集临界区的最大已测时长，单位为 µs

### 独立 CAN 记录与方向对照

[抓包对照](tools/compare_can.py)只读文件，输入为同一时段的板载完整导出和单通道经典 CAN 数据帧，使用帧起点时标，核对设备实际导出的时标含义，不能用 USB 批量到达电脑的时间代替

- CSV 表头为 `time_us,id,extended,data`，依次为递增或相等的整数微秒、十六进制 ID、标准帧 0 或扩展帧 1、按线上顺序排列的实际十六进制字节，空帧最后一列留空
- 也可用 [can-utils 日志格式](https://github.com/linux-can/can-utils/blob/master/log2asc.c#L407-L416)的单通道 `candump -L`，时间为秒和六位小数，[标准与扩展 ID](https://github.com/linux-can/can-utils/blob/master/lib.c#L170-L214)分别用三位和八位十六进制表示
- 当前工具只解析经典数据帧，保留独立设备的原始错误和仲裁记录另查，仅靠导出格式无法判断时标来源

```powershell
python -B tools/compare_can.py exit.log wire.csv --report comparison.json
python -B tools/analyze_vibration.py vibration.log --ht-period-ms 10 --report vibration.json
```

对时只用两端都唯一的连续三条发送帧，至少覆盖 6 个不同帧位置，按时差中位数换算，默认 `--tolerance-us 50` 是分析选项，不能作为抖动合格线，残差超界或重复帧无法确定基准时拒绝对时

`matched` 只统计时间容差内两边都唯一的匹配，`ambiguous` 单列多解，`cancelled[].same_payload` 只列相同帧的时间关系，后来出现的同内容帧不能反证原请求发出，`release.wire` 与 `release.board` 分列两侧记录

`--ht-period-ms` 按原镜像选 10 或 20，额外输出 `command_cycles`，只将外环指令变化当作分段时标，说明和限制见[方向对照](执行层实测.md#指令方向与角速度)

### R10 长时观测

`trace yaw` 默认关闭，与其他采集模式互斥，仅在外环生成 YAW 目标时累计，支持在手动状态预先开启，切换到手动后结束当前段，下一次接管会开新段，切换其他采集模式会覆盖本轮记录

- 每段从首个尝试开始，收集 100 ms 内的尝试，实际首末时刻见 `first_us` 和 `last_us`，退出或冻结时保留不足一段的尾部，空闲时不虚构数据
- `attempts`、`rejected`、`limited` 为外环提交尝试、缓存拒绝和步长限制次数，`imu_age_us`、`motor_age_us` 为该段最大的 IMU 与 YAW 反馈年龄，均按控制快照计时
- `q`、`e`、`goal`、`cmd` 分别为编码器、航向误差、步长限制前的滤波目标和提交候选位置的最小及最大值，`roll_peak` 与 `pitch_peak` 是另外两轴编码器的绝对峰值，均为 µrad
- `rate_peak` 是航向角速度的绝对峰值，单位 µrad/s，`j00_min` 为几何映射中 YAW 对角元的最小值乘一百万，所有范围都包含被拒的尝试，不能替代总线实发记录
- 在线只发最新完成段，串口忙时可能跳段，重读行前缀为 `yaw`，关闭电源后只能使用外部设备已经保存的记录，不能为保数据推迟断电

[长时记录汇总](tools/summarize_yaw.py)按 `index` 合并同一次采集内的在线与重读行，出现重启、冲突或截断时拒绝合并，分段时标为主控微秒，`from_first_us` 从第一条可用记录算起，不代表实际开始晃动的时刻

```powershell
python -B tools/summarize_yaw.py controller.log --report controller.json --timeline controller.csv
```

检查 `missing_before` 和 `gap_us` 后再比较各段，长间隔可能包括手动状态和等待，应结合模式记录判读，不能跨缺口算频率或把末行当作停止事件

### 停止扰动后的 YAW 分析

[独立记录分析](tools/analyze_yaw.py)只读上述单通道抓包，不连接主控，断电后也可处理外部设备保存的数据，以下时标仅为格式示例

```powershell
python -B tools/analyze_yaw.py wire.csv --yaw-limit-deg 45 --report yaw.json --timeline yaw.csv
python -B tools/analyze_yaw.py wire.csv --yaw-limit-deg 45 --base-stop-us 6100000 --until-us 7400000 --bin-ms 250 --check-speed --report stopped.json --timeline stopped.csv
```

- `--base-stop-us` 是独立观测到底座停止的抓包时标，`--until-us` 排除人工干预、切换或其他事件起始时刻及以后的帧，均为同一时基的整数微秒，缺少停止时标时从首帧分段，不判断停后响应
- 仅识别本机 R6 的标准帧 1 和固定 MIT 后六字节 `7F F0 10 01 07 FF`，只使用随后不足 3 ms 内的首个标准帧 0 且状态字节为 `11` 的八字节回包，此处字节为十六进制，时间相邻不证明因果关系
- `segment` 隔开失能、模式请求与异常回包，`index` 在有停止标记时以停止为零向前后分段，`mit` 为线上位置请求，`YAW`、`ROLL`、`PITCH` 为回包位置，按各自帧的时标入段，时标相等时不推断先后
- 核对每段采样数、首末时标、最大间隔和未匹配请求后，再读峰峰值及逐帧时间线，少于两点时没有峰峰值，缺段不补零，不把关节编码器当作底座或载荷姿态，不能由接近限位的请求认定实际碰撞

`--check-speed` 在逐帧时间线追加 `feedback_speed_deg_s`，仅填写配对的 YAW 回包，JSON 每个 `YAW.velocity_check` 只比较本段首末有效回包之间的位移和速度积分，关闭选项时保留原输出格式

- `delta_deg` 为末位置减首位置，`integral_deg` 为回包速度的梯形积分，`residual_deg` 为前者减后者，均以度计
- `breaks` 统计段内相邻配对之间的可疑间隔，包括中间有未配对的 MIT 或使能回包、间隔非正或达到两个名义发送周期即 6 ms，任何一项出现或有效点不足两个时，本段比较结果为 `null`
- 仅当位移绝对值超过两个位置码且积分绝对值超过一个速度码乘以时长时，`direction` 才分为 `same` 或 `opposite`，其余为 `small`，以上不判断实际丢帧、传感器时延或机械失稳

### R13 双轴跟随与收敛记录

`trace tilt` 与原采集模式互斥，允许手动状态预先开启，ROLL 和 PITCH 提交外环目标时保存逐拍数据，已有记录后离开增稳即停采，`trace dump` 可提前冻结或重复导出，主控掉电后缓存失效

[R19 三轴累计统计](执行层实测.md#r19-双轴逐拍记录与三轴全程统计)另在 `tilt_axes=3` 的导出中给出三条 `tilt_total`，`full_capture` 按轴汇总本次采集期间的外环尝试、接受、已接受且限步的次数、最大间隔、姿态误差绝对峰值及其首次发生时标、角速度绝对峰值，YAW 只计外环，不重复计入周期 MIT

`axes` 和 CSV 时间线仍仅覆盖高擎保留段，独立停止时标须落在这一段内，旧日志没有 `full_capture` 字段，累计时标按同一轮采集短于一次 32 位微秒回绕周期解释

两轴共用 1024 行，每轴约 100 Hz 时合计可保留约 5.12 s，约 50 Hz 时为 10.24 s，按实际时标计算时长，`overwritten` 标记被覆盖的行数，采集时无逐行串口输出

```powershell
python -B tools/analyze_tilt.py capture.log --report tilt.json --timeline tilt.csv
```

- `axis` 为逻辑轴号 1 ROLL、2 PITCH，与电机 ID 分开，`ref_us` 为控制快照时标，`event_us` 为提交返回后的时标，`imu_us` 与 `rx_us` 标记姿态采样与电机接收，均为 MCU 微秒
- `error_urad` 为持有姿态减实测姿态的有符号误差，`rate_urads` 为外环使用的欧拉角速度，`q_urad`、`v_urads` 为关节位置与驱动器回报速度，`encoder_dps` 仅用同轴连续序号的位置差与接收时差计算
- `filtered_urad` 为限步前的滤波目标，`base_urad` 为限速起点，`cmd_urad` 为本次提交候选，单位均为 µrad，`limited` 为步长限制标志，`accepted` 为本次软件提交结果，`previous_cancelled` 为前次位置帧已确认取消，同一取消可能跨多次拒绝
- `limited_accepted` 统计软件已接受且受步长限制的次数，`peak_abs_base_minus_q_deg` 只说明限速起点与实测关节角的最大差值，软件接受与硬件发送、驱动器实际运动分别核对
- 时间线的 `step_deg`、`filtered_minus_cmd_deg` 和 `cmd_minus_q_deg` 分别为候选减起点、滤波目标减候选、候选减编码器，单位为度，拒绝行仍是候选值
- `limited_ratio` 为受限且已接受的次数除以接受次数，未接受任何目标时为 `null`，`longest_limited_run` 取同向连续限步拍数最多的首段，列出方向、首末控制时标及其间隔，单拍间隔为零，换向、零步长、未受限、拒绝、前帧取消或反馈序号不连续均断开计数
- 可选 `--base-stop-us` 必须来自独立记录并已对齐到主控微秒时钟，按 `imu_us` 区分 `before_stop` 和 `after_stop`，等于停止时标的样本归入停后，两段各自计算限步占比和最长连续限步，不按发送时间划分
- `first_opposite_imu_us` 为相对首个停后误差首次异号的样本时标，`peak_opposite_abs_error_deg` 为后续异号样本的最大绝对值，首样本为零或没有异号时返回 `null`
- 误差反号可能含噪声或后续新扰动，判断到位超调前需确认只有一次停止、样本覆盖完整且无后续输入，未提供停止时标不计算停后指标

## 结构

| 目录 | 职责 |
|---|---|
| `src/product/app` | 应用入口、PA15、状态灯 |
| `src/product/service` | 模式切换、姿态服务、三轴执行、总线和电机握手、时序记录 |
| `src/product/assemble` | 板级配置、实例绑定、共享总线恢复及各电机后端适配 |
| `src/product/domain` | 运动学、姿态位置外环与高擎查询调度 |
| `src/components/device` | BMI088、RGB、电机协议 |
| `src/platform` | STM32 HAL 适配 |
| `src/components/infra` | 时间与日志基础接口 |

保留现有 Interface、配置/PortOps、Doxygen 和 snippets 分区

手动瞄准、接管、故障确认及电机增益沿用原有配置

执行服务按 PA15 模式请求释放和重新接管，各电机后端维护自己的协议握手状态

## 构建

1. 用 VS Code 打开 [robot.code-workspace](robot.code-workspace)，保留本机 HAL、CMSIS 及 CubeMX 生成文件，EIDE 目标配置见 [.eide/eide.yml](.eide/eide.yml)
2. 切换分支或外部修改工程后，若 EIDE 提示项目文件已更改，在项目树选勾重新加载，选 Debug 或 Release，首次执行 `rebuild`，确认生成对应的 `build/Debug/robot.hex` 或 `build/Release/robot.hex`
3. 烧录前核对当前目标有 `GIMBAL_MANUAL_BENCH` 和其余六个 R26 宏，烧录器为 OpenOCD，接口 `cmsis-dap`，目标 `stm32h7x`，确认目标板与现场防护后用 `build and flash`，查看校验结果，复位后串口应显示 `GIMBAL MANUAL BENCH`，等待 PA15

若提示找不到 `entry.h`、`bus_motor/dm_motor.h` 或 `imu/imu.h`，先检查编译命令是否含 `-Isrc/product/app` 和 `-Isrc/components/device`，出现 `-Isrc/app`、`-Isrc/device` 时，核对工程配置后在 EIDE 项目树重新加载，执行 `clean` 再 `rebuild`，确认编译命令和 R26 宏已更新

`build/` 下的 `builder.params` 由 EIDE 生成，直接修改会被覆盖

`flash` 只使用上一次编译的产物，切换版本或编译失败后不要直接烧录旧文件

本次构建使用的 `Core/Src/fdcan.c` 中 FDCAN1 的 `TxEventsNbr` 为 8，重新生成后需核对这一项，若为 0 则 `trace ht` 仍记录软件事件，但没有硬件发帧时标

## 验证

回归覆盖 MIT 帧与分发、PA15 接管、时标对齐与去重、分轴提交、UART 抢占及共享 CAN 发送节拍

主机回归使用仓库外的临时验证环境，固件使用 EIDE 的 Debug 和 Release 目标构建

实机状态与各阶段验证结果见[执行步骤](步骤.md)
