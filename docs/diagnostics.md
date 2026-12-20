# 串口诊断与采集

[返回首页](../README.md) · [R26 实测与验证](validation.md) · [工具源码](../tools)

主控使用 USART1，921600 baud、8N1，命令以 LF 或 CRLF 结束，以下示例在仓库根目录执行，COM10 和 COM23 为台架示例端口，按实际设备替换

## 先看状态

发送 `status` 获取一帧完整摘要，`log on` 和 `log off` 开关 1 Hz 周期摘要，`raw on` 打开 10 Hz 原始数据，10 秒后自动关闭，也可用 `raw off` 提前关闭，`help` 列出命令

| 现象 | 先核对 | 如何解读 |
| --- | --- | --- |
| 上电后一直等待 | `[IMU]` 的 `samples`、`still` 和 `[MOTOR]` 中三轴反馈年龄 | 静止标定需要 2000 个有效陀螺样本，绿灯只反映手动释放流程，仍需核对标定进度 |
| 按键后迟迟不接管 | `[SYS]` 的 `state`、`run_block`、`input`，以及 `[WAIT]` | `REARMING` 表示接管请求尚在，条件满足后会继续，`RUN_WAIT` 表示运行中短暂等待 |
| 手动时目标为 `nan` | `MANUAL`、`hold=OFF`、`pending=NONE` | 手动时没有位置目标，`MANUAL_WAIT` 表示尚未满足手动释放条件 |
| 运行中出现等待 | `[WAIT_IMU]` 的年龄、有效位和序号，`[DIAG]` 的 `run_wait`、`log_drop` | 只在该次运行的首次等待由 IMU 触发时输出 `[WAIT_IMU]`，不能用这一行解释全部等待 |
| 红灯或锁存故障 | `fault`、`stop_reason`、`[STOP]` 和 `[FIRST_BAD]` | 保留首次异常和停止前后的日志，排查原因后按[模式切换](../README.md#模式切换)处理 |

`timing` 给出上电以来的峰值，`loop` 是一次服务耗时，`start_gap` 是连续两次服务入口间隔，二者均可能包含中断耗时，不能等同于 CPU 净占用或中断入口延迟

## 选择记录模式

各模式共用缓冲区，新开记录会覆盖前一批，先保存所需数据，一轮选择一个模式，确认记录已开始后再观察，发送 `trace dump` 冻结并导出，收到 `TRACE end` 才表示完整，可在重开记录前重复导出

| 命令 | 适用问题 | 导出内容 |
| --- | --- | --- |
| `trace on` | 目标有没有提交 | 最近 512 条控制提交和周期 MIT 发送事件 |
| `trace ht` | 查询、反馈、提交和硬件发送是否连续 | 三轴收发、原始字节、硬件事件与高擎窗口统计 |
| `trace cancel` | 哪条发送被硬件取消 | 首次取消附近的记录，触发后自动停止，仍需导出 |
| `trace release` | PA15 退出时各轴 STOP 和失能如何发出 | 仅在 RUN 中开启，等待退出请求，不改变模式 |
| `trace tilt` | 横滚或俯仰跟随慢、到位超调 | 两轴共 1024 条逐拍记录，10 ms 节拍约保留最后 5.12 s，另有三轴全程统计 |
| `trace yaw` | 航向回摆和响应 | 在线输出约 100 ms 一段的 `yaw_live`，可回读最近 512 段 |
| `trace vib` | 运动中有高频声响 | 按 IMU 序号保留最近 1024 组校正角速度、反馈和指令 |

### 分析控制器日志

下面的输入文件分别来自对应模式，保留原始串口文本，采集与离线解析分开进行

```powershell
python -B tools/analyze_tilt.py tilt.log --report tilt.json --timeline tilt.csv
python -B tools/summarize_yaw.py yaw.log --report yaw.json --timeline yaw.csv
python -B tools/analyze_ht.py ht.log --report ht.json --timeline ht.csv
python -B tools/analyze_vibration.py vib.log --ht-period-ms 10 --report vib.json
```

- `axis` 的 0、1、2 依次为 YAW、ROLL、PITCH，与 CAN 电机 ID 不同
- `ref_us` 是取控制快照的时刻，`event_us` 随事件类型而变，时间戳按 32 位无符号微秒计数处理回绕，`overwritten` 统计已覆盖的早期行
- `tilt` 的 `q_urad` 为关节编码器位置，`error_urad` 为姿态误差，`base_urad`、`filtered_urad`、`cmd_urad` 分别是限速起点、滤波目标、提交候选，`accepted` 只代表软件接受
- `previous_cancelled` 说明上次位置帧已确认取消，`limited` 说明本拍受步长限制，`cmd_minus_q_deg` 是请求与编码器的差，测量停后载荷超调还需底座停止时标和载荷姿态
- 同一镜像、同一工况的多个完整 RUN 窗口可用 [summarize_ht.py](../tools/summarize_ht.py) 汇总，逐拍 ROLL、PITCH 分析见 [analyze_tilt.py](../tools/analyze_tilt.py)

### 看懂总线事件

| 事件 | 含义 |
| --- | --- |
| 0 / 1 | 驱动接受或拒绝目标，YAW 接受仅表示写入发送缓存 |
| 2 / 3 | 周期 MIT 帧入队成功或失败 |
| 4–7 | 高擎查询和接收分类 |
| 8 / 9 | 硬件发送事件或时标配对未知，未知项不参与发帧间隔计算 |
| 10–12 | 达妙状态、参数应答和其他回包 |
| 13 | 硬件取消，用请求时刻排序 |

事件 8 的 `request_us` 取提交给 HAL 之前的时刻，`event_us` 为换算后的硬件帧起点，若没有时标，先检查 FDCAN1 的 `TxEventsNbr` 和配对结果

`trace release` 中，`triggered=false` 表示没有捕获退出，`manual_after_us` 记录满足手动条件的相对时间，核对各轴 `tx_us`、`cancel_us` 和 `feedback_us` 时以退出请求为零点，STOP 上线与电机实际卸力须分开判断

## 从电脑采集

在线采集需要 Python 3 和 `pyserial`，离线回放不要求连接设备，使用新的输出目录，避免多个程序同时占用同一串口

**主控串口**　[capture_ht.py](../tools/capture_ht.py) 会发送诊断和冻结命令，检查预期状态，不操作 PA15，下例只采集已处于手动状态的静止窗口

```powershell
python -B tools/capture_ht.py build/bench-logs/still-01 --port COM10 --state MANUAL --case still --build R26 --seconds 0.45
```

`--watch-cancel` 用于首次取消，`--watch-release` 要求 `--state RUN --case mode`，两者互斥，`--build` 仅记录操作者填写的版本标识

**达妙 USB2CAN**　[capture_dm_usb2can.py](../tools/capture_dm_usb2can.py) 读取达妙 16 字节上行包，需要预先配置好适配器，只读串口不会自动将 CAN 硬件设为静默模式

```powershell
python -B tools/capture_dm_usb2can.py build/dm-01 --port COM23 --seconds 7
python -B tools/capture_dm_usb2can.py build/dm-replay --replay build/dm-01 --seconds 7
```

保存采集目录中的 `raw.bin` 和 `reads.json`，实采与回放都生成 `frames.csv` 和 `summary.json`，默认跳过首秒，`host_read_us` 是整批数据到达主机的时间

**交叉核对**　使用同一轮的两份记录，针对输入格式选一条命令

```powershell
python -B tools/compare_dm_usb2can.py release.log build/dm-01 --report release.json
python -B tools/compare_can.py ht.log wire.csv --report comparison.json
python -B tools/analyze_yaw.py wire.csv --report wire-yaw.json --timeline wire-yaw.csv
```

- 第一条需要单次 `trace release` 导出和达妙原始目录，用于核对帧顺序与内容，报告文件需为新文件
- 后两条需要独立 CAN 设备的帧起点时标，CSV 列为 `time_us,id,extended,data`，依次为整数微秒、十六进制 ID、标准帧 0 或扩展帧 1、按线上顺序排列的十六进制数据，空帧数据留空，不能直接使用 USB 串口批次时间
- [analyze_dm_yaw.py](../tools/analyze_dm_yaw.py) 用于 R22 同参数记录的速度核对，需至少两段连续收发，首段拟合、后续复核，实测偏差的统计关系未用于控制器补偿
