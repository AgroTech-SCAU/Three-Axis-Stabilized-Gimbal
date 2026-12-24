# 三轴增稳云台

基于 STM32H723VGT6 和 BMI088 的三轴增稳固件，通过一条经典 CAN 总线控制达妙 YAW 和高擎 ROLL、PITCH 电机，用 PA15 在手动瞄准与姿态增稳之间切换

**RollTracking 手动启动版** · [编译与烧录](#编译与烧录) · [模式切换](#模式切换) · [串口与采集](docs/diagnostics.md) · [抑振版实测](docs/roll-tracking.md) · [第一阶段验证](docs/validation.md)

EIDE 的 Debug 和 Release 默认构建 RollTracking 抑振版，上电标定完成后等待 PA15 按键，接管时锁定当前姿态，切换模式不会重设机械零位

ROLL 外环启用短时超前补偿与回摆抑制，基础增益为 `Kp = 0.562`、`Kd = 0.0227`，目标滤波时间常数 11.7 ms，YAW 沿用 MIT 参数 `Kp = 2.0`、`Kd = 0.05`

> [!WARNING]
> [新机构 R26 三轴实测](docs/r26-final.md)中 ROLL 出现约 3.41 Hz 的持续振荡，人工干预后振幅才减小，旧基线未通过自主稳定性验证，请勿用该基线做带动力演示

[ROLL 跟随延迟与抑振对照](docs/roll-tracking.md)　抑振版在底座运动和平台受力两轮实测中均自行回稳，撤力后仍有短时回摆，部分三轴组合仿真的停后反向峰值仍增加

[ROLL 振荡复现与离线修正](docs/roll-blend.md)　早期 RollBlend 对照与原始实测分析

[ROLL 单轴 MPC 台架记录与离线复现](docs/mpc.md)　固定底座 +1° 单次定位用时 344 ms 进入 ±0.2° 误差带，超调 0.025°，数据来自板载 IMU 相对测量，[第三版动态实测](docs/mpc.md#第三版动态实测)中运动预报未进入持续跟随

[三轴开源方案复现与本机对照](docs/open-gimbal.md)　开源控制器、关节逆解和预报重试的对照在主机运行，不改变上电行为

[ROLL 跟随与回摆对照](docs/roll-compare.md)　离线比较 R26、MPC、LQR 和 LQG，MPC 与 LQR 在实机快速侧倾时跟随滞后，仅保留在独立台架构建中

> [!WARNING]
> 手动模式仍在收发 CAN 帧，高擎反馈没有独立的失能确认位，绿灯不能证明三轴已经卸力
>
> 上电前固定底座，确保活动区无人且可从防护区外独立断电，发生持续振荡、突跳或无法退出时立即从区外切断动力，不用手推平台或制动

## 硬件与坐标

| 关节 | 旋转轴 | 电机配置 | CAN ID | 软件范围 |
| --- | --- | --- | ---: | ---: |
| YAW 航向 | 外框 Z | 达妙 DMG6220，MIT 模式，Master ID 0 | 1 | ±120° |
| ROLL 横滚 | 中框 X | 高擎 5047_36 | 8 | ±90° |
| PITCH 俯仰 | 内框 Y | 高擎 6056_36 | 2 | ±90° |

- FDCAN1 使用经典 CAN，速率 1 Mbit/s，达妙使用标准帧，高擎使用扩展帧
- IMU 坐标为 X 向前、Y 向左、Z 向上，关节按右手定则取正，内部单位为 rad 和 rad/s
- 关节零位、方向和范围按当前台架设置，移植到其他机构时先核对机械行程、线束余量和[轴参数](src/product/assemble/gimbal_config.c)
- BMI088 采用六轴 Mahony 姿态估计，没有绝对航向观测，长时间运行时 YAW 可能漂移

## 编译与烧录

1. **准备工程**　仓库保留 [robot.ioc](robot.ioc) 和 [main.c](Core/Src/main.c)，未跟踪 HAL、CMSIS、启动文件和其余 CubeMX 生成文件，首次克隆需先用 STM32CubeMX 生成这些依赖，工程记录的版本为 CubeMX 6.17.0 和 STM32CubeH7 1.13.0
2. **核对生成结果**　保留 `main.c` 用户代码区的 `entry.h`、`entry_init()` 与 `entry_loop()`，检查 `Core/Src/fdcan.c` 中 FDCAN1 的 `TxEventsNbr`，实测配置为 8，设为 0 时缺少硬件发送时标
3. **构建**　用 VS Code 打开 [robot.code-workspace](robot.code-workspace)，在 EIDE 中配置 Arm GNU Toolchain，更新工程后重新加载 [eide.yml](.eide/eide.yml)，选择 Debug 或 Release 执行 `rebuild`，产物为 `build/Debug/robot.hex` 或 `build/Release/robot.hex`
4. **写入**　核对目标板和[实测固件标识](docs/roll-tracking.md#默认构建与实测固件)，使用 OpenOCD、`cmsis-dap` 和 `stm32h7x`，执行 `build and flash` 并确认校验成功，首次启动通过 USART1 核对 `roll=RollTracking` 和 `GIMBAL MANUAL BENCH; wait for PA15`

> [!IMPORTANT]
> 直接执行 `flash` 会使用上次构建的产物，移除全部台架宏会恢复上电自动接管，编译失败或版本不明时不要烧录

**找不到 `entry.h` 或 `bus_motor/dm_motor.h` 时**，检查编译命令是否含 `-Isrc/product/app` 和 `-Isrc/components/device`，若仍是旧目录，在 EIDE 项目树重新加载工程，执行 `clean` 再 `rebuild`，避免直接修改自动生成的 `builder.params`

## 模式切换

上电后保持静止，通过 USART1（921600 baud，8N1）发送 `status`，确认 IMU 标定达到 `2000/2000`、状态为 `MANUAL` 且 `fault=NONE` 后再请求接管

| 指示灯 | 当前状态 | PA15 行为 |
| --- | --- | --- |
| 绿色常亮 | 手动瞄准 | 按一次请求增稳，等待反馈和电机握手 |
| 蓝色常亮 | 姿态增稳 | 按一次请求释放三轴，等待返回手动 |
| 黄色慢闪 | 初始化、等待输入或切换中 | 若为 `REARMING`，再按一次可取消接管 |
| 红色快闪 | 故障或安全停止 | 排除故障后，锁存故障的首次按键只确认故障并请求释放，回到手动后需另按一次才接管 |

若接管一直停在黄灯，用 `status` 查看 `run_block`、`input` 和轴反馈，超出软件范围或姿态不可控时不会自动拉回

## 代码导航

| 入口 | 职责 |
| --- | --- |
| [应用](src/product/app) · [服务](src/product/service) | 按键、指示灯、姿态估计、模式切换、执行与记录 |
| [控制算法](src/product/domain) · [硬件装配](src/product/assemble) | 关节映射、目标生成、调度、轴参数与电机握手 |
| [电机](src/components/device/bus_motor) · [IMU](src/components/device/imu) · [RGB](src/components/device/rgb_led) | 可复用的设备接口与协议驱动 |
| [平台适配](src/platform) · [基础组件](src/components/infra) | STM32 HAL、微秒时钟、日志与延时 |
| [分析工具](tools) | 串口采集、总线对照与主机仿真 |
