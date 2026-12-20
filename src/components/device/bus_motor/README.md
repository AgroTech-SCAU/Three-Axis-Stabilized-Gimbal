# 总线电机接口

`bus_motor` 提供统一配置、反馈和控制接口，私有参数通过 `driver_config` 传入

当前云台使用达妙 YAW 1、高擎 ROLL 8 和 PITCH 2，共用 FDCAN1，型号与软件范围见[硬件与坐标](../../../../README.md#硬件与坐标)

[达妙装配](../../../product/assemble/assemble_dm_motor.c)和[高擎装配](../../../product/assemble/assemble_ht_motor.c)负责握手与目标提交，通过 `BusMotorPortOps` 对接 FDCAN 收发，型号换算和协议编码留在设备层

| 实现 | 用途 |
|---|---|
| `dm_motor.*` 与 `dm_motor/` | 达妙驱动与协议版本 |
| `ht_motor.*` | 高擎驱动 |
| `dji_motor.*` | 保留 M3508/C620 与 M2006/C610 兼容接口 |
| `agv_motor.*` | 保留通用兼容实现 |

角度使用 rad，角速度使用 rad/s，云台方向、比例和机械零位在项目配置中换算

DJI 反馈按输出轴换算，型号由 `DjiMotorConfig` 指定，未提供时使用原 M2006 默认值
