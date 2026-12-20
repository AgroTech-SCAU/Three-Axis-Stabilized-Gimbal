#ifndef _assemble_h_
#define _assemble_h_

#include <stdbool.h>
#include <stdint.h>
#include "bus_motor/bus_motor.h"
#include "motor_execution.h"
extern volatile float g_yaw_velocity;
// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //

typedef enum {
    SYSTEM_STATUS_OK = 0,
    SYSTEM_STATUS_ERROR,
} SystemStatus;

extern const MotorExecutionHtBackend ht_execution_backend;
extern const MotorExecutionDmBackend dm_execution_backend;

// ! ========================= 接 口 函 数 声 明 ========================= ! //

/** @brief 查询前台和 CAN 中断是否需要发布采集事件 */
bool assemble_trace_active(void);
/** @brief 前台记录共享总线最近一次电机请求成功入队的时刻 */
void assemble_motor_tx_note(void);
/** @brief 周期续发失能与达妙接管前给上一条请求留出回包时间，不限制首次停止或故障处理 */
bool assemble_motor_slot_ready(void);
/** @brief 前台检查对侧周期请求的回包间隔，未到期时保留本次调度机会 */
bool assemble_periodic_slot_ready(GimbalAxis axis);
/** @brief 周期 MIT、达妙失能续发或高擎查询成功入队后调用，首次停止和故障处理不等待 */
void assemble_periodic_tx_note(GimbalAxis axis);
/** @brief 前台在高擎位置与速度上限成功入队后记录短暂回包间隔，只影响周期 MIT */
void assemble_ht_position_tx_note(void);
/** @brief 采集期间按值复制一条查询或接收记录，队列满时累计丢弃数 */
void assemble_trace_push(const GimbalTraceFrame* frame);
SystemStatus assemble_gimbal(void);
SystemStatus assemble_user_io(void);
SystemStatus assemble_delay(void);
SystemStatus assemble_log(void);
SystemStatus assemble_rgb(void);
SystemStatus assemble_imu(void);
SystemStatus assemble_ht_motor(void);
void assemble_ht_motor_process(void);
void assemble_ht_motor_set_released(uint16_t id, bool released);
bool assemble_ht_motor_is_released(uint16_t id);
bool assemble_ht_motor_has_feedback(uint16_t id);
bool assemble_ht_motor_get_raw_position(uint16_t id, float* position);
bool assemble_ht_motor_set_target_position(uint16_t id, float position);
bool assemble_ht_motor_set_target_position_speed(uint16_t id, float position, float speed);
bool assemble_ht_motor_set_target_speed(uint16_t id, float speed);
bool assemble_ht_motor_get_feedback_snapshot_age(uint16_t id, BusMotorFeedback* feedback, uint32_t* age_ms);
/** @brief 返回有后续反馈确认的编码器快照，样本及元数据来自同一帧 */
bool assemble_ht_motor_read_feedback(uint16_t id, MotorExecutionFeedback* sample);
bool assemble_ht_motor_set_control_target(uint16_t id, float position, float speed, uint32_t timeout_ms);
void assemble_ht_motor_cancel_control(uint16_t id);
SystemStatus assemble_dm_motor(void);
void assemble_dm_motor_process(void);
/** @brief 目标更新后提交到期的 MIT 帧，BUSY 和 QUEUED 时返回本次尝试的位置 rad */
GimbalTxResult assemble_dm_motor_submit_due_target(float* position_rad);
void assemble_dm_motor_set_position_limits(float min_position, float max_position);
/** @brief 绑定运行中 MIT 位置指令的最大变化率 rad/s，取项目 YAW 轴的 max_speed */
void assemble_dm_motor_set_run_speed_limit(float max_speed_rad_s);
void assemble_dm_motor_set_released(bool released);
bool assemble_dm_motor_is_released(void);
bool assemble_dm_motor_get_last_sent_target(float* position);
bool assemble_dm_motor_get_feedback_snapshot(BusMotorFeedback* feedback);
bool assemble_dm_motor_get_feedback_snapshot_age(BusMotorFeedback* feedback, uint32_t* age_ms);
/** @brief 读取最新已接收的达妙反馈及其共同发布的时间戳、序号 */
bool assemble_dm_motor_read_feedback(MotorExecutionFeedback* sample);
bool assemble_dm_motor_set_target_position_guarded(float position, float speed, uint32_t timeout_ms);
void assemble_dm_motor_clear_control_target(void);
bool assemble_ht_motor_get_feedback_snapshot(uint16_t id, BusMotorFeedback* feedback);
bool assemble_dm_motor_has_feedback(void);
bool assemble_dm_motor_is_ready(void);
bool assemble_dm_motor_get_position(float* position);
bool assemble_dm_motor_set_target_position(float position, float speed);

#endif
