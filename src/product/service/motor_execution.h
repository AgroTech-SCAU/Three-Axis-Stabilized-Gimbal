#ifndef _motor_execution_h_
#define _motor_execution_h_

#include "bus_motor/bus_motor.h"
#include "gimbal.h"

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //

/** @brief 同一接收帧的反馈和元数据，rx_timestamp_us 为 MCU 中断中的微秒时刻 */
typedef struct {
    BusMotorFeedback feedback;
    uint32_t rx_timestamp_us;
    uint32_t sequence;
    uint32_t age_ms;
} MotorExecutionFeedback;

typedef struct {
    void (*process)(void); /**< 推进两轴发现、查询和释放握手 */
    bool (*has_feedback)(uint16_t id); /**< 收到有效期内的反馈，可用于启动总线握手 */
    bool (*read)(uint16_t id, MotorExecutionFeedback* sample); /**< 复制已确认的反馈及同帧时间 */
    bool (*set_target)(uint16_t id, float position, float speed, uint32_t timeout_ms); /**< 位置 rad、速度参数 rad/s，返回是否入队 */
    void (*clear_target)(uint16_t id); /**< 取消当前外部目标 */
    void (*set_released)(uint16_t id, bool released); /**< 请求释放或重新接管 */
    bool (*is_released)(uint16_t id); /**< 已提交停止并收到后续有效反馈 */
    void (*trace_begin)(void); /**< 清空并开启查询与接收记录 */
    bool (*trace_take)(GimbalTraceFrame* frame); /**< 复制一条查询或接收事件 */
    uint32_t (*trace_end)(void); /**< 关闭并返回未消费事件丢失数 */
} MotorExecutionHtBackend;

typedef struct {
    void (*process)(void); /**< 推进接收、模式和启停握手 */
    bool (*is_ready)(void); /**< 握手完成且反馈有效 */
    bool (*read)(MotorExecutionFeedback* sample); /**< 复制已接收的反馈及同帧时间 */
    bool (*set_target)(float position, float speed, uint32_t timeout_ms); /**< 暂存位置 rad、速度参数 rad/s */
    GimbalTxResult (*submit_due)(float* position_rad); /**< 尝试提交到期的 MIT 命令，输出本次尝试的位置 */
    void (*clear_target)(void); /**< 取消当前外部目标 */
    void (*set_released)(bool released); /**< 请求释放或重新接管 */
    bool (*is_released)(void); /**< 已收到新的失能状态反馈 */
} MotorExecutionDmBackend;

typedef struct {
    const MotorExecutionHtBackend* ht;
    const MotorExecutionDmBackend* dm;
    void (*service_bus)(void); /**< 推进共享总线恢复，先于电机服务调用 */
    uint16_t pitch_id;
    uint16_t roll_id;
} MotorExecutionConfig;

// ! ========================= 接 口 函 数 声 明 ========================= ! //

/** @brief 绑定已初始化的后端，配置及其引用在服务生命周期内有效 */
void motor_execution_init(const MotorExecutionConfig* config);
/** @brief 在主循环消费反馈前推进总线与电机握手 */
void motor_execution_process_bus(void);
/** @brief 在同轮目标生成后提交到期的缓存命令，BUSY 或 QUEUED 时输出位置 rad */
GimbalTxResult motor_execution_submit_due_targets(float* position_rad);
/** @brief 主循环将一帧反馈按关节归一化，返回位置是否可用 */
bool motor_execution_read(GimbalAxis axis, GimbalMotorFeedback* motor);
/** @brief 请求关节位置 rad 和电机速度参数 rad/s，返回对应后端是否接受 */
bool motor_execution_set_target(GimbalAxis axis, float position, float speed, uint32_t timeout_ms);
/** @brief 取消指定轴的外部目标 */
void motor_execution_clear_target(GimbalAxis axis);
/** @brief 记住释放或接管请求，并交给所选轴的后端执行 */
void motor_execution_set_released(GimbalAxis axis, bool released);
/** @brief 查询后端是否确认释放 */
bool motor_execution_is_released(GimbalAxis axis);

/** @brief 前台启用高擎事件记录 */
void motor_execution_trace_begin(void);
/** @brief 前台非阻塞读取高擎查询或回包，已转换为云台轴号 */
bool motor_execution_trace_take(GimbalTraceFrame* frame);
/** @brief 前台关闭高擎采集并返回丢失数 */
uint32_t motor_execution_trace_end(void);

#endif
