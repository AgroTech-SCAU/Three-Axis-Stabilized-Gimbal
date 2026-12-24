#ifndef _gimbal_trace_h_
#define _gimbal_trace_h_

#include "gimbal_control.h"

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //

typedef enum {
    TRACE_TARGET_ACCEPTED,
    TRACE_TARGET_REJECTED,
    TRACE_MIT_QUEUED,
    TRACE_MIT_BUSY,
    TRACE_HT_QUERY,
    TRACE_HT_FEEDBACK,
    TRACE_HT_STATUS,
    TRACE_HT_OTHER,
    TRACE_CAN_TX,
    TRACE_CAN_UNKNOWN,
    TRACE_DM_FEEDBACK,
    TRACE_DM_PARAMETER,
    TRACE_DM_OTHER,
    TRACE_CAN_CANCELLED,
} GimbalTraceEvent;

typedef struct {
    GimbalTraceEvent event;
    GimbalAxis axis;
    uint32_t event_us;   /**< DWT 尝试或接收时刻，硬件事件为换算后的帧起点 */
    uint32_t request_us; /**< 硬件事件关联的发送请求时刻 */
    uint32_t due_ms;
    uint32_t attempt_ms;
    uint32_t sequence;
    uint32_t id;
    uint8_t data[8];
    uint8_t dlc;
    uint8_t marker;
    bool extended;       /**< 原始 CAN 帧使用 29 位标识符 */
    uint8_t result;      /**< 查询为平台返回值，0 表示成功入队 */
} GimbalTraceFrame;

typedef struct {
    uint32_t elapsed_us;
    uint32_t at_us;
} GimbalTracePeak;

typedef struct {
    GimbalTracePeak can_rx, imu_dma, imu_mask;
    uint32_t dropped, queued, confirmed, cancelled, lost, conflicts;
    uint32_t fifo_free, tx_errors, rx_errors, recoveries;
    bool available;
} GimbalTraceBus;

typedef struct {
    void (*begin)(void); /**< 前台开启电机与总线诊断窗口 */
    bool (*take)(GimbalTraceFrame* frame); /**< 前台非阻塞复制下一条记录，空时返回 false */
    void (*end)(GimbalTraceBus* bus); /**< 停采并交付本次窗口统计 */
} GimbalTraceOps;

// ! ========================= 接 口 函 数 声 明 ========================= ! //

/** @brief 前台初始化记录状态，默认关闭 */
void gimbal_trace_reset(void);
/** @brief 前台开始一轮新的环形采集，覆盖旧记录 */
void gimbal_trace_start(void);
/** @brief 前台按 IMU 序号记录三轴校正角速度、反馈与外环指令，覆盖旧窗口 */
void gimbal_trace_start_vibration(void);
/** @brief 仅观测 YAW 外环尝试，分段在线输出并保留最近记录，不切换模式 */
void gimbal_trace_start_yaw(void);
/** @brief 累计三轴外环统计，逐次保留最近的 ROLL 和 PITCH 提交、误差与反馈，退出增稳后停采 */
void gimbal_trace_start_tilt(void);
#ifdef GIMBAL_MPC_BENCH
/** @brief 标记一次台架试验，角度 rad，已录到前段才接受，保留标记后 2.5 s */
bool gimbal_trace_trial(uint32_t us, GimbalAxis axis, float initial, float from, float target);
#endif
/** @brief 开启高擎专用窗口，ops 在整个窗口内有效 */
void gimbal_trace_start_ht(const GimbalTraceOps* ops, uint32_t now_us);
/** @brief 前台观察首次硬件取消，保留触发前后事件后停采，仍由 freeze 请求导出，ops 在整个窗口内有效 */
void gimbal_trace_start_cancel(const GimbalTraceOps* ops, uint32_t now_us);
/** @brief 前台等待本次增稳退出，保留首次释放和维护重发，ops 在整个窗口内有效 */
void gimbal_trace_start_release(const GimbalTraceOps* ops, uint32_t now_us);
/** @brief 前台在 PA15 退出增稳并提交首条失能指令前记录时标，不触发模式切换 */
void gimbal_trace_release_requested(uint32_t now_us);
/** @brief 每轮控制后记录手动模式与绿灯的逻辑条件，不能证明实际卸力 */
void gimbal_trace_release_state(uint32_t now_us, bool manual, bool ready);
/** @brief 在一轮控制结束后消费总线快照，按 IMU 序号累计运行期统计 */
void gimbal_trace_collect(uint32_t ref_us, const GimbalMeasurement* measurement, const GimbalMotorFeedback* motors,
                          const GimbalControl* control);
/** @brief 前台在本轮结束时更新各分段耗时峰值，所有时刻均为同一微秒计数 */
void gimbal_trace_loop(uint32_t begin, uint32_t imu_end, uint32_t bus, uint32_t control, uint32_t end);
/** @brief 前台保存一次提交及其输入快照，单位为 MCU 时钟 us 和 rad，不做外部 I/O */
void gimbal_trace_record(uint32_t ref_us, uint32_t event_us, const GimbalMeasurement* measurement, const GimbalMotorFeedback* motors,
                         const GimbalControl* control, GimbalAxis axis, GimbalTraceEvent event, float target);
/** @brief 前台冻结当前记录并从最老记录开始导出，重复请求可重读同一批数据 */
void gimbal_trace_freeze(void);
/** @brief 前台限频导出，写接口在返回 true 前须复制整行，忙时保留当前行 */
void gimbal_trace_drain(uint32_t now_us, bool (*write_line)(const char*, uint32_t));

#endif
