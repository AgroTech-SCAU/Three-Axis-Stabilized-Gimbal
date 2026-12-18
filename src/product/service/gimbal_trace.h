#ifndef _gimbal_trace_h_
#define _gimbal_trace_h_

#include "gimbal_control.h"

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //

typedef enum {
    TRACE_TARGET_ACCEPTED,
    TRACE_TARGET_REJECTED,
    TRACE_MIT_QUEUED,
    TRACE_MIT_BUSY,
} GimbalTraceEvent;

// ! ========================= 接 口 函 数 声 明 ========================= ! //

/** @brief 前台初始化记录状态，默认关闭 */
void gimbal_trace_reset(void);
/** @brief 前台开始一轮新的环形采集，覆盖旧记录 */
void gimbal_trace_start(void);
/** @brief 前台保存一次提交及其输入快照，单位为 MCU 时钟 us 和 rad，不做外部 I/O */
void gimbal_trace_record(uint32_t ref_us, uint32_t event_us, const GimbalMeasurement* measurement, const GimbalMotorFeedback* motors,
                         const GimbalControl* control, GimbalAxis axis, GimbalTraceEvent event, float target);
/** @brief 前台冻结当前记录并从最老记录开始导出，重复请求可重读同一批数据 */
void gimbal_trace_freeze(void);
/** @brief 前台限频导出，写接口在返回 true 前须复制整行，忙时保留当前行 */
void gimbal_trace_drain(uint32_t now_us, bool (*write_line)(const char*, uint32_t));

#endif
