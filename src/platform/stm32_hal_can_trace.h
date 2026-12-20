#ifndef _stm32_hal_can_trace_h_
#define _stm32_hal_can_trace_h_

#include "stm32_hal_can.h"

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //

typedef struct {
    uint32_t id;
    uint32_t request_us;
    uint32_t start_us;
    uint8_t data[8];
    uint8_t len;
    uint8_t marker;
    bool valid;
    bool cancelled; /**< TXBCF 确认取消且 TXBTO 未置位，无线上起点 */
} CanTxObservation;

typedef struct {
    uint32_t queued;
    uint32_t confirmed;
    uint32_t cancelled;
    uint32_t lost;
    uint32_t conflicts;
    bool available;
} CanTraceCounters;

// ! ========================= 接 口 函 数 声 明 ========================= ! //

/** @brief 在 FDCAN1 启动前配置 1 Mbit/s 经典 CAN 的帧起点时标，失败只影响观测 */
void can1_trace_init(void);
/** @brief 前台开始一次新窗口，清除上个窗口未读事件 */
void can1_trace_begin(void);
/** @brief 前台提交经典帧时使用，返回 HAL 入队结果，关闭采集时保持原发送头 */
HAL_StatusTypeDef can1_trace_submit(FDCAN_TxHeaderTypeDef* header, const uint8_t* data, uint8_t len);
/** @brief 前台非阻塞读取一个硬件事件，只有 valid 为真时 start_us 才可与 DWT 比较 */
bool can1_trace_take(CanTxObservation* out);
/** @brief 总线恢复时废弃未决配对，不干预总线恢复 */
void can1_trace_invalidate(void);
/** @brief 前台停采并返回该窗口计数，queued 减 confirmed 为未确认数 */
CanTraceCounters can1_trace_end(void);

#endif
