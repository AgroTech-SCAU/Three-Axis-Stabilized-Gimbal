#ifndef _stm32_hal_dwt_h_
#define _stm32_hal_dwt_h_

#include <stdint.h>

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //



typedef enum {
    DWT_CAN_RX,
    DWT_IMU_DMA,
    DWT_IMU_MASK,
    DWT_PEAK_COUNT
} DwtPeakId;

typedef struct {
    uint32_t elapsed_us;
    uint32_t at_us;
} DwtPeak;

// ! ========================= 接 口 函 数 声 明 ========================= ! //

void dwt_init(void);
uint32_t dwt_get_us(void);
/** @brief 将一次 DWT 周期差按初始化时的系统频率换算为整微秒，向上取整，未初始化时返回 0 */
uint32_t dwt_cycles_to_us_ceil(uint32_t cycles);

/** @brief 前台清空并开启当前窗口的耗时统计 */
void dwt_peaks_begin(void);
/** @brief 中断或临界区出口记录 DWT 周期差，仅新峰值读取微秒时钟 */
void dwt_peak_note(DwtPeakId id, uint32_t cycles);
/** @brief 前台停止采集，复制各窗口峰值与发生时标，未采到的项为零 */
void dwt_peaks_end(DwtPeak out[DWT_PEAK_COUNT]);

#endif
