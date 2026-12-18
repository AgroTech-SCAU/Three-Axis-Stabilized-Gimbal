#ifndef _stm32_hal_dwt_h_
#define _stm32_hal_dwt_h_

#include <stdint.h>

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //



// ! ========================= 接 口 函 数 声 明 ========================= ! //

void dwt_init(void);
uint32_t dwt_get_us(void);
/** @brief 将一次 DWT 周期差按初始化时的系统频率换算为整微秒，向上取整，未初始化时返回 0 */
uint32_t dwt_cycles_to_us_ceil(uint32_t cycles);

#endif
