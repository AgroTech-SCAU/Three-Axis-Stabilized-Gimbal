#ifndef _stm32_hal_bmi088_h_
#define _stm32_hal_bmi088_h_

#include <stdint.h>

#include "imu/bmi088.h"
#include "main.h" // IWYU pragma: keep

// ! ========================= 接 口 函 数 声 明 ========================= ! //

const Bmi088PortOps* stm32_bmi088_get_ops(void);
uint16_t stm32_bmi088_get_accel_int_pin(void);
uint16_t stm32_bmi088_get_gyro_int_pin(void);

/**
 * @brief 注册 BMI088 所需的 EXTI 和 SPI 回调
 *
 * 将板级 wiring 下沉到平台层，避免组装层直接依赖底层回调注册细节
 */
void stm32_bmi088_register_callbacks(void);
void stm32_bmi088_spi_txrx_complete_callback(SPI_HandleTypeDef* hspi);
void stm32_bmi088_spi_error_callback(SPI_HandleTypeDef* hspi);

/** @brief 上电以来 SPI2 DMA 完成回调的最大耗时，含抢占，单位 us 向上取整，尚无样本时为 0 */
uint32_t stm32_bmi088_dma_irq_peak_us(void);
/** @brief 上电以来 BMI088 最外层临界区的最大耗时，覆盖嵌套调用，单位 us 向上取整，尚无样本时为 0 */
uint32_t stm32_bmi088_irq_mask_peak_us(void);

#endif
