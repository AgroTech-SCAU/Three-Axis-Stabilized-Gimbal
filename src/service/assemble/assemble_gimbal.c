#include "assemble.h"

#include "attitude.h"
#include "gimbal_config.h"
#include "delay.h"
#include "log.h"
#include "motor_execution.h"
#include "stm32_hal_bmi088.h"
#include "stm32_hal_can.h"
#include "stm32_hal_uart.h"
#include "user_io.h"

#include <math.h>
#include <stdio.h>

// ! ========================= 变 量 声 明 ========================= ! //

static ms_t s_gimbal_can1_recovery_error_log_timer;
static ms_t s_gimbal_can1_recovery_progress_log_timer;
static bool s_gimbal_can1_recovery_active;

// ! ========================= 私 有 函 数 声 明 ========================= ! //

static void gimbal_service_can(void);
static void gimbal_read_irq_timing(GimbalIrqTiming* timing);
static void gimbal_format_led_diagnostics(char* text, uint32_t capacity);

// ! ========================= 变 量 定 义 ========================= ! //

static const MotorExecutionConfig motor_config = {
    .ht = &ht_execution_backend,
    .dm = &dm_execution_backend,
    .service_bus = gimbal_service_can,
    .pitch_id = GIMBAL_PITCH_MOTOR_ID,
    .roll_id = GIMBAL_ROLL_MOTOR_ID,
};

static const GimbalPortOps gimbal_ops = {
    .process_motor_bus = motor_execution_process_bus,
    .submit_due_targets = motor_execution_submit_due_targets,
    .read_motor = motor_execution_read,
    .set_motor_target = motor_execution_set_target,
    .clear_motor_target = motor_execution_clear_target,
    .set_motor_released = motor_execution_set_released,
    .is_motor_released = motor_execution_is_released,
    .read_console_byte = uart1_read_byte,
    .take_console_rx_reset = uart1_take_rx_reset,
    .write_console = uart1_write_it,
    .format_led_diagnostics = gimbal_format_led_diagnostics,
    .read_irq_timing = gimbal_read_irq_timing,
};

// ! ========================= 接 口 函 数 实 现 ========================= ! //

SystemStatus assemble_gimbal(void) {
    if(assemble_delay() != SYSTEM_STATUS_OK || assemble_log() != SYSTEM_STATUS_OK) {
        return SYSTEM_STATUS_ERROR;
    }
    log_info("BOOT gimbal-execution-20261201");
    if(assemble_user_io() != SYSTEM_STATUS_OK || assemble_imu() != SYSTEM_STATUS_OK) {
        return SYSTEM_STATUS_ERROR;
    }
    AttitudeConfig attitude_config = attitude.default_config();
    if(attitude.init(&attitude_config) != ATTITUDE_OK) {
        return SYSTEM_STATUS_ERROR;
    }
    delay_ms(100u);
    if(assemble_dm_motor() != SYSTEM_STATUS_OK) {
        return SYSTEM_STATUS_ERROR;
    }
    delay_ms(100u);
    if(assemble_ht_motor() != SYSTEM_STATUS_OK) {
        return SYSTEM_STATUS_ERROR;
    }
    delay_ms(100u);
    if(!uart1_console_init()) {
        log_warn("UART RX retry");
    }
    delay_ms(500u);
    GimbalConfig config = gimbal_project_config(&gimbal_ops);
    const GimbalAxisConfig* yaw = &config.control.axis[GIMBAL_AXIS_YAW];
    float scale = yaw->direction * yaw->ratio;
    if(!isfinite(scale) || scale == 0.0f) {
        return SYSTEM_STATUS_ERROR;
    }
    float first = yaw->zero + yaw->min_angle / scale;
    float second = yaw->zero + yaw->max_angle / scale;
    assemble_dm_motor_set_position_limits(fminf(first, second), fmaxf(first, second));
    assemble_dm_motor_set_run_speed_limit(yaw->max_speed);
    motor_execution_init(&motor_config);
    return gimbal.init(&config) == GIMBAL_STATUS_OK ? SYSTEM_STATUS_OK : SYSTEM_STATUS_ERROR;
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //

static void gimbal_read_irq_timing(GimbalIrqTiming* timing) {
    timing->can_rx_us = can1_rx_irq_peak_us();
    timing->imu_dma_us = stm32_bmi088_dma_irq_peak_us();
    timing->imu_critical_us = stm32_bmi088_irq_mask_peak_us();
}

/** @brief 灯态摘要，tx 为完成数/接受数 */
static void gimbal_format_led_diagnostics(char* text, uint32_t capacity) {
    if(text == NULL || capacity == 0u) {
        return;
    }
    static const char* const indicator_names[] = { "WAIT", "RUN", "FAULT", "MANUAL" };
    const UserIoState* state = user_io.get_state();
    const char* target = "INIT";
    if(state->initialized && (unsigned)state->indicator < sizeof(indicator_names) / sizeof(indicator_names[0])) {
        target = indicator_names[state->indicator];
    }
    const char* submit = !state->submit_attempted ? "NONE" : state->last_submit_status == USER_IO_STATUS_OK     ? "OK"
                                                         : state->last_submit_status == USER_IO_STATUS_LED_BUSY ? "BUSY"
                                                                                                                : "ERR";
    (void)snprintf(text, capacity,
                   "state=%s init=%s send=%s tx=%lu/%lu err=%lu/%lu",
                   target, state->led_init_ok ? "OK" : "FAIL", submit,
                   (unsigned long)state->tx.completed_count, (unsigned long)state->tx.started_count,
                   (unsigned long)state->error_count, (unsigned long)state->tx.error_count);
}

/** @brief 推进板上共享 CAN1 的恢复并报告总线状态 */
static void gimbal_service_can(void) {
    bool can1_recovered = false;
    BspCanStatus can1_status = can_service_recovery(&hfdcan1, &can1_recovered);
    BspCanHealth health;
    bool have_health = can_get_health(&hfdcan1, &health) == STM32_HAL_CAN_OK;

    if(have_health && health.recovery_in_progress && !s_gimbal_can1_recovery_active) {
        s_gimbal_can1_recovery_active = true;
        log_warn("CAN1 recovery started cause_lec=%lu fault_irq=0x%lX fault_lec=%lu fault_act=%lu fault_ep=%lu fault_warn=%lu fault_busoff=%lu fault_txerr=%lu fault_rxerr=%lu free=%lu backoff=%lu ms",
                 (unsigned long)health.last_recovery_error_code,
                 (unsigned long)health.last_fault_irq_flags,
                 (unsigned long)health.last_fault_error_code,
                 (unsigned long)health.last_fault_activity,
                 (unsigned long)health.last_fault_error_passive,
                 (unsigned long)health.last_fault_warning,
                 (unsigned long)health.last_fault_bus_off,
                 (unsigned long)health.last_fault_tx_error_count,
                 (unsigned long)health.last_fault_rx_error_count,
                 (unsigned long)health.last_recovery_tx_fifo_free_level,
                 (unsigned long)health.recovery_backoff_ms);
    }

    if(have_health && health.recovery_in_progress && s_gimbal_can1_recovery_active &&
       delay_nb_ms(&s_gimbal_can1_recovery_progress_log_timer, 2000u)) {
        log_warn("CAN1 recovery waiting age=%lu ms lec=%lu act=%lu ep=%lu busoff=%lu txerr=%lu rxerr=%lu free=%lu",
                 (unsigned long)(HAL_GetTick() - health.recovery_started_ms),
                 (unsigned long)health.last_error_code,
                 (unsigned long)health.activity,
                 (unsigned long)health.error_passive,
                 (unsigned long)health.bus_off,
                 (unsigned long)health.tx_error_count,
                 (unsigned long)health.rx_error_count,
                 (unsigned long)health.tx_fifo_free_level);
    }

    if(can1_recovered) {
        s_gimbal_can1_recovery_active = false;
        if(have_health) {
            log_warn("CAN1 recovery complete count=%lu lec=%lu act=%lu busoff=%lu txerr=%lu rxerr=%lu free=%lu",
                     (unsigned long)health.recovery_count,
                     (unsigned long)health.last_error_code,
                     (unsigned long)health.activity,
                     (unsigned long)health.bus_off,
                     (unsigned long)health.tx_error_count,
                     (unsigned long)health.rx_error_count,
                     (unsigned long)health.tx_fifo_free_level);
        }
        else {
            log_warn("CAN1 recovery complete");
        }
    }
    else if(can1_status != STM32_HAL_CAN_OK &&
            delay_nb_ms(&s_gimbal_can1_recovery_error_log_timer, 1000u)) {
        log_error("CAN1 recovery service: %s", can_error_code_to_str(can1_status));
    }
}
