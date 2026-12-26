#include "assemble.h"

#include "attitude.h"
#include "gimbal_config.h"
#include "delay.h"
#include "log.h"
#include "motor_execution.h"
#include "stm32_hal_bmi088.h"
#include "stm32_hal_can.h"
#include "stm32_hal_can_trace.h"
#include "stm32_hal_dwt.h"
#include "stm32_hal_uart.h"
#include "user_io.h"

#include <math.h>
#include <stdio.h>

// ! ========================= 变 量 声 明 ========================= ! //

#define MOTOR_TRACE_DEPTH 16u
/* 1 Mbit/s 台架查询帧起点至回包出 FIFO 实测峰值 597 us */
#define MOTOR_REPLY_GAP_US 650u
static uint32_t last_motor_tx_us;
/* 10 ms 台架的达妙正常回包约 245 us，高擎还要在收到反馈后提交位置 */
#define DM_REPLY_GAP_US 350u
static uint32_t periodic_tx_us;
static bool periodic_is_yaw, periodic_pending;
/* 10 ms 静止台架保留段中，高擎位置请求到同轴空帧最大 464 us */
#define HT_POSITION_REPLY_GAP_US 500u
static uint32_t ht_position_tx_us;
static bool ht_position_pending;

static volatile bool trace_active;
static GimbalTraceFrame trace_frames[MOTOR_TRACE_DEPTH];
static volatile uint32_t trace_in, trace_out, trace_dropped;
static ms_t s_gimbal_can1_recovery_error_log_timer;
static ms_t s_gimbal_can1_recovery_progress_log_timer;
static bool s_gimbal_can1_recovery_active;

// ! ========================= 私 有 函 数 声 明 ========================= ! //

static void gimbal_service_can(void);
static void motor_trace_begin(void);
static bool motor_trace_take(GimbalTraceFrame* frame);
static uint32_t motor_trace_end(void);
static void trace_begin(void);
static bool trace_take(GimbalTraceFrame* frame);
static void trace_end(GimbalTraceBus* bus);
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

static const GimbalTraceOps trace_ops = {
    .begin = trace_begin,
    .take = trace_take,
    .end = trace_end,
};

static const GimbalPortOps gimbal_ops = {
    .trace = &trace_ops,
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

void assemble_motor_tx_note(void) {
    last_motor_tx_us = delay_now_us();
}

bool assemble_motor_slot_ready(void) {
    return delay_now_us() - last_motor_tx_us >= MOTOR_REPLY_GAP_US;
}

bool assemble_periodic_slot_ready(GimbalAxis axis) {
    if(axis == GIMBAL_AXIS_YAW && ht_position_pending) {
        if(delay_now_us() - ht_position_tx_us < HT_POSITION_REPLY_GAP_US) return false;
        ht_position_pending = false;
    }
    if(!periodic_pending || periodic_is_yaw == (axis == GIMBAL_AXIS_YAW)) return true;
    uint32_t gap = periodic_is_yaw ? DM_REPLY_GAP_US : MOTOR_REPLY_GAP_US;
    if(delay_now_us() - periodic_tx_us < gap) return false;
    periodic_pending = false;
    return true;
}

void assemble_periodic_tx_note(GimbalAxis axis) {
    periodic_tx_us = last_motor_tx_us;
    periodic_is_yaw = axis == GIMBAL_AXIS_YAW;
    periodic_pending = true;
}

void assemble_ht_position_tx_note(void) {
    ht_position_tx_us = last_motor_tx_us;
    ht_position_pending = true;
}

bool assemble_trace_active(void) {
    return trace_active;
}

void assemble_trace_push(const GimbalTraceFrame* frame) {
    /* 查询在前台，反馈在 CAN IRQ，两者共享固定长度的发布操作 */
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    if(trace_in - trace_out < MOTOR_TRACE_DEPTH) {
        trace_frames[trace_in % MOTOR_TRACE_DEPTH] = *frame;
        ++trace_in;
    }
    else {
        ++trace_dropped;
    }
    __set_PRIMASK(key);
}

SystemStatus assemble_gimbal(void) {
    if(assemble_delay() != SYSTEM_STATUS_OK || assemble_log() != SYSTEM_STATUS_OK) {
        return SYSTEM_STATUS_ERROR;
    }
#ifdef GIMBAL_TILT_LEAD_BENCH
    log_info("BOOT gimbal-execution-20261201 tilt=TiltLead");
#elif defined(GIMBAL_ROLL_SETTLE_BENCH)
    log_info("BOOT gimbal-execution-20261201 roll=RollSettle");
#elif defined(GIMBAL_ROLL_TRACKING_BENCH)
    log_info("BOOT gimbal-execution-20261201 roll=RollTracking");
#elif defined(GIMBAL_ROLL_BLEND_BENCH)
    log_info("BOOT gimbal-execution-20261201 roll=RollBlend");
#else
    log_info("BOOT gimbal-execution-20261201");
#endif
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

static void trace_begin(void) {
    can1_trace_begin();
    motor_trace_begin();
    dwt_peaks_begin();
}

static bool trace_take(GimbalTraceFrame* frame) {
    if(motor_trace_take(frame)) return true;
    CanTxObservation tx;
    if(!can1_trace_take(&tx)) return false;
    uint32_t id = tx.id & 0x7fu;
    GimbalAxis axis = id == GIMBAL_PITCH_MOTOR_ID ? GIMBAL_AXIS_PITCH :
                      id == GIMBAL_ROLL_MOTOR_ID ? GIMBAL_AXIS_ROLL : GIMBAL_AXIS_YAW;
    *frame = (GimbalTraceFrame){
        .axis = axis, .event = tx.cancelled ? TRACE_CAN_CANCELLED : tx.valid ? TRACE_CAN_TX : TRACE_CAN_UNKNOWN,
        .event_us = tx.start_us, .request_us = tx.request_us, .marker = tx.marker,
        .id = tx.id, .dlc = tx.len, .extended = tx.id > 0x7FFu,
    };
    for(unsigned i = 0; i < tx.len; ++i) frame->data[i] = tx.data[i];
    return true;
}

static void trace_end(GimbalTraceBus* bus) {
    DwtPeak peaks[DWT_PEAK_COUNT];
    dwt_peaks_end(peaks);
    CanTraceCounters tx = can1_trace_end();
    *bus = (GimbalTraceBus){
        .dropped = motor_trace_end(), .available = tx.available,
        .queued = tx.queued, .confirmed = tx.confirmed, .cancelled = tx.cancelled,
        .lost = tx.lost, .conflicts = tx.conflicts,
        .can_rx = { peaks[DWT_CAN_RX].elapsed_us, peaks[DWT_CAN_RX].at_us },
        .imu_dma = { peaks[DWT_IMU_DMA].elapsed_us, peaks[DWT_IMU_DMA].at_us },
        .imu_mask = { peaks[DWT_IMU_MASK].elapsed_us, peaks[DWT_IMU_MASK].at_us },
    };
    BspCanHealth health;
    if(can_get_health(&hfdcan1, &health) == STM32_HAL_CAN_OK) {
        bus->fifo_free = health.tx_fifo_free_level;
        bus->tx_errors = health.tx_error_count;
        bus->rx_errors = health.rx_error_count;
        bus->recoveries = health.recovery_count;
    }
}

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

static void motor_trace_begin(void) {
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    trace_in = trace_out = trace_dropped = 0u;
    trace_active = true;
    __set_PRIMASK(key);
}

static bool motor_trace_take(GimbalTraceFrame* frame) {
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    bool available = trace_in != trace_out;
    if(available) {
        *frame = trace_frames[trace_out % MOTOR_TRACE_DEPTH];
        ++trace_out;
    }
    __set_PRIMASK(key);
    return available;
}

static uint32_t motor_trace_end(void) {
    trace_active = false;
    return trace_dropped + (trace_in - trace_out);
}
