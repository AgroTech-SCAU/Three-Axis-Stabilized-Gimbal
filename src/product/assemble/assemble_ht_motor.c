#include "assemble.h"

#include "bus_motor/ht_motor.h"
#include "delay.h"
#include "gimbal_config.h"
#include "ht_query_schedule.h"
#include "log.h"
#include "stm32_hal_can.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

// ! ========================= 变 量 声 明 ========================= ! //

#define HT_PITCH_MOTOR_ID          2u
#define HT_ROLL_MOTOR_ID           8u
#define HT_FEEDBACK_PERIOD_MS      GIMBAL_HT_FEEDBACK_PERIOD_MS
#define HT_DISCOVERY_PERIOD_MS      250u
#define HT_DISCOVERY_MAX_PERIOD_MS  4000u
#define HT_TARGET_TX_PERIOD_MS     10u
#define HT_RELEASE_RETRY_MS        100u
#define HT_FEEDBACK_STALE_TIMEOUT_MS 200u
#define HT_CAN_DIAG_LOG_PERIOD_MS   1000u
#define HT_TWO_PI                   6.28318530717958647692f

typedef enum {
    HT_STOP_IDLE,
    HT_STOP_QUEUED,
    HT_STOP_RETRY,
    HT_STOP_SENT,
} HtStopState;

static HtQuerySchedule s_schedule;
static BspCanStatus last_submit;
static GimbalTraceFrame query_frame;

static volatile bool s_feedback_updated[HT_QUERY_AXIS_COUNT];
static BusMotorFeedback s_feedback[HT_QUERY_AXIS_COUNT];
static volatile float s_raw_position[HT_QUERY_AXIS_COUNT];
static volatile bool s_feedback_seen[HT_QUERY_AXIS_COUNT];
static volatile uint32_t s_last_feedback_seen_ms[HT_QUERY_AXIS_COUNT];
static volatile uint32_t s_feedback_rx_us[HT_QUERY_AXIS_COUNT];
static uint32_t s_last_target_tx_ms[HT_QUERY_AXIS_COUNT];
static bool s_position_command_sent[HT_QUERY_AXIS_COUNT];
static bool s_control_active[HT_QUERY_AXIS_COUNT];
static BspCanTxReceipt s_target_receipt[HT_QUERY_AXIS_COUNT];
static BspCanTxState s_target_state[HT_QUERY_AXIS_COUNT];
static float s_control_speed[HT_QUERY_AXIS_COUNT];
static uint32_t s_control_ms[HT_QUERY_AXIS_COUNT], s_control_timeout[HT_QUERY_AXIS_COUNT];
static uint32_t s_cancel_attempt_ms[HT_QUERY_AXIS_COUNT];
static HtStopState s_stop_state[HT_QUERY_AXIS_COUNT];
static BspCanTxReceipt s_stop_receipt[HT_QUERY_AXIS_COUNT];
static bool s_release_requested[HT_QUERY_AXIS_COUNT];
static uint32_t s_last_release_tx_ms[HT_QUERY_AXIS_COUNT];
static volatile uint32_t s_feedback_sequence[HT_QUERY_AXIS_COUNT];
static uint32_t s_stop_feedback_sequence[HT_QUERY_AXIS_COUNT];
static bool s_discovery_logged[HT_QUERY_AXIS_COUNT];
static uint32_t s_discovery_period_ms[HT_QUERY_AXIS_COUNT];
static uint32_t s_last_can_diag_log_ms;
static uint32_t s_seen_can_recovery_count;
static const uint16_t s_ht_motor_ids[HT_QUERY_AXIS_COUNT] = { HT_PITCH_MOTOR_ID, HT_ROLL_MOTOR_ID };
static const HtMotorDeviceProfile s_ht_motor_profiles[HT_QUERY_AXIS_COUNT] = {
    { HT_PITCH_MOTOR_ID, HT_MOTOR_MODEL_6056_36 },
    { HT_ROLL_MOTOR_ID, HT_MOTOR_MODEL_5047_36 },
};
static const HtMotorDriverConfig s_ht_driver_config = {
    .profiles = s_ht_motor_profiles,
    .count = HT_QUERY_AXIS_COUNT,
};

// ! ========================= 私 有 函 数 声 明 ========================= ! //

static bool ht_motor_can_send(uint32_t id, const uint8_t* data, uint8_t len);
static void ht_motor_can_rx_callback(FDCAN_HandleTypeDef* hcan,
    const FDCAN_RxHeaderTypeDef* header,
    const uint8_t data[64],
    uint32_t rx_us,
    void* user);
static uint8_t ht_motor_rx_length(uint32_t data_length);
static float ht_motor_wrap_one_turn(float position);
static float ht_motor_nearest_absolute_target(float current_position,
    float encoder_target);
static bool ht_feedback_is_fresh(uint8_t idx);
static bool ht_check_runtime_feedback(uint8_t idx);
static bool ht_ready_queries_can_alternate(void);
static void ht_query_next_ready_motor(uint32_t now_ms);
static BspCanStatus ht_query_feedback(uint8_t idx, uint32_t now_ms, uint32_t due_ms);
static void ht_handle_can_recovery(uint32_t now_ms);
static void ht_poll_stop(uint8_t idx);
static void ht_submit_stop(uint8_t idx, uint32_t now_ms);
static void ht_process_released(uint8_t idx, uint32_t now_ms);
static void ht_log_can_diagnostic(const char* action, uint16_t id, BusMotorStatus motor_status, uint32_t now_ms);

static uint8_t ht_motor_index_by_id(uint16_t id);

static const BusMotorPortOps ht_motor_ops = {
    .send = ht_motor_can_send,
    .now_ms = HAL_GetTick,
    .delay_ms = delay_ms,
};

// ! ========================= 接 口 变 量 定 义 ========================= ! //

const MotorExecutionHtBackend ht_execution_backend = {
    .process = assemble_ht_motor_process,
    .has_feedback = assemble_ht_motor_has_feedback,
    .read = assemble_ht_motor_read_feedback,
    .set_target = assemble_ht_motor_set_control_target,
    .clear_target = assemble_ht_motor_cancel_control,
    .set_released = assemble_ht_motor_set_released,
    .is_released = assemble_ht_motor_is_released,
};

// ! ========================= 接 口 函 数 实 现 ========================= ! //

SystemStatus assemble_ht_motor(void) {
    BusMotorConfig config = {
        .ops = &ht_motor_ops,
        .timeout_ms = 20u,
        .retry_count = 0u,
        .driver_config = &s_ht_driver_config,
    };
    BusMotorStatus status;
    uint8_t i;

    BspCanStatus can_status;

    log_info("HT begin");

    for(i = 0u; i < HT_QUERY_AXIS_COUNT; ++i) {
        s_feedback_updated[i] = false;
        s_feedback[i] = (BusMotorFeedback){ 0 };
        s_raw_position[i] = 0.0f;
        s_feedback_seen[i] = false;
        s_last_feedback_seen_ms[i] = 0u;
        s_feedback_rx_us[i] = 0u;
        s_schedule.axis[i] = (HtQuerySlot){ .last_attempt_ms = HAL_GetTick() };
        s_last_target_tx_ms[i] = 0u;
        s_position_command_sent[i] = false;
        s_control_active[i] = false;
        s_control_speed[i] = 0.0f;
        s_control_ms[i] = s_control_timeout[i] = s_cancel_attempt_ms[i] = 0u;
        s_feedback_sequence[i] = s_stop_feedback_sequence[i] = 0u;
        s_stop_state[i] = HT_STOP_IDLE;
        s_release_requested[i] = false;
        s_last_release_tx_ms[i] = 0u;
        s_discovery_logged[i] = false;
        s_discovery_period_ms[i] = HT_DISCOVERY_PERIOD_MS;
    }
    s_last_can_diag_log_ms = 0u;
    s_schedule.period_ms = HT_FEEDBACK_PERIOD_MS;
    ht_query_pause(&s_schedule);
    s_seen_can_recovery_count = can_get_recovery_count(&hfdcan1);

    can_status = can_register_rx_callback(&hfdcan1, ht_motor_can_rx_callback, NULL);
    if(can_status != STM32_HAL_CAN_OK) {
        log_error("HT rx callback: %s", can_error_code_to_str(can_status));
        return SYSTEM_STATUS_ERROR;
    }
    log_info("HT rx ready");

    can_status = can_filter_init();
    if(can_status != STM32_HAL_CAN_OK) {
        log_error("HT CAN filter: %s", can_error_code_to_str(can_status));
        return SYSTEM_STATUS_ERROR;
    }
    log_info("HT filter ready");

    can_status = can_start(&hfdcan1);
    if(can_status != STM32_HAL_CAN_OK) {
        log_error("HT CAN start: %s", can_error_code_to_str(can_status));
        return SYSTEM_STATUS_ERROR;
    }
    log_info("HT CAN started");
    log_info("HT CAN cfg: Classic CAN IDs 2(6056-36),8(5047-36) on FDCAN1");

    log_info("HT driver init");
    status = ht_motor_instance.init(&config);
    if(status != MOTOR_STATUS_OK) {
        log_error("HT_MOTOR driver init failed: %s", ht_motor_instance.status_str(status));
        return SYSTEM_STATUS_ERROR;
    }
    log_info("HT driver ready");

    /*
     * Safe-stop is deliberately deferred to the runtime loop. This gives the
     * motor power rail/transceivers the remaining boot-settle time and avoids
     * entering Bus-Off before the recovery service is running
     */
    log_info("HT safe stop deferred to runtime; waiting for encoder feedback");

    log_info("HT ready: Classic CAN pitch=6056-36(id=%u) roll=5047-36(id=%u) on FDCAN1",
             HT_PITCH_MOTOR_ID,
             HT_ROLL_MOTOR_ID);
    return SYSTEM_STATUS_OK;
}

void assemble_ht_motor_process(void) {
    uint32_t now = HAL_GetTick();
    BusMotorStatus status;
    uint8_t i;

    ht_handle_can_recovery(now);
    for(i = 0u; i < HT_QUERY_AXIS_COUNT; ++i) {
        ht_poll_stop(i);
        /* 位置和 STOP 各自持有回执，槽位复用前保存本轴位置帧的结果 */
        if(s_control_active[i] && s_target_state[i] == BSP_CAN_TX_PENDING) {
            s_target_state[i] = can_tx_state(&hfdcan1, s_target_receipt[i]);
        }
    }
    bool alternate_queries = ht_ready_queries_can_alternate();
    for(uint8_t k=0; k<HT_QUERY_AXIS_COUNT; ++k) {
        if(s_control_active[k] && (uint32_t)(now-s_control_ms[k])>s_control_timeout[k])
            assemble_ht_motor_cancel_control(s_ht_motor_ids[k]);
    }

    for(i = 0u; i < HT_QUERY_AXIS_COUNT; ++i) {
        bool fresh = ht_check_runtime_feedback(i);

        if(s_release_requested[i] && !alternate_queries) ht_process_released(i, now);

        /*
         * Never hammer an unready CAN bus at the normal 20 ms feedback rate
         * Before the first valid reply (or after feedback goes stale), send a
         * single discovery query only every 250 ms.  This gives motor power
         * rails/transceivers time to boot and prevents application-level retry
         * traffic from driving TEC to Bus-Off when no node is ready to ACK
         */
        if(!fresh) {
            alternate_queries = false;
            if(can_tx_ready(&hfdcan1) &&
               (uint32_t)(now - s_schedule.axis[i].last_attempt_ms) >= s_discovery_period_ms[i]) {
                uint32_t next_period;

                s_schedule.axis[i].last_attempt_ms = now;
                status = ht_motor_request_feedback(s_ht_motor_ids[i]);
                if(status != MOTOR_STATUS_OK) {
                    ht_log_can_diagnostic("discovery", s_ht_motor_ids[i], status, now);
                }
                else {
                    if(!s_discovery_logged[i]) {
                        s_discovery_logged[i] = true;
                        log_info("HT discovery id=%u query sent; waiting first feedback",
                                 s_ht_motor_ids[i]);
                    }

                    /* Exponential backoff while the node is still silent */
                    next_period = s_discovery_period_ms[i] << 1u;
                    if(next_period > HT_DISCOVERY_MAX_PERIOD_MS ||
                       next_period < s_discovery_period_ms[i]) {
                        next_period = HT_DISCOVERY_MAX_PERIOD_MS;
                    }
                    s_discovery_period_ms[i] = next_period;
                }
            }
            continue;
        }

        /* 首次停止立即提交，硬件确认之前不让普通查询推进释放状态 */
        if(s_stop_state[i] != HT_STOP_SENT) {
            if(!s_release_requested[i] && s_stop_state[i] != HT_STOP_QUEUED && can_tx_ready(&hfdcan1) &&
               (s_stop_state[i] != HT_STOP_RETRY || assemble_motor_slot_ready())) {
                ht_submit_stop(i, now);
                s_schedule.axis[i].last_attempt_ms = now;
            }
            continue;
        }

        if(!alternate_queries && can_tx_ready(&hfdcan1) &&
           (uint32_t)(now - s_schedule.axis[i].last_attempt_ms) >= HT_FEEDBACK_PERIOD_MS) {
            uint32_t due = s_schedule.axis[i].last_attempt_ms + HT_FEEDBACK_PERIOD_MS;
            s_schedule.axis[i].last_attempt_ms = now;
            if(ht_query_feedback(i, now, due) == STM32_HAL_CAN_OK) {
                s_schedule.axis[i].last_success_ms = HAL_GetTick();
            }
        }
    }
    if(!alternate_queries) {
        if(s_schedule.active) ht_query_pause(&s_schedule);
    }
    else if(can_tx_ready(&hfdcan1)) {
        ht_query_next_ready_motor(now);
        for(i = 0u; i < HT_QUERY_AXIS_COUNT; ++i) {
            if(s_release_requested[i]) ht_process_released(i, now);
        }
    }

    for(i = 0u; i < HT_QUERY_AXIS_COUNT; ++i) {
        BusMotorFeedback feedback;
        float raw_position = 0.0f;
        uint32_t primask;
        bool updated = false;

        primask = __get_PRIMASK();
        __disable_irq();
        if(s_feedback_updated[i]) {
            feedback = s_feedback[i];
            raw_position = s_raw_position[i];
            s_feedback_updated[i] = false;
            updated = true;
        }
        if(primask == 0u) {
            __enable_irq();
        }

        if(updated) {
            int32_t position_mrad = (int32_t)(feedback.position * 1000.0f);
            int32_t speed_mrad_s = (int32_t)(feedback.speed * 1000.0f);

            (void)raw_position;
            (void)position_mrad;
            (void)speed_mrad_s;
        }
    }
}

void assemble_ht_motor_set_released(uint16_t id, bool released) {
    uint8_t idx = ht_motor_index_by_id(id);
    uint32_t now = HAL_GetTick();

    if(idx >= HT_QUERY_AXIS_COUNT || released == s_release_requested[idx]) return;
    if(!released) {
        uint32_t key = __get_PRIMASK();
        __disable_irq();
        bool stopped = s_stop_state[idx] == HT_STOP_SENT && s_feedback_seen[idx] &&
            (int32_t)(s_feedback_sequence[idx] - s_stop_feedback_sequence[idx]) > 0;
        __set_PRIMASK(key);
        /* 接受已确认停止后的恢复请求，瞬时反馈年龄交给上层等待 */
        if(!stopped) return;
    }
    ht_query_pause(&s_schedule);
    s_release_requested[idx] = released;
    s_control_active[idx] = false;
    s_position_command_sent[idx] = false;
    s_control_speed[idx] = 0.0f;
    s_control_ms[idx] = s_control_timeout[idx] = 0u;
    s_last_target_tx_ms[idx] = 0u;
    if(released) {
        s_stop_state[idx] = HT_STOP_IDLE;
        s_last_release_tx_ms[idx] = now - HT_DISCOVERY_MAX_PERIOD_MS;
        s_schedule.axis[idx].last_attempt_ms = now - HT_FEEDBACK_PERIOD_MS;
        ht_process_released(idx, now);
    }
}

bool assemble_ht_motor_is_released(uint16_t id) {
    uint8_t idx = ht_motor_index_by_id(id);
    if(idx >= HT_QUERY_AXIS_COUNT) return false;
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    /* HT 无扭矩状态位，仅确认 STOP 已发出且收到后续反馈 */
    bool released = s_release_requested[idx] && s_stop_state[idx] == HT_STOP_SENT &&
        s_feedback_seen[idx] &&
        (int32_t)(s_feedback_sequence[idx] - s_stop_feedback_sequence[idx]) > 0 &&
        (uint32_t)(HAL_GetTick() - s_last_feedback_seen_ms[idx]) <= HT_FEEDBACK_STALE_TIMEOUT_MS &&
        (s_feedback[idx].valid & BUS_MOTOR_FEEDBACK_POSITION) && isfinite(s_raw_position[idx]);
    __set_PRIMASK(key);
    return released && can_tx_ready(&hfdcan1) &&
        s_seen_can_recovery_count == can_get_recovery_count(&hfdcan1);
}

bool assemble_ht_motor_has_feedback(uint16_t id) {
    uint8_t idx = ht_motor_index_by_id(id);

    return ht_feedback_is_fresh(idx);
}

bool assemble_ht_motor_get_raw_position(uint16_t id, float* position) {
    uint8_t idx = ht_motor_index_by_id(id);
    uint32_t primask;
    if(idx >= HT_QUERY_AXIS_COUNT || position == NULL || !ht_feedback_is_fresh(idx)) {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    *position = s_raw_position[idx];
    if(primask == 0u) {
        __enable_irq();
    }

    return true;
}

bool assemble_ht_motor_set_target_position(uint16_t id, float position) {
    uint8_t idx = ht_motor_index_by_id(id);
    BusMotorStatus status;
    float target_position = position;
    float current_position = 0.0f;
    uint32_t now = HAL_GetTick();

    if(idx >= HT_QUERY_AXIS_COUNT || s_release_requested[idx] || !can_tx_ready(&hfdcan1)) {
        return false;
    }

    if(!assemble_ht_motor_get_raw_position(id, &current_position)) {
        return false;
    }
    target_position = ht_motor_nearest_absolute_target(current_position, position);

    if(s_position_command_sent[idx]
        && (uint32_t)(now - s_last_target_tx_ms[idx]) < HT_TARGET_TX_PERIOD_MS) {
        return true;
    }

    if(!s_position_command_sent[idx]) {
        status = ht_motor_instance.enable(id);
        if(status != MOTOR_STATUS_OK) {
            ht_log_can_diagnostic("enable", id, status, now);
            return false;
        }
        s_position_command_sent[idx] = true;

        log_info("HT Classic target start id=%u encoder=%ld absolute=%ld",
                 id,
                 (long)(ht_motor_wrap_one_turn(position) * 1000.0f),
                 (long)(target_position * 1000.0f));
    }

    status = ht_motor_instance.set_pos(id, target_position);
    if(status != MOTOR_STATUS_OK) {
        ht_log_can_diagnostic("target", id, status, now);
        return false;
    }
    s_last_target_tx_ms[idx] = now;

    return true;
}

bool assemble_ht_motor_set_target_position_speed(uint16_t id, float position, float speed) {
    uint8_t idx = ht_motor_index_by_id(id);
    BusMotorStatus status;
    uint32_t now = HAL_GetTick();

    if(idx >= HT_QUERY_AXIS_COUNT || s_release_requested[idx] || !can_tx_ready(&hfdcan1) ||
       !ht_feedback_is_fresh(idx)) {
        return false;
    }

    if(!s_position_command_sent[idx]) {
        status = ht_motor_instance.enable(id);
        if(status != MOTOR_STATUS_OK) {
            ht_log_can_diagnostic("enable pos_vel", id, status, now);
            return false;
        }
        s_position_command_sent[idx] = true;
    }

    status = ht_motor_instance.set_pos_vel(id, position, speed);
    if(status != MOTOR_STATUS_OK) {
        ht_log_can_diagnostic("target pos_vel", id, status, now);
        return false;
    }

    return true;
}

bool assemble_ht_motor_set_target_speed(uint16_t id, float speed) {
    uint8_t idx = ht_motor_index_by_id(id);
    BusMotorStatus status;
    uint32_t now = HAL_GetTick();

    if(idx >= HT_QUERY_AXIS_COUNT || s_release_requested[idx] || !can_tx_ready(&hfdcan1) ||
       !ht_feedback_is_fresh(idx)) {
        return false;
    }

    if(!s_position_command_sent[idx]) {
        status = ht_motor_instance.enable(id);
        if(status != MOTOR_STATUS_OK) {
            ht_log_can_diagnostic("enable speed", id, status, now);
            return false;
        }
        s_position_command_sent[idx] = true;
    }

    status = ht_motor_instance.set_spd(id, speed);
    if(status != MOTOR_STATUS_OK) {
        ht_log_can_diagnostic("speed", id, status, now);
        return false;
    }

    return true;
}

/* Read-only coherent snapshot; return false for absent/stale feedback */
bool assemble_ht_motor_get_feedback_snapshot(uint16_t id, BusMotorFeedback* feedback) {
    uint8_t idx = ht_motor_index_by_id(id);
    if(idx >= HT_QUERY_AXIS_COUNT || feedback == NULL) return false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool fresh = ht_feedback_is_fresh(idx);
    if(fresh) {
        *feedback = s_feedback[idx];
        feedback->position = s_raw_position[idx];
    }
    __set_PRIMASK(primask);
    return fresh;
}

bool assemble_ht_motor_read_feedback(uint16_t id, MotorExecutionFeedback* sample) {
    uint8_t i = ht_motor_index_by_id(id);
    if(i >= HT_QUERY_AXIS_COUNT || sample == NULL) return false;
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    bool seen = s_feedback_seen[i];
    bool confirmed = seen && s_stop_state[i] == HT_STOP_SENT && s_feedback_sequence[i] != s_stop_feedback_sequence[i];
    sample->age_ms = seen ? HAL_GetTick() - s_last_feedback_seen_ms[i] : UINT32_MAX;
    sample->rx_timestamp_us = s_feedback_rx_us[i];
    sample->sequence = s_feedback_sequence[i];
    if(confirmed) {
        sample->feedback = s_feedback[i];
        sample->feedback.position = s_raw_position[i];
    }
    __set_PRIMASK(key);
    sample->target_cancelled = s_control_active[i] && s_target_state[i] == BSP_CAN_TX_CANCELLED;
    return confirmed && sample->age_ms <= HT_FEEDBACK_STALE_TIMEOUT_MS;
}

bool assemble_ht_motor_get_feedback_snapshot_age(uint16_t id, BusMotorFeedback* feedback, uint32_t* age_ms) {
    if(feedback == NULL || age_ms == NULL) return false;
    MotorExecutionFeedback sample = { .age_ms = UINT32_MAX };
    bool ready = assemble_ht_motor_read_feedback(id, &sample);
    *age_ms = sample.age_ms;
    if(ready) *feedback = sample.feedback;
    return ready;
}
bool assemble_ht_motor_set_control_target(uint16_t id, float position, float speed, uint32_t timeout_ms) {
    uint8_t i=ht_motor_index_by_id(id);
    if(i>=HT_QUERY_AXIS_COUNT || !timeout_ms || !isfinite(position) || !isfinite(speed) || speed<=0) return false;
    /* 未决时沿用本轴提交忙的处理，不覆盖尚在发送的回执 */
    if(s_control_active[i] && s_target_state[i] == BSP_CAN_TX_PENDING) return false;
    if(!assemble_ht_motor_set_target_position_speed(id, position, speed)) return false;
    s_target_receipt[i] = can_last_tx_receipt(&hfdcan1);
    s_target_state[i] = BSP_CAN_TX_PENDING;
    assemble_ht_position_tx_note();
    s_control_active[i] = true;
    s_control_speed[i] = speed;
    s_control_ms[i] = HAL_GetTick();
    s_control_timeout[i] = timeout_ms;
    return true;
}
void assemble_ht_motor_cancel_control(uint16_t id) {
    uint8_t i=ht_motor_index_by_id(id); uint32_t now=HAL_GetTick();
    if(i>=HT_QUERY_AXIS_COUNT) return;
    if(s_release_requested[i]) {
        s_control_active[i]=false;
        s_position_command_sent[i]=false;
        return;
    }
    if(!s_control_active[i] || !can_tx_ready(&hfdcan1)) return;
    if((uint32_t)(now-s_cancel_attempt_ms[i])<HT_TARGET_TX_PERIOD_MS) return;
    s_cancel_attempt_ms[i]=now;
    /* Best-effort hold at latest measured position. Cannot stop a disconnected motor */
    float q; uint32_t key=__get_PRIMASK(); __disable_irq(); q=s_raw_position[i]; __set_PRIMASK(key);
    if(isfinite(q) && ht_motor_instance.set_pos_vel(id,q,s_control_speed[i])==MOTOR_STATUS_OK)
        s_control_active[i]=false;
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //

static uint8_t ht_motor_index_by_id(uint16_t id) {
    uint8_t i;

    for(i = 0u; i < HT_QUERY_AXIS_COUNT; ++i) {
        if(s_ht_motor_ids[i] == id) {
            return i;
        }
    }
    return HT_QUERY_AXIS_COUNT;
}

static void ht_poll_stop(uint8_t idx) {
    if(s_stop_state[idx] != HT_STOP_QUEUED) return;
    BspCanTxState state = can_tx_state(&hfdcan1, s_stop_receipt[idx]);
    if(state == BSP_CAN_TX_PENDING) return;
    if(state == BSP_CAN_TX_TRANSMITTED) {
        /* 只接受确认发出后新到的反馈，不把入队期间的回包当成释放凭据 */
        s_stop_feedback_sequence[idx] = s_feedback_sequence[idx];
        s_stop_state[idx] = HT_STOP_SENT;
    }
    else {
        s_stop_state[idx] = HT_STOP_RETRY;
    }
}

static void ht_submit_stop(uint8_t idx, uint32_t now_ms) {
    BusMotorStatus status = ht_motor_instance.stop(s_ht_motor_ids[idx]);
    if(status != MOTOR_STATUS_OK) {
        if(s_stop_state[idx] != HT_STOP_SENT) s_stop_state[idx] = HT_STOP_RETRY;
        ht_log_can_diagnostic("stop", s_ht_motor_ids[idx], status, now_ms);
    }
    else if(s_stop_state[idx] != HT_STOP_SENT) {
        s_stop_receipt[idx] = can_last_tx_receipt(&hfdcan1);
        s_stop_state[idx] = HT_STOP_QUEUED;
    }
}

static void ht_process_released(uint8_t idx, uint32_t now_ms) {
    HtStopState state = s_stop_state[idx];
    if(state == HT_STOP_QUEUED || !can_tx_ready(&hfdcan1)) return;
    uint32_t period = ht_feedback_is_fresh(idx) ?
        (state == HT_STOP_RETRY ? 1u : HT_RELEASE_RETRY_MS) : s_discovery_period_ms[idx];
    if((uint32_t)(now_ms - s_last_release_tx_ms[idx]) < period) return;
    if(state != HT_STOP_IDLE && !assemble_motor_slot_ready()) return;
    s_last_release_tx_ms[idx] = now_ms;
    ht_submit_stop(idx, now_ms);
}

static bool ht_ready_queries_can_alternate(void) {
    for(unsigned i = 0u; i < HT_QUERY_AXIS_COUNT; ++i) {
        if(s_stop_state[i] != HT_STOP_SENT ||
           s_feedback_sequence[i] == s_stop_feedback_sequence[i] || !ht_feedback_is_fresh(i)) {
            return false;
        }
    }
    return true;
}

static void ht_query_next_ready_motor(uint32_t now_ms) {
    HtQueryRequest request;
    if(!ht_query_select(&s_schedule, now_ms, &request)) return;
    GimbalAxis axis = request.index == 0u ? GIMBAL_AXIS_PITCH : GIMBAL_AXIS_ROLL;
    if(!assemble_periodic_slot_ready(axis)) return;

    uint32_t attempt_ms = HAL_GetTick();
    BspCanStatus status = ht_query_feedback(request.index, attempt_ms, request.due_ms);
    HtQueryResult result = HT_QUERY_FAILED;
    if(status == STM32_HAL_CAN_OK) {
        result = HT_QUERY_QUEUED;
        assemble_periodic_tx_note(axis);
    }
    else if(status == STM32_HAL_CAN_TX_MAILBOX_TIMEOUT) result = HT_QUERY_QUEUE_FULL;
    ht_query_complete(&s_schedule, &request, result, attempt_ms, HAL_GetTick());
}

static BspCanStatus ht_query_feedback(uint8_t idx, uint32_t now_ms, uint32_t due_ms) {
    /* 同步发送回调保留平台错误码，未进入回调或其他错误均不触发补发 */
    last_submit = STM32_HAL_CAN_TX_FAILED;
    if(assemble_trace_active()) {
        query_frame = (GimbalTraceFrame){
            .event = TRACE_HT_QUERY, .axis = idx == 0u ? GIMBAL_AXIS_PITCH : GIMBAL_AXIS_ROLL,
            .event_us = delay_now_us(), .attempt_ms = now_ms, .due_ms = due_ms,
        };
    }
    BusMotorStatus status = ht_motor_request_feedback(s_ht_motor_ids[idx]);
    if(assemble_trace_active()) {
        query_frame.result = last_submit;
        assemble_trace_push(&query_frame);
    }
    if(status != MOTOR_STATUS_OK) {
        ht_log_can_diagnostic("feedback request", s_ht_motor_ids[idx], status, now_ms);
    }
    return last_submit;
}

static bool ht_motor_can_send(uint32_t id, const uint8_t* data, uint8_t len) {
#ifdef GIMBAL_PASSIVE_BENCH
    static const uint8_t stop[] = { 0x01, 0, 0 };
    static const uint8_t query[] = { 0x17, 0x01, 0, 0, 0, 0, 0, 0 };
    if(id != (0x8000u | HT_PITCH_MOTOR_ID) && id != (0x8000u | HT_ROLL_MOTOR_ID)) return false;
    if(!((len == sizeof(stop) && memcmp(data, stop, len) == 0) ||
         (len == sizeof(query) && memcmp(data, query, len) == 0))) return false;
#endif
    if(assemble_trace_active() && len <= sizeof(query_frame.data)) {
        query_frame.id = id;
        query_frame.extended = id > 0x7FFu;
        query_frame.dlc = len;
        memcpy(query_frame.data, data, len);
    }
    last_submit = can_send_classic(&hfdcan1, id, data, len);
    if(last_submit == STM32_HAL_CAN_OK) assemble_motor_tx_note();
    return last_submit == STM32_HAL_CAN_OK;
}

static void ht_motor_can_rx_callback(FDCAN_HandleTypeDef* hcan,
                                     const FDCAN_RxHeaderTypeDef* header,
                                     const uint8_t data[64],
                                     uint32_t rx_us,
                                     void* user) {
    uint8_t len;
    BusMotorFeedback feedback;
    uint8_t idx;

    (void)hcan;
    (void)user;
    if(header == NULL || header->RxFrameType != FDCAN_DATA_FRAME || header->FDFormat != FDCAN_CLASSIC_CAN) {
        return;
    }

    uint32_t id = header->Identifier;
    if(id != HT_PITCH_MOTOR_ID && id != HT_ROLL_MOTOR_ID &&
       id != (HT_PITCH_MOTOR_ID << 8) && id != (HT_ROLL_MOTOR_ID << 8)) return;
    len = ht_motor_rx_length(header->DataLength);
    idx = HT_QUERY_AXIS_COUNT;
    if(len != 0u) {
        if(ht_motor_parse_feedback_frame(header->Identifier, data, len, &feedback) == MOTOR_STATUS_OK) {
            idx = ht_motor_index_by_id(feedback.id);
            if(idx < HT_QUERY_AXIS_COUNT) {
                s_feedback_rx_us[idx] = rx_us;
                s_last_feedback_seen_ms[idx] = HAL_GetTick();
                s_raw_position[idx] = feedback.position;
                feedback.position = ht_motor_wrap_one_turn(feedback.position);
                s_feedback[idx] = feedback;
                ++s_feedback_sequence[idx];
                s_feedback_seen[idx] = true;
                s_feedback_updated[idx] = true;
                s_discovery_period_ms[idx] = HT_DISCOVERY_PERIOD_MS;
            }
        }
    }
    if(assemble_trace_active()) {
        bool parsed = idx < HT_QUERY_AXIS_COUNT;
        if(!parsed) {
            uint32_t source = (header->Identifier >> 8) & 0x7fu;
            if(!source) source = header->Identifier & 0x7fu;
            idx = ht_motor_index_by_id((uint16_t)source);
            if(idx >= HT_QUERY_AXIS_COUNT) return;
        }
        bool status_frame = len == 8u && data[0] <= 0x11u;
        GimbalTraceFrame rx = {
            .event = parsed ? TRACE_HT_FEEDBACK : status_frame ? TRACE_HT_STATUS : TRACE_HT_OTHER,
            .axis = idx == 0u ? GIMBAL_AXIS_PITCH : GIMBAL_AXIS_ROLL,
            .extended = header->IdType == FDCAN_EXTENDED_ID,
            .id = header->Identifier, .event_us = rx_us, .dlc = len, .sequence = s_feedback_sequence[idx],
        };
        memcpy(rx.data, data, len);
        assemble_trace_push(&rx);
    }
}

static bool ht_feedback_is_fresh(uint8_t idx) {
    bool seen;
    uint32_t last_ms;
    uint32_t primask;

    if(idx >= HT_QUERY_AXIS_COUNT) {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    seen = s_feedback_seen[idx];
    last_ms = s_last_feedback_seen_ms[idx];
    if(primask == 0u) {
        __enable_irq();
    }

    return seen && (uint32_t)(HAL_GetTick() - last_ms) <= HT_FEEDBACK_STALE_TIMEOUT_MS;
}

static bool ht_check_runtime_feedback(uint8_t idx) {
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    bool seen = s_feedback_seen[idx];
    uint32_t now_ms = HAL_GetTick();
    uint32_t age_ms = now_ms - s_last_feedback_seen_ms[idx];
    bool fresh = seen && age_ms <= HT_FEEDBACK_STALE_TIMEOUT_MS;
    if(seen && !fresh) {
        s_feedback_seen[idx] = false;
        s_control_active[idx] = false;
        s_position_command_sent[idx] = false;
        s_stop_state[idx] = HT_STOP_IDLE;
        s_discovery_period_ms[idx] = HT_DISCOVERY_PERIOD_MS;
    }
    __set_PRIMASK(key);
    if(seen && !fresh && now_ms - s_last_can_diag_log_ms >= HT_CAN_DIAG_LOG_PERIOD_MS) {
        s_last_can_diag_log_ms = now_ms;
        log_warn("HT feedback stale id=%u age=%lu ms; return to discovery",
                 s_ht_motor_ids[idx], (unsigned long)age_ms);
    }
    return fresh;
}

static void ht_handle_can_recovery(uint32_t now_ms) {
    uint32_t recovery_count = can_get_recovery_count(&hfdcan1);
    uint8_t i;

    if(recovery_count == s_seen_can_recovery_count) {
        return;
    }

    ht_query_pause(&s_schedule);
    s_seen_can_recovery_count = recovery_count;
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        for(i = 0u; i < HT_QUERY_AXIS_COUNT; ++i) {
            s_feedback_seen[i] = false;
            s_feedback_updated[i] = false;
            s_control_active[i] = false;
            s_position_command_sent[i] = false;
            s_stop_state[i] = HT_STOP_IDLE;
            s_last_release_tx_ms[i] = now_ms - HT_DISCOVERY_MAX_PERIOD_MS;
            s_discovery_logged[i] = false;
            s_discovery_period_ms[i] = HT_DISCOVERY_PERIOD_MS;
            s_schedule.axis[i].last_attempt_ms = now_ms;
            s_last_target_tx_ms[i] = now_ms;
        }
        if(primask == 0u) {
            __enable_irq();
        }
    }
    log_warn("HT CAN recovery observed count=%lu; feedback/enable handshake reset",
             (unsigned long)recovery_count);
}

static void ht_log_can_diagnostic(const char* action,
                                  uint16_t id,
                                  BusMotorStatus motor_status,
                                  uint32_t now_ms) {
    BspCanHealth health;

    if((uint32_t)(now_ms - s_last_can_diag_log_ms) < HT_CAN_DIAG_LOG_PERIOD_MS) {
        return;
    }
    s_last_can_diag_log_ms = now_ms;

    if(can_get_health(&hfdcan1, &health) == STM32_HAL_CAN_OK) {
        log_error("HT %s id=%u: %s can=%s lec=%lu fault_lec=%lu fault_irq=0x%lX busoff=%lu txerr=%lu rxerr=%lu free=%lu fail=%lu recovery=%lu",
                  action,
                  id,
                  ht_motor_instance.status_str(motor_status),
                  can_error_code_to_str(health.last_tx_status),
                  (unsigned long)health.last_error_code,
                  (unsigned long)health.last_fault_error_code,
                  (unsigned long)health.last_fault_irq_flags,
                  (unsigned long)health.bus_off,
                  (unsigned long)health.tx_error_count,
                  (unsigned long)health.rx_error_count,
                  (unsigned long)health.tx_fifo_free_level,
                  (unsigned long)health.consecutive_tx_failures,
                  (unsigned long)health.recovery_count);
    }
    else {
        log_error("HT %s id=%u: %s", action, id, ht_motor_instance.status_str(motor_status));
    }
}

static uint8_t ht_motor_rx_length(uint32_t data_length) {
    switch(data_length) {
        case FDCAN_DLC_BYTES_0: return 0u;
        case FDCAN_DLC_BYTES_1: return 1u;
        case FDCAN_DLC_BYTES_2: return 2u;
        case FDCAN_DLC_BYTES_3: return 3u;
        case FDCAN_DLC_BYTES_4: return 4u;
        case FDCAN_DLC_BYTES_5: return 5u;
        case FDCAN_DLC_BYTES_6: return 6u;
        case FDCAN_DLC_BYTES_7: return 7u;
        case FDCAN_DLC_BYTES_8: return 8u;
        default:
            /* Some HAL versions expose the raw DLC nibble instead of encoded macros */
            return data_length <= 8u ? (uint8_t)data_length : 0u;
    }
}

static float ht_motor_wrap_one_turn(float position) {
    float wrapped = fmodf(position, HT_TWO_PI);

    if(wrapped < 0.0f) {
        wrapped += HT_TWO_PI;
    }
    return wrapped;
}

static float ht_motor_nearest_absolute_target(float current_position,
                                               float encoder_target) {
    float current_wrapped = ht_motor_wrap_one_turn(current_position);
    float target_wrapped = ht_motor_wrap_one_turn(encoder_target);
    float delta = target_wrapped - current_wrapped;

    if(delta > (HT_TWO_PI * 0.5f)) {
        delta -= HT_TWO_PI;
    }
    else if(delta < -(HT_TWO_PI * 0.5f)) {
        delta += HT_TWO_PI;
    }
    return current_position + delta;
}
