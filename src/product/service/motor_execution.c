#include "motor_execution.h"

#include "delay.h"
#include "log.h"

#include <math.h>

// ! ========================= 变 量 声 明 ========================= ! //

static const MotorExecutionConfig* config;
static bool yaw_release_requested;
static bool ht_ready_logged;
static ms_t wait_log_timer;

// ! ========================= 私 有 函 数 声 明 ========================= ! //

static bool ht_pair_has_feedback(void);
static uint16_t ht_motor_id(GimbalAxis axis);

// ! ========================= 接 口 函 数 实 现 ========================= ! //

void motor_execution_init(const MotorExecutionConfig* binding) {
    config = binding;
    yaw_release_requested = false;
    ht_ready_logged = false;
    wait_log_timer = 0u;
}

void motor_execution_process_bus(void) {
    config->service_bus();
    config->ht->process();
    bool ht_ready = ht_pair_has_feedback();
    if(ht_ready || yaw_release_requested) {
        if(ht_ready && !ht_ready_logged) {
            ht_ready_logged = true;
            log_info("MOTOR BUS verified by HT feedback; DM handshake released");
        }
        config->dm->process();
    }
    else if(delay_nb_ms(&wait_log_timer, 1000u)) {
        log_info("MOTOR BUS discovery: waiting for HT id=%u/%u feedback before DM handshake",
                 (unsigned)config->pitch_id, (unsigned)config->roll_id);
    }
}

GimbalTxResult motor_execution_submit_due_targets(float* position_rad) {
    if(!ht_pair_has_feedback()) return GIMBAL_TX_IDLE;
    return config->dm->submit_due(position_rad);
}

bool motor_execution_read(GimbalAxis axis, GimbalMotorFeedback* motor) {
    MotorExecutionFeedback sample = { .age_ms = UINT32_MAX };
    bool ready;
    if(axis == GIMBAL_AXIS_YAW) {
        ready = config->dm->read(&sample);
        ready = ready && (yaw_release_requested || (config->dm->is_ready() && ht_pair_has_feedback()));
    }
    else {
        ready = config->ht->read(ht_motor_id(axis), &sample);
    }
    motor->rx_timestamp_us = sample.rx_timestamp_us;
    motor->sequence = sample.sequence;
    motor->age_ms = sample.age_ms;
    motor->ready = ready && (sample.feedback.valid & BUS_MOTOR_FEEDBACK_POSITION) != 0u;
    motor->position = (sample.feedback.valid & BUS_MOTOR_FEEDBACK_POSITION) != 0u ? sample.feedback.position : NAN;
    motor->velocity = sample.feedback.velocity;
    motor->velocity_valid = ready && (sample.feedback.valid & BUS_MOTOR_FEEDBACK_VELOCITY) != 0u;
    return motor->ready;
}

bool motor_execution_set_target(GimbalAxis axis, float position, float speed, uint32_t timeout_ms) {
    if(axis == GIMBAL_AXIS_YAW) return config->dm->set_target(position, speed, timeout_ms);
    return config->ht->set_target(ht_motor_id(axis), position, speed, timeout_ms);
}

void motor_execution_clear_target(GimbalAxis axis) {
    if(axis == GIMBAL_AXIS_YAW) config->dm->clear_target();
    else config->ht->clear_target(ht_motor_id(axis));
}

void motor_execution_set_released(GimbalAxis axis, bool released) {
    if(axis == GIMBAL_AXIS_YAW) {
        yaw_release_requested = released;
        config->dm->set_released(released);
    }
    else config->ht->set_released(ht_motor_id(axis), released);
}

bool motor_execution_is_released(GimbalAxis axis) {
    if(axis == GIMBAL_AXIS_YAW) return config->dm->is_released();
    return config->ht->is_released(ht_motor_id(axis));
}

void motor_execution_trace_begin(void) {
    config->ht->trace_begin();
}

bool motor_execution_trace_take(GimbalTraceFrame* frame) {
    return config->ht->trace_take(frame);
}

uint32_t motor_execution_trace_end(void) {
    return config->ht->trace_end();
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //

static bool ht_pair_has_feedback(void) {
    return config->ht->has_feedback(config->pitch_id) && config->ht->has_feedback(config->roll_id);
}

static uint16_t ht_motor_id(GimbalAxis axis) {
    return axis == GIMBAL_AXIS_ROLL ? config->roll_id : config->pitch_id;
}
