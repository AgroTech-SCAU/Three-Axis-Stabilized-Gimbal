#include "gimbal_control.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

// ! ========================= 私 有 函 数 声 明 ========================= ! //

static GimbalControlStatus gimbal_validate(const GimbalControlConfig* config, const GimbalMeasurement* measurement,
                                          const GimbalMotorFeedback motor[GIMBAL_AXIS_COUNT], uint32_t now_us, GimbalKinematics* model);
static float gimbal_clamp(float value, float lower, float upper);
static float gimbal_wrap(float angle);
#ifdef GIMBAL_TILT_LEAD_BENCH
static float gimbal_tilt_lead(const GimbalControl* state, const GimbalControlConfig* config, GimbalAxis i,
                              const GimbalMotorFeedback* motor, float load, float dt, float alpha, GimbalTiltLead* next);
#endif
#ifdef GIMBAL_ROLL_IDENTIFY
static float gimbal_identify_goal(RollIdentification* id, uint32_t now_us);
#endif
static bool gimbal_config_valid(const GimbalControlConfig* config);
static void gimbal_encoder_limits(const GimbalAxisConfig* config, float* lower, float* upper);
static float gimbal_error_correction(const GimbalAxisConfig* config, float error, float rate);
#ifdef GIMBAL_ROLL_BLEND_BENCH
static float gimbal_roll_error(GimbalControl* state, const GimbalControlConfig* config, const GimbalMeasurement* measurement);
#endif
#ifdef GIMBAL_ROLL_TRACKING_BENCH
static float gimbal_roll_deadband(float error, float width);
static float gimbal_roll_vibration(GimbalRollTracking* s, const GimbalRollTrackingConfig* c,
                                   float motion, float dt, float deadband);
static float gimbal_roll_tracking(GimbalControl* state, const GimbalControlConfig* config, const GimbalMotorFeedback* motor,
                                  uint32_t now_us, float load, float error, float correction);
#endif
static void gimbal_update_yaw_feedforward(GimbalControl* state, const GimbalControlConfig* config, uint32_t elapsed_us);
#ifdef GIMBAL_MPC_SOLVER
static void gimbal_prepare_roll(GimbalControl* state, const GimbalControlConfig* config,
                                const GimbalMotorFeedback* motor, float lower, float upper, float step);
#ifdef GIMBAL_ROLL_FOLLOW
#ifdef GIMBAL_ROLL_COMPARE
static void gimbal_roll_blend(RollFollow* f, float q, float dq, float change, float load, float scale, float code);
static float gimbal_track_roll(RollHistory* roll, const GimbalAxisState* axis, float q, float dq,
                               float seconds, float step, float* drift);
#else
static bool gimbal_roll_rate_matches(const RollFollow* f, float load, float gyro, float code);
static float gimbal_roll_preview(RollHistory* roll, const GimbalAxisState* axis, float x, float dq, float seconds, float max_drift);
#endif
#endif
#endif
#ifdef GIMBAL_YAW_DAMPING_BENCH
static float gimbal_yaw_correction(GimbalControl* state, const GimbalControlConfig* config, uint32_t sample_us);
#endif

// ! ========================= 接 口 函 数 实 现 ========================= ! //

GimbalControlStatus gimbal_control_check(const GimbalControlConfig* config,
                                         const GimbalMeasurement* measurement, const GimbalMotorFeedback motor[GIMBAL_AXIS_COUNT], uint32_t now_us) {
    GimbalKinematics model;
    return gimbal_validate(config, measurement, motor, now_us, &model);
}

GimbalControlStatus gimbal_control_start(GimbalControl* state, const GimbalControlConfig* config,
                                         const GimbalMeasurement* measurement, const GimbalMotorFeedback motor[GIMBAL_AXIS_COUNT], uint32_t now_us) {
    if(state == NULL) {
        return GIMBAL_CONTROL_INVALID_PARAM;
    }
    GimbalKinematics model;
    GimbalControlStatus status = gimbal_validate(config, measurement, motor, now_us, &model);
    if(status != GIMBAL_CONTROL_OK) {
        return status;
    }
    memset(state, 0, sizeof(*state));
#ifdef GIMBAL_ROLL_TRACKING_BENCH
    state->tracking.load_mean = measurement->roll;
    state->tracking.detector_mean = measurement->roll;
    state->tracking.joint_mean = motor[GIMBAL_AXIS_ROLL].position;
    state->tracking.previous_goal = motor[GIMBAL_AXIS_ROLL].position;
#endif
#ifdef GIMBAL_ROLL_BLEND_BENCH
    state->roll_estimate = measurement->roll;
    state->roll_last_rate = model.angle_rate[GIMBAL_AXIS_ROLL];
    state->roll_sample_us = measurement->timestamp_us;
#endif
#ifdef GIMBAL_ROLL_IDENTIFY
    state->identify.origin = motor[GIMBAL_AXIS_ROLL].position;
#endif
    const float target[GIMBAL_AXIS_COUNT] = { measurement->yaw, measurement->roll, measurement->pitch };
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        state->axis[i].target = target[i];
        state->axis[i].command = motor[i].position;
        state->axis[i].command_base = motor[i].position;
        state->axis[i].filtered_goal = motor[i].position;
        state->axis[i].last_tick_us = now_us;
        state->axis[i].tick_sequence = measurement->sequence;
        /* 同频轴首次跟随本轴下一帧，限速仍从接管时刻开始计时 */
        const GimbalAxisConfig* tuning = &config->axis[i];
        state->axis[i].last_us = tuning->feedback_jitter_us ? now_us - tuning->period_us : now_us;
        state->axis[i].sequence = measurement->sequence;
        state->axis[i].last_command_us = now_us;
        state->axis[i].feedback_sequence = motor[i].sequence;
    }
#ifdef GIMBAL_YAW_DAMPING_BENCH
    state->yaw_rate_us = measurement->timestamp_us;
#endif
    state->running = true;
    return GIMBAL_CONTROL_OK;
}

GimbalControlStatus gimbal_control_update(GimbalControl* state, const GimbalControlConfig* config,
                                          const GimbalMeasurement* measurement, const GimbalMotorFeedback motor[GIMBAL_AXIS_COUNT],
                                          uint32_t now_us, GimbalMotorCommand command[GIMBAL_AXIS_COUNT]) {
    if(state == NULL || command == NULL || !state->running) {
        return GIMBAL_CONTROL_INVALID_PARAM;
    }
    memset(command, 0, sizeof(*command) * GIMBAL_AXIS_COUNT);
#ifdef GIMBAL_MPC_SOLVER
    state->roll.result = (RollSolution){ 0 };
    state->roll.prepared = false;
#endif
    GimbalKinematics model;
    GimbalControlStatus status = gimbal_validate(config, measurement, motor, now_us, &model);
    if(status != GIMBAL_CONTROL_OK) {
        state->running = false;
        return status;
    }
    state->kinematics = model;
    if(model.velocity_aligned && config->yaw_ff_gain > 0.0f) {
        /* 对齐时立即采纳，窄于 YAW 周期的观测窗口也可用于下一次控制 */
        state->yaw_observed_rate = model.angle_rate[GIMBAL_AXIS_YAW];
        for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
            state->yaw_observed_rate -= model.angle_jacobian[GIMBAL_AXIS_YAW][i] * motor[i].velocity;
        }
        state->yaw_observation_us = measurement->timestamp_us;
        state->yaw_observation_valid = true;
    }
    else if(!model.velocities_valid || config->yaw_ff_gain == 0.0f ||
            now_us - state->yaw_observation_us > config->yaw_ff_hold_us) {
        state->yaw_observation_valid = false;
    }
    const float angle[GIMBAL_AXIS_COUNT] = { measurement->yaw, measurement->roll, measurement->pitch };
    float correction[GIMBAL_AXIS_COUNT];
#ifdef GIMBAL_ROLL_BLEND_BENCH
    float roll_error = 0.0f;
#endif
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        GimbalAxisState* axis = &state->axis[i];
        axis->error = gimbal_wrap(axis->target - angle[i]);
        axis->rate = state->kinematics.angle_rate[i];
#ifdef GIMBAL_ROLL_BLEND_BENCH
        /* 保留原始误差供记录，短时估计只用于独立横滚外环 */
        if(i == GIMBAL_AXIS_ROLL && !config->coupled_tilt) {
            roll_error = gimbal_roll_error(state, config, measurement);
            correction[i] = gimbal_error_correction(&config->axis[i], roll_error, axis->rate);
            continue;
        }
#endif
#ifdef GIMBAL_YAW_DAMPING_BENCH
        if(i == GIMBAL_AXIS_YAW) {
            correction[i] = gimbal_yaw_correction(state, config, measurement->timestamp_us);
            continue;
        }
#endif
        correction[i] = gimbal_error_correction(&config->axis[i], axis->error, axis->rate);
    }
    float (*jacobian)[GIMBAL_AXIS_COUNT] = state->kinematics.angle_jacobian;
    if(config->coupled_tilt) {
        float determinant = jacobian[1][1] * jacobian[2][2] - jacobian[1][2] * jacobian[2][1];
        if(!isfinite(determinant) || fabsf(determinant) < config->min_jacobian_det) {
            state->running = false;
            return GIMBAL_CONTROL_SINGULAR;
        }
        float roll = correction[1];
        float pitch = correction[2];
        correction[1] = (jacobian[2][2] * roll - jacobian[1][2] * pitch) / determinant;
        correction[2] = (-jacobian[2][1] * roll + jacobian[1][1] * pitch) / determinant;
    }
    else {
        correction[1] /= jacobian[1][1];
        correction[2] /= jacobian[2][2];
    }
    correction[0] /= jacobian[0][0];
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        GimbalAxisState* axis = &state->axis[i];
        const GimbalAxisConfig* tuning = &config->axis[i];
        uint32_t tick_elapsed = now_us - axis->last_tick_us;
        if(tick_elapsed > config->stall_timeout_us) {
            state->running = false;
            return GIMBAL_CONTROL_STALLED;
        }
        if(tick_elapsed >= tuning->period_us && axis->tick_sequence != measurement->sequence) {
            axis->last_tick_us = now_us;
            axis->tick_sequence = measurement->sequence;
        }
        uint32_t elapsed = now_us - axis->last_us;
        /* 正常反馈有小幅到达抖动，按实际 dt 限速，未提交成功时不提前重试 */
        uint32_t interval = tuning->period_us;
        if(axis->last_us == axis->last_command_us) interval -= tuning->feedback_jitter_us;
        if(elapsed < interval || axis->sequence == measurement->sequence ||
           motor[i].sequence == axis->feedback_sequence) {
            continue; /* 已到期而反馈未到时，保留本次提交机会 */
        }
        axis->last_us = now_us;
        axis->sequence = measurement->sequence;
        if(i == GIMBAL_AXIS_YAW && config->yaw_ff_gain > 0.0f) {
            gimbal_update_yaw_feedforward(state, config, elapsed);
            correction[i] += state->yaw_ff_position;
        }
#ifdef GIMBAL_ROLL_TRACKING_BENCH
        if(i == GIMBAL_AXIS_ROLL && !config->coupled_tilt) {
            correction[i] = gimbal_roll_tracking(state, config, &motor[i], now_us, measurement->roll, roll_error, correction[i]);
        }
#endif
        if(!isfinite(correction[i])) {
            state->running = false;
            return GIMBAL_CONTROL_SINGULAR;
        }
        float lower;
        float upper;
        gimbal_encoder_limits(tuning, &lower, &upper);
        float delta = gimbal_clamp(correction[i], -tuning->max_correction, tuning->max_correction);
        float goal = gimbal_clamp(motor[i].position + delta, lower, upper);
        elapsed = now_us - axis->last_command_us;
        uint32_t filter_us = elapsed > tuning->max_step_us ? tuning->max_step_us : elapsed;
        float filter_dt = filter_us * 1.0e-6f;
        float alpha = filter_dt / (tuning->goal_filter_s + filter_dt);
#ifdef GIMBAL_MPC_SOLVER
        if(i == GIMBAL_AXIS_ROLL && state->roll.mode == ROLL_ACTIVE && motor[i].target_cancelled) {
            axis->filtered_goal = axis->command_base;
        }
#endif
        axis->filtered_goal += alpha * (goal - axis->filtered_goal);
#ifdef GIMBAL_TILT_LEAD_BENCH
        if(i == GIMBAL_AXIS_ROLL || i == GIMBAL_AXIS_PITCH) {
            GimbalTiltLead next = {0};
            if(elapsed >= 8500u && elapsed <= 11500u && now_us - motor[i].rx_timestamp_us <= 2000u &&
               now_us - measurement->timestamp_us <= 2000u && !motor[i].target_cancelled &&
               motor[i].sequence - axis->feedback_sequence == 1u) {
                float extra = gimbal_tilt_lead(state, config, i, &motor[i], angle[i], filter_dt, alpha, &next);
                axis->filtered_goal = gimbal_clamp(axis->filtered_goal + extra, lower, upper);
            }
            state->tilt_lead[i - GIMBAL_AXIS_ROLL] = next;
        }
#endif
#ifdef GIMBAL_ROLL_IDENTIFY
        if(i == GIMBAL_AXIS_ROLL) axis->filtered_goal = gimbal_identify_goal(&state->identify, now_us);
#endif
        /* 高擎恢复时不一次补齐积压位移，滤波仍按原来的时间推进 */
        uint32_t step_us = filter_us;
        if(tuning->step_period_us && step_us > tuning->step_period_us) {
            step_us = tuning->step_period_us;
        }
        float step = tuning->max_speed * (step_us * 1.0e-6f);
        /* 硬件取消不消耗位置步长，沿用已更新的滤波目标和新鲜反馈 */
        if(!motor[i].target_cancelled) axis->command_base = axis->command;
#ifdef GIMBAL_MPC_SOLVER
        if(i == GIMBAL_AXIS_ROLL && state->roll.mode != ROLL_BASELINE) {
            gimbal_prepare_roll(state, config, &motor[i], lower, upper, step);
        }
#endif
        float change = axis->filtered_goal - axis->command_base;
        axis->rate_limited = fabsf(change) > step;
        axis->command = axis->command_base + gimbal_clamp(change, -step, step);
        axis->command = gimbal_clamp(axis->command,
                                     fmaxf(lower, motor[i].position - tuning->max_correction),
                                     fminf(upper, motor[i].position + tuning->max_correction));
        axis->last_command_us = now_us;
        axis->feedback_sequence = motor[i].sequence;
#ifdef GIMBAL_MPC_SOLVER
        if(i == GIMBAL_AXIS_ROLL && state->roll.mode != ROLL_BASELINE) {
            state->roll.last_move = axis->command - axis->command_base;
            if(state->roll.mode == ROLL_ACTIVE && !state->roll.prepared) axis->filtered_goal = axis->command;
        }
#endif
        command[i] = (GimbalMotorCommand){
            .position = axis->command,
            .speed = tuning->command_speed,
            .timeout_ms = tuning->command_timeout_ms,
            .updated = true,
        };
    }
    return GIMBAL_CONTROL_OK;
}

#ifdef GIMBAL_MPC_SOLVER
void gimbal_control_apply_roll(GimbalControl* state, const GimbalControlConfig* config,
                               RollSolution solution, GimbalMotorCommand* command) {
    RollHistory* roll = &state->roll;
    if(!roll->prepared) return;
    roll->prepared = false;
    const RollInput* p = &roll->input;
    float request = p->base + solution.move;
    float lower = fmaxf(p->lower, p->position - p->correction);
    float upper = fminf(p->upper, p->position + p->correction);
    /* 一个位置码以内的数值容差仅用于判解，提交前仍精确限幅 */
    const float quantum = 0.000628319f;
    if(solution.status == ROLL_SOLVED && (!isfinite(request) || fabsf(solution.move) > p->step + quantum ||
       request < lower - quantum || request > upper + quantum)) solution.status = ROLL_OUT_OF_RANGE;
    if(config->roll_budget_us && solution.elapsed_us > config->roll_budget_us) solution.status = ROLL_OVER_BUDGET;
    roll->result = solution;
    if(solution.status != ROLL_SOLVED) {
        roll->mode = ROLL_BASELINE;
        roll->valid = false;
    }
    else if(roll->mode == ROLL_ACTIVE) {
        GimbalAxisState* axis = &state->axis[GIMBAL_AXIS_ROLL];
        axis->rate_limited = fabsf(solution.move) >= p->step;
        float step = gimbal_clamp(solution.move, -p->step, p->step);
        axis->command = gimbal_clamp(p->base + step, lower, upper);
        command->position = axis->filtered_goal = axis->command;
        roll->last_move = axis->command - p->base;
    }
}
#endif

void gimbal_control_stop(GimbalControl* state) {
    if(state != NULL) {
#ifdef GIMBAL_ROLL_IDENTIFY
        state->identify = (RollIdentification){ 0 };
#endif
#ifdef GIMBAL_MPC_SOLVER
        state->roll = (RollHistory){ 0 };
#endif
        state->running = false;
        state->yaw_observation_valid = false;
        state->yaw_observed_rate = 0.0f;
        state->yaw_observation_us = 0u;
        state->yaw_base_rate = 0.0f;
        state->yaw_ff_position = 0.0f;
    }
}

bool gimbal_control_kinematics(const GimbalControlConfig* config, const GimbalMeasurement* measurement,
                               const GimbalMotorFeedback motor[GIMBAL_AXIS_COUNT], uint32_t now_us, GimbalKinematics* result) {
    if(config == NULL || measurement == NULL || motor == NULL || result == NULL ||
       !isfinite(measurement->roll) || !isfinite(measurement->pitch) ||
       fabsf(cosf(measurement->pitch)) < config->min_cos_pitch) {
        return false;
    }
    memset(result, 0, sizeof(*result));
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        const GimbalAxisConfig* axis = &config->axis[i];
        result->joint[i] = axis->direction * axis->ratio * (motor[i].position - axis->zero);
        if(!isfinite(result->joint[i])) {
            return false;
        }
    }
    float qr = result->joint[GIMBAL_AXIS_ROLL];
    float qp = result->joint[GIMBAL_AXIS_PITCH];
    /* R_BP = Rz(yaw) Rx(roll) Ry(pitch)；关节轴列向量表达于载荷前左上坐标 */
    const float joint_axis[3][GIMBAL_AXIS_COUNT] = {
        { -sinf(qp) * cosf(qr), cosf(qp), 0.0f },
        { sinf(qr), 0.0f, 1.0f },
        { cosf(qp) * cosf(qr), sinf(qp), 0.0f },
    };
    float sr = sinf(measurement->roll);
    float cr = cosf(measurement->roll);
    float cp = cosf(measurement->pitch);
    float tp = tanf(measurement->pitch);
    result->velocities_valid = true;
    result->velocity_aligned = true;
    uint32_t imu_age = now_us - measurement->timestamp_us;
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        float scale = config->axis[i].direction * config->axis[i].ratio;
        for(unsigned row = 0; row < 3; ++row) {
            result->body_jacobian[row][i] = joint_axis[row][i] * scale;
        }
        float x = result->body_jacobian[0][i];
        float y = result->body_jacobian[1][i];
        float z = result->body_jacobian[2][i];
        result->angle_jacobian[0][i] = (sr * y + cr * z) / cp;
        result->angle_jacobian[1][i] = x + tp * (sr * y + cr * z);
        result->angle_jacobian[2][i] = cr * y - sr * z;
        /* 快照先读取，now_us 后读取，两份样本的无符号年龄可跨时钟回绕 */
        uint32_t motor_age = now_us - motor[i].rx_timestamp_us;
        uint32_t skew = motor_age > imu_age ? motor_age - imu_age : imu_age - motor_age;
        if(!motor[i].ready || !motor[i].velocity_valid || !isfinite(motor[i].velocity) ||
           motor[i].age_ms > config->axis[i].feedback_max_age_ms) {
            result->velocities_valid = false;
        }
        if(skew > config->fusion_max_skew_us) result->velocity_aligned = false;
    }
    result->velocity_aligned = result->velocity_aligned && result->velocities_valid;
    result->angle_rate[0] = (sr * measurement->gyro[1] + cr * measurement->gyro[2]) / cp;
    result->angle_rate[1] = measurement->gyro[0] + tp * (sr * measurement->gyro[1] + cr * measurement->gyro[2]);
    result->angle_rate[2] = cr * measurement->gyro[1] - sr * measurement->gyro[2];
    if(result->velocity_aligned) {
        for(unsigned row = 0; row < 3; ++row) {
            result->base_rate[row] = measurement->gyro[row];
            for(unsigned col = 0; col < GIMBAL_AXIS_COUNT; ++col) {
                result->base_rate[row] -= result->body_jacobian[row][col] * motor[col].velocity;
            }
        }
    }
    return true;
}

const char* gimbal_control_status_str(GimbalControlStatus status) {
    switch(status) {
        case GIMBAL_CONTROL_OK:
            return "Ready";
        case GIMBAL_CONTROL_INVALID_PARAM:
            return "Invalid config/input";
        case GIMBAL_CONTROL_UNCONFIRMED:
            return "Coordinates not confirmed";
        case GIMBAL_CONTROL_IMU_INVALID:
            return "IMU not ready/stale";
        case GIMBAL_CONTROL_MOTOR_INVALID:
            return "Motor feedback not ready/stale";
        case GIMBAL_CONTROL_LIMIT:
            return "Mechanical/protocol limit";
        case GIMBAL_CONTROL_SINGULAR:
            return "Geometry singular";
        case GIMBAL_CONTROL_STALLED:
            return "Control loop stalled";
        default:
            return "Unknown";
    }
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //

static void gimbal_update_yaw_feedforward(GimbalControl* state, const GimbalControlConfig* config, uint32_t elapsed_us) {
    /* 交错回包间保持最近一次对齐观测，过期或速度失效后按原时间常数退出 */
    float base_rate = state->yaw_observation_valid ? state->yaw_observed_rate : 0.0f;
    float dt = elapsed_us * 1.0e-6f;
    float alpha = dt / (config->yaw_ff_filter_s + dt);
    state->yaw_base_rate += alpha * (base_rate - state->yaw_base_rate);
    float ff_goal = 0.0f;
    if(state->yaw_observation_valid && fabsf(state->yaw_base_rate) >= config->yaw_ff_deadband) {
        float yaw_response = state->kinematics.angle_jacobian[GIMBAL_AXIS_YAW][GIMBAL_AXIS_YAW];
        ff_goal = -config->yaw_ff_gain * config->yaw_ff_lead_s * base_rate / yaw_response;
    }
    state->yaw_ff_position += alpha * (ff_goal - state->yaw_ff_position);
}

static GimbalControlStatus gimbal_validate(const GimbalControlConfig* config, const GimbalMeasurement* measurement,
                                          const GimbalMotorFeedback motor[GIMBAL_AXIS_COUNT], uint32_t now_us, GimbalKinematics* model) {
    if(!gimbal_config_valid(config) || measurement == NULL || motor == NULL) {
        return GIMBAL_CONTROL_INVALID_PARAM;
    }
    if(!config->coordinates_confirmed) {
        return GIMBAL_CONTROL_UNCONFIRMED;
    }
    /* 新鲜反馈越限立即退出，其他输入失效不延后限位保护 */
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        const GimbalAxisConfig* axis = &config->axis[i];
        if(motor[i].ready && motor[i].age_ms <= axis->feedback_max_age_ms && isfinite(motor[i].position)) {
            float joint = axis->direction * axis->ratio * (motor[i].position - axis->zero);
            if(!isfinite(joint) || joint < axis->min_angle || joint > axis->max_angle ||
               fabsf(motor[i].position) > axis->protocol_limit) {
                return GIMBAL_CONTROL_LIMIT;
            }
        }
    }
    if(!measurement->valid || !isfinite(measurement->roll) || !isfinite(measurement->pitch) ||
       !isfinite(measurement->yaw) || (uint32_t)(now_us - measurement->timestamp_us) > config->imu_max_age_us ||
       (uint32_t)(now_us - measurement->acc_timestamp_us) > config->imu_max_age_us) {
        return GIMBAL_CONTROL_IMU_INVALID;
    }
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        if(!isfinite(measurement->gyro[i])) {
            return GIMBAL_CONTROL_IMU_INVALID;
        }
    }
    if(fabsf(cosf(measurement->pitch)) < config->min_cos_pitch) {
        return GIMBAL_CONTROL_SINGULAR;
    }
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        const GimbalAxisConfig* axis = &config->axis[i];
        if(!motor[i].ready || motor[i].age_ms > axis->feedback_max_age_ms || !isfinite(motor[i].position)) {
            return GIMBAL_CONTROL_MOTOR_INVALID;
        }
    }
    if(!gimbal_control_kinematics(config, measurement, motor, now_us, model)) {
        return GIMBAL_CONTROL_SINGULAR;
    }
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        if((i == GIMBAL_AXIS_YAW || !config->coupled_tilt) &&
           (!isfinite(model->angle_jacobian[i][i]) || fabsf(model->angle_jacobian[i][i]) < config->min_axis_response)) {
            return GIMBAL_CONTROL_SINGULAR;
        }
    }
    if(config->coupled_tilt) {
        float determinant = model->angle_jacobian[1][1] * model->angle_jacobian[2][2] -
                            model->angle_jacobian[1][2] * model->angle_jacobian[2][1];
        if(!isfinite(determinant) || fabsf(determinant) < config->min_jacobian_det) {
            return GIMBAL_CONTROL_SINGULAR;
        }
    }
    return GIMBAL_CONTROL_OK;
}

#ifdef GIMBAL_ROLL_COMPARE
/* 对比刚性和三种附加响应下关节目标二阶差分的快速变化，模型输出只用于分配滤波权重 */
static void gimbal_roll_blend(RollFollow* f, float q, float dq, float change, float load, float scale, float code) {
    /* 100 Hz 采样下的二阶递推系数 2r cos(2πfT)，半径 0.963，频率约 2.4、3.3、5.5 Hz */
    static const float pole[] = {1.904144f, 1.884746f, 1.812133f};
    float accel = change - f->previous;
    f->rigid_change += 0.18f * (fabsf(accel - f->impulse) - f->rigid_change);
    f->impulse += 0.4f * (accel - f->impulse);
    for(unsigned i = 0; i < 3; ++i) {
        float response = pole[i] * f->response[i] - 0.927369f * f->response_old[i] +
                         (1.0f - pole[i] + 0.927369f) * (q - dq);
        float flexible = (response - f->response[i]) * scale - load;
        f->response_old[i] = f->response[i];
        f->response[i] = response;
        float bend = flexible - f->response_step[i];
        f->curvature[i] += 0.18f * (fabsf(bend - f->deviation[i]) - f->curvature[i]);
        f->deviation[i] += 0.4f * (bend - f->deviation[i]);
        f->response_step[i] = flexible;
    }
    f->flexible_change = fminf(f->curvature[0], fminf(f->curvature[1], f->curvature[2]));
    if(f->rigid_change > 1.4f * code + 1.95f * f->flexible_change && fabsf(dq) > 1.5f * code) {
        if(f->evidence < 3u) ++f->evidence;
    }
    else f->evidence = 0;

    /* 连续快速换向也逐步恢复陷波，单次起步或急停不凭一个样本切换 */
    f->slope += 0.35f * (change - f->slope);
    if(f->since_reversal < 1000u) ++f->since_reversal;
    if((f->slope > code && f->direction <= 0) || (f->slope < -code && f->direction >= 0)) {
        f->direction = f->slope > 0.0f ? 1 : -1;
        if(f->since_reversal >= 20u) f->reversals = 0;
        else if(f->reversals < 4u) ++f->reversals;
        f->since_reversal = 0;
    }
    /* 持续换向或停住时保留宽陷波，下一次长间隔换向后再倒计时 */
    if(f->reversals >= 4u || (f->reversals >= 2u && f->attenuate)) f->hold = 100u;
    else if(f->hold) --f->hold;
    if(f->evidence >= 3u || f->hold) f->attenuate = true;
    else if(f->curvature[1] > 0.6f * code + 1.10f * f->rigid_change) f->attenuate = false;
    if(fabsf(f->slope) > 2.5f * code && fabsf(change) > 2.0f * code) f->moving = true;
    f->blend += 0.50f * ((!f->moving || f->attenuate ? 1.0f : 0.0f) - f->blend);
    bool broad = f->hold || (f->attenuate && f->curvature[1] > 1.3f * f->flexible_change);
    f->wide += 0.45f * ((broad ? 1.0f : 0.0f) - f->wide);
}

/* 用相邻载荷样本的变化量做阻尼，和编码器差分覆盖同一拍，目标变化及反馈中断时重新建窗 */
static float gimbal_track_roll(RollHistory* roll, const GimbalAxisState* axis, float q, float dq,
                               float seconds, float step, float* drift) {
    RollFollow* f = &roll->follow;
    const float code = 0.000628319f;
    float scale = 0.010f / seconds;
    float x = q + axis->error;
    float change = gimbal_wrap(x - f->reference) * scale;
    float load = gimbal_wrap(f->error - axis->error) * scale;
    gimbal_roll_blend(f, q, dq, change, load, scale, code);

    /* 两条路径始终更新，正常跟随按较小同向增量预报，急停和换向时立即取消该项 */
    float preview = 0.0f;
    if(change * f->previous > 0.0f) {
        preview = copysignf(fminf(step, fminf(fabsf(change), fabsf(f->previous))), change);
    }
    /* 两条陷波通路共享输入，宽陷波串联额外低通 */
    float notch = 0.82619466f * (x + roll->x2) - 1.61699663f * (roll->x1 - f->notch1) -
                  0.65238932f * f->notch2;
    float advance = (notch - f->notch1) * scale;
    f->notch2 = f->notch1;
    f->notch1 = notch;
    f->damping += seconds / (0.030f + seconds) * (2.0f * (load + dq * scale) - f->damping);
    float y = 0.70006360f * (x + roll->x2) - 1.36922547f * (roll->x1 - roll->y1) -
              (2.0f * 0.70006360f - 1.0f) * roll->y2;
    roll->x2 = roll->x1;
    roll->x1 = x;
    roll->y2 = roll->y1;
    roll->y1 = y;
    float damping = 0.40f * load + 2.80f * dq * scale;
    roll->damping += seconds / (0.030f + seconds) * (damping - roll->damping);
    float old = f->filtered;
    f->filtered += 0.30f * (y - old);
    float trend = gimbal_clamp((f->filtered - old) * scale, -0.60f * step, 0.60f * step);
    float direct = 1.0f - f->blend;
    float broad = f->blend * f->wide;
    float narrow = f->blend * (1.0f - f->wide);
    float lead = 0.723f + 0.700f * gimbal_clamp(1.0f - fabsf(f->slope) / (0.294f * step), 0.0f, 1.0f);
    *drift = lead * direct * preview + 0.40f * broad * trend +
             0.93f * narrow * gimbal_clamp(advance, -0.60f * step, 0.60f * step);
    float e = axis->error + broad * ((f->filtered - x) - roll->damping) +
              narrow * ((notch - x) - f->damping);
    float brake = 0.739f * load + 1.269f * dq * scale;
    f->brake += 0.45f * (brake - f->brake);
    e -= direct * (0.334f * brake + 0.666f * f->brake);
    f->reference = x;
    f->previous = change;
    f->error = axis->error;
    f->stage = f->blend < 0.25f ? (preview != 0.0f ? ROLL_FOLLOW_CONFIRMED : 0u) : 1u;
    /* 对照版没有定位预设，动态指令和关节差值不积入静态零偏 */
    f->freeze_offset = true;
    return copysignf(fmaxf(0.0f, fabsf(e) - direct * 4.45f * code), e);
}
#endif

#if defined(GIMBAL_ROLL_FOLLOW) && !defined(GIMBAL_ROLL_COMPARE)
static bool gimbal_roll_rate_matches(const RollFollow* f, float load, float gyro, float code) {
    float mismatch = fminf(fabsf(load - gyro), fminf(fabsf(f->load1 - gyro), fabsf(f->load2 - gyro)));
    return mismatch <= fmaxf(2.0f * code, 0.5f * fabsf(gyro));
}

/* 刚性近似下 q + 误差等于目标减底座角，目标变化时不外推，所有增量归一到 10 ms */
static float gimbal_roll_preview(RollHistory* roll, const GimbalAxisState* axis, float x, float dq, float seconds, float max_drift) {
    RollFollow* f = &roll->follow;
    const float code = 0.000628319f;
    const float scale = 0.010f / seconds;
    float drift = gimbal_wrap(x - f->reference) * scale;
    float speed = fabsf(drift);
    float joint = dq * scale;
    float gyro = 0.010f * axis->rate;
    float load = joint - drift;
    float growth = speed - fabsf(f->previous);
    float change = drift - f->previous;
    bool steady = speed > 7.5f * code && fabsf(change) < fmaxf(2.0f * code, 0.30f * speed);
    if(axis->target != f->target) {
        *f = (RollFollow){ .target = axis->target, .reference = x };
        return 0.0f;
    }
    /* 持续跟随后允许平滑换向，过零不外推，连续 15 拍不超过一码则结束 */
    f->quiet_ticks = speed <= code && f->stage == ROLL_FOLLOW_CONFIRMED ? f->quiet_ticks + 1u : 0u;
    bool smooth = f->tracking_ticks >= 3 && f->quiet_ticks < 15 &&
                  fabsf(change) < 18.0f * code && fabsf(change - f->last_change) < 12.0f * code;
    /* 角速率可能滞后，按当前与前两拍的载荷增量核对，不引入未来样本 */
    bool consistent = gimbal_roll_rate_matches(f, load, gyro, code);
    /* 急换向时陀螺是瞬时量，编码器差分覆盖一整拍，仅持续跟随时再核对区间均值 */
    if(!consistent && smooth) {
        consistent = gimbal_roll_rate_matches(f, load, 0.5f * (gyro + f->last_gyro), code);
    }
    f->last_gyro = gyro;
    if(!consistent || (!smooth && speed > max_drift + code)) {
        f->stage = 0;
    }
    else if(!f->stage) {
        /* 起步时推算的外部运动应明显大于关节运动与近期指令变化 */
        if(!f->freeze_offset && steady && load * drift < 0.0f && fabsf(gyro) > 2.0f * code && gyro * load > 0.0f &&
           fmaxf(f->activity, fabsf(joint)) < 0.5f * speed) {
            f->growth = fmaxf(0.0f, growth);
            f->initial_dq = joint;
            f->initial_speed = speed;
            f->stage = 1;
        }
    }
    else if(!smooth && (drift * f->previous <= 0.0f || speed <= code || growth >= f->growth + 3.0f * code)) {
        f->stage = 0;
    }
    else {
        /* 初期保留陷波，关节加速且载荷朝补偿方向的增量也有变化，才认可刚性近似 */
        if(f->stage < ROLL_FOLLOW_CONFIRMED) {
            float response = (joint - f->initial_dq) * copysignf(1.0f, drift);
            float load_response = response - (speed - f->initial_speed);
            bool tracking = response > 2.5f * code && load_response > 2.4f * code;
            /* 两拍后核对关节与载荷，允许一拍额外的指令延迟 */
            if(!steady && fabsf(change) > 4.0f * code) f->stage = 0;
            else if(f->stage >= 2 && tracking) f->stage = ROLL_FOLLOW_CONFIRMED;
            else if(f->stage < 3) ++f->stage;
            else f->stage = 0;
        }
        /* 不让关节自身的加速不断抬高下一拍允许的外部增速 */
        f->growth = fminf(f->growth, fmaxf(0.0f, growth) + 0.5f * code);
    }
    /* 活动量只计指令和关节变化，载荷角速率已单独核对，避免把底座运动算作自身动作 */
    float activity = fabsf(roll->last_move) * scale + fabsf(joint);
    f->activity += seconds / (0.090f + seconds) * (activity - f->activity);
    if(f->stage != ROLL_FOLLOW_CONFIRMED) f->tracking_ticks = 0;
    else if(f->tracking_ticks < 3) ++f->tracking_ticks;
    f->freeze_offset = f->stage || (f->freeze_offset && f->activity > 2.0f * code);
    f->load2 = f->load1;
    f->load1 = load;
    f->last_change = change;
    /* 持续跟随时按两拍均值外推，减速时以当前较小的增量为准 */
    float predicted = drift;
    if(smooth && f->stage == ROLL_FOLLOW_CONFIRMED && drift * f->previous > 0.0f) {
        predicted = copysignf(fminf(speed, fabsf(0.5f * (drift + f->previous))), drift);
    }
    /* 已跟随后给刹车留出余量，限制预报斜率，不改变关节限速 */
    if(f->stage == ROLL_FOLLOW_CONFIRMED) max_drift *= 0.60f;
    f->previous = drift;
    f->reference = x;
    return f->stage && speed > code ? gimbal_clamp(predicted, -max_drift, max_drift) : 0.0f;
}
#endif

#ifdef GIMBAL_MPC_SOLVER
/* 只准备本拍输入，求解与计时均由服务在 ROLL 提交前执行 */
static void gimbal_prepare_roll(GimbalControl* state, const GimbalControlConfig* config,
                                const GimbalMotorFeedback* motor, float lower, float upper, float step) {
    RollHistory* roll = &state->roll;
    GimbalAxisState* axis = &state->axis[GIMBAL_AXIS_ROLL];
    uint32_t dt = motor->rx_timestamp_us - roll->rx_us;
    bool continuous = roll->valid && !motor->target_cancelled && motor->sequence - roll->sequence == 1u &&
                      dt >= 5000u && dt <= 15000u;
    float dq = motor->position - roll->last_position;
    roll->last_position = motor->position;
    roll->sequence = motor->sequence;
    roll->rx_us = motor->rx_timestamp_us;
    roll->valid = true;
    if(!continuous) roll->input.offset = 0.0f;
#ifdef GIMBAL_ROLL_COMPARE
    if(!continuous || axis->target != roll->follow.target) {
        float x = motor->position + axis->error;
        roll->follow = (RollFollow){
            .target = axis->target, .reference = x, .error = axis->error, .filtered = x,
            .since_reversal = 1000u,
            .blend = 1.0f, .notch1 = x, .notch2 = x
        };
        for(unsigned i = 0; i < 3; ++i) roll->follow.response[i] = roll->follow.response_old[i] = motor->position;
        roll->x1 = roll->x2 = roll->y1 = roll->y2 = x;
        roll->damping = roll->input.drift = 0.0f;
        return;
    }
    float drift;
    float error = gimbal_track_roll(roll, axis, motor->position, dq, dt * 1.0e-6f,
                                    config->axis[GIMBAL_AXIS_ROLL].max_speed * 0.010f, &drift);
#elif defined(GIMBAL_ROLL_NOTCH)
    /* 台架专用，100 Hz 下的 3.3 Hz 陷波只作用于推算的关节目标 */
    if(!continuous) {
        roll->x1 = roll->x2 = roll->y1 = roll->y2 = axis->command_base;
#ifdef GIMBAL_ROLL_FOLLOW
        roll->follow = (RollFollow){ .target = axis->target, .reference = motor->position + axis->error };
        roll->input.drift = 0.0f;
#endif
#ifdef GIMBAL_ROLL_RATE_DAMPING
        roll->damping = 0.0f;
#endif
        return;
    }
    float x = motor->position + axis->error;
#ifdef GIMBAL_ROLL_RATE_DAMPING
    /* Q=0.50，单独平滑载荷和关节速率的阻尼项，避免对阶跃目标求导 */
    float y = 0.82619466f * (x + roll->x2) - 1.61699663f * (roll->x1 - roll->y1) - 0.65238932f * roll->y2;
    float seconds = (float)dt * 1.0e-6f;
#ifdef GIMBAL_ROLL_FOLLOW
    float max_drift = config->axis[GIMBAL_AXIS_ROLL].max_speed * 0.010f;
    float drift = gimbal_roll_preview(roll, axis, x, dq, seconds, max_drift);
    if(roll->follow.stage == ROLL_FOLLOW_CONFIRMED) {
        /* 确认后用两拍逐步减弱陷波并同步历史，退出时沿当前参考恢复陷波，保留速率阻尼 */
        float blend = fminf(1.0f, (float)roll->follow.tracking_ticks * 0.5f);
        y += blend * (x - y);
        roll->y1 += blend * (roll->x1 - roll->y1);
    }
#endif
    float damping = 0.020f * (axis->rate + dq / seconds);
#if defined(GIMBAL_ROLL_HOST) && defined(GIMBAL_ROLL_ONLY_RATE)
    y = x;
#elif defined(GIMBAL_ROLL_HOST) && defined(GIMBAL_ROLL_ONLY_NOTCH)
    damping = 0.0f;
#endif
    roll->damping += seconds / (0.030f + seconds) * (damping - roll->damping);
#else
    float y = 0.79873609f * (x + roll->x2) - 1.56325578f * (roll->x1 - roll->y1) - 0.59747219f * roll->y2;
#endif
    roll->x2 = roll->x1;
    roll->x1 = x;
    roll->y2 = roll->y1;
    roll->y1 = y;
    float error = y - motor->position;
#ifdef GIMBAL_ROLL_RATE_DAMPING
    error -= roll->damping;
#endif
#else
    if(!continuous) return;
    float error = axis->error;
#endif

    const float correction = config->axis[GIMBAL_AXIS_ROLL].max_correction;
    /* 前一拍请求已经确认，慢变偏差只修正预测，连续性中断后重新估计 */
    float offset = roll->input.offset;
    offset += config->roll_offset_gain * (axis->command_base - motor->position - offset);
#ifdef GIMBAL_ROLL_FOLLOW
    /* 跟随与制动时请求和关节位置的动态差值不作为静态偏差 */
    if(roll->follow.freeze_offset) offset = roll->input.offset;
#endif
    roll->input = (RollInput){
#ifdef GIMBAL_ROLL_COMPARE
        .use_lqr = roll->use_lqr,
#endif
#ifdef GIMBAL_ROLL_FOLLOW
        .drift = drift,
#endif
        .dq = dq, .du = roll->last_move, .error = error, .position = motor->position,
        .base = axis->command_base, .lower = lower, .upper = upper, .step = step, .correction = correction,
        .offset = gimbal_clamp(offset, -config->roll_offset_limit, config->roll_offset_limit),
    };
    roll->prepared = true;
}
#endif

#ifdef GIMBAL_ROLL_IDENTIFY
/* 首尾速度和加速度均为零，完成后保持终点，避免计时器回绕重新起步 */
static float gimbal_identify_goal(RollIdentification* id, uint32_t now_us) {
    if(!id->started) return id->origin;
    uint32_t elapsed = now_us - id->start_us;
    if(elapsed >= GIMBAL_ROLL_ID_US) id->complete = true;
    if(id->complete) return id->origin + GIMBAL_ROLL_ID_RAD;
    float t = (float)elapsed / (float)GIMBAL_ROLL_ID_US;
    float progress = t * t * t * (10.0f + t * (6.0f * t - 15.0f));
    return id->origin + GIMBAL_ROLL_ID_RAD * progress;
}
#endif

static float gimbal_clamp(float value, float lower, float upper) {
    return fminf(fmaxf(value, lower), upper);
}

static float gimbal_wrap(float angle) {
    return atan2f(sinf(angle), cosf(angle));
}

static bool gimbal_config_valid(const GimbalControlConfig* config) {
    if(config == NULL || !isfinite(config->min_cos_pitch) || config->min_cos_pitch <= 0.0f ||
       config->min_cos_pitch > 1.0f || !isfinite(config->min_axis_response) || config->min_axis_response <= 0.0f ||
       !isfinite(config->min_jacobian_det) || config->min_jacobian_det <= 0.0f || config->imu_max_age_us == 0u ||
       config->stall_timeout_us == 0u || !isfinite(config->yaw_ff_gain) || config->yaw_ff_gain < 0.0f ||
#ifdef GIMBAL_ROLL_BLEND_BENCH
       !isfinite(config->roll_blend_s) || config->roll_blend_s <= 0.0f ||
       !isfinite(config->roll_gyro_weight) || config->roll_gyro_weight < 0.0f || config->roll_gyro_weight > 1.0f ||
#endif
#ifdef GIMBAL_YAW_DAMPING_BENCH
       !isfinite(config->yaw_response_rad) || config->yaw_response_rad <= 0.0f ||
       !isfinite(config->yaw_rate_filter_s) || config->yaw_rate_filter_s < 0.0f ||
#endif
       !isfinite(config->yaw_ff_lead_s) || config->yaw_ff_lead_s < 0.0f ||
       !isfinite(config->yaw_ff_filter_s) || config->yaw_ff_filter_s < 0.0f ||
       !isfinite(config->yaw_ff_deadband) || config->yaw_ff_deadband < 0.0f) {
        return false;
    }
#ifdef GIMBAL_ROLL_TRACKING_BENCH
    const GimbalAxisConfig* roll = &config->axis[GIMBAL_AXIS_ROLL];
    const GimbalRollTrackingConfig* c = &config->tracking;
    if(roll->direction != 1.0f || roll->ratio != 1.0f || roll->deadband <= 0.0f ||
       !isfinite(c->lead_s) || c->lead_s <= 0.0f || !isfinite(c->innovation_gain) || !isfinite(c->error_gain) ||
       !isfinite(c->brake_limit) || c->brake_limit < 0.0f || c->brake_limit > 1.0f ||
       !isfinite(c->drive_limit) || c->drive_limit < 0.0f ||
       !isfinite(c->motion_s) || c->motion_s <= 0.0f || !isfinite(c->detector_s) || c->detector_s <= 0.0f ||
       !isfinite(c->energy_s) || c->energy_s <= 0.0f ||
       !isfinite(c->blend_s) || c->blend_s <= 0.0f || !isfinite(c->inverse_q) || c->inverse_q <= 0.0f ||
       !isfinite(c->frequency_hz) || c->frequency_hz <= 0.0f || c->frequency_hz * roll->max_step_us >= 500000.0f ||
       !isfinite(c->energy_ratio) || c->energy_ratio < 0.0f || c->energy_ratio >= 1.0f ||
       !isfinite(c->blend_gain) || c->blend_gain < 0.0f || !isfinite(c->hold_kp) || c->hold_kp < 0.0f ||
       !isfinite(c->base_start) || c->base_start < 0.0f || !isfinite(c->base_span) || c->base_span <= 0.0f ||
       !isfinite(c->attack_s) || c->attack_s <= 0.0f || !isfinite(c->release_s) || c->release_s <= 0.0f ||
       !isfinite(c->base_kp) || c->base_kp < 0.0f || !isfinite(c->base_kd) || c->base_kd < 0.0f ||
       !isfinite(c->previous_weight) || c->previous_weight < 0.0f || c->previous_weight > 0.5f) {
        return false;
    }
#endif
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        const GimbalAxisConfig* axis = &config->axis[i];
#ifdef GIMBAL_TILT_LEAD_BENCH
        if(i != GIMBAL_AXIS_YAW && (config->coupled_tilt || axis->direction != 1.0f || axis->ratio != 1.0f ||
           axis->deadband <= 0.0f || axis->period_us != 10000u ||
           !isfinite(axis->lead_s) || axis->lead_s < 0.0f || axis->lead_s > 0.030f ||
           !isfinite(axis->lead_rate) || axis->lead_rate < 0.0f || axis->lead_rate > axis->max_speed)) {
            return false;
        }
#endif
        if((axis->direction != 1.0f && axis->direction != -1.0f) || !isfinite(axis->ratio) || axis->ratio <= 0.0f ||
           !isfinite(axis->zero) || !isfinite(axis->min_angle) || !isfinite(axis->max_angle) || axis->min_angle >= axis->max_angle ||
           !isfinite(axis->protocol_limit) || axis->protocol_limit <= 0.0f || !isfinite(axis->kp) || axis->kp < 0.0f ||
           !isfinite(axis->kd) || axis->kd < 0.0f || !isfinite(axis->deadband) || axis->deadband < 0.0f ||
           !isfinite(axis->error_power) || axis->error_power < 1.0f || !isfinite(axis->error_reference) || axis->error_reference <= 0.0f ||
           !isfinite(axis->max_correction) || axis->max_correction <= 0.0f || !isfinite(axis->max_speed) || axis->max_speed <= 0.0f ||
           !isfinite(axis->command_speed) || axis->command_speed <= 0.0f || !isfinite(axis->goal_filter_s) || axis->goal_filter_s < 0.0f ||
           axis->period_us == 0u || axis->feedback_jitter_us >= axis->period_us ||
           axis->max_step_us < axis->period_us || axis->feedback_max_age_ms == 0u ||
           axis->command_timeout_ms == 0u || axis->period_us > config->stall_timeout_us) {
            return false;
        }
        float lower;
        float upper;
        gimbal_encoder_limits(axis, &lower, &upper);
        if(!isfinite(lower) || !isfinite(upper) || lower >= upper) {
            return false;
        }
    }
    return true;
}

static void gimbal_encoder_limits(const GimbalAxisConfig* config, float* lower, float* upper) {
    float scale = config->direction * config->ratio;
    float a = config->zero + config->min_angle / scale;
    float b = config->zero + config->max_angle / scale;
    *lower = fmaxf(fminf(a, b), -config->protocol_limit);
    *upper = fminf(fmaxf(a, b), config->protocol_limit);
}

#ifdef GIMBAL_YAW_DAMPING_BENCH
static float gimbal_yaw_correction(GimbalControl* state, const GimbalControlConfig* config, uint32_t sample_us) {
    const GimbalAxisState* yaw = &state->axis[GIMBAL_AXIS_YAW];
    const GimbalAxisConfig* tuning = &config->axis[GIMBAL_AXIS_YAW];
    /* 每个新 IMU 时标只推进一次，电机重试不重复滤波，诊断仍记录原始航向角速度 */
    if(sample_us != state->yaw_rate_us) {
        float dt = (sample_us - state->yaw_rate_us) * 1.0e-6f;
        float alpha = dt / (config->yaw_rate_filter_s + dt);
        state->yaw_damping_rate += alpha * (yaw->rate - state->yaw_damping_rate);
        state->yaw_rate_us = sample_us;
    }
    /* 零点附近保持比例和阻尼，大修正平滑压缩，不改关节映射、机械范围和指令步长 */
    float correction = gimbal_error_correction(tuning, yaw->error, state->yaw_damping_rate);
    float ratio = correction / config->yaw_response_rad;
    return correction / sqrtf(1.0f + ratio * ratio);
}
#endif

#ifdef GIMBAL_ROLL_BLEND_BENCH
static float gimbal_roll_error(GimbalControl* state, const GimbalControlConfig* config, const GimbalMeasurement* measurement) {
    const GimbalAxisState* roll = &state->axis[GIMBAL_AXIS_ROLL];
    uint32_t elapsed = measurement->timestamp_us - state->roll_sample_us;
    if(elapsed != 0u) {
        /* 只衰减融合角与陀螺积分的短时差异，匀速转动不额外延迟 */
        float dt = elapsed * 1.0e-6f;
        float predicted = state->roll_estimate + 0.5f * (state->roll_last_rate + roll->rate) * dt;
        float weight = config->roll_blend_s / (config->roll_blend_s + dt);
        /* 超过已有滤波时间窗的缺口不插值，直接从当前姿态重新起算 */
        state->roll_estimate = measurement->roll;
        if(elapsed <= config->axis[GIMBAL_AXIS_ROLL].max_step_us) {
            state->roll_estimate += weight * gimbal_wrap(predicted - measurement->roll);
        }
        state->roll_last_rate = roll->rate;
        state->roll_sample_us = measurement->timestamp_us;
    }
    /* 权重只用于位置反馈，不写回积分状态，避免随采样率改变回归时间常数 */
    float difference = measurement->roll - state->roll_estimate;
    return gimbal_wrap(roll->error + config->roll_gyro_weight * difference);
}
#endif

static float gimbal_error_correction(const GimbalAxisConfig* config, float error, float rate) {
    float e = fabsf(error) <= config->deadband ? 0.0f : error - copysignf(config->deadband, error);
    float magnitude = config->error_reference * powf(fabsf(e) / config->error_reference, config->error_power);
    return config->kp * copysignf(magnitude, e) - config->kd * rate;
}

#ifdef GIMBAL_TILT_LEAD_BENCH
/* 仅用于正向、单位速比的两轴，小角度下关节增量减载荷增量近似抵消底座运动所需的增量 */
static float gimbal_tilt_lead(const GimbalControl* state, const GimbalControlConfig* config, GimbalAxis i,
                              const GimbalMotorFeedback* motor, float load, float dt, float alpha, GimbalTiltLead* next) {
    const GimbalAxisConfig* tuning = &config->axis[i];
    const GimbalAxisState* axis = &state->axis[i];
    const GimbalAxisState* roll = &state->axis[GIMBAL_AXIS_ROLL];
    const GimbalTiltLead* old = &state->tilt_lead[i - GIMBAL_AXIS_ROLL];
    *next = (GimbalTiltLead){ .position = motor->position, .load = load, .target = axis->target, .valid = true };
    if(!old->valid || old->target != axis->target) return 0.0f;

    float joint = motor->position - old->position;
    float motion = gimbal_wrap(load - old->load);
    /* 载荷偏差超过 5° 或变化快于 32°/s 时重新观察，横滚失稳时俯仰也不加速 */
    const float error_limit = 0.08726646f;
    const float rate_limit = 0.55850536f;
    if(fabsf(axis->error) > error_limit || fabsf(roll->error) > error_limit ||
       fabsf(motion) > rate_limit * dt || fabsf(roll->rate) > rate_limit) return 0.0f;

    float velocity = (joint - motion) / dt;
    next->velocity = velocity;
    /* 关节位移占优且每 10 ms 超过约两个编码器码才累计，避免把停后的载荷摆动计作底座运动 */
    const float motion_rate = 0.1257f;
    float margin = fabsf(joint) - fabsf(motion);
    bool following = fabsf(velocity) > motion_rate && margin > 0.0f;
    float credit = following ? dt : -0.25f * dt;
    next->motion_s = gimbal_clamp(old->motion_s + credit, 0.0f, 0.85f);
    if(next->motion_s <= 0.75f || velocity * old->velocity <= 0.0f || velocity * axis->error <= 0.0f) return 0.0f;
    /* 最早 750 ms 后进入，100 ms 渐增，接近死区时连续撤回 */
    float weight = (next->motion_s - 0.75f) * 10.0f;
    weight *= gimbal_clamp(fabsf(axis->error) / tuning->deadband - 1.0f, 0.0f, 1.0f);
    if(i == GIMBAL_AXIS_ROLL) {
        if(velocity * joint <= 0.0f) return 0.0f;
        /* 已经在跟随时也要逐拍核对，避免等到窄带能量积累后才退出 */
        weight *= gimbal_clamp(margin / (motion_rate * dt), 0.0f, 1.0f);
        weight *= 1.0f - fminf(1.0f, state->tracking.weight * config->tracking.blend_gain);
    }
    /* 取同向两拍中较慢的一拍，补偿不越过当前几何目标，后续仍执行原始位置和速度限制 */
    float gap = motor->position + axis->error - axis->filtered_goal;
    if(gap * velocity <= 0.0f) return 0.0f;
    float speed = fminf(fabsf(velocity), fabsf(old->velocity));
    float advance = weight * alpha * tuning->lead_s * speed;
    return copysignf(fminf(advance, fminf(fabsf(gap), tuning->lead_rate * dt)), velocity);
}
#endif

#ifdef GIMBAL_ROLL_TRACKING_BENCH
static float gimbal_roll_deadband(float error, float width) {
    return copysignf(fmaxf(0.0f, fabsf(error) - width), error);
}

/* 按本次提交间隔离散化二阶带通，带内能量持续占优时才压低快速反馈 */
static float gimbal_roll_vibration(GimbalRollTracking* s, const GimbalRollTrackingConfig* c,
                                   float motion, float dt, float deadband) {
    float w = tanf(3.14159265f * c->frequency_hz * dt);
    float band = (s->band_state + w * (motion - s->low_state)) / (1.0f + w * (c->inverse_q + w));
    s->band_state = 2.0f * band - s->band_state;
    s->low_state += 2.0f * w * band;
    float pass = c->inverse_q * band;
    float alpha = dt / (c->energy_s + dt);
    float floor_energy = 0.02f * deadband * deadband;
    /* 前一段运动的能量已消退，下一次离开死区时从新一段运动起算 */
    if(s->motion_energy < deadband * deadband && s->band_energy < deadband * deadband && fabsf(motion) >= deadband) {
        s->weight = 0.0f;
    }
    s->band_energy += alpha * (pass * pass - s->band_energy);
    s->motion_energy += alpha * (motion * motion - s->motion_energy);
    /* 用死区平方的 2% 作噪声底，避免静止时用两个接近零的能量直接相除 */
    float excess = fmaxf(0.0f, s->band_energy - c->energy_ratio * s->motion_energy);
    float ratio = excess / (s->motion_energy + floor_energy);
    /* 停稳后两项能量会同时衰减，不能仅因信号消失就重新放大反馈 */
    if(ratio >= s->weight || fabsf(motion) >= deadband) {
        s->weight += dt / (c->blend_s + dt) * (ratio - s->weight);
    }
    return fminf(1.0f, c->blend_gain * s->weight);
}

static float gimbal_roll_tracking(GimbalControl* state, const GimbalControlConfig* config, const GimbalMotorFeedback* motor,
                                  uint32_t now_us, float load, float error, float correction) {
    const GimbalAxisConfig* tuning = &config->axis[GIMBAL_AXIS_ROLL];
    const GimbalAxisState* axis = &state->axis[GIMBAL_AXIS_ROLL];
    const GimbalRollTrackingConfig* c = &config->tracking;
    GimbalRollTracking* s = &state->tracking;
    /* 当前手动版横滚编码器为正向、单位速比，已发但还没走完的位移不再重复追赶 */
    float pending = (motor->target_cancelled ? axis->command_base : axis->command) - motor->position;
    float e = gimbal_roll_deadband(error, tuning->deadband);
    float signal = c->innovation_gain * gimbal_wrap(load - state->roll_estimate) + c->error_gain * (e - pending);
    uint32_t elapsed = now_us - axis->last_command_us;
    if(elapsed > tuning->max_step_us) {
        *s = (GimbalRollTracking){ .lead_mean = signal, .load_mean = load, .detector_mean = load, .joint_mean = motor->position,
                                   .previous_goal = motor->position + correction };
        return correction;
    }
    float dt = elapsed * 1.0e-6f;
    s->lead_mean += dt / (c->lead_s + dt) * (signal - s->lead_mean);
    float lead = signal - s->lead_mean;
    /* 反向补偿不翻转原修正，同向加速随剩余误差收小 */
    if(lead * correction < 0.0f) {
        float limit = c->brake_limit * fabsf(correction);
        lead = gimbal_clamp(lead, -limit, limit);
    }
    if(lead * e > 0.0f) {
        float limit = c->drive_limit * fabsf(e);
        lead = gimbal_clamp(lead, -limit, limit);
    }
    correction += lead;

    /* 用相同时间常数分离载荷和关节的快变分量，振动时只跟随慢变底座估计 */
    float alpha = dt / (c->motion_s + dt);
    s->load_mean += alpha * gimbal_wrap(load - s->load_mean);
    s->joint_mean += alpha * (motor->position - s->joint_mean);
    float motion = gimbal_wrap(load - s->load_mean);
    float base = motion - (motor->position - s->joint_mean);
    /* 大幅运动时逐渐改用原始角度反馈，急停后缓慢恢复超前项，避免继续追赶旧误差 */
    float level = gimbal_clamp((fabsf(base) - c->base_start) / c->base_span, 0.0f, 1.0f);
    float tau = level > s->base_weight ? c->attack_s : c->release_s;
    s->base_weight += dt / (dt + tau) * (level - s->base_weight);
    float direct = c->base_kp * gimbal_roll_deadband(axis->error, tuning->deadband) - c->base_kd * axis->rate;
    correction += s->base_weight * (direct - correction);

    /* 急停时慢变偏移仍大，单独去掉局部均值，避免它掩盖刚出现的窄带振动 */
    s->detector_mean += dt / (c->detector_s + dt) * gimbal_wrap(load - s->detector_mean);
    float blend = gimbal_roll_vibration(s, c, gimbal_wrap(load - s->detector_mean), dt, tuning->deadband);
    float slow_error = gimbal_wrap(axis->error + base);
    float hold = c->hold_kp * gimbal_roll_deadband(slow_error, tuning->deadband);
#ifdef GIMBAL_ROLL_SETTLE_BENCH
    /* 只有载荷和底座都已安静，且关节仍落后于上拍同向指令时，才补偿保持偏差 */
    if(blend > 0.0f && hold * pending > 0.0f && !motor->target_cancelled && !axis->rate_limited) {
        float width = tuning->deadband;
        float energy = fmaxf(s->motion_energy, s->band_energy);
        float quiet = gimbal_clamp(1.0f - 0.5f * energy / (width * width), 0.0f, 1.0f);
        float still = gimbal_clamp(1.0f - fmaxf(fabsf(base), fabsf(motion)) / width, 0.0f, 1.0f);
        /* 只补超过半个死区的部分，不积累，附加量不超过原保持量或一个死区 */
        float gap = fmaxf(0.0f, fabsf(pending) - 0.5f * width);
        float trim = fminf(0.875f * gap, fminf(fabsf(hold), width));
        hold += copysignf(quiet * still * trim, hold);
    }
#endif
    correction += blend * (hold - correction);

    /* 对关节目标做两拍加权，衰减 100 Hz 提交时逐拍正负交替的分量 */
    float goal = motor->position + correction;
    correction += c->previous_weight * (s->previous_goal - goal);
    s->previous_goal = goal;
    return correction;
}
#endif
