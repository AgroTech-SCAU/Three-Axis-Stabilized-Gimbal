#include "gimbal_config.h"
#ifdef GIMBAL_MPC_SOLVER
#include "assemble_roll_mpc.h"
#include "roll_model.h"
#endif

/* 关节工作范围以机械中位为零，单位 rad，所有启动方式共用 */
#define YAW_LIMIT_RAD 2.094395102f  /**< ±120° */
#define TILT_LIMIT_RAD 1.570796327f /**< ROLL 与 PITCH 均为 ±90° */

/* 兼容 R12 的构建参数，保留手动启动约束 */
#if defined(GIMBAL_YAW_UNITY_BENCH) && (!defined(GIMBAL_MANUAL_BENCH) || defined(GIMBAL_PASSIVE_BENCH))
#error "GIMBAL_YAW_UNITY_BENCH requires the manual bench profile"
#endif

/* YAW 对照只选一组外环参数，不改变达妙 MIT 和高擎配置 */
#if defined(GIMBAL_YAW_STIFFNESS_BENCH) && !defined(GIMBAL_YAW_DAMPING_BENCH)
#error "GIMBAL_YAW_STIFFNESS_BENCH requires GIMBAL_YAW_DAMPING_BENCH"
#endif
#ifdef GIMBAL_YAW_DAMPING_BENCH
#if !defined(GIMBAL_MANUAL_BENCH) || defined(GIMBAL_PASSIVE_BENCH) || defined(GIMBAL_YAW_UNITY_BENCH) || defined(GIMBAL_YAW_KP_110_BENCH)
#error "GIMBAL_YAW_DAMPING_BENCH requires the manual bench profile without other yaw overrides"
#endif
#ifdef GIMBAL_YAW_STIFFNESS_BENCH
/* R25 小幅提高位置增益和压缩尺度，配合阻尼抑制卸载回摆 */
#define YAW_POSITION_KP 2.85f
#define YAW_RATE_KD 0.33f
#define YAW_RESPONSE_RAD 0.57595865f /* 33° */
#else
#define YAW_POSITION_KP 2.70f
#define YAW_RATE_KD 0.29f
#define YAW_RESPONSE_RAD 0.55850536f /* 32° */
#endif
#elif defined(GIMBAL_YAW_KP_110_BENCH)
#if !defined(GIMBAL_MANUAL_BENCH) || defined(GIMBAL_PASSIVE_BENCH) || defined(GIMBAL_YAW_UNITY_BENCH)
#error "GIMBAL_YAW_KP_110_BENCH requires the manual bench profile without the unity override"
#endif
#define YAW_POSITION_KP 1.10f
#else
#define YAW_POSITION_KP 1.0f
#endif

/* R26 仅在 10 ms、3.14 rad/s 的高擎台架配置上比较横滚角速度阻尼 */
#if defined(GIMBAL_ROLL_DAMPING_BENCH) && !defined(GIMBAL_HT_SPEED_314_BENCH)
#error "GIMBAL_ROLL_DAMPING_BENCH requires GIMBAL_HT_SPEED_314_BENCH"
#endif

/* 手动版只减小横滚姿态误差修正量，历史基线与独立对照保持原增益 */
#if defined(GIMBAL_ROLL_SETTLE_BENCH) && !defined(GIMBAL_ROLL_TRACKING_BENCH)
#error "RollSettle requires RollTracking"
#endif
#if defined(GIMBAL_ROLL_TRACKING_BENCH)
#if !defined(GIMBAL_ROLL_BLEND_BENCH) || defined(GIMBAL_ROLL_BASELINE) || defined(GIMBAL_ROLL_IDENTIFY)
#error "RollTracking requires the standalone RollBlend profile"
#endif
#define HT_ROLL_KP 0.562f
#elif defined(GIMBAL_ROLL_DAMPING_BENCH) && !defined(GIMBAL_ROLL_BASELINE) && \
    !defined(GIMBAL_ROLL_BLEND_BENCH) && !defined(GIMBAL_MPC_BENCH) && !defined(GIMBAL_MPC_SOLVER)
#define HT_ROLL_KP 0.7f
#else
#define HT_ROLL_KP 1.0f
#endif

/* 保留 R26 和各求解器原来的对照条件，单独构建横滚反馈修正版 */
#ifdef GIMBAL_ROLL_BLEND_BENCH
#if !defined(GIMBAL_ROLL_DAMPING_BENCH) || defined(GIMBAL_MPC_BENCH) || defined(GIMBAL_MPC_SOLVER)
#error "GIMBAL_ROLL_BLEND_BENCH requires the R26 manual profile without MPC"
#endif
#ifdef GIMBAL_ROLL_TRACKING_BENCH
#define HT_ROLL_KD 0.0227f
#define HT_ROLL_GOAL_FILTER_S 0.0117f
#else
#define HT_ROLL_KD 0.022f
#define HT_ROLL_GOAL_FILTER_S 0.015f
#endif
#elif defined(GIMBAL_ROLL_DAMPING_BENCH)
#ifdef GIMBAL_ROLL_BASELINE
#define HT_ROLL_KD 0.012f
#else
#define HT_ROLL_KD 0.015f
#endif
#define HT_ROLL_GOAL_FILTER_S 0.020f
#else
#define HT_ROLL_KD 0.001f
#define HT_ROLL_GOAL_FILTER_S 0.020f
#endif

#if defined(GIMBAL_HT_SPEED_314_BENCH) && !defined(GIMBAL_HT_RESPONSE_BENCH)
#error "GIMBAL_HT_SPEED_314_BENCH requires GIMBAL_HT_RESPONSE_BENCH"
#endif
#ifdef GIMBAL_HT_RESPONSE_BENCH
#if !defined(GIMBAL_MANUAL_BENCH) || defined(GIMBAL_PASSIVE_BENCH) || GIMBAL_HT_FEEDBACK_PERIOD_MS != 10u
#error "GIMBAL_HT_RESPONSE_BENCH requires the manual 10 ms bench profile"
#endif
/* R15 与 R16 均采用线性修正，只改变两轴共用的位置步长和速度指令上限 */
#define HT_ROLL_ERROR_POWER 1.0f
#ifdef GIMBAL_HT_SPEED_314_BENCH
#define HT_CONTROL_SPEED 3.14f
#else
#define HT_CONTROL_SPEED 2.0f
#endif
#else
#define HT_ROLL_ERROR_POWER 1.1f
#define HT_CONTROL_SPEED 1.5f
#endif

// ! ========================= 接 口 函 数 实 现 ========================= ! //

GimbalConfig gimbal_project_config(const GimbalPortOps* ops) {
    GimbalConfig config = {
        .ops = ops,
        .motor_id = { GIMBAL_YAW_MOTOR_ID, GIMBAL_ROLL_MOTOR_ID, GIMBAL_PITCH_MOTOR_ID },
#ifdef GIMBAL_PASSIVE_BENCH
        .boot_mode = GIMBAL_BOOT_OBSERVE,
#elif defined(GIMBAL_MANUAL_BENCH)
        .boot_mode = GIMBAL_BOOT_MANUAL,
#endif
        .hold_speed = 0.3f,
        .hold_period_ms = 10u,
        .hold_timeout_ms = 100u,
        .prepare_feedback_max_age_ms = 200u,
        .run_recovery_ms = 30u, /**< 保持 HT 60ms 有效门槛；等待时不算新目标，仍留足 Yaw 40ms 看门狗余量 */
        .status_period_ms = 1000u,
        .raw_log_period_ms = 100u,
#ifdef GIMBAL_MPC_SOLVER
        .roll_solve = assemble_roll_mpc_solve,
#endif
        .control = {
#ifdef GIMBAL_MPC_SOLVER
            .roll_budget_us = GIMBAL_ROLL_BUDGET_US,
            .roll_offset_gain = ROLL_OFFSET_GAIN,
            .roll_offset_limit = ROLL_OFFSET_LIMIT,
#endif
            /* 用户确认：IMU 前X/左Y/上Z；三轴正向符合右手法则，中位反馈均为0
             * 沿用既有外Yaw(Z)-中Roll(X)-内Pitch(Y)机构模型
             * 反馈已为关节输出角，ratio=1；不重复除减速比，不将启动位置改写为零位
             * 普通版上电完成标定与准备保持后自动进入 RUN
             */
            .coordinates_confirmed = true,
            .coupled_tilt = false,
            .min_cos_pitch = 0.50f,
            .min_axis_response = 0.20f,
            .min_jacobian_det = 0.20f,
            .imu_max_age_us = 10000u,
            .stall_timeout_us = 100000u,
            .fusion_max_skew_us = 10000u,
            /* 旧记录中反馈速度积分与编码器位移不符，保留几何映射，停用速度扰动前馈 */
            .yaw_ff_hold_us = 20000u,
            .yaw_ff_gain = 0.0f,
#ifdef GIMBAL_ROLL_TRACKING_BENCH
            .roll_blend_s = 0.400f,
            .roll_gyro_weight = 0.92f,
            .tracking = {
                .lead_s = 0.068f, .innovation_gain = 1.31f, .error_gain = 1.28f,
                .brake_limit = 0.38f, .drive_limit = 0.74f,
                .motion_s = 0.240f, .detector_s = 0.100f,
                .energy_s = 0.350f, .blend_s = 0.030f,
                .frequency_hz = 3.30f, .inverse_q = 0.50f,
                .energy_ratio = 0.26f, .blend_gain = 7.0f, .hold_kp = 0.28f,
                .base_start = 0.05235988f, .base_span = 0.06981317f, /* 快变分量从 3° 到 7° */
                .attack_s = 0.023f, .release_s = 0.550f,
                .base_kp = 0.76f, .base_kd = 0.023f, .previous_weight = 0.36f,
            },
#elif defined(GIMBAL_ROLL_BLEND_BENCH)
            .roll_blend_s = 0.300f,
            .roll_gyro_weight = 0.85f,
#endif
#ifdef GIMBAL_YAW_DAMPING_BENCH
            .yaw_rate_filter_s = 0.020f,
            .yaw_response_rad = YAW_RESPONSE_RAD,
#endif
            .yaw_ff_lead_s = 0.10f,
            .yaw_ff_filter_s = 0.006f,
            .yaw_ff_deadband = 0.1f,
            .axis = {
                [GIMBAL_AXIS_YAW] = {
                    .direction = 1.0f,
                    .ratio = 1.0f,
                    .zero = 0.0f,
                    .min_angle = -YAW_LIMIT_RAD,
                    .max_angle = YAW_LIMIT_RAD,
                    .protocol_limit = 12.5f,
                    /* 默认水平静止底座下位置项抵消本轴位移，台架对照保留陀螺阻尼 */
                    .kp = YAW_POSITION_KP,
#ifdef GIMBAL_YAW_DAMPING_BENCH
                    .kd = YAW_RATE_KD,
#else
                    .kd = 0.03f,
#endif
                    .deadband = 0.000745329f,
                    .error_power = 1.0f,
                    .error_reference = 0.052359878f,
                    .max_correction = 10.0f,
                    .max_speed = 40.0f,
                    .command_speed = 30.0f,
                    .goal_filter_s = 0.0f,
                    .period_us = 3000u,
                    .max_step_us = 10000u,
                    .step_period_us = 3000u,
                    .feedback_max_age_ms = 20u,
                    .command_timeout_ms = 40u,
                },
                [GIMBAL_AXIS_ROLL] = {
                    .direction = 1.0f,
                    .ratio = 1.0f,
                    .zero = 0.0f,
                    .min_angle = -TILT_LIMIT_RAD,
                    .max_angle = TILT_LIMIT_RAD,
                    .protocol_limit = 20.58f,
                    .kp = HT_ROLL_KP,
                    .kd = HT_ROLL_KD,
#ifdef GIMBAL_ROLL_TRACKING_BENCH
                    .deadband = 0.002268928f, /* 0.13° */
#else
                    .deadband = 0.0034906585f,
#endif
                    .error_power = HT_ROLL_ERROR_POWER,
                    .error_reference = 0.052359878f,
                    .max_correction = 3.0f,
                    .max_speed = HT_CONTROL_SPEED,
                    .command_speed = HT_CONTROL_SPEED,
                    .goal_filter_s = HT_ROLL_GOAL_FILTER_S,
#ifdef GIMBAL_TILT_LEAD_BENCH
                    .lead_s = 0.019f,
                    .lead_rate = 0.75f,
#endif
                    .period_us = 10000u,
                    .feedback_jitter_us = GIMBAL_HT_FEEDBACK_PERIOD_MS == 10u ? 1000u : 0u,
                    .max_step_us = 30000u,
                    .step_period_us = GIMBAL_HT_FEEDBACK_PERIOD_MS * 1000u,
                    .feedback_max_age_ms = 60u,
                    .command_timeout_ms = 100u,
                },
                [GIMBAL_AXIS_PITCH] = {
                    .direction = 1.0f,
                    .ratio = 1.0f,
                    .zero = 0.0f,
                    .min_angle = -TILT_LIMIT_RAD,
                    .max_angle = TILT_LIMIT_RAD,
                    .protocol_limit = 20.58f,
                    .kp = 1.0f,
                    .kd = 0.001f,
                    .deadband = 0.0034906585f,
                    .error_power = 1.0f,
                    .error_reference = 0.052359878f,
                    .max_correction = 30.0f,
                    .max_speed = HT_CONTROL_SPEED,
                    .command_speed = HT_CONTROL_SPEED,
                    .goal_filter_s = 0.020f,
#ifdef GIMBAL_TILT_LEAD_BENCH
                    .lead_s = 0.026f,
                    .lead_rate = 1.8f,
#endif
                    .period_us = 10000u,
                    .feedback_jitter_us = GIMBAL_HT_FEEDBACK_PERIOD_MS == 10u ? 1000u : 0u,
                    .max_step_us = 30000u,
                    .step_period_us = GIMBAL_HT_FEEDBACK_PERIOD_MS * 1000u,
                    .feedback_max_age_ms = 60u,
                    .command_timeout_ms = 100u,
                },
            },
        },
    };
    return config;
}
