#ifndef _gimbal_control_h_
#define _gimbal_control_h_

/**
 * @file gimbal_control.h
 * @brief Z-X-Y 云台运动学与位置外环；不依赖设备协议或 HAL
 * @details IMU 提供载荷姿态，编码器用于关节映射、限位、Jacobian 和速度前馈
 */

#include <stdbool.h>
#include <stdint.h>
#if defined(GIMBAL_TILT_LEAD_BENCH) && (!defined(GIMBAL_ROLL_TRACKING_BENCH) || !defined(GIMBAL_MANUAL_BENCH) || \
    defined(GIMBAL_ROLL_SETTLE_BENCH) || GIMBAL_HT_FEEDBACK_PERIOD_MS != 10u)
#error "TiltLead requires manual 10 ms RollTracking without RollSettle"
#endif
#ifdef GIMBAL_MPC_SOLVER
#include "roll_mpc.h"
#endif

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //

/** @brief 机械串联顺序：外偏航、中横滚、内俯仰 */
typedef enum {
    GIMBAL_AXIS_YAW = 0,
    GIMBAL_AXIS_ROLL,
    GIMBAL_AXIS_PITCH,
    GIMBAL_AXIS_COUNT,
} GimbalAxis;

typedef enum {
    GIMBAL_CONTROL_OK = 0,
    GIMBAL_CONTROL_INVALID_PARAM,
    GIMBAL_CONTROL_UNCONFIRMED,
    GIMBAL_CONTROL_IMU_INVALID,
    GIMBAL_CONTROL_MOTOR_INVALID,
    GIMBAL_CONTROL_LIMIT,
    GIMBAL_CONTROL_SINGULAR,
    GIMBAL_CONTROL_STALLED,
} GimbalControlStatus;

/** @brief 前左上机体系下的姿态；角度 rad，物理角速度 rad/s */
typedef struct {
    float roll;
    float pitch;
    float yaw;
    float gyro[3];
    uint32_t timestamp_us;
    uint32_t acc_timestamp_us;
    uint32_t sequence;
    bool valid;
} GimbalMeasurement;

/** @brief 原驱动反馈，不在驱动中改变方向、零位或单位 */
typedef struct {
    float position;
    float velocity;
    uint32_t age_ms;
    bool ready;
    bool velocity_valid;
    bool target_cancelled;   /**< 上一位置提交已明确取消，不能作为下一步的起点 */
    uint32_t rx_timestamp_us; /**< 状态反馈在 MCU 的接收时刻，与 IMU 共用微秒时钟，可回绕 */
    uint32_t sequence;        /**< 每轴每收到一帧新的状态反馈递增，0 是有效序号 */
} GimbalMotorFeedback;

/** @brief 输出编码器单位的位置目标，通过既有驱动接口提交 */
typedef struct {
    float position;
    float speed;
    uint32_t timeout_ms;
    bool updated;
} GimbalMotorCommand;

typedef struct {
    float direction; /**< +1 或 -1；正关节角按前左上右手定则 */
    float ratio;     /**< 关节 rad / 驱动反馈 rad；反馈已是输出轴时为 1 */
    float zero;      /**< 可重复机械中位对应的原始编码器读数 */
    float min_angle;
    float max_angle;
    float protocol_limit;
    float kp;
    float kd;
    float deadband;
    float error_power;
    float error_reference;
    float max_correction;
    float max_speed;
    float command_speed;
    float goal_filter_s;
#ifdef GIMBAL_TILT_LEAD_BENCH
    float lead_s;    /**< 底座运动补偿时间 s，补偿量按原目标滤波系数衰减 */
    float lead_rate; /**< 滤波后每秒允许额外推进的上限 rad/s */
#endif
    uint32_t period_us;
    uint32_t feedback_jitter_us; /**< 由新反馈定相时允许的提前量，重试仍等满周期，0 表示固定最小间隔 */
    uint32_t max_step_us;       /**< 滤波和位置增量的最大计算间隔，单位 us */
    uint32_t step_period_us;    /**< 位置增量额外限制为一个标称周期，单位 us，0 表示沿用 max_step_us */
    uint32_t feedback_max_age_ms;
    uint32_t command_timeout_ms;
} GimbalAxisConfig;

#ifdef GIMBAL_ROLL_TRACKING_BENCH
typedef struct {
    float lead_s, innovation_gain, error_gain; /**< 超前时间常数 s，角度预测残差和未执行误差增益 */
    float brake_limit, drive_limit;           /**< 分别相对原修正量和死区外误差的比例 */
    float motion_s, detector_s;               /**< 底座分离和振动检测各自的低通时间常数 s */
    float energy_s, blend_s;                  /**< 能量估计和权重平滑时间常数 s */
    float frequency_hz, inverse_q;            /**< 带通中心频率和品质因数倒数 */
    float energy_ratio, blend_gain, hold_kp;
    float base_start, base_span;              /**< 底座快变分量的过渡起点和宽度 rad */
    float attack_s, release_s;                /**< 大幅运动权重上升和下降时间常数 s */
    float base_kp, base_kd, previous_weight;  /**< 大幅运动反馈增益与双拍滤波的前拍权重 */
} GimbalRollTrackingConfig;

typedef struct {
    float lead_mean, load_mean, joint_mean; /**< 同一提交时刻的低通状态 rad */
    float detector_mean;                    /**< 带通输入的局部均值 rad */
    float band_state, low_state;            /**< 状态变量滤波器的两个积分状态 */
    float band_energy, motion_energy;       /**< 指数加权均方角 rad² */
    float weight, base_weight;
    float previous_goal;                    /**< 上一拍滤波前关节目标 rad */
} GimbalRollTracking;
#endif

#ifdef GIMBAL_TILT_LEAD_BENCH
typedef struct {
    float position, load, target; /**< 上次新反馈时的关节角、载荷角和锁定角 rad */
    float velocity;              /**< 保持锁定角需要的近似关节速度 rad/s */
    float motion_s;              /**< 满足跟随条件的累计时间，停止时衰减 */
    bool valid;
} GimbalTiltLead;
#endif

typedef struct {
    GimbalAxisConfig axis[GIMBAL_AXIS_COUNT];
#ifdef GIMBAL_ROLL_TRACKING_BENCH
    GimbalRollTrackingConfig tracking;
#endif
#ifdef GIMBAL_MPC_SOLVER
    uint32_t roll_budget_us; /**< 0 仅供离线仿真和旁路测时 */
    float roll_offset_gain, roll_offset_limit; /**< 慢变偏差估计增益与幅值上限 rad */
#endif
    bool coordinates_confirmed;
    bool coupled_tilt;
    float min_cos_pitch;
    float min_axis_response;
    float min_jacobian_det;
    uint32_t imu_max_age_us;
    uint32_t stall_timeout_us;
    uint32_t fusion_max_skew_us;
    uint32_t yaw_ff_hold_us; /**< 相邻对齐观测之间可保持上次底座速率的时间，单位 us，0 表示不保持 */
#ifdef GIMBAL_ROLL_BLEND_BENCH
    float roll_blend_s; /**< 横滚外环角度向融合角回归的时间常数，单位 s */
    float roll_gyro_weight; /**< 横滚位置反馈中短时预测所占比例，范围 0 至 1 */
#endif
#ifdef GIMBAL_YAW_DAMPING_BENCH
    float yaw_response_rad;  /**< 航向修正的平滑压缩尺度，单位 rad，在关节映射之前使用 */
    float yaw_rate_filter_s; /**< 载荷航向角速度低通时间常数，单位 s，仅作用于阻尼项 */
#endif
    float yaw_ff_gain;
    float yaw_ff_lead_s;
    float yaw_ff_filter_s;
    float yaw_ff_deadband;
} GimbalControlConfig;

typedef struct {
    float joint[GIMBAL_AXIS_COUNT];
    float body_jacobian[3][GIMBAL_AXIS_COUNT]; /**< 行 x/y/z，列 yaw/roll/pitch */
    float angle_jacobian[GIMBAL_AXIS_COUNT][GIMBAL_AXIS_COUNT];
    float angle_rate[GIMBAL_AXIS_COUNT];
    float base_rate[3]; /**< 扣除关节运动后，表达于载荷机体系的底座角速度 */
    bool velocities_valid; /**< 全部参与运算的电机速度有效且未超龄 */
    bool velocity_aligned; /**< 本次各轴速度与 IMU 的时差均满足融合条件 */
} GimbalKinematics;

typedef struct {
    float target;
    float command;
    float command_base; /**< 当前提交前的限速起点，连续取消时沿用同一起点 */
    float filtered_goal;
    bool rate_limited; /**< 本轮滤波目标与上次提交位置之差超过可用步长 */
    float error;
    float rate;
    uint32_t last_tick_us;      /**< 上一次按本轴周期检查到新 IMU 的时刻，用于识别调度停滞 */
    uint32_t tick_sequence;     /**< 上述调度检查使用的 IMU 序号 */
    uint32_t last_us;           /**< 上次生成并尝试提交目标的时刻，限制提交频率 */
    uint32_t sequence;          /**< 上次生成目标使用的 IMU 序号 */
    uint32_t last_command_us;   /**< 上次采纳目标的时刻，决定下一目标的滤波与限速步长 */
    uint32_t feedback_sequence; /**< 上次采纳的本轴状态反馈，提交被拒绝时由 service 恢复 */
} GimbalAxisState;

#ifdef GIMBAL_ROLL_IDENTIFY
#if !defined(GIMBAL_MPC_BENCH) || GIMBAL_ROLL_BUDGET_US || GIMBAL_BENCH_ROLL_DEG || GIMBAL_BENCH_PITCH_DEG || GIMBAL_BENCH_YAW_DEG
#error "Joint identification is exclusive to the fixed-base bench without active MPC or attitude presets"
#endif
#define GIMBAL_ROLL_ID_RAD 0.01745329252f
#define GIMBAL_ROLL_ID_US 500000u
typedef struct {
    float origin; /**< 本次接管时的编码器角，单位 rad */
    uint32_t start_us;
    bool started, complete;
} RollIdentification;
#endif

typedef struct {
    GimbalAxisState axis[GIMBAL_AXIS_COUNT];
#ifdef GIMBAL_ROLL_IDENTIFY
    RollIdentification identify;
#endif
#ifdef GIMBAL_MPC_SOLVER
    RollHistory roll;
#endif
    GimbalKinematics kinematics;
#ifdef GIMBAL_ROLL_TRACKING_BENCH
    GimbalRollTracking tracking;
#endif
#ifdef GIMBAL_TILT_LEAD_BENCH
    GimbalTiltLead tilt_lead[2]; /**< 按 ROLL、PITCH 分开保存，不共用历史 */
#endif
#ifdef GIMBAL_ROLL_BLEND_BENCH
    float roll_estimate;    /**< 仅用于横滚位置反馈的短时姿态，单位 rad */
    float roll_last_rate;   /**< 上一 IMU 样本的横滚欧拉角速度，单位 rad/s */
    uint32_t roll_sample_us; /**< 上一次参与积分的 IMU 时标，可回绕 */
#endif
#ifdef GIMBAL_YAW_DAMPING_BENCH
    uint32_t yaw_rate_us;   /**< 最后一次参与滤波的 IMU 样本时标 */
    float yaw_damping_rate; /**< 本次接管以来的载荷航向角速度低通值，单位 rad/s */
#endif
    float yaw_base_rate;
    float yaw_ff_position;
    float yaw_observed_rate;       /**< 最近一次真正对齐的三轴速度推得的底座偏航速率 */
    uint32_t yaw_observation_us;   /**< 对应的 IMU 样本时刻，与电机反馈使用同一时钟 */
    bool yaw_observation_valid;
    bool running;
} GimbalControl;

// ! ========================= 接 口 函 数 声 明 ========================= ! //

/** @brief 检查配置、数据时效、机械限位和当前姿态可控性 */
GimbalControlStatus gimbal_control_check(const GimbalControlConfig* config,
                                         const GimbalMeasurement* measurement, const GimbalMotorFeedback motor[GIMBAL_AXIS_COUNT], uint32_t now_us);

/** @brief 仅捕获本次保持目标，不改变机械零位或 IMU 标定 */
GimbalControlStatus gimbal_control_start(GimbalControl* state, const GimbalControlConfig* config,
                                         const GimbalMeasurement* measurement, const GimbalMotorFeedback motor[GIMBAL_AXIS_COUNT], uint32_t now_us);

/** @brief 每轮检查故障，每轴到期且有新 IMU 才生成目标，横滚与俯仰另须本轴新反馈
 *  @details 拒绝时由调用方恢复该轴 command、filtered_goal、last_command_us 和 feedback_sequence
 *           保留尝试时刻 last_us 与对应 IMU sequence，以原周期重试 */
GimbalControlStatus gimbal_control_update(GimbalControl* state, const GimbalControlConfig* config,
                                          const GimbalMeasurement* measurement, const GimbalMotorFeedback motor[GIMBAL_AXIS_COUNT],
                                          uint32_t now_us, GimbalMotorCommand command[GIMBAL_AXIS_COUNT]);

#ifdef GIMBAL_MPC_SOLVER
/** @brief 仅对本拍已准备的 ROLL 求解结果调用一次，旁路或失败保留 R26 候选 */
void gimbal_control_apply_roll(GimbalControl* state, const GimbalControlConfig* config,
                               RollSolution solution, GimbalMotorCommand* command);
#endif
void gimbal_control_stop(GimbalControl* state);
bool gimbal_control_kinematics(const GimbalControlConfig* config, const GimbalMeasurement* measurement,
                               const GimbalMotorFeedback motor[GIMBAL_AXIS_COUNT], uint32_t now_us, GimbalKinematics* result);
const char* gimbal_control_status_str(GimbalControlStatus status);

#endif
