/* 仅供主机比较 ROLL 到位过程，直接调用产品外环，不访问硬件 */
#include "gimbal_config.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ! ========================= 变 量 声 明 ========================= ! //

typedef struct {
    const char* name;
    double a, b, c, d;
} Servo;

typedef struct {
    double angle_deg;
    int ticks;
} Move;

static const double rad = 0.017453292519943295;
static const double quantum = 0.036;

#ifdef GIMBAL_ROLL_HOST
/* 主机动态库每次只跑一个闭环，采样值与命令均用 rad */
static GimbalControl host_state;
static GimbalControlConfig host_config;
#ifdef GIMBAL_MPC_SOLVER
static RollSolve host_solve;
#endif
static GimbalMeasurement host_imu;
static GimbalMotorFeedback host_feedback[GIMBAL_AXIS_COUNT];
#endif

/* 由 R25 与 R22 的 ROLL 回包和随后的位置请求拟合，取样周期 10 ms */
static const Servo models[] = {
    {"r25",       0.60772572, 0.05213732, 0.32275136,  0.00000000},
    {"r25_22s",   0.52570224, 0.06571511, 0.39173516,  0.00000000},
    {"r25_55s",   0.62874928, 0.06468529, 0.28285020,  0.00000000},
    {"r25_d",     0.64288249, 0.05536593, 0.38198736, -0.09904204},
    {"r25_22s_d", 0.59568921, 0.07053330, 0.47405084, -0.15875660},
    {"r25_55s_d", 0.70401073, 0.07139182, 0.42329036, -0.22574326},
    {"r22_d",     0.74362193, 0.06924639, 0.31276433, -0.15469995},
};

// ! ========================= 私 有 函 数 声 明 ========================= ! //

static double base_angle(Move motion, int ramp, int tick);
static int simulate(Servo model, Move motion, int ramp, int delay, int timeline);
#ifdef GIMBAL_ROLL_HOST
static void roll_host_init(void);
#endif

// ! ========================= 接 口 函 数 实 现 ========================= ! //

#ifdef GIMBAL_ROLL_HOST
int roll_host_start(int mode) {
#ifndef GIMBAL_MPC_SOLVER
    if(mode != 0) return 0;
#endif
    roll_host_init();
    if(gimbal_control_start(&host_state, &host_config, &host_imu, host_feedback, 0) != GIMBAL_CONTROL_OK) return 0;
#ifdef GIMBAL_ROLL_COMPARE
    host_state.roll.use_lqr = mode == 3;
    host_state.roll.mode = mode == 3 ? ROLL_ACTIVE : (RollMode)mode;
#elif defined(GIMBAL_MPC_SOLVER)
    host_state.roll.mode = (RollMode)mode;
#endif
    return 1;
}

int roll_host_step(uint32_t us, float q, float roll, float rate, float target, int cancelled, float out[7]) {
    host_imu.timestamp_us = host_imu.acc_timestamp_us = us;
    ++host_imu.sequence;
    host_imu.roll = roll;
    host_imu.gyro[0] = rate;
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        host_feedback[i].rx_timestamp_us = us;
        ++host_feedback[i].sequence;
    }
    const unsigned axis = GIMBAL_AXIS_ROLL;
    host_feedback[axis].position = q;
    host_feedback[axis].target_cancelled = cancelled != 0;
    host_state.axis[axis].target = target;
    GimbalMotorCommand cmd[GIMBAL_AXIS_COUNT];
    if(gimbal_control_update(&host_state, &host_config, &host_imu, host_feedback, us, cmd) != GIMBAL_CONTROL_OK ||
       !cmd[axis].updated) return 0;
#ifdef GIMBAL_MPC_SOLVER
    if(host_state.roll.prepared) {
        gimbal_control_apply_roll(&host_state, &host_config, host_solve(&host_state.roll.input), &cmd[axis]);
    }
    out[1] = host_state.roll.result.status;
    out[2] = host_state.roll.result.move;
    out[3] = host_state.roll.result.iterations;
    out[6] = host_state.roll.input.error;
#else
    out[1] = host_state.axis[GIMBAL_AXIS_YAW].command;
    out[2] = host_state.axis[GIMBAL_AXIS_PITCH].command;
    out[3] = host_state.axis[axis].rate;
    out[6] = host_state.axis[axis].error;
#endif
    out[0] = cmd[axis].position;
    out[4] = host_state.axis[axis].command_base;
    out[5] = host_state.axis[axis].rate_limited;
    return 1;
}

#ifdef GIMBAL_ROLL_FOLLOW
void roll_host_preview(float out[3]) {
    out[0] = host_state.roll.input.drift;
    out[1] = host_state.roll.follow.stage;
    out[2] = host_state.roll.follow.freeze_offset;
}
#endif

#ifndef GIMBAL_MPC_SOLVER
#ifdef GIMBAL_ROLL_BLEND_BENCH
/* 仅在主机拆分角度反馈与参数修改的贡献，每次启动重新装入完整配置 */
void roll_host_ablate(int use_blend, int use_tuning) {
    if(!use_blend) host_config.roll_gyro_weight = 0.0f;
    if(!use_tuning) {
        host_config.axis[GIMBAL_AXIS_ROLL].kd = 0.012f;
        host_config.axis[GIMBAL_AXIS_ROLL].goal_filter_s = 0.020f;
    }
}
#endif

/* 两轴同步的固定输入回放，三列姿态和三列关节角按 Y/R/P 排列，附加三列机体系角速率 */
int tilt_host_sample(uint32_t us, uint32_t age, int start, int cancelled, const float row[9], float out[8]) {
    if(start) roll_host_init();
    host_imu.timestamp_us = host_imu.acc_timestamp_us = us;
    ++host_imu.sequence;
    host_imu.yaw = row[0];
    host_imu.roll = row[1];
    host_imu.pitch = row[2];
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        host_imu.gyro[i] = row[i+6];
        host_feedback[i].position = row[i+3];
        host_feedback[i].rx_timestamp_us = us - age;
        host_feedback[i].age_ms = age / 1000u;
        host_feedback[i].target_cancelled = (cancelled & (1 << i)) != 0;
        ++host_feedback[i].sequence;
    }
    if(start) return gimbal_control_start(&host_state, &host_config, &host_imu, host_feedback, us) == GIMBAL_CONTROL_OK;
    GimbalMotorCommand cmd[GIMBAL_AXIS_COUNT];
    if(gimbal_control_update(&host_state, &host_config, &host_imu, host_feedback, us, cmd) != GIMBAL_CONTROL_OK) return 0;
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        out[i] = host_state.axis[i].command;
        out[3+i] = cmd[i].updated;
    }
#ifdef GIMBAL_TILT_LEAD_BENCH
    out[6] = host_state.tilt_lead[0].motion_s;
    out[7] = host_state.tilt_lead[1].motion_s;
#else
    out[6] = out[7] = 0.0f;
#endif
    return 1;
}

/* 固定测量回放，首帧只还原外环起点，后续不覆盖控制器自己的指令历史 */
int roll_host_replay(uint32_t now, uint32_t sample_us, uint32_t rx, int start, const float row[7], float out[6]) {
    const unsigned r = GIMBAL_AXIS_ROLL;
    if(start) roll_host_init();
    if(sample_us != host_imu.timestamp_us) ++host_imu.sequence;
    host_imu.timestamp_us = host_imu.acc_timestamp_us = sample_us;
    host_imu.roll = row[1];
    host_imu.gyro[0] = row[2];
    host_imu.yaw = row[5];
    host_imu.pitch = row[6];
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        if(host_feedback[i].rx_timestamp_us != rx) ++host_feedback[i].sequence;
        host_feedback[i].rx_timestamp_us = rx;
    }
    host_feedback[r].position = row[0];
    if(start) {
        if(gimbal_control_start(&host_state, &host_config, &host_imu, host_feedback, now) != GIMBAL_CONTROL_OK) return 0;
        host_state.axis[r].command = host_state.axis[r].filtered_goal = row[4];
        return 1;
    }
    host_state.axis[r].target = row[3];
    GimbalMotorCommand cmd[GIMBAL_AXIS_COUNT];
    if(gimbal_control_update(&host_state, &host_config, &host_imu, host_feedback, now, cmd) != GIMBAL_CONTROL_OK) return 0;
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) out[i] = host_state.axis[i].command;
    out[3] = host_state.axis[r].error;
    out[4] = cmd[r].updated;
#ifdef GIMBAL_ROLL_BLEND_BENCH
    out[5] = host_state.roll_estimate;
#else
    out[5] = host_imu.roll;
#endif
    return 1;
}
#endif

double roll_host_base(double angle, int ticks, int ramp, int k) {
    return base_angle((Move){angle, ticks}, ramp, k);
}
#endif

int main(int argc, char** argv) {
    const Move moves[] = {{5, 24}, {15, 30}, {15, 19}, {20, 20}, {25, 20}, {20, 16}};
    int timeline = argc > 1 && strcmp(argv[1], "timeline") == 0;
    if(timeline) puts("model,angle_deg,move_ms,ramp_ms,delay_ms,ms,base_deg,roll_deg,encoder_deg,request_deg");
    else puts("model,angle_deg,move_ms,ramp_ms,delay_ms,overshoot_deg,rms_deg,peak_deg,settle_ms,residual_deg,limited");
    for(size_t m = 0; m < sizeof(models) / sizeof(models[0]); ++m) {
        for(size_t j = 0; j < sizeof(moves) / sizeof(moves[0]); ++j) {
            for(int sign = -1; sign <= 1; sign += 2) {
                Move move = moves[j];
                move.angle_deg *= sign;
                for(int ramp = 2; ramp <= 6; ramp += 4) {
                    for(int delay = 0; delay <= 1; ++delay) {
                        if(!simulate(models[m], move, ramp, delay, timeline)) return EXIT_FAILURE;
                    }
                }
            }
        }
    }
    return EXIT_SUCCESS;
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //

#ifdef GIMBAL_ROLL_HOST
static void roll_host_init(void) {
    GimbalConfig config = gimbal_project_config(NULL);
    host_config = config.control;
#ifdef GIMBAL_MPC_SOLVER
    host_solve = config.roll_solve;
#endif
    host_imu = (GimbalMeasurement){ .valid = true };
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        host_feedback[i] = (GimbalMotorFeedback){ .ready = true, .velocity_valid = true };
    }
}
#endif

static double base_angle(Move motion, int ramp, int tick) {
    /* 梯形速度，起步和刹车时间相同，结束后底座停在新位置 */
    if(tick >= motion.ticks) return motion.angle_deg;
    double speed = motion.angle_deg / (motion.ticks - ramp);
    int left = motion.ticks - tick;
    if(tick < ramp) return speed * tick * tick / (2 * ramp);
    if(left < ramp) return motion.angle_deg - speed * left * left / (2 * ramp);
    return speed * (tick - 0.5 * ramp);
}

static int simulate(Servo model, Move motion, int ramp, int delay, int timeline) {
    const GimbalControlConfig cfg = gimbal_project_config(NULL).control;
    const int axis = GIMBAL_AXIS_ROLL;
    GimbalControl state = {0};
    GimbalMotorFeedback motors[GIMBAL_AXIS_COUNT] = {0};
    GimbalMeasurement obs = {.valid = true};
    GimbalMotorCommand commands[GIMBAL_AXIS_COUNT];
    double q = 0, dq = 0, u = 0, du = 0, request = 0, previous = 0;
    double over = 0, square = 0, peak = 0;
    int settle = 0, limited = 0;
    for(int j = 0; j < GIMBAL_AXIS_COUNT; ++j) motors[j].ready = motors[j].velocity_valid = true;
    if(gimbal_control_start(&state, &cfg, &obs, motors, 0) != GIMBAL_CONTROL_OK) return 0;
    for(int i = 1; i <= motion.ticks + 100; ++i) {
        uint32_t us = (uint32_t)i * 10000u;
        double base = base_angle(motion, ramp, i);
        double roll = base + q;
        obs.timestamp_us = obs.acc_timestamp_us = us;
        ++obs.sequence;
        obs.roll = (float)(roll * rad);
        obs.gyro[0] = (float)((roll - previous) * rad / 0.010);
        previous = roll;
        for(int j = 0; j < GIMBAL_AXIS_COUNT; ++j) {
            motors[j].rx_timestamp_us = us;
            ++motors[j].sequence;
        }
        motors[axis].position = (float)(round(q / quantum) * quantum * rad);
        if(gimbal_control_update(&state, &cfg, &obs, motors, us, commands) != GIMBAL_CONTROL_OK) return 0;
        if(!commands[axis].updated || !isfinite(commands[axis].position)) return 0;
        limited += state.axis[axis].rate_limited;
        /* 编码器以最近码值反馈，位置请求沿用高擎协议向零截断 */
        double last = request;
        request = truncf(commands[axis].position / 6.283185307f * 10000.0f) * quantum;
        if(i <= motion.ticks) {
            square += roll * roll;
            peak = fmax(peak, fabs(roll));
        }
        if(i >= motion.ticks) {
            over = fmax(over, -copysign(1.0, motion.angle_deg) * roll);
            if(fabs(roll) > 0.5) settle = (i - motion.ticks + 1) * 10;
        }
        if(timeline) printf("%s,%.0f,%d,%d,%d,%d,%.6f,%.6f,%.6f,%.6f\n", model.name, motion.angle_deg,
                            motion.ticks * 10, ramp * 10, delay * 10, i * 10, base, roll, q, request);
        /* 本拍反馈在本拍请求之前，额外时延只作用于电机输入 */
        double applied = delay ? last : request;
        double change = applied - u;
        dq = model.a * dq + model.b * (applied - q) + model.c * change + model.d * du;
        q += dq;
        u = applied;
        du = change;
        if(!isfinite(q) || fabs(q * rad) > cfg.axis[axis].max_angle) return 0;
    }
    if(!timeline) printf("%s,%.0f,%d,%d,%d,%.6f,%.6f,%.6f,%d,%.6f,%d\n", model.name, motion.angle_deg,
                        motion.ticks * 10, ramp * 10, delay * 10, over, sqrt(square / motion.ticks),
                        peak, settle > 500 ? -1 : settle, fabs(previous), limited);
    return 1;
}
