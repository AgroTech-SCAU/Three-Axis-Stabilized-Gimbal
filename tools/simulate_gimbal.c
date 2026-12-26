/* 三轴主机仿真，1 ms 递推底座和载荷姿态，调用产品控制器，不访问设备 */
#include "gimbal_config.h"
#ifdef GIMBAL_ROLL_COMPARE
#include "roll_model.h"
#endif

#include <math.h>
#include <string.h>

// ! ========================= 变 量 声 明 ========================= ! //

typedef struct {
    double q, dq, u, du, pending;
    double load, previous_load, step, load_step;
} Tilt;

typedef struct {
    double heading, speed, torque, line[5];
} Yaw;

typedef struct {
    double r[3][3];
} Rotation;

static const double quantum = 6.283185307179586 / 10000.0;

/* 旧三轴试验的 MIT 阻尼编码为 16，新版 ROLL 对照在两侧统一传入 40 */
#ifndef GIMBAL_HOST_YAW_KD_CODE
#define GIMBAL_HOST_YAW_KD_CODE 16
#endif

// ! ========================= 私 有 函 数 声 明 ========================= ! //

static void rotate(Rotation* pose, int axis, double angle);
static Rotation measure(const double base[3], const double joint[3], Rotation previous, GimbalMeasurement* sample);
static void tilt_step(Tilt* m, const double model[4], double request, int delayed, double radius);
static void yaw_step(Yaw* m, double request, double q, double rate, int ms, int delay, const double plant[4]);

// ! ========================= 接 口 函 数 实 现 ========================= ! //

/* 输入均为 rad，base 列序 Y/R/P，plant 为偏航惯量、摩擦、力矩时滞 ms 和横滚附加极点半径
 * 输出为载荷 Y/R/P、关节 Y/R/P、指令 Y/R/P、限速掩码、求解结果、预报阶段和迭代次数 */
int gimbal_host_run(int mode, int count, const double base[][3], const double servo[2][4], const double plant[4],
                    int delay, int gyro_ms, double out[][13]) {
    GimbalConfig cfg = gimbal_project_config(NULL);
#ifdef GIMBAL_HOST_FILTER_MS
    /* 只在主机对照中缩短两轴滤波，其他配置与实测版一致 */
    cfg.control.axis[GIMBAL_AXIS_ROLL].goal_filter_s = GIMBAL_HOST_FILTER_MS * 0.001f;
    cfg.control.axis[GIMBAL_AXIS_PITCH].goal_filter_s = GIMBAL_HOST_FILTER_MS * 0.001f;
#endif
    GimbalControl ctl;
    GimbalMeasurement sample = { .valid = true };
    GimbalMotorFeedback fb[3] = {0};
    GimbalMotorCommand cmd[3];
    Tilt tilt[2] = {0};
    Yaw yaw = {0};
    Rotation pose = { .r = {{1,0,0}, {0,1,0}, {0,0,1}} };
    double old_q = 0;
    uint32_t old_us = 0;
    float gyro[21][3] = {0};
    for(int i = 0; i < 3; ++i) fb[i].ready = true;
    if(gimbal_control_start(&ctl, &cfg.control, &sample, fb, 0) != GIMBAL_CONTROL_OK) return -1;
#ifdef GIMBAL_ROLL_COMPARE
    /* 3 为直接反馈 LQR，4 为相同增益加稳态卡尔曼观测器，均只替换 ROLL */
    ctl.roll.use_lqr = mode == 3 || mode == 4;
    ctl.roll.mode = ctl.roll.use_lqr ? ROLL_ACTIVE : (RollMode)mode;
    float estimate = 0, velocity = 0, previous_move = 0;
#elif defined(GIMBAL_MPC_SOLVER)
    ctl.roll.mode = (RollMode)mode;
#else
    if(mode != 0) return -1;
#endif
    for(int ms = 1; ms < count; ++ms) {
        uint32_t us = (uint32_t)ms * 1000u;
        int phase = ms % 10;
        double joint[] = {yaw.heading - base[ms][0], tilt[0].load, tilt[1].load};
        pose = measure(base[ms], joint, pose, &sample);
        sample.timestamp_us = sample.acc_timestamp_us = us;
        ++sample.sequence;
        memcpy(gyro[ms % 21], sample.gyro, sizeof(sample.gyro));
        memcpy(sample.gyro, gyro[(ms + 21 - gyro_ms) % 21], sizeof(sample.gyro));
        /* 达妙外环取前一帧关节反馈，高擎两轴错开 5 ms，保留反馈与指令量化 */
        if(phase == 3 || phase == 6 || phase == 0) {
            fb[0].position = (float)(round((old_q + 12.5) * 65535 / 25) * 25 / 65535 - 12.5);
            fb[0].rx_timestamp_us = old_us;
            ++fb[0].sequence;
            old_us = us;
            old_q = joint[0];
        }
        for(int i = 1; i < 3; ++i) {
            joint[i] = tilt[i-1].q;
            if(phase == (i-1)*5) {
                fb[i].rx_timestamp_us = us;
                fb[i].position = (float)(round(joint[i] / quantum) * quantum);
                ++fb[i].sequence;
            }
        }
        for(int i = 0; i < 3; ++i) fb[i].age_ms = (us - fb[i].rx_timestamp_us) / 1000u;
        GimbalControlStatus status = gimbal_control_update(&ctl, &cfg.control, &sample, fb, us, cmd);
        if(status != GIMBAL_CONTROL_OK) {
            /* 首行保留退出时刻和触发检查的关节快照，截断的试次不参与误差统计 */
            out[0][0] = ms;
            for(int i = 0; i < 3; ++i) out[0][3+i] = fb[i].position;
            return status;
        }
#ifdef GIMBAL_MPC_SOLVER
        if(ctl.roll.prepared) {
            RollInput input = ctl.roll.input;
#ifdef GIMBAL_ROLL_COMPARE
            if(mode == 4) {
                /* 用已接受的关节请求做时间更新，只校正反馈状态，限步和验解仍以实际编码器为准 */
                float change = roll_servo[0]*velocity + roll_servo[1]*(input.base - estimate) +
                               roll_servo[2]*input.du + roll_servo[3]*previous_move;
                float innovation = input.position - (estimate + change);
                estimate += change + roll_observer[0]*innovation;
                velocity = change + roll_observer[1]*innovation;
                previous_move = input.du;
                input.dq = velocity;
                input.error += input.position - estimate;
                input.offset += estimate - input.position;
            }
#endif
            gimbal_control_apply_roll(&ctl, &cfg.control, cfg.roll_solve(&input), &cmd[1]);
        }
#endif
        int limited = 0;
        for(int i = 0; i < 3; ++i) {
            const GimbalAxisConfig* axis = &cfg.control.axis[i];
            float u = ctl.axis[i].command;
            if(!isfinite(u) || u < axis->min_angle || u > axis->max_angle) return -2;
            if(cmd[i].updated) {
                if(fabsf(u - ctl.axis[i].command_base) > axis->max_speed * axis->step_period_us * 1e-6f + 1e-6f) return -3;
                if(ctl.axis[i].rate_limited) limited |= 1 << i;
                if(i) tilt_step(&tilt[i-1], servo[i-1], u, delay, i == 1 ? plant[3] : 0);
            }
            out[ms][i] = -ctl.axis[i].error;
            out[ms][3+i] = joint[i];
            out[ms][6+i] = u;
        }
        out[ms][9] = limited;
#ifdef GIMBAL_MPC_SOLVER
        out[ms][10] = ctl.roll.result.status;
        out[ms][11] = cmd[1].updated ? ctl.roll.follow.stage : 0;
        out[ms][12] = ctl.roll.result.iterations;
#endif
        for(int i = 0; i < 2; ++i) {
            tilt[i].q += tilt[i].step;
            tilt[i].load += tilt[i].load_step;
        }
        if(ms + 1 < count) {
            double rate = 1000 * (base[ms+1][0] - base[ms][0]);
            yaw_step(&yaw, ctl.axis[0].command, joint[0], rate, ms, delay * 4, plant);
        }
    }
    gimbal_control_stop(&ctl);
    return GIMBAL_CONTROL_OK;
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //

/* 右乘局部轴旋转，底座采用 Z-Y-X，关节按实际外 Z 中 X 内 Y 串联 */
static void rotate(Rotation* pose, int axis, double angle) {
    double s = sin(angle), c = cos(angle);
    int j = (axis + 1) % 3, k = (axis + 2) % 3;
    for(int i = 0; i < 3; ++i) {
        double x = pose->r[i][j], y = pose->r[i][k];
        pose->r[i][j] = c*x + s*y;
        pose->r[i][k] = c*y - s*x;
    }
}

static Rotation measure(const double base[3], const double joint[3], Rotation previous, GimbalMeasurement* sample) {
    Rotation pose = { .r = {{1,0,0}, {0,1,0}, {0,0,1}} };
    rotate(&pose, 2, base[0]);
    rotate(&pose, 1, base[2]);
    rotate(&pose, 0, base[1]);
    rotate(&pose, 2, joint[0]);
    rotate(&pose, 0, joint[1]);
    rotate(&pose, 1, joint[2]);
    const double (*r)[3] = pose.r;
    sample->yaw = (float)atan2(r[1][0], r[0][0]);
    sample->roll = (float)atan2(r[2][1], r[2][2]);
    sample->pitch = (float)atan2(-r[2][0], hypot(r[2][1], r[2][2]));
    /* 相邻姿态相对旋转的反对称部分给出机体系角速率的一阶近似 */
    for(int i = 0; i < 3; ++i) {
        int j = (i + 1) % 3, k = (i + 2) % 3;
        double diff = 0;
        for(int n = 0; n < 3; ++n) diff += previous.r[n][k]*r[n][j] - previous.r[n][j]*r[n][k];
        sample->gyro[i] = (float)(500 * diff);
    }
    return pose;
}

static void tilt_step(Tilt* m, const double model[4], double request, int delayed, double radius) {
    /* 10 ms 位置响应在两次反馈之间线性插值，附加结构环节仅用于灵敏度分析 */
    double wire = trunc(request / quantum) * quantum;
    double u = delayed ? m->pending : wire;
    double du = u - m->u;
    m->pending = wire;
    m->dq = model[0]*m->dq + model[1]*(u - m->q) + model[2]*du + model[3]*m->du;
    m->u = u;
    m->du = du;
    m->step = m->dq / 10;
    m->load_step = m->step;
    if(radius > 0) {
        double a = 2*radius*cos(6.283185307179586 * 3.3 * 0.010);
        double b = radius*radius;
        double next = a*m->load - b*m->previous_load + (1 - a + b)*m->q;
        m->previous_load = m->load;
        m->load_step = (next - m->load) / 10;
    }
}

/* 复用单轴对照中的偏航惯量和 MIT 近似，机架动力学忽略各轴之间的惯量耦合 */
static void yaw_step(Yaw* m, double request, double q, double rate, int ms, int delay, const double plant[4]) {
    m->line[ms % 5] = request;
    double u = m->line[(ms + 5 - delay) % 5];
    double desired = (16.0 * 500.0 / 4095) * (u - q) - (GIMBAL_HOST_YAW_KD_CODE * 5.0 / 4095) * (m->speed - rate);
    m->torque += (desired - m->torque) / (1 + plant[2]);
    m->speed += (m->torque - 0.005 * (m->speed - rate)) * 0.001 / plant[0];
    double step = plant[1] * 0.001 / plant[0];
    m->speed -= fmin(step, fmax(-step, m->speed - rate));
    m->heading += 0.001 * m->speed;
}
