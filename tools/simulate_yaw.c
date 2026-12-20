/* 仅供主机离线比较 YAW 外环，输入是合成运动，不访问串口、调试器或电机 */
#include "gimbal_config.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ! ========================= 变 量 声 明 ========================= ! //

static const double rad = 0.017453292519943295;
static const double dt = 0.001;

typedef struct {
    double inertia;
    double friction;
    double lag_ms;
    int delay_ms;
} Plant;

typedef struct {
    const char* name;
    double amplitude;
    double hz;
    int cycles;
    double load_nm;
} Motion;

// ! ========================= 私 有 函 数 声 明 ========================= ! //

static int simulate(Plant plant, Motion motion, int detail);
static double base_angle(Motion m, int ms, int stop);

// ! ========================= 接 口 函 数 实 现 ========================= ! //

int main(int argc, char** argv) {
    const Motion motions[] = {
        {"small", 2.5, 0, 0, 0}, {"medium", 10, 0, 0, 0}, {"large", 15, 0, 0, 0},
        {"offset28", 28, 0, 0, 0}, {"offset60", 60, 0, 0, 0},
        {"slow", 30, 0.65, 6, 0}, {"swing", 60, 0.85, 8, 0}, {"fast", 45, 1.20, 10, 0},
    };
    const Motion loads[] = {
        {"load+0.15", 0, 0, 0, 0.15}, {"load-0.15", 0, 0, 0, -0.15},
        {"load+0.45", 0, 0, 0, 0.45}, {"load-0.45", 0, 0, 0, -0.45},
        {"load+0.90", 0, 0, 0, 0.90}, {"load-0.90", 0, 0, 0, -0.90},
    };
    const double inertia[] = {0.045, 0.065, 0.090};
    const double friction[] = {0.015, 0.045, 0.075};
    const double lag[] = {0.0, 12.5};
    const int delay[] = {0, 4};
    int loaded = argc > 1 && strcmp(argv[1], "load") == 0;
    int detail = argc > 1 + loaded && argv[1 + loaded][0] == 't';
    const Motion* cases = loaded ? loads : motions;
    size_t count = loaded ? sizeof(loads) / sizeof(loads[0]) : sizeof(motions) / sizeof(motions[0]);
    if(detail) puts("motion,ms,base_deg,heading_deg,encoder_deg,target_deg,motor_nm");
    else if(loaded) puts("motion,inertia,friction,lag_ms,delay_ms,load_nm,hold_deg,hold_pp_deg,"
                         "load_peak_deg,release_overshoot_deg,residual_deg,peak_nm,limited");
    else puts("motion,inertia,friction,lag_ms,delay_ms,first_quarter_ms,half_ms,settle_ms,peak_deg,rms_deg,residual_deg,peak_nm,limited");
    for(size_t m = 0; m < count; ++m) {
        for(unsigned i = 0; i < 3; ++i) {
            for(unsigned j = 0; j < 3; ++j) {
                for(unsigned k = 0; k < 2; ++k) {
                    for(unsigned d = 0; d < 2; ++d) {
                        if(detail && (i != 1 || j != 1 || k != 1 || d != 0)) continue;
                        Plant plant = {inertia[i], friction[j], lag[k], delay[d]};
                        if(!simulate(plant, cases[m], detail)) return EXIT_FAILURE;
                    }
                }
            }
        }
    }
    return EXIT_SUCCESS;
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //

static double base_angle(Motion m, int ms, int stop) {
    if(!m.cycles || ms >= stop) return 0.0;
    double s = sin(360.0 * rad * m.cycles * ms / stop);
    return m.amplitude * rad * s * s * s;
}

static int simulate(Plant plant, Motion motion, int detail) {
    const GimbalControlConfig cfg = gimbal_project_config(NULL).control;
    GimbalControl state = {0};
    GimbalMotorFeedback motors[3] = {0};
    GimbalMeasurement obs = {.valid = true};
    GimbalMotorCommand command[3];
    /* 恒载试验保持底座不动，加载 4 秒后撤去外力矩，继续观察 4 秒 */
    const int loaded = motion.load_nm != 0;
    const int hold_ms = 500;
    const int motion_ms = motion.hz > 0 ? (int)lround(1000.0 * motion.cycles / motion.hz) : 0;
    const int stop = loaded ? 4000 : motion_ms;
    const int end = stop + 4000;
    /* 固定底座试验从给定偏差释放，接管目标保持为零，初始电机位置与载荷一致 */
    double yaw = stop ? 0 : motion.amplitude * rad;
    double speed = 0, torque = 0, base = 0, old_q = yaw, target = yaw;
    double line[5] = {yaw, yaw, yaw, yaw, yaw};
    double peak = 0, peak_torque = 0, square = 0;
    double hold = 0, hold_min = INFINITY, hold_max = -INFINITY, load_peak = 0;
    uint32_t old_q_us = 0;
    int first_quarter = -1, half = -1, last_outside = -1, limited = 0;
    for(int i = 0; i < 3; ++i) motors[i].ready = motors[i].velocity_valid = true;
    motors[0].position = (float)yaw;
    if(gimbal_control_start(&state, &cfg, &obs, motors, 0) != GIMBAL_CONTROL_OK) return 0;
    for(int ms = 1; ms <= end; ++ms) {
        uint32_t us = (uint32_t)ms * 1000u;
        double q = yaw - base;
        obs.timestamp_us = obs.acc_timestamp_us = us;
        ++obs.sequence;
        obs.yaw = (float)yaw;
        obs.gyro[2] = (float)speed;
        /* 每 10 ms 到三帧，外环使用上一帧关节角，另两轴水平静止 */
        if(ms % 10 == 3 || ms % 10 == 6 || ms % 10 == 0) {
            motors[0].position = (float)(round((old_q + 12.5) * 65535 / 25) * 25 / 65535 - 12.5);
            motors[0].rx_timestamp_us = old_q_us;
            old_q_us = us;
            ++motors[0].sequence;
            old_q = q;
        }
        for(int i = 1; i < 3; ++i) {
            if(ms % 10 == (i == 1 ? 0 : 5)) {
                motors[i].rx_timestamp_us = us;
                ++motors[i].sequence;
            }
        }
        for(int i = 0; i < 3; ++i) motors[i].age_ms = (us - motors[i].rx_timestamp_us) / 1000;
        if(gimbal_control_update(&state, &cfg, &obs, motors, us, command) != GIMBAL_CONTROL_OK) return 0;
        if(command[0].updated) {
            target = command[0].position;
            if(!isfinite(target) || fabs(target) > cfg.axis[0].max_angle) return 0;
            limited += state.axis[0].rate_limited;
        }
        line[ms % 5] = target;
        double request = line[(ms + 5 - plant.delay_ms) % 5];
        double next_base = base_angle(motion, ms, stop);
        double base_rate = (next_base - base) / dt;
        /* 按 7FF0100107FF 量化后的 MIT 比例和阻尼建模，时滞仅作敏感性对照 */
        double desired = (16.0 * 500.0 / 4095) * (request - q) - (16.0 * 5.0 / 4095) * (speed - base_rate);
        torque += (desired - torque) / (1 + plant.lag_ms);
        peak_torque = fmax(peak_torque, fabs(torque));
        double external = ms <= stop ? motion.load_nm : 0;
        speed += (torque + external - 0.005 * (speed - base_rate)) * dt / plant.inertia;
        double friction_step = plant.friction * dt / plant.inertia;
        speed -= fmin(friction_step, fmax(-friction_step, speed - base_rate));
        yaw += dt * speed;
        base = next_base;
        if(!isfinite(yaw) || fabs(yaw - base) > cfg.axis[0].max_angle) return 0;
        double error = fabs(yaw) / rad;
        if(!stop && first_quarter < 0 && error <= motion.amplitude - 0.25) first_quarter = ms;
        if(!stop && half < 0 && error <= motion.amplitude / 2) half = ms;
        if(loaded) {
            /* 沿加载方向取正，卸载后只统计越过零点的反向峰值 */
            double displacement = copysign(1.0, motion.load_nm) * yaw / rad;
            if(ms <= stop) {
                load_peak = fmax(load_peak, displacement);
                if(ms > stop - hold_ms) {
                    hold += displacement;
                    hold_min = fmin(hold_min, displacement);
                    hold_max = fmax(hold_max, displacement);
                }
            }
            else peak = fmax(peak, -displacement);
        }
        else if(ms <= stop) square += error * error;
        if(!loaded && ms >= stop) {
            if(error > 2) last_outside = ms - stop;
            peak = fmax(peak, stop ? error : -yaw / rad);
        }
        if(detail && (ms % 5 == 0 || ms == stop)) {
            printf("%s,%d,%.6f,%.6f,%.6f,%.6f,%.6f\n", motion.name, ms, base / rad, yaw / rad,
                   (yaw - base) / rad, target / rad, torque);
        }
    }
    /* 最后至少连续 0.5 秒留在 ±2° 才报告就位，否则记为 -1 */
    int settle = last_outside >= 3500 ? -1 : last_outside + 1;
    if(detail) return 1;
    if(loaded) {
        printf("%s,%.3f,%.3f,%.1f,%d,%.2f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d\n", motion.name,
               plant.inertia, plant.friction, plant.lag_ms, plant.delay_ms, motion.load_nm, hold / hold_ms,
               hold_max - hold_min, load_peak, peak, fabs(yaw) / rad, peak_torque, limited);
        return 1;
    }
    printf("%s,%.3f,%.3f,%.1f,%d,%d,%d,%d,%.6f,%.6f,%.6f,%.6f,%d\n", motion.name,
           plant.inertia, plant.friction, plant.lag_ms, plant.delay_ms, first_quarter, half, settle,
           peak, stop ? sqrt(square / stop) : 0, fabs(yaw) / rad, peak_torque, limited);
    return 1;
}
