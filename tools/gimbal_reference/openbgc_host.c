#include "openbgc_host.h"

#include <Arduino.h>
#include <string.h>
#include "ahrs.h"
#include "encoder.h"
#include "axes.h"
#include "main.h"

// ! ========================= 变 量 声 明 ========================= ! //

static const float home[3] = { 0, 0, 0 };

// ! ========================= 私 有 函 数 声 明 ========================= ! //


// ! ========================= 接 口 函 数 实 现 ========================= ! //

void openbgc_reference(const float *load, const float *joint, const float *target, float *frame, float *angles, int universal) {
    struct axes_data_s cfg = {
        .axes = {{0,0,1}, {1,0,0}, {0,1,0}},
        .orthogonal = !universal,
        .axis_to_encoder = {0,1,2},
        .encoder_scale = {1,1,1},
        .main_imu_mount_q = {1,0,0,0}
    };
    obgc_ahrs imu = {0};
    obgc_encoder enc[3] = {0};
    obgc_encoder *readings[3] = {enc, enc + 1, enc + 2};
    memcpy(imu.q, load, sizeof(imu.q));
    for(int i = 0; i < 3; ++i) enc[i].reading_rad = joint[i];
    float rel[4], goal[4];
    axes_precalc_rel_q(&cfg, readings, &imu, NULL, rel, frame, false);
    float inv[4] = INIT_CONJ_Q(frame);
    quaternion_mult_to(inv, target, goal);
    axes_q_to_angles_universal(&cfg, goal, home, angles);
    for(int i = 0; i < 3; ++i) angles[i] = angle_normalize_pi(angles[i]);
}

/* 只链接几何路径，其余硬件入口均不参与测试 */
void error_serial_print(const char *func, const char *msg) { (void)func; (void)msg; }
void ahrs_set_encoder_q(obgc_ahrs *imu, const float *q) { (void)imu; (void)q; abort(); }
void ahrs_update(obgc_ahrs *imu) { (void)imu; abort(); }
void main_beep(void) { abort(); }
void main_loop_sleep(void) { abort(); }
unsigned long millis(void) { abort(); }

// ! ========================= 私 有 函 数 实 现 ========================= ! //
