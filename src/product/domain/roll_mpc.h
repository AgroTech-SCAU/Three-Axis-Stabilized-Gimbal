#ifndef _roll_mpc_h_
#define _roll_mpc_h_

#include <stdbool.h>
#include <stdint.h>

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //

typedef enum { ROLL_BASELINE, ROLL_SHADOW, ROLL_ACTIVE } RollMode;

typedef enum {
    ROLL_IDLE,
    ROLL_SOLVED,
    ROLL_UPDATE_FAILED,
    ROLL_NOT_SOLVED,
    ROLL_OUT_OF_RANGE,
    ROLL_OVER_BUDGET,
} RollStatus;

/** @brief 全部输入为输出轴 rad，base 为已考虑拒绝与取消的限步起点 */
typedef struct {
    float dq, du, error, position, base, step, lower, upper, correction;
    float offset; /**< 仅用于预测关节响应，不移动请求和机械限位的基准 */
#ifdef GIMBAL_ROLL_FOLLOW
    float drift; /**< 推算的关节参考每个标称周期的变化量 rad */
#endif
#ifdef GIMBAL_ROLL_COMPARE
    bool use_lqr; /**< 本次接管选用离散 LQR，默认由六拍 MPC 计算 */
#endif
} RollInput;

typedef struct {
    RollStatus status;
    uint32_t elapsed_us, iterations;
    int solver_status;
    float move;
} RollSolution;

#ifdef GIMBAL_ROLL_FOLLOW
#if !defined(GIMBAL_ROLL_RATE_DAMPING) || !defined(GIMBAL_ROLL_NOTCH) || !defined(GIMBAL_MPC_SOLVER)
#error "ROLL disturbance preview requires the damped MPC"
#endif
#if !defined(GIMBAL_ROLL_HOST) && (!defined(GIMBAL_MPC_BENCH) || !defined(GIMBAL_MANUAL_BENCH) || GIMBAL_ROLL_FOLLOW != 6)
#error "Board preview requires the six-step manual bench"
#endif
#define ROLL_FOLLOW_CONFIRMED 4u
#ifdef GIMBAL_ROLL_COMPARE
typedef struct {
    float target, reference, previous, error;
    float response[3], response_old[3], response_step[3], curvature[3];
    float rigid_change, flexible_change, impulse, deviation[3];
    float slope, filtered, blend;
    float notch1, notch2, damping, wide, brake;
    uint8_t stage, evidence, reversals, hold;
    int8_t direction;
    uint16_t since_reversal;
    bool moving, attenuate, freeze_offset;
} RollFollow;
#else
typedef struct {
    float target, reference, previous, activity;
    float initial_dq, initial_speed, growth, last_change;
    float load1, load2, last_gyro;
    uint8_t stage; /**< 0 无预报，1 至 3 等待响应，4 观测到跟随 */
    uint8_t tracking_ticks, quiet_ticks;
    bool freeze_offset;
} RollFollow;
#endif
#endif

typedef struct {
    RollMode mode;
    RollInput input;
    RollSolution result;
    float last_position, last_move;
#ifdef GIMBAL_ROLL_FOLLOW
    RollFollow follow;
#endif
#ifdef GIMBAL_ROLL_COMPARE
#ifndef GIMBAL_ROLL_FOLLOW
#error "Controller comparison requires the manual follow bench"
#endif
    bool use_lqr;
#endif
#ifdef GIMBAL_ROLL_NOTCH
    float x1, x2, y1, y2;
#ifdef GIMBAL_ROLL_RATE_DAMPING
    float damping;
#endif
#endif
    uint32_t sequence, rx_us;
    bool valid, prepared;
} RollHistory;

/** @brief 由装配绑定单实例求解器，同步求解一次，不提交电机命令 */
typedef RollSolution (*RollSolve)(const RollInput* input);

// ! ========================= 接 口 函 数 声 明 ========================= ! //

#endif
