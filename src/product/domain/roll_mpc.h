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
} RollInput;

typedef struct {
    RollStatus status;
    uint32_t elapsed_us, iterations;
    int solver_status;
    float move;
} RollSolution;

typedef struct {
    RollMode mode;
    RollInput input;
    RollSolution result;
    float last_position, last_move;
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
