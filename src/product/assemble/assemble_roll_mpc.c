#include "assemble_roll_mpc.h"

#ifdef GIMBAL_MPC_SOLVER
#include "roll_model.h"
#ifndef ROLL_DIRECT
#include "osqp.h"
#include "workspace.h"
#endif
#include <math.h>
#ifndef GIMBAL_ROLL_HOST
#include "delay.h"
#endif

// ! ========================= 变 量 声 明 ========================= ! //

#define ROWS (ROLL_M * 2 + ROLL_N)

#if defined(GIMBAL_ROLL_FOLLOW) && !defined(GIMBAL_ROLL_HOST)
_Static_assert(ROLL_DIRECT == 1 && ROLL_PREVIEW_STEPS == GIMBAL_ROLL_FOLLOW, "Regenerate matching preview matrices");
#endif

#ifdef ROLL_DIRECT
_Static_assert(ROLL_M == 3, "Regenerate the three-move controller");
#else
_Static_assert(sizeof(OSQPFloat) == sizeof(float), "Regenerate OSQP with use_float=True");
_Static_assert(OSQP_EMBEDDED_MODE == 1, "Regenerate OSQP with fixed matrices");
#endif

// ! ========================= 私 有 函 数 声 明 ========================= ! //

static RollSolution roll_solve(const RollInput* input);
#ifdef ROLL_DIRECT
static RollSolution roll_active_set(const float* cost, const float* low, const float* high);
#endif

// ! ========================= 接 口 函 数 实 现 ========================= ! //

RollSolution assemble_roll_mpc_solve(const RollInput* input) {
#ifdef GIMBAL_ROLL_HOST
    return roll_solve(input);
#else
    uint32_t begin = delay_now_us();
    RollSolution result = roll_solve(input);
    result.elapsed_us = delay_now_us() - begin;
    return result;
#endif
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //

static RollSolution roll_solve(const RollInput* p) {
    RollSolution result = { .status = ROLL_UPDATE_FAILED };
    const float x[] = {
        p->dq, p->base - p->position - p->offset, p->du, p->error,
#ifdef GIMBAL_ROLL_FOLLOW
        p->drift,
#endif
    };
    _Static_assert(sizeof(x) == sizeof(roll_cost[0]), "Regenerate the matching ROLL cost matrix");
#ifdef GIMBAL_ROLL_COMPARE
    _Static_assert(ROLL_COMPARE_REVISION == 4, "Regenerate the matching comparison controller");
    if(p->use_lqr) {
        /* LQR 仅在输出端施加本拍的限步、关节限位和最大修正 */
        _Static_assert(sizeof(roll_feedback) == sizeof(x), "Regenerate the matching LQR gains");
        float move = 0.0f;
        for(unsigned i = 0; i < sizeof(x) / sizeof(x[0]); ++i) move += roll_feedback[i] * x[i];
        float lo = fmaxf(-p->step, fmaxf(p->lower, p->position - p->correction) - p->base);
        float hi = fminf(p->step, fminf(p->upper, p->position + p->correction) - p->base);
        if(!isfinite(move) || !isfinite(lo) || !isfinite(hi) || lo > hi) return result;
        result.move = fminf(hi, fmaxf(lo, move));
        result.status = ROLL_SOLVED;
        return result;
    }
#endif
    float cost[ROLL_M], low[ROWS], high[ROWS];
    for(unsigned i = 0; i < ROLL_M; ++i) {
        float value = 0.0f;
        for(unsigned j = 0; j < sizeof(x) / sizeof(x[0]); ++j) value += roll_cost[i][j] * x[j];
        cost[i] = value / ROLL_STEP;
        if(!isfinite(cost[i])) return result;
        high[i] = i ? 1.0f : p->step / ROLL_STEP;
        low[i] = -high[i];
        low[i + ROLL_M] = (p->lower - p->base) / ROLL_STEP;
        high[i + ROLL_M] = (p->upper - p->base) / ROLL_STEP;
    }
    low[ROLL_M] = fmaxf(low[ROLL_M], (p->position - p->correction - p->base) / ROLL_STEP);
    high[ROLL_M] = fminf(high[ROLL_M], (p->position + p->correction - p->base) / ROLL_STEP);
    for(unsigned i = 0; i < ROLL_N; ++i) {
        float predicted = p->position;
        for(unsigned j = 0; j < 3; ++j) predicted += roll_free[i][j] * x[j];
        low[2 * ROLL_M + i] = (p->lower - predicted) / ROLL_STEP;
        high[2 * ROLL_M + i] = (p->upper - predicted) / ROLL_STEP;
    }
    for(unsigned i = 0; i < ROWS; ++i) {
        if(!isfinite(low[i]) || !isfinite(high[i]) || low[i] > high[i]) return result;
    }
#ifdef ROLL_DIRECT
    return roll_active_set(cost, low, high);
#else
    if(osqp_update_data_vec(&solver, cost, low, high) != 0) return result;
    result.status = ROLL_NOT_SOLVED;
    if(osqp_solve(&solver) != 0) return result;
    result.iterations = (uint32_t)solver.info->iter;
    result.solver_status = solver.info->status_val;
    if(result.solver_status != OSQP_SOLVED) return result;
    result.move = solver.solution->x[0] * ROLL_STEP;
    result.status = ROLL_SOLVED;
    return result;
#endif
}

#ifdef ROLL_DIRECT
/* 每个增量有自由、下限、上限三种状态，先找增量约束下的凸二次规划最优解
 * 若最优解同时满足其余约束，它也是完整问题的最优解，否则本拍不输出预测解 */
static RollSolution roll_active_set(const float* cost, const float* low, const float* high) {
    RollSolution result = { .status = ROLL_NOT_SOLVED };
    const float tol = 1.0e-5f;
    for(unsigned pattern = 0; pattern < 27u; ++pattern) {
        unsigned mask = 0, trits = pattern;
        float fixed[ROLL_M] = { 0 }, rhs[ROLL_M], z[ROLL_M];
        unsigned side[ROLL_M];
        result.iterations = pattern + 1u;
        for(unsigned i = 0; i < ROLL_M; ++i) {
            side[i] = trits % 3u;
            trits /= 3u;
            if(!side[i]) continue;
            mask |= 1u << i;
            fixed[i] = side[i] == 1u ? low[i] : high[i];
        }
        for(unsigned i = 0; i < ROLL_M; ++i) {
            rhs[i] = -cost[i];
            for(unsigned j = 0; j < ROLL_M; ++j) rhs[i] -= roll_h[i][j] * fixed[j];
        }
        bool feasible = true;
        for(unsigned i = 0; i < ROLL_M; ++i) {
            z[i] = fixed[i];
            for(unsigned j = 0; j < ROLL_M; ++j) z[i] += roll_gain[mask * ROLL_M + i][j] * rhs[j];
            if(!isfinite(z[i]) || z[i] < low[i] - tol || z[i] > high[i] + tol) feasible = false;
        }
        if(!feasible) continue;
        for(unsigned i = 0; i < ROLL_M; ++i) {
            float grad = cost[i];
            for(unsigned j = 0; j < ROLL_M; ++j) grad += roll_h[i][j] * z[j];
            if(!isfinite(grad) || (side[i] == 1u && grad < -tol) || (side[i] == 2u && grad > tol) ||
               (!side[i] && fabsf(grad) > 0.0001f * (1.0f + fabsf(cost[i])))) feasible = false;
        }
        if(!feasible) continue;
        float sum = 0.0f;
        for(unsigned i = 0; i < ROLL_M; ++i) {
            sum += z[i];
            if(sum < low[ROLL_M + i] || sum > high[ROLL_M + i]) return result;
        }
        for(unsigned i = 0; i < ROLL_N; ++i) {
            float v = 0.0f;
            for(unsigned j = 0; j < ROLL_M; ++j) v += roll_response[i][j] * z[j];
            if(v < low[2 * ROLL_M + i] || v > high[2 * ROLL_M + i]) return result;
        }
        result.move = z[0] * ROLL_STEP;
        result.status = ROLL_SOLVED;
        return result;
    }
    return result;
}
#endif
#endif
