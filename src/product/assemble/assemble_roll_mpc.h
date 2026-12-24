#ifndef _assemble_roll_mpc_h_
#define _assemble_roll_mpc_h_

#include "roll_mpc.h"

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //

// ! ========================= 接 口 函 数 声 明 ========================= ! //

/** @brief 主循环独占，不可重入，只有 ROLL_SOLVED 的增量可用 */
RollSolution assemble_roll_mpc_solve(const RollInput* input);

#endif
