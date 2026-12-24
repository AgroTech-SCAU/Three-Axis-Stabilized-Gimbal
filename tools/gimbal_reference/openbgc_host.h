#ifndef _openbgc_host_h_
#define _openbgc_host_h_

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //


// ! ========================= 接 口 函 数 声 明 ========================= ! //

/** 主机离线几何验证，姿态为 wxyz 单位四元数，关节输入与输出均按 ZXY 排列，单位 rad
 *  通过编码器与载荷姿态反算底座姿态，再按目标姿态计算关节参考，不调用硬件
 */
void openbgc_reference(const float *load, const float *joint, const float *target, float *frame, float *angles, int universal);

#endif
