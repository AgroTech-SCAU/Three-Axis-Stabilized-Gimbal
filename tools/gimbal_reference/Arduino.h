#ifndef _Arduino_h_
#define _Arduino_h_

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

/* 供 OpenBGC 几何文件在主机编译，仅通过工具的编译参数加入搜索路径 */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#ifndef M_PI_2
#define M_PI_2 1.57079632679489661923
#endif

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //


// ! ========================= 接 口 函 数 声 明 ========================= ! //

unsigned long millis(void);
static inline float constrain(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

#endif
