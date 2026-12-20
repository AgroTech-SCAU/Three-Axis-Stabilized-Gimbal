#include "stm32_hal_dwt.h"

#include <stdbool.h>

#include "main.h" // IWYU pragma: keep

// ! ========================= 变 量 声 明 ========================= ! //

#define DWT_LAR_UNLOCK_KEY 0xC5ACCE55U

static uint32_t s_cycles_per_us = 0u;
static uint32_t s_last_cyccnt = 0u;
static uint64_t s_total_cycles = 0u;
static volatile bool collecting;
static volatile DwtPeak window[DWT_PEAK_COUNT];

// ! ========================= 私 有 函 数 声 明 ========================= ! //



// ! ========================= 接 口 函 数 实 现 ========================= ! //

void dwt_init(void) {
    s_cycles_per_us = SystemCoreClock / 1000000u;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

#if defined(DWT_LAR)
    DWT->LAR = DWT_LAR_UNLOCK_KEY;
#endif

    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    s_last_cyccnt = 0u;
    s_total_cycles = 0u;
}

uint32_t dwt_get_us(void) {
    uint32_t now_cycles;
    uint32_t delta_cycles;
    uint32_t key, result;

    if(s_cycles_per_us == 0u) return 0u;

    key = __get_PRIMASK();
    __disable_irq();
    now_cycles = DWT->CYCCNT;
    delta_cycles = now_cycles - s_last_cyccnt;
    s_last_cyccnt = now_cycles;
    s_total_cycles += (uint64_t)delta_cycles;

    result = (uint32_t)(s_total_cycles / s_cycles_per_us);
    __set_PRIMASK(key);
    return result;
}

uint32_t dwt_cycles_to_us_ceil(uint32_t cycles) {
    return cycles == 0u || s_cycles_per_us == 0u ? 0u : 1u + (cycles - 1u) / s_cycles_per_us;
}

void dwt_peaks_begin(void) {
    collecting = false;
    for(unsigned i = 0; i < DWT_PEAK_COUNT; ++i) window[i] = (DwtPeak){ 0 };
    collecting = true;
}

void dwt_peak_note(DwtPeakId id, uint32_t cycles) {
    if(!collecting) return;
    uint32_t us = dwt_cycles_to_us_ceil(cycles);
    if(us > window[id].elapsed_us) {
        window[id].elapsed_us = us;
        window[id].at_us = dwt_get_us();
    }
}

void dwt_peaks_end(DwtPeak out[DWT_PEAK_COUNT]) {
    collecting = false;
    for(unsigned i = 0; i < DWT_PEAK_COUNT; ++i) out[i] = window[i];
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //


