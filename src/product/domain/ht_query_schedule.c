#include "ht_query_schedule.h"

// ! ========================= 变 量 声 明 ========================= ! //

#define HT_QUERY_SPACING_MS 5u
#define HT_QUERY_RETRY_MS   1u

// ! ========================= 私 有 函 数 声 明 ========================= ! //

static void start_schedule(HtQuerySchedule* schedule, uint32_t now_ms);

// ! ========================= 接 口 函 数 实 现 ========================= ! //

void ht_query_pause(HtQuerySchedule* schedule) {
    schedule->active = false;
    for(unsigned i = 0; i < HT_QUERY_AXIS_COUNT; ++i) {
        schedule->axis[i].retry_pending = false;
    }
}

bool ht_query_select(HtQuerySchedule* schedule, uint32_t now_ms, HtQueryRequest* request) {
    if(!schedule->active) start_schedule(schedule, now_ms);

    /* 半圈以内的无符号差表示已到期，正常时隙优先，逾期多个周期也只发一次 */
    uint8_t selected = HT_QUERY_AXIS_COUNT;
    uint32_t longest = 0u;
    for(uint8_t i = 0; i < HT_QUERY_AXIS_COUNT; ++i) {
        HtQuerySlot* slot = &schedule->axis[i];
        uint32_t late = now_ms - slot->due_ms;
        if(late >= 0x80000000u) continue;
        slot->retry_pending = false;
        if(selected == HT_QUERY_AXIS_COUNT || late > longest) {
            selected = i;
            longest = late;
        }
    }
    if(selected != HT_QUERY_AXIS_COUNT) {
        *request = (HtQueryRequest){ .index = selected, .due_ms = schedule->axis[selected].due_ms };
        return true;
    }
    for(uint8_t i = 0; i < HT_QUERY_AXIS_COUNT; ++i) {
        const HtQuerySlot* slot = &schedule->axis[i];
        if(slot->retry_pending && now_ms - slot->last_attempt_ms >= HT_QUERY_RETRY_MS) {
            *request = (HtQueryRequest){
                .index = i, .retry = true, .due_ms = slot->last_attempt_ms + HT_QUERY_RETRY_MS,
            };
            return true;
        }
    }
    return false;
}

void ht_query_complete(HtQuerySchedule* schedule, const HtQueryRequest* request,
                       HtQueryResult result, uint32_t attempt_ms, uint32_t finish_ms) {
    HtQuerySlot* slot = &schedule->axis[request->index];
    slot->last_attempt_ms = attempt_ms;
    slot->retry_pending = !request->retry && result == HT_QUERY_QUEUE_FULL;
    if(result == HT_QUERY_QUEUED) {
        slot->last_success_ms = finish_ms;
        slot->due_ms = slot->last_success_ms + schedule->period_ms;
    }
    else if(!request->retry) {
        slot->due_ms = attempt_ms + schedule->period_ms;
    }
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //

static void start_schedule(HtQuerySchedule* schedule, uint32_t now_ms) {
    uint32_t offset = 0u;
    for(unsigned i = 0; i < HT_QUERY_AXIS_COUNT; ++i) {
        HtQuerySlot* slot = &schedule->axis[i];
        uint32_t elapsed = now_ms - slot->last_attempt_ms;
        if(elapsed < schedule->period_ms && schedule->period_ms - elapsed > offset) {
            offset = schedule->period_ms - elapsed;
        }
        slot->due_ms = now_ms + offset;
        offset += HT_QUERY_SPACING_MS;
    }
    schedule->active = true;
}
