#ifndef _ht_query_schedule_h_
#define _ht_query_schedule_h_

#include <stdbool.h>
#include <stdint.h>

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //

#define HT_QUERY_AXIS_COUNT 2u

typedef struct {
    uint32_t due_ms;
    uint32_t last_attempt_ms;
    uint32_t last_success_ms;
    bool retry_pending;
} HtQuerySlot;

typedef struct {
    HtQuerySlot axis[HT_QUERY_AXIS_COUNT]; /**< 索引 0 为 PITCH，1 为 ROLL */
    uint32_t period_ms;
    bool active;
} HtQuerySchedule;

typedef struct {
    uint32_t due_ms;
    uint8_t index;
    bool retry;
} HtQueryRequest;

typedef enum {
    HT_QUERY_QUEUED,
    HT_QUERY_QUEUE_FULL,
    HT_QUERY_FAILED,
} HtQueryResult;

// ! ========================= 接 口 函 数 声 明 ========================= ! //

/** @brief 退出双轴就绪，丢弃补发意图，保留发现与失能确认使用的时钟 */
void ht_query_pause(HtQuerySchedule* schedule);
/** @brief 按毫秒时钟选择本轮唯一请求，首次就绪时基于各轴最近尝试重建错峰 */
bool ht_query_select(HtQuerySchedule* schedule, uint32_t now_ms, HtQueryRequest* request);
/** @brief 同一前台轮次在发送后调用，按实际结果推进本轴时隙 */
void ht_query_complete(HtQuerySchedule* schedule, const HtQueryRequest* request,
                       HtQueryResult result, uint32_t attempt_ms, uint32_t finish_ms);

#endif
