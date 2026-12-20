#include "stm32_hal_can_trace.h"

#include "stm32_hal_dwt.h"

#include <string.h>

// ! ========================= 变 量 声 明 ========================= ! //

/* 标记仅有 8 位，复用未完成的槽会把旧帧误认成新帧 */
typedef struct {
    CanTxObservation frame;
    uint8_t buffer;
    bool pending;
} MarkerSlot;

static MarkerSlot slots[256];
static uint8_t next_marker;
static uint8_t buffer_marker[32];
static uint32_t tracked_buffers;
static bool active;
static bool configured;
static CanTraceCounters counters;

// ! ========================= 私 有 函 数 声 明 ========================= ! //

static void discard_events(void);
static void check_loss(void);

// ! ========================= 接 口 函 数 实 现 ========================= ! //

void can1_trace_init(void) {
    configured = hfdcan1.Init.TxEventsNbr != 0u &&
                 HAL_FDCAN_ConfigTimestampCounter(&hfdcan1, FDCAN_TIMESTAMP_PRESC_1) == HAL_OK &&
                 HAL_FDCAN_EnableTimestampCounter(&hfdcan1, FDCAN_TIMESTAMP_INTERNAL) == HAL_OK;
}

void can1_trace_begin(void) {
    discard_events();
    counters = (CanTraceCounters){ .available = configured };
    active = true;
}

HAL_StatusTypeDef can1_trace_submit(FDCAN_TxHeaderTypeDef* header, const uint8_t* data, uint8_t len) {
    if(!active) return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, header, data);

    MarkerSlot* slot = &slots[next_marker];
    bool mark = configured && !slot->pending;
    if(mark) {
        header->TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
        header->MessageMarker = next_marker;
    }
    uint32_t request_us = dwt_get_us();
    HAL_StatusTypeDef result = HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, header, data);
    if(result != HAL_OK) return result;

    ++counters.queued;
    uint32_t bit = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
    tracked_buffers &= ~bit;
    if(mark) {
        slot->frame = (CanTxObservation){
            .request_us = request_us, .id = header->Identifier, .len = len, .marker = next_marker,
        };
        memcpy(slot->frame.data, data, len);
        slot->pending = true;
        if(bit) {
            slot->buffer = (uint8_t)__builtin_ctz(bit);
            buffer_marker[slot->buffer] = next_marker;
            tracked_buffers |= bit;
        }
    }
    else if(configured) {
        ++counters.conflicts;
        slot->pending = false;
    }
    ++next_marker;
    return result;
}

void can1_trace_invalidate(void) {
    if(active) {
        ++counters.lost;
        discard_events();
    }
}

bool can1_trace_take(CanTxObservation* out) {
    if(!active || !configured) return false;
    check_loss();
    /* DAR 仲裁失败时没有发送事件，只认已经完成且未传输的取消位 */
    uint32_t cancelled = tracked_buffers & hfdcan1.Instance->TXBCF &
                         ~hfdcan1.Instance->TXBRP & ~hfdcan1.Instance->TXBTO;
    if(cancelled) {
        unsigned index = __builtin_ctz(cancelled);
        MarkerSlot* failed = &slots[buffer_marker[index]];
        tracked_buffers &= ~(1u << index);
        if(failed->pending) {
            failed->pending = false;
            *out = failed->frame;
            out->cancelled = true;
            ++counters.cancelled;
            return true;
        }
    }
    if((hfdcan1.Instance->TXEFS & FDCAN_TXEFS_EFFL) == 0u) return false;

    FDCAN_TxEventFifoTypeDef event;
    if(HAL_FDCAN_GetTxEvent(&hfdcan1, &event) != HAL_OK) return false;
    MarkerSlot* slot = &slots[(uint8_t)event.MessageMarker];
    *out = (CanTxObservation){ .id = event.Identifier, .marker = (uint8_t)event.MessageMarker };
    if(slot->pending && buffer_marker[slot->buffer] == event.MessageMarker) {
        tracked_buffers &= ~(1u << slot->buffer);
    }
    if(!slot->pending || slot->frame.id != event.Identifier) {
        slot->pending = false;
        ++counters.conflicts;
        return true;
    }

    *out = slot->frame;
    slot->pending = false;
    /* 只展开入队至读取间小于一圈的时标，不把前台轮询时间当作发帧时间 */
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    uint16_t ticks = HAL_FDCAN_GetTimestampCounter(&hfdcan1);
    uint32_t now_us = dwt_get_us();
    __set_PRIMASK(key);
    uint32_t age = (uint16_t)(ticks - (uint16_t)event.TxTimestamp);
    uint32_t elapsed = now_us - out->request_us;
    /* M_CAN 关闭自动重传时，成功发送也以 ET=10 写入 Tx Event FIFO */
    bool transmitted = event.EventType == FDCAN_TX_EVENT ||
                       (event.EventType == FDCAN_TX_IN_SPITE_OF_ABORT &&
                        (hfdcan1.Instance->CCCR & FDCAN_CCCR_DAR) != 0u);
    if(elapsed <= UINT16_MAX && age <= elapsed && transmitted) {
        out->start_us = now_us - age;
        out->valid = true;
        ++counters.confirmed;
    }
    return true;
}

CanTraceCounters can1_trace_end(void) {
    check_loss();
    active = false;
    return counters;
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //

static void discard_events(void) {
    tracked_buffers = 0u;
    memset(slots, 0, sizeof(slots));
    if(!configured) return;
    __HAL_FDCAN_CLEAR_FLAG(&hfdcan1, FDCAN_FLAG_TX_EVT_FIFO_ELT_LOST);
    for(uint32_t i = 0; i < hfdcan1.Init.TxEventsNbr; ++i) {
        if((hfdcan1.Instance->TXEFS & FDCAN_TXEFS_EFFL) == 0u) break;
        FDCAN_TxEventFifoTypeDef discarded;
        if(HAL_FDCAN_GetTxEvent(&hfdcan1, &discarded) != HAL_OK) break;
    }
}

static void check_loss(void) {
    if(configured && (hfdcan1.Instance->IR & FDCAN_FLAG_TX_EVT_FIFO_ELT_LOST) != 0u) {
        can1_trace_invalidate();
    }
}
