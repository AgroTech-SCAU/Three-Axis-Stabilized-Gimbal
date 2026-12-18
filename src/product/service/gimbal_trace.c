#include "gimbal_trace.h"

#include <math.h>
#include <stdio.h>

// ! ========================= 变 量 声 明 ========================= ! //

#define TRACE_CAPACITY 512u
#define TRACE_DRAIN_PERIOD_US 5000u

typedef struct {
    uint32_t ref_us;
    uint32_t event_us;
    uint32_t imu_us;
    uint32_t imu_sequence;
    uint32_t rx_us[GIMBAL_AXIS_COUNT];
    uint32_t sequence[GIMBAL_AXIS_COUNT];
    float measured;
    float target;
    float yaw_ff;
    GimbalAxis axis;
    GimbalTraceEvent event;
    bool aligned;
} TraceRow;

static TraceRow rows[TRACE_CAPACITY];
static unsigned head;
static unsigned count;
static unsigned cursor;
static unsigned remaining;
static uint32_t overwritten;
static uint32_t last_drain_us;
static bool recording;
static bool draining;
static bool header_pending;

// ! ========================= 私 有 函 数 声 明 ========================= ! //

static long trace_microradians(float radians);

// ! ========================= 接 口 函 数 实 现 ========================= ! //

void gimbal_trace_reset(void) {
    head = count = cursor = remaining = 0u;
    overwritten = last_drain_us = 0u;
    recording = draining = header_pending = false;
}

void gimbal_trace_start(void) {
    gimbal_trace_reset();
    recording = true;
}

void gimbal_trace_record(uint32_t ref_us, uint32_t event_us, const GimbalMeasurement* measurement, const GimbalMotorFeedback* motors,
                         const GimbalControl* control, GimbalAxis axis, GimbalTraceEvent event, float target) {
    if(!recording) return;
    TraceRow* row = &rows[head];
    row->ref_us = ref_us;
    row->event_us = event_us;
    row->imu_us = measurement->timestamp_us;
    row->imu_sequence = measurement->sequence;
    for(unsigned i = 0u; i < GIMBAL_AXIS_COUNT; ++i) {
        row->rx_us[i] = motors[i].rx_timestamp_us;
        row->sequence[i] = motors[i].sequence;
    }
    row->measured = motors[axis].position;
    row->target = target;
    row->yaw_ff = control->yaw_ff_position;
    row->aligned = control->kinematics.velocity_aligned;
    row->axis = axis;
    row->event = event;
    head = (head + 1u) % TRACE_CAPACITY;
    if(count < TRACE_CAPACITY) ++count;
    else ++overwritten;
}

void gimbal_trace_freeze(void) {
    recording = false;
    cursor = (head + TRACE_CAPACITY - count) % TRACE_CAPACITY;
    remaining = count;
    header_pending = draining = true;
}

void gimbal_trace_drain(uint32_t now_us, bool (*write_line)(const char*, uint32_t)) {
    if(!draining || (uint32_t)(now_us - last_drain_us) < TRACE_DRAIN_PERIOD_US) return;
    last_drain_us = now_us;
    char line[240];
    int length;
    if(header_pending) {
        length = snprintf(line, sizeof(line), "TRACE count=%u overwritten=%lu\r\n"
            "trace,event_us,ref_us,event,axis,imu_seq,imu_us,y_seq,y_us,r_seq,r_us,p_seq,p_us,q_urad,target_urad,ff_urad,aligned\r\n",
            count, (unsigned long)overwritten);
    }
    else if(remaining != 0u) {
        const TraceRow* r = &rows[cursor];
        length = snprintf(line, sizeof(line), "trace,%lu,%lu,%u,%u,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%u\r\n",
            (unsigned long)r->event_us, (unsigned long)r->ref_us, (unsigned)r->event, (unsigned)r->axis,
            (unsigned long)r->imu_sequence, (unsigned long)r->imu_us,
            (unsigned long)r->sequence[0], (unsigned long)r->rx_us[0],
            (unsigned long)r->sequence[1], (unsigned long)r->rx_us[1],
            (unsigned long)r->sequence[2], (unsigned long)r->rx_us[2],
            trace_microradians(r->measured), trace_microradians(r->target),
            trace_microradians(r->yaw_ff), (unsigned)r->aligned);
    }
    else {
        static const char end[] = "TRACE end\r\n";
        if(write_line(end, sizeof(end) - 1u)) draining = false;
        return;
    }
    if(length <= 0 || (size_t)length >= sizeof(line) || !write_line(line, (uint32_t)length)) return;
    if(header_pending) header_pending = false;
    else {
        cursor = (cursor + 1u) % TRACE_CAPACITY;
        --remaining;
    }
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //

static long trace_microradians(float radians) {
    return isfinite(radians) && fabsf(radians) <= 2147.0f ? (long)(radians * 1.0e6f) : INT32_MIN;
}
