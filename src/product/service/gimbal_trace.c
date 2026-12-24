#include "gimbal_trace.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

// ! ========================= 变 量 声 明 ========================= ! //

#define TRACE_CAPACITY 512u
#define TRACE_DRAIN_PERIOD_US 5000u
#define TRACE_SAMPLE_CAPACITY 1024u
#define TRACE_SUMMARY_LINES 6u
#define TRACE_YAW_PERIOD_US 100000u
#define TRACE_CANCEL_TAIL_US 20000u
#define TRACE_CANCEL_TAIL_ROWS 64u
#define TRACE_RELEASE_TAIL_US 150000u
#define TRACE_RELEASE_TAIL_ROWS (TRACE_CAPACITY - 64u)

typedef struct {
    uint32_t ref_us, imu_us, imu_sequence;
    uint32_t rx_us[GIMBAL_AXIS_COUNT], sequence[GIMBAL_AXIS_COUNT];
    float measured, target, yaw_ff;
    bool aligned;
    GimbalTraceFrame frame;
    float error, gyro, velocity, filtered;
    bool limited, observed;
} TraceRow;

typedef struct {
    uint32_t queries, rejected, samples, cancelled;
    GimbalTraceFrame last_cancel;
    float gyro_peak, error_peak;
    double gyro_squares, error_squares;
} AxisStats;

typedef struct {
    uint32_t first_us, last_us, max_gap_us;
    uint32_t attempts, accepted, limited_accepted;
    uint32_t peak_error_us;
    float peak_error, peak_rate;
} TiltTotal;

typedef struct {
    const GimbalTraceOps* ops;
    GimbalTraceBus bus;
    GimbalTracePeak loop, gap, imu_end, motor_bus, control, console;
    /* ht 与 tilt 互斥，各用本窗口内的分轴统计空间 */
    union {
        AxisStats axis[GIMBAL_AXIS_COUNT];
        TiltTotal tilt[GIMBAL_AXIS_COUNT];
    };
    uint32_t start, end, previous_begin, last_sequence;
    uint32_t loops, gap_over_ms;
    uint32_t imu_total, bus_total, control_total, console_total;
    uint32_t trigger_ref_us, trigger_row;
    uint32_t manual_ready_us;
    bool has_begin, has_sample, watch_cancel, watch_release, triggered;
    bool manual_ready, interrupted;
} TraceWindow;

typedef struct {
    uint32_t imu_us, sequence;
    float gyro[GIMBAL_AXIS_COUNT], position[GIMBAL_AXIS_COUNT], command[GIMBAL_AXIS_COUNT];
    bool running;
} VibrationRow;

typedef struct {
    uint32_t ref_us, event_us, imu_us, imu_sequence, rx_us, rx_sequence;
    float position, velocity, error, rate, filtered, base, command;
    uint8_t axis;
    bool accepted, limited, previous_cancelled;
} TiltRow;

typedef struct {
    uint32_t index, first_us, last_us;
    uint32_t attempts, rejected, limited;
    uint32_t imu_age_us, motor_age_us;
    float min_angle, max_angle, min_error, max_error;
    float min_goal, max_goal, min_command, max_command;
    float peak_rate, peak_roll, peak_pitch, min_response;
} YawRow;

_Static_assert(sizeof(YawRow) <= sizeof(TraceRow), "yaw trace RAM budget");

/* 各类采集互斥，长时统计与逐样本记录复用原有 RAM */
static union {
    TraceRow events[TRACE_CAPACITY];
    YawRow yaw[TRACE_CAPACITY];
    VibrationRow vibration[TRACE_SAMPLE_CAPACITY];
    TiltRow tilt[TRACE_SAMPLE_CAPACITY];
} storage;
_Static_assert(sizeof(storage.vibration) <= sizeof(storage.events), "trace RAM budget");
_Static_assert(sizeof(storage.tilt) <= sizeof(storage.events), "tilt trace RAM budget");
_Static_assert(sizeof(TiltTotal) <= sizeof(AxisStats), "tilt totals RAM budget");
static TraceWindow window;
static unsigned head, count, cursor, remaining, summary;
static uint32_t overwritten, last_drain_us;
static bool recording, draining, header_pending, ht_mode, vib_mode, yaw_mode, tilt_mode;
#ifdef GIMBAL_MPC_BENCH
static struct {
    uint32_t us, id;
    GimbalAxis axis;
    float initial, from, target;
    bool marked, pending;
} trial;
#endif
static bool yaw_pending;
static YawRow yaw_current;

// ! ========================= 私 有 函 数 声 明 ========================= ! //

static long trace_microradians(float radians);
static void trace_stop(void);
static void trace_peak(GimbalTracePeak* peak, uint32_t elapsed, uint32_t at);
static void trace_save(uint32_t ref_us, const GimbalMeasurement* measurement, const GimbalMotorFeedback* motors,
                       const GimbalControl* control, const GimbalTraceFrame* frame, float target);
static void trace_vibration(const GimbalMeasurement* measurement, const GimbalMotorFeedback* motors,
                            const GimbalControl* control);
static int format_vibration(char* text, size_t size, const VibrationRow* row);
static int format_tilt(char* text, size_t size, const TiltRow* row);
static void trace_tilt_total(uint32_t ref_us, GimbalAxis axis, const GimbalAxisState* state, bool accepted);
static int format_tilt_total(char* text, size_t size, unsigned axis);
static void trace_yaw(uint32_t now_us, const GimbalMeasurement* measurement, const GimbalMotorFeedback* motors,
                      const GimbalControl* control, bool rejected);
static void trace_yaw_close(void);
static int format_yaw(char* text, size_t size, const YawRow* row, bool live);
static int format_summary(char* text, size_t size);
static int format_row(char* text, size_t size, const TraceRow* row);

// ! ========================= 接 口 函 数 实 现 ========================= ! //

void gimbal_trace_reset(void) {
    trace_stop();
#ifdef GIMBAL_MPC_BENCH
    trial.marked = trial.pending = false;
#endif
    head = count = cursor = remaining = summary = 0u;
    overwritten = last_drain_us = 0u;
    recording = draining = header_pending = ht_mode = vib_mode = yaw_mode = tilt_mode = yaw_pending = false;
}

void gimbal_trace_start(void) {
    gimbal_trace_reset();
    recording = true;
}

void gimbal_trace_start_vibration(void) {
    gimbal_trace_start();
    vib_mode = true;
    window.has_sample = false;
}

void gimbal_trace_start_yaw(void) {
    gimbal_trace_start();
    yaw_mode = true;
    yaw_current = (YawRow){ 0 };
}

void gimbal_trace_start_tilt(void) {
    gimbal_trace_start();
    tilt_mode = true;
    memset(window.tilt, 0, sizeof(window.tilt));
}

#ifdef GIMBAL_MPC_BENCH
bool gimbal_trace_trial(uint32_t us, GimbalAxis axis, float initial, float from, float target) {
    if(!recording || trial.marked) return false;
    if(axis == GIMBAL_AXIS_YAW ? (!yaw_mode || count < 3u) : (!tilt_mode || count < 60u)) return false;
    trial.us = us;
    trial.axis = axis;
    trial.initial = initial;
    trial.from = from;
    trial.target = target;
    ++trial.id;
    trial.marked = true;
    return true;
}
#endif

void gimbal_trace_start_ht(const GimbalTraceOps* ops, uint32_t now_us) {
    gimbal_trace_start();
    ht_mode = true;
    window = (TraceWindow){ .ops = ops, .start = now_us, .end = now_us };
    if(ops) ops->begin();
}

void gimbal_trace_start_cancel(const GimbalTraceOps* ops, uint32_t now_us) {
    gimbal_trace_start_ht(ops, now_us);
    window.watch_cancel = true;
}

void gimbal_trace_start_release(const GimbalTraceOps* ops, uint32_t now_us) {
    gimbal_trace_start_ht(ops, now_us);
    window.watch_release = true;
}

void gimbal_trace_release_requested(uint32_t now_us) {
    if(!recording || !ht_mode || !window.watch_release || window.triggered) return;
    window.triggered = true;
    window.trigger_ref_us = now_us;
    window.trigger_row = overwritten + count;
    window.end = now_us;
}

void gimbal_trace_release_state(uint32_t now_us, bool manual, bool ready) {
    if(!recording || !ht_mode || !window.watch_release || !window.triggered) return;
    window.end = now_us;
    if(!manual || (window.manual_ready && !ready)) window.interrupted = true;
    if(manual && ready && !window.manual_ready && !window.interrupted) {
        window.manual_ready = true;
        window.manual_ready_us = now_us;
    }
}

void gimbal_trace_record(uint32_t ref_us, uint32_t event_us, const GimbalMeasurement* measurement,
                         const GimbalMotorFeedback* motors, const GimbalControl* control,
                         GimbalAxis axis, GimbalTraceEvent event, float target) {
    if(!recording || vib_mode || (ht_mode && axis == GIMBAL_AXIS_YAW)) return;
    if(tilt_mode) {
        if((unsigned)axis >= GIMBAL_AXIS_COUNT || (event != TRACE_TARGET_ACCEPTED && event != TRACE_TARGET_REJECTED)) return;
        /* 三轴累计值覆盖本次采集，周期 MIT 入队不重复计入 YAW 外环 */
        const GimbalAxisState* state = &control->axis[axis];
        trace_tilt_total(ref_us, axis, state, event == TRACE_TARGET_ACCEPTED);
        if(axis == GIMBAL_AXIS_YAW) return;
        /* 提交后、拒绝回滚前保存同一拍的候选值，采集时不做串口格式化 */
        const GimbalMotorFeedback* motor = &motors[axis];
        storage.tilt[head] = (TiltRow){
            .ref_us = ref_us, .event_us = event_us, .axis = axis,
            .imu_us = measurement->timestamp_us, .imu_sequence = measurement->sequence,
            .rx_us = motor->rx_timestamp_us, .rx_sequence = motor->sequence,
            .position = motor->position, .velocity = motor->velocity_valid ? motor->velocity : NAN,
            .error = state->error, .rate = state->rate, .filtered = state->filtered_goal,
            .base = state->command_base, .command = target, .accepted = event == TRACE_TARGET_ACCEPTED,
            .limited = state->rate_limited, .previous_cancelled = motor->target_cancelled,
        };
        head = (head + 1u) % TRACE_SAMPLE_CAPACITY;
        if(count < TRACE_SAMPLE_CAPACITY) ++count;
        else ++overwritten;
        return;
    }
    if(yaw_mode) {
        if(axis == GIMBAL_AXIS_YAW && (event == TRACE_TARGET_ACCEPTED || event == TRACE_TARGET_REJECTED)) {
            trace_yaw(ref_us, measurement, motors, control, event == TRACE_TARGET_REJECTED);
        }
        return;
    }
    GimbalTraceFrame frame = { .event_us = event_us, .axis = axis, .event = event };
    trace_save(ref_us, measurement, motors, control, &frame, target);
}

void gimbal_trace_collect(uint32_t ref_us, const GimbalMeasurement* measurement, const GimbalMotorFeedback* motors,
                          const GimbalControl* control) {
    if(!recording) return;
#ifdef GIMBAL_MPC_BENCH
    if((trial.marked && (!control->running || ref_us - trial.us >= 2500000u)) ||
       (yaw_mode && !control->running && (count || yaw_current.attempts))) {
        if(yaw_mode && yaw_current.attempts) trace_yaw_close();
        trace_stop();
        return;
    }
#endif
    if(tilt_mode) {
        if(!control->running && (count || window.tilt[GIMBAL_AXIS_YAW].attempts)) trace_stop();
        return;
    }
    if(yaw_mode) {
        if(yaw_current.attempts && (!control->running || ref_us - yaw_current.first_us >= TRACE_YAW_PERIOD_US)) {
            trace_yaw_close();
        }
        return;
    }
    if(vib_mode) {
        trace_vibration(measurement, motors, control);
        return;
    }
    if(!ht_mode) return;
    window.end = ref_us;
    if(control->running && measurement->valid && (!window.has_sample || window.last_sequence != measurement->sequence)) {
        const float angle[] = { measurement->yaw, measurement->roll, measurement->pitch };
        const unsigned gyro_index[] = { 2u, 0u, 1u };
        window.last_sequence = measurement->sequence;
        window.has_sample = true;
        for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
            AxisStats* stats = &window.axis[i];
            float error = remainderf(control->axis[i].target - angle[i], 6.28318530718f);
            float gyro = measurement->gyro[gyro_index[i]];
            stats->gyro_peak = fmaxf(stats->gyro_peak, fabsf(gyro));
            stats->error_peak = fmaxf(stats->error_peak, fabsf(error));
            stats->gyro_squares += (double)gyro * gyro;
            stats->error_squares += (double)error * error;
            ++stats->samples;
        }
    }

    if(!window.ops) return;
    for(unsigned i = 0; i < 24u; ++i) {
        GimbalTraceFrame frame;
        if(!window.ops->take(&frame)) break;
        if(frame.event == TRACE_HT_QUERY) {
            ++window.axis[frame.axis].queries;
            if(frame.result) ++window.axis[frame.axis].rejected;
        }
        else if(frame.event == TRACE_CAN_CANCELLED) {
            /* 长窗口可能覆盖事件行，按轴保留最后一次取消的原请求 */
            AxisStats* stats = &window.axis[frame.axis];
            ++stats->cancelled;
            stats->last_cancel = frame;
            if(window.watch_cancel && !window.triggered) {
                window.triggered = true;
                window.trigger_ref_us = ref_us;
                window.trigger_row = overwritten + count + 1u;
            }
        }
        trace_save(ref_us, measurement, motors, control, &frame, control->axis[frame.axis].command);
    }
}

void gimbal_trace_loop(uint32_t begin, uint32_t imu_end, uint32_t bus, uint32_t control, uint32_t end) {
    if(!recording || !ht_mode || (!window.has_begin && (int32_t)(begin - window.start) < 0)) return;
    if(window.has_begin) {
        uint32_t gap = begin - window.previous_begin;
        trace_peak(&window.gap, gap, begin);
        if(gap > 1000u) ++window.gap_over_ms;
    }
    ++window.loops;
    window.imu_total += imu_end - begin;
    window.bus_total += bus - imu_end;
    window.control_total += control - bus;
    window.console_total += end - control;
    window.has_begin = true;
    window.previous_begin = begin;
    window.end = end;
    trace_peak(&window.loop, end - begin, end);
    trace_peak(&window.imu_end, imu_end - begin, imu_end);
    trace_peak(&window.motor_bus, bus - imu_end, bus);
    trace_peak(&window.control, control - bus, control);
    trace_peak(&window.console, end - control, end);
    /* 一轮收集完整再停，不在控制过程中启动串口导出 */
    if(!window.triggered) return;
    /* 退出窗口覆盖 100 ms 维护重发，突发事件接近环容量时优先留下首批 STOP */
    uint32_t tail_us = window.watch_release ? TRACE_RELEASE_TAIL_US : TRACE_CANCEL_TAIL_US;
    uint32_t tail_rows = window.watch_release ? TRACE_RELEASE_TAIL_ROWS : TRACE_CANCEL_TAIL_ROWS;
    if(end - window.trigger_ref_us >= tail_us || overwritten + count - window.trigger_row >= tail_rows) {
        trace_stop();
    }
}

void gimbal_trace_freeze(void) {
    if(recording && yaw_mode && yaw_current.attempts) trace_yaw_close();
    trace_stop();
    unsigned capacity = (vib_mode || tilt_mode) ? TRACE_SAMPLE_CAPACITY : TRACE_CAPACITY;
    cursor = (head + capacity - count) % capacity;
    remaining = count;
    summary = 0u;
    header_pending = draining = true;
#ifdef GIMBAL_MPC_BENCH
    trial.pending = trial.marked;
#endif
}

void gimbal_trace_drain(uint32_t now_us, bool (*write_line)(const char*, uint32_t)) {
    bool live = recording && yaw_mode && yaw_pending;
    if((!draining && !live) || (uint32_t)(now_us - last_drain_us) < TRACE_DRAIN_PERIOD_US) return;
    last_drain_us = now_us;
    char line[448];
    int length;
#ifdef GIMBAL_MPC_BENCH
    if(trial.pending) {
#ifdef GIMBAL_ROLL_IDENTIFY
        /* 载荷保持参考、关节起点和终点，区别于载荷阶跃的三个姿态角 */
        length = snprintf(line, sizeof(line), "joint_trial,%lu,%lu,%u,%ld,%ld,%ld\r\n",
#else
        length = snprintf(line, sizeof(line), "trial,%lu,%lu,%u,%ld,%ld,%ld\r\n",
#endif
                          (unsigned long)trial.id, (unsigned long)trial.us, (unsigned)trial.axis,
                          trace_microradians(trial.initial), trace_microradians(trial.from),
                          trace_microradians(trial.target));
        if(length > 0 && (size_t)length < sizeof(line) && write_line(line, (uint32_t)length)) trial.pending = false;
        return;
    }
#endif
    if(live) {
        /* 只在线发送最新完成段，串口忙时不追发积压，停采后仍可从环中重读 */
        const YawRow* latest = &storage.yaw[(head + TRACE_CAPACITY - 1u) % TRACE_CAPACITY];
        length = format_yaw(line, sizeof(line), latest, true);
        if(length > 0 && (size_t)length < sizeof(line) && write_line(line, (uint32_t)length)) yaw_pending = false;
    }
    else if(header_pending && yaw_mode) {
        length = snprintf(line, sizeof(line), "TRACE count=%u overwritten=%lu\r\n"
            "yaw,index,first_us,last_us,attempts,rejected,limited,imu_age_us,motor_age_us,"
            "q_min,q_max,e_min,e_max,goal_min,goal_max,cmd_min,cmd_max,rate_peak,roll_peak,pitch_peak,j00_min\r\n",
            count, (unsigned long)overwritten);
        if(length > 0 && (size_t)length < sizeof(line) && write_line(line, (uint32_t)length)) header_pending = false;
    }
    else if(header_pending && tilt_mode) {
        length = snprintf(line, sizeof(line), "TRACE count=%u overwritten=%lu tilt_axes=%u\r\n"
            "tilt,ref_us,event_us,axis,imu_us,imu_seq,rx_us,rx_seq,q_urad,v_urads,error_urad,rate_urads,"
            "filtered_urad,base_urad,cmd_urad,accepted,limited,previous_cancelled\r\n"
            "tilt_total,axis,first_us,last_us,max_gap_us,attempts,accepted,limited_accepted,"
            "peak_error_us,peak_error_urad,peak_rate_urads\r\n", count, (unsigned long)overwritten, (unsigned)GIMBAL_AXIS_COUNT);
        if(length > 0 && (size_t)length < sizeof(line) && write_line(line, (uint32_t)length)) header_pending = false;
    }
    else if(header_pending && vib_mode) {
        length = snprintf(line, sizeof(line), "TRACE count=%u overwritten=%lu\r\n"
            "vib,imu_us,imu_seq,running,gx_urads,gy_urads,gz_urads,y_urad,r_urad,p_urad,cy_urad,cr_urad,cp_urad\r\n",
            count, (unsigned long)overwritten);
        if(length > 0 && (size_t)length < sizeof(line) && write_line(line, (uint32_t)length)) header_pending = false;
    }
    else if(header_pending) {
        length = snprintf(line, sizeof(line), "TRACE count=%u overwritten=%lu\r\n"
            "%s,event_us,ref_us,event,axis,imu_seq,imu_us,y_seq,y_us,r_seq,r_us,p_seq,p_us,q_urad,target_urad,ff_urad,aligned%s\r\n",
            count, (unsigned long)overwritten, ht_mode ? "ht" : "trace",
            ht_mode ? ",error_urad,gyro_urads,vel_urads,filtered_urad,limited,observed,due_ms,attempt_ms,result,rx_seq,request_us,marker,extended,id,dlc,data" : "");
        if(length > 0 && (size_t)length < sizeof(line) && write_line(line, (uint32_t)length)) header_pending = false;
    }
    else if(tilt_mode && summary < GIMBAL_AXIS_COUNT) {
        length = format_tilt_total(line, sizeof(line), summary);
        if(length > 0 && (size_t)length < sizeof(line) && write_line(line, (uint32_t)length)) ++summary;
    }
    else if(ht_mode && summary < TRACE_SUMMARY_LINES) {
        length = format_summary(line, sizeof(line));
        if(length > 0 && (size_t)length < sizeof(line) && write_line(line, (uint32_t)length)) ++summary;
    }
    else if(remaining != 0u) {
        if(yaw_mode) length = format_yaw(line, sizeof(line), &storage.yaw[cursor], false);
        else if(tilt_mode) length = format_tilt(line, sizeof(line), &storage.tilt[cursor]);
        else if(vib_mode) length = format_vibration(line, sizeof(line), &storage.vibration[cursor]);
        else length = format_row(line, sizeof(line), &storage.events[cursor]);
        if(length <= 0 || (size_t)length >= sizeof(line) || !write_line(line, (uint32_t)length)) return;
        cursor = (cursor + 1u) % ((vib_mode || tilt_mode) ? TRACE_SAMPLE_CAPACITY : TRACE_CAPACITY);
        --remaining;
    }
    else {
        static const char end[] = "TRACE end\r\n";
        if(write_line(end, sizeof(end) - 1u)) draining = false;
    }
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //

static void trace_stop(void) {
    if(recording && ht_mode && window.ops) window.ops->end(&window.bus);
    recording = false;
}

static void trace_peak(GimbalTracePeak* peak, uint32_t elapsed, uint32_t at) {
    if(elapsed > peak->elapsed_us) *peak = (GimbalTracePeak){ elapsed, at };
}

static void trace_save(uint32_t ref_us, const GimbalMeasurement* measurement, const GimbalMotorFeedback* motors,
                       const GimbalControl* control, const GimbalTraceFrame* frame, float target) {
    TraceRow* row = &storage.events[head];
    GimbalAxis axis = frame->axis;
    row->frame = *frame;
    row->ref_us = ref_us;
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
    if(ht_mode) {
        row->error = control->axis[axis].error;
        row->gyro = measurement->gyro[axis == GIMBAL_AXIS_YAW ? 2u : axis - 1u];
        row->velocity = motors[axis].velocity_valid ? motors[axis].velocity : NAN;
        row->filtered = control->axis[axis].filtered_goal;
        row->limited = control->axis[axis].rate_limited;
        row->observed = control->yaw_observation_valid;
    }
    head = (head + 1u) % TRACE_CAPACITY;
    if(count < TRACE_CAPACITY) ++count;
    else ++overwritten;
}

static long trace_microradians(float radians) {
    return isfinite(radians) && fabsf(radians) <= 2147.0f ? (long)(radians * 1.0e6f) : INT32_MIN;
}

static void trace_tilt_total(uint32_t ref_us, GimbalAxis axis, const GimbalAxisState* state, bool accepted) {
    TiltTotal* total = &window.tilt[axis];
    if(!total->attempts) {
        total->first_us = ref_us;
        total->peak_error_us = ref_us;
    }
    else {
        uint32_t gap = ref_us - total->last_us;
        if(gap > total->max_gap_us) total->max_gap_us = gap;
    }
    total->last_us = ref_us;
    ++total->attempts;
    if(accepted) {
        ++total->accepted;
        if(state->rate_limited) ++total->limited_accepted;
    }
    float error = fabsf(state->error);
    if(error > total->peak_error) {
        total->peak_error = error;
        total->peak_error_us = ref_us;
    }
    total->peak_rate = fmaxf(total->peak_rate, fabsf(state->rate));
}

static int format_tilt_total(char* text, size_t size, unsigned axis) {
    const TiltTotal* r = &window.tilt[axis];
    return snprintf(text, size, "tilt_total,%u,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld\r\n",
        axis, (unsigned long)r->first_us, (unsigned long)r->last_us, (unsigned long)r->max_gap_us,
        (unsigned long)r->attempts, (unsigned long)r->accepted, (unsigned long)r->limited_accepted,
        (unsigned long)r->peak_error_us, trace_microradians(r->peak_error), trace_microradians(r->peak_rate));
}

static void trace_yaw_close(void) {
    yaw_current.index = overwritten + count;
    storage.yaw[head] = yaw_current;
    head = (head + 1u) % TRACE_CAPACITY;
    if(count < TRACE_CAPACITY) ++count;
    else ++overwritten;
    yaw_current = (YawRow){ 0 };
    yaw_pending = true;
}

static void trace_yaw(uint32_t now_us, const GimbalMeasurement* measurement, const GimbalMotorFeedback* motors,
                      const GimbalControl* control, bool rejected) {
    YawRow* row = &yaw_current;
    const GimbalAxisState* axis = &control->axis[GIMBAL_AXIS_YAW];
    const GimbalMotorFeedback* motor = &motors[GIMBAL_AXIS_YAW];
    float response = control->kinematics.angle_jacobian[GIMBAL_AXIS_YAW][GIMBAL_AXIS_YAW];
    if(row->attempts && now_us - row->first_us >= TRACE_YAW_PERIOD_US) trace_yaw_close();
    if(!row->attempts) {
        row->first_us = now_us;
        row->min_angle = row->max_angle = motor->position;
        row->min_error = row->max_error = axis->error;
        row->min_goal = row->max_goal = axis->filtered_goal;
        row->min_command = row->max_command = axis->command;
        row->min_response = response;
    }
    ++row->attempts;
    if(rejected) ++row->rejected;
    if(axis->rate_limited) ++row->limited;
    row->last_us = now_us;
    uint32_t imu_age = now_us - measurement->timestamp_us;
    uint32_t motor_age = now_us - motor->rx_timestamp_us;
    if(imu_age > row->imu_age_us) row->imu_age_us = imu_age;
    if(motor_age > row->motor_age_us) row->motor_age_us = motor_age;
    row->min_angle = fminf(row->min_angle, motor->position);
    row->max_angle = fmaxf(row->max_angle, motor->position);
    row->min_error = fminf(row->min_error, axis->error);
    row->max_error = fmaxf(row->max_error, axis->error);
    row->min_goal = fminf(row->min_goal, axis->filtered_goal);
    row->max_goal = fmaxf(row->max_goal, axis->filtered_goal);
    row->min_command = fminf(row->min_command, axis->command);
    row->max_command = fmaxf(row->max_command, axis->command);
    row->peak_rate = fmaxf(row->peak_rate, fabsf(axis->rate));
    row->peak_roll = fmaxf(row->peak_roll, fabsf(motors[GIMBAL_AXIS_ROLL].position));
    row->peak_pitch = fmaxf(row->peak_pitch, fabsf(motors[GIMBAL_AXIS_PITCH].position));
    row->min_response = fminf(row->min_response, response);
}

static int format_yaw(char* text, size_t size, const YawRow* r, bool live) {
    return snprintf(text, size, "%s,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,"
        "%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
        live ? "yaw_live" : "yaw", (unsigned long)r->index, (unsigned long)r->first_us, (unsigned long)r->last_us,
        (unsigned long)r->attempts, (unsigned long)r->rejected, (unsigned long)r->limited,
        (unsigned long)r->imu_age_us, (unsigned long)r->motor_age_us,
        trace_microradians(r->min_angle), trace_microradians(r->max_angle),
        trace_microradians(r->min_error), trace_microradians(r->max_error),
        trace_microradians(r->min_goal), trace_microradians(r->max_goal),
        trace_microradians(r->min_command), trace_microradians(r->max_command),
        trace_microradians(r->peak_rate), trace_microradians(r->peak_roll),
        trace_microradians(r->peak_pitch), trace_microradians(r->min_response));
}

static void trace_vibration(const GimbalMeasurement* m, const GimbalMotorFeedback* motors,
                            const GimbalControl* control) {
    if(!m->valid || (window.has_sample && m->sequence == window.last_sequence)) return;
    window.last_sequence = m->sequence;
    window.has_sample = true;
    VibrationRow* row = &storage.vibration[head];
    row->imu_us = m->timestamp_us;
    row->sequence = m->sequence;
    row->running = control->running;
    for(unsigned i = 0; i < GIMBAL_AXIS_COUNT; ++i) {
        row->gyro[i] = m->gyro[i];
        row->position[i] = motors[i].ready ? motors[i].position : NAN;
        row->command[i] = control->running ? control->axis[i].command : NAN;
    }
    head = (head + 1u) % TRACE_SAMPLE_CAPACITY;
    if(count < TRACE_SAMPLE_CAPACITY) ++count;
    else ++overwritten;
}

static int format_vibration(char* text, size_t size, const VibrationRow* r) {
    return snprintf(text, size, "vib,%lu,%lu,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
        (unsigned long)r->imu_us, (unsigned long)r->sequence, (unsigned)r->running,
        trace_microradians(r->gyro[0]), trace_microradians(r->gyro[1]), trace_microradians(r->gyro[2]),
        trace_microradians(r->position[0]), trace_microradians(r->position[1]), trace_microradians(r->position[2]),
        trace_microradians(r->command[0]), trace_microradians(r->command[1]), trace_microradians(r->command[2]));
}

static int format_tilt(char* text, size_t size, const TiltRow* r) {
    return snprintf(text, size, "tilt,%lu,%lu,%u,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%u,%u\r\n",
        (unsigned long)r->ref_us, (unsigned long)r->event_us, (unsigned)r->axis,
        (unsigned long)r->imu_us, (unsigned long)r->imu_sequence,
        (unsigned long)r->rx_us, (unsigned long)r->rx_sequence,
        trace_microradians(r->position), trace_microradians(r->velocity), trace_microradians(r->error),
        trace_microradians(r->rate), trace_microradians(r->filtered), trace_microradians(r->base),
        trace_microradians(r->command), (unsigned)r->accepted, (unsigned)r->limited, (unsigned)r->previous_cancelled);
}

static int format_row(char* text, size_t size, const TraceRow* r) {
    const GimbalTraceFrame* f = &r->frame;
    int n = snprintf(text, size, "%s,%lu,%lu,%u,%u,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%u",
        ht_mode ? "ht" : "trace", (unsigned long)f->event_us, (unsigned long)r->ref_us,
        (unsigned)f->event, (unsigned)f->axis, (unsigned long)r->imu_sequence, (unsigned long)r->imu_us,
        (unsigned long)r->sequence[0], (unsigned long)r->rx_us[0],
        (unsigned long)r->sequence[1], (unsigned long)r->rx_us[1],
        (unsigned long)r->sequence[2], (unsigned long)r->rx_us[2],
        trace_microradians(r->measured), trace_microradians(r->target),
        trace_microradians(r->yaw_ff), (unsigned)r->aligned);
    if(n <= 0 || (size_t)n >= size) return -1;
    if(!ht_mode) return n + snprintf(text + n, size - n, "\r\n");
    const uint8_t* d = f->data;
    return n + snprintf(text + n, size - n,
        ",%ld,%ld,%ld,%ld,%u,%u,%lu,%lu,%u,%lu,%lu,%u,%u,%lX,%u,%02X%02X%02X%02X%02X%02X%02X%02X\r\n",
        trace_microradians(r->error), trace_microradians(r->gyro), trace_microradians(r->velocity),
        trace_microradians(r->filtered), (unsigned)r->limited, (unsigned)r->observed,
        (unsigned long)f->due_ms, (unsigned long)f->attempt_ms, f->result, (unsigned long)f->sequence,
        (unsigned long)f->request_us, f->marker, (unsigned)f->extended, (unsigned long)f->id, f->dlc,
        d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
}

static int format_summary(char* text, size_t size) {
    const GimbalTraceBus* bus = &window.bus;
    if(summary == 0u) {
        int n = snprintf(text, size, "HT bus start_us=%lu end_us=%lu stamps=%u queued=%lu confirmed=%lu cancelled=%lu "
                        "loss_events=%lu conflicts=%lu dropped=%lu free=%lu tec=%lu rec=%lu recoveries=%lu watch_cancel=%u",
                        (unsigned long)window.start, (unsigned long)window.end, (unsigned)bus->available,
                        (unsigned long)bus->queued, (unsigned long)bus->confirmed,
                        (unsigned long)bus->cancelled, (unsigned long)bus->lost,
                        (unsigned long)bus->conflicts, (unsigned long)bus->dropped, (unsigned long)bus->fifo_free,
                        (unsigned long)bus->tx_errors, (unsigned long)bus->rx_errors, (unsigned long)bus->recoveries,
                        (unsigned)window.watch_cancel);
        if(n <= 0 || (size_t)n >= size) return -1;
        if(!window.watch_release) return n + snprintf(text + n, size - n, "\r\n");
        return n + snprintf(text + n, size - n, " watch_release=1 release_seen=%u release_us=%lu "
            "manual_ready=%u manual_us=%lu interrupted=%u\r\n", (unsigned)window.triggered,
            (unsigned long)window.trigger_ref_us, (unsigned)window.manual_ready,
            (unsigned long)window.manual_ready_us, (unsigned)window.interrupted);
    }
#define PEAK_ARGS(p) (unsigned long)(p).elapsed_us, (unsigned long)(p).at_us
    if(summary == 1u) {
        return snprintf(text, size, "HT peak_us loop=%lu@%lu gap=%lu@%lu imu=%lu@%lu bus=%lu@%lu "
                        "control_tx=%lu@%lu console=%lu@%lu loops=%lu gap_over_1ms=%lu "
                        "sum_imu=%lu sum_bus=%lu sum_control=%lu sum_console=%lu\r\n", PEAK_ARGS(window.loop),
                        PEAK_ARGS(window.gap), PEAK_ARGS(window.imu_end), PEAK_ARGS(window.motor_bus),
                        PEAK_ARGS(window.control), PEAK_ARGS(window.console),
                        (unsigned long)window.loops, (unsigned long)window.gap_over_ms,
                        (unsigned long)window.imu_total, (unsigned long)window.bus_total,
                        (unsigned long)window.control_total, (unsigned long)window.console_total);
    }
    if(summary == 2u) {
        return snprintf(text, size, "HT irq_us can_rx=%lu@%lu imu_dma=%lu@%lu mask=%lu@%lu\r\n",
                        PEAK_ARGS(bus->can_rx), PEAK_ARGS(bus->imu_dma), PEAK_ARGS(bus->imu_mask));
    }
#undef PEAK_ARGS
    unsigned axis = summary - 3u;
    const AxisStats* a = &window.axis[axis];
    int n = snprintf(text, size, "HT axis=%u queries=%lu rejected=%lu samples=%lu gyro_peak_urads=%ld "
        "gyro_rms_urads=%ld error_peak_urad=%ld error_rms_urad=%ld cancel_count=%lu", axis,
        (unsigned long)a->queries, (unsigned long)a->rejected, (unsigned long)a->samples,
        trace_microradians(a->gyro_peak),
        trace_microradians(a->samples ? sqrtf((float)(a->gyro_squares / a->samples)) : NAN),
        trace_microradians(a->error_peak),
        trace_microradians(a->samples ? sqrtf((float)(a->error_squares / a->samples)) : NAN),
        (unsigned long)a->cancelled);
    if(n <= 0 || (size_t)n >= size) return -1;
    if(!a->cancelled) return n + snprintf(text + n, size - n, "\r\n");
    const GimbalTraceFrame* f = &a->last_cancel;
    const uint8_t* d = f->data;
    return n + snprintf(text + n, size - n, " last_cancel=%lu/%u/%lX/%u/%02X%02X%02X%02X%02X%02X%02X%02X\r\n",
        (unsigned long)f->request_us, (unsigned)f->marker, (unsigned long)f->id, (unsigned)f->dlc,
        d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
}
