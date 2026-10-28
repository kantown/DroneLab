#include "diag/loop.h"

static uint32_t to_ns(uint64_t cycles, uint32_t clock_hz) {
    return (uint32_t)(cycles * 1000000000u / clock_hz);
}

static void new_window(DiagLoop *loop) {
    loop->period_min = UINT32_MAX;
    loop->period_max = 0u;
    loop->period_sum = 0u;
    loop->periods = 0u;
    loop->busy_max = 0u;
}

void diag_loop_init(DiagLoop *loop, uint32_t clock_hz) {
    *loop = (DiagLoop){.clock_hz = clock_hz};
    new_window(loop);
}

void diag_loop_begin(DiagLoop *loop, uint32_t start_cycles, uint32_t ticks) {
    if (loop->started) {
        uint32_t period = start_cycles - loop->last_start;
        if (period < loop->period_min) loop->period_min = period;
        if (period > loop->period_max) loop->period_max = period;
        loop->period_sum += period;
        loop->periods++;
        if (ticks > 1u) loop->overruns += ticks - 1u;
    }
    loop->started = true;
    loop->last_start = start_cycles;
    loop->step_start = start_cycles;
    loop->steps++;
}

void diag_loop_end(DiagLoop *loop, uint32_t end_cycles) {
    diag_loop_busy(loop, loop->step_start, end_cycles);
}

void diag_loop_busy(DiagLoop *loop, uint32_t start_cycles, uint32_t end_cycles) {
    uint32_t busy = end_cycles - start_cycles;
    if (busy > loop->busy_max) loop->busy_max = busy;
}

DiagLoopReport diag_loop_report(DiagLoop *loop) {
    DiagLoopReport report = {
        .steps = loop->steps,
        .busy_max_ns = to_ns(loop->busy_max, loop->clock_hz),
        .overruns = loop->overruns,
    };
    if (loop->periods > 0u) {
        report.period_min_ns = to_ns(loop->period_min, loop->clock_hz);
        report.period_max_ns = to_ns(loop->period_max, loop->clock_hz);
        report.period_mean_ns = to_ns(loop->period_sum / loop->periods, loop->clock_hz);
    }
    new_window(loop);
    return report;
}
