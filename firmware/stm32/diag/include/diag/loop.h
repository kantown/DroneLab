#ifndef DIAG_LOOP_H
#define DIAG_LOOP_H

#include <stdbool.h>
#include <stdint.h>

/* The loop's timing over a status window, in the cycles of a counter at `clock_hz` that wraps at 2^32. */
typedef struct {
    uint32_t clock_hz;
    bool started;
    uint32_t last_start;
    uint32_t step_start;
    uint32_t steps;
    uint32_t period_min;
    uint32_t period_max;
    uint64_t period_sum;
    uint32_t periods;
    uint32_t busy_max;
    /* Since boot, not per window. */
    uint32_t overruns;
} DiagLoop;

typedef struct {
    uint32_t steps;
    uint32_t period_min_ns;
    uint32_t period_max_ns;
    uint32_t period_mean_ns;
    uint32_t busy_max_ns;
    uint32_t overruns;
} DiagLoopReport;

void diag_loop_init(DiagLoop *loop, uint32_t clock_hz);

/* `ticks`: the loop ticks that came since the last step began, 1 when it finished in time. */
void diag_loop_begin(DiagLoop *loop, uint32_t start_cycles, uint32_t ticks);
void diag_loop_end(DiagLoop *loop, uint32_t end_cycles);
/* Busy time outside a step, such as a wake for received bytes alone: counted in the busy maximum only, never as a
   step or a period. */
void diag_loop_busy(DiagLoop *loop, uint32_t start_cycles, uint32_t end_cycles);

/* The window so far, then a new window: 0 for what it has not measured yet. */
DiagLoopReport diag_loop_report(DiagLoop *loop);

#endif
