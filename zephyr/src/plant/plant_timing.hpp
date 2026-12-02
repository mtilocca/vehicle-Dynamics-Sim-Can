#pragma once
// zephyr/src/plant/plant_timing.hpp
// E3 timing instrumentation for the 10 ms plant loop (CONFIG_HDV_PLANT_TIMING).
//
// Hot-path cost per iteration: 4 DWT->CYCCNT reads (single LDR each) and one
// call to plant_timing_record(), which is ~40 integer ops and one 14-way
// compare chain. No locks, no logging, no allocation, no floating point.
//
// All statistics are written by plant_thread only. Readers (shell) call
// plant_timing_snapshot(), which copies the struct under k_sched_lock() so the
// (higher priority) plant thread cannot be seen half-way through an update.

#include <stdint.h>

#ifdef CONFIG_HDV_PLANT_TIMING

#include <cmsis_core.h>   // DWT, CoreDebug (Cortex-M7)

// Histogram of PlantModel::step() execution time. Bin i counts samples with
//   PT_EDGES_US[i-1] <= t < PT_EDGES_US[i]   (bin 0: t < PT_EDGES_US[0];
//   last bin: t >= PT_EDGES_US[PT_NEDGES-1]).
static constexpr int PT_NEDGES = 13;
static constexpr int PT_NBINS  = PT_NEDGES + 1;
static constexpr uint32_t PT_EDGES_US[PT_NEDGES] = {
    100, 200, 300, 400, 500, 750, 1000, 1500, 2000, 3000, 5000, 9500, 10000
};

struct PlantTiming {
    // configuration (set once by plant_timing_init)
    uint32_t cyc_per_sec;
    uint32_t period_cyc;               // nominal period in DWT cycles (10 ms)
    uint32_t edges_cyc[PT_NEDGES];
    uint32_t calib_cyc_per_10ms;       // DWT cycles measured over k_busy_wait(10000)

    // PlantModel::step() execution time (cycles)
    uint32_t n;                        // samples
    uint32_t step_min, step_max;
    uint64_t step_sum;
    uint32_t hist[PT_NBINS];

    // whole iteration: wake-up -> just before the watchdog semaphore give (cycles)
    uint32_t iter_min, iter_max;
    uint64_t iter_sum;

    // release period: tw[n] - tw[n-1] (cycles); jitter = period - nominal
    uint32_t per_n;
    int32_t  jit_min, jit_max;         // signed, cycles
    uint64_t jit_abs_sum;
    // phase offset of tw[n] against an ideal 10 ms grid anchored at the first sample
    int32_t  phase_min, phase_max;     // signed, cycles

    // counters
    uint32_t deadline_miss;            // step execution > period
    uint32_t iter_over;                // whole iteration > period
    uint32_t missed_release;           // measured period > 1.5 x nominal (coalesced tick)

    // private running state
    uint32_t last_tw;
    uint32_t expected_tw;
    bool     have_last;
};

extern PlantTiming g_pt;

void plant_timing_init(void);          // call once, outside the loop
void plant_timing_reset(void);         // shell: zero statistics
void plant_timing_snapshot(PlantTiming* out);

static inline uint32_t plant_timing_now(void) { return DWT->CYCCNT; }

// tw = after k_sem_take returned, ts0/ts1 = around s_plant->step(), te = end of body
static inline void plant_timing_record(uint32_t tw, uint32_t ts0, uint32_t ts1, uint32_t te)
{
    PlantTiming& p = g_pt;
    const uint32_t step = ts1 - ts0;
    const uint32_t iter = te - tw;

    if (p.n == 0 || step < p.step_min) p.step_min = step;
    if (step > p.step_max) p.step_max = step;
    p.step_sum += step;
    if (p.n == 0 || iter < p.iter_min) p.iter_min = iter;
    if (iter > p.iter_max) p.iter_max = iter;
    p.iter_sum += iter;
    p.n++;

    int b = 0;
    while (b < PT_NEDGES && step >= p.edges_cyc[b]) b++;
    p.hist[b]++;

    if (step > p.period_cyc) p.deadline_miss++;
    if (iter > p.period_cyc) p.iter_over++;

    if (!p.have_last) {
        p.have_last   = true;
        p.expected_tw = tw;            // anchor the ideal grid on the first release
    } else {
        const uint32_t per = tw - p.last_tw;
        const int32_t  jit = (int32_t)(per - p.period_cyc);
        if (p.per_n == 0 || jit < p.jit_min) p.jit_min = jit;
        if (p.per_n == 0 || jit > p.jit_max) p.jit_max = jit;
        p.jit_abs_sum += (uint32_t)(jit < 0 ? -jit : jit);
        p.per_n++;
        uint32_t ticks = 1;
        if (per > p.period_cyc + (p.period_cyc >> 1)) {
            p.missed_release++;
            ticks = (per + (p.period_cyc >> 1)) / p.period_cyc;   // rare path
        }
        p.expected_tw += ticks * p.period_cyc;
        const int32_t ph = (int32_t)(tw - p.expected_tw);
        if (p.per_n == 1 || ph < p.phase_min) p.phase_min = ph;
        if (p.per_n == 1 || ph > p.phase_max) p.phase_max = ph;
    }
    p.last_tw = tw;
}

#define PLANT_TIMING_INIT()                 plant_timing_init()
#define PLANT_TIMING_NOW()                  plant_timing_now()
#define PLANT_TIMING_RECORD(a, b, c, d)     plant_timing_record((a), (b), (c), (d))

#else  // !CONFIG_HDV_PLANT_TIMING

#define PLANT_TIMING_INIT()                 do {} while (0)
#define PLANT_TIMING_NOW()                  0u
#define PLANT_TIMING_RECORD(a, b, c, d)     do { (void)(a); (void)(b); (void)(c); (void)(d); } while (0)

#endif
