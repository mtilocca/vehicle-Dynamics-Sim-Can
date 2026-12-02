// zephyr/src/plant/plant_timing.cpp
// E3 timing instrumentation — state, DWT bring-up, snapshot/reset.
// Compiled only with CONFIG_HDV_PLANT_TIMING=y.

#include "plant/plant_timing.hpp"

#ifdef CONFIG_HDV_PLANT_TIMING

#include <zephyr/kernel.h>
#include <string.h>
#include <stddef.h>

PlantTiming g_pt;

void plant_timing_init(void)
{
    // Enable the trace block and the cycle counter (Cortex-M7 needs the lock
    // access register unlocked before DWT registers are writable).
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55u;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    memset(&g_pt, 0, sizeof(g_pt));
    g_pt.cyc_per_sec = sys_clock_hw_cycles_per_sec();
    g_pt.period_cyc  = g_pt.cyc_per_sec / 100u;                    // 10 ms
    for (int i = 0; i < PT_NEDGES; i++) {
        g_pt.edges_cyc[i] = (uint32_t)(((uint64_t)PT_EDGES_US[i] * g_pt.cyc_per_sec) / 1000000u);
    }

    // Sanity check of the cycles/second constant against the DWT counter.
    // Runs once at thread start, before the periodic timer is armed.
    const uint32_t c0 = DWT->CYCCNT;
    k_busy_wait(10000);
    g_pt.calib_cyc_per_10ms = DWT->CYCCNT - c0;
}

void plant_timing_reset(void)
{
    k_sched_lock();
    // Keep configuration (everything up to and including calib_cyc_per_10ms).
    const size_t keep = offsetof(PlantTiming, n);
    memset(reinterpret_cast<uint8_t*>(&g_pt) + keep, 0, sizeof(g_pt) - keep);
    k_sched_unlock();
}

void plant_timing_snapshot(PlantTiming* out)
{
    k_sched_lock();
    *out = g_pt;
    k_sched_unlock();
}

#endif
