# E3: on-target plant timing (DWT instrumentation)

Enabled by `CONFIG_HDV_PLANT_TIMING=y` (default `n`, Cortex-M7 only). Code:
`zephyr/src/plant/plant_timing.{hpp,cpp}`, hooks in `plant_thread.cpp`, shell in
`debug_cmds.cpp`.

## What is measured (all in DWT->CYCCNT cycles, converted with `cyc_per_sec`)

| Quantity | Definition |
|----------|------------|
| `step_us` min/mean/max | `PlantModel::step()` only (two counter reads around the call) |
| `iter_us` min/mean/max | wake-up from `k_sem_take` until just before the watchdog `k_sem_give`; includes mutex copies and `can_tx_send_all()` |
| `jitter_us` | measured release period `tw[n]-tw[n-1]` minus 10 ms (signed). `tw` is taken right after `k_sem_take` returns, so this includes scheduling latency |
| `phase_us` | `tw[n]` against an ideal 10 ms grid anchored on the first sample after boot/reset (signed) |
| `deadline_miss` | count of `step` > 10 ms |
| `iter_over` | count of whole iteration > 10 ms |
| `missed_release` | count of measured period > 15 ms (a timer tick was coalesced because the semaphore has limit 1) |

Mean values are exact sums of cycles divided by the sample count. Release
jitter is bounded from below by the resolution of one cycle (about 2 ns at
480 MHz); it is not the time between the timer expiry and the thread running,
because the expiry instant is not observable without an extra hook.

## Histogram bins (step_us, microseconds, lower bound inclusive)

`[0,100) [100,200) [200,300) [300,400) [400,500) [500,750) [750,1000)
[1000,1500) [1500,2000) [2000,3000) [3000,5000) [5000,9500) [9500,10000)
[10000,inf)`

Edges are defined in `PT_EDGES_US` in `plant_timing.hpp`; change them there
once the real distribution is known.

## Use

```
timing          # summary
timing hist     # histogram
timing reset    # clear (do this after boot settles, e.g. 10 s after the HTTP/MQTT threads start)
```

`calib_cyc_per_10ms` in the summary is the DWT count measured over
`k_busy_wait(10000)` at thread start; it should be close to `period_cyc`
(4 800 000 at 480 MHz). If not, the `cyc_per_sec` assumption is wrong and all
microsecond figures scale accordingly.

## Cost and limits

* Per iteration: 4 DWT reads + one inline function, about 40 integer
  operations and one compare chain over 13 edges. No locks, logging,
  allocation or floating point. The cost itself is **not yet measured on the
  target**; to measure it, compare `iter_us` of a build with and without the
  option, or temporarily record DWT reads back-to-back.
* Statistics are written only by the plant thread and read under
  `k_sched_lock()` by the shell.
* The statistics also contain other activity (HTTP, MQTT, CAN, Ethernet
  interrupts preempt the plant thread). That is intended: it is the timing seen
  by the application. For a quiet-system figure, report both with and without
  network load.
* Not exposed through `SysStats`: that struct is redeclared (copy-pasted) in
  `plant_thread.cpp` and `debug_cmds.cpp`, so adding fields would require
  changing three places consistently.
