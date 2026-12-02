#pragma once
// zephyr/src/plant/replay.hpp
// E2 board-side scripted replay + state recorder (CONFIG_HDV_REPLAY).
//
// The plant thread calls replay_pre_step() / replay_post_step() once per
// iteration. When no replay is armed the cost is a single atomic read.
// Everything is static storage; no allocation, no logging, no locks, no
// blocking in those two functions. The shell (debug_cmds.cpp) arms, stops and
// dumps; dumping runs in the shell thread and only touches the buffer once the
// replay has finished (state != RUNNING).

#include <stdint.h>
#include <stddef.h>

#ifdef CONFIG_HDV_REPLAY

#include "plant/plant_main/plant_state.hpp"
#include "sim/actuator_cmd.hpp"

struct ReplayRow {            // one scenario row, zero-order hold from `step` onwards
    uint32_t step;            // plant step index = round(t_s / 0.01)
    float    steer_deg;
    float    torque_nm;
    float    brake_pct;
    uint8_t  gear;            // 0 N, 1 D, 2 R
    uint8_t  enable;
};

struct ReplayRec {            // one recorded step (72 B)
    uint32_t step;
    float    yaw_rad, v_mps, vy_mps, yaw_rate_radps;
    double   x_m, y_m;
    float    a_long_mps2, a_lat_mps2, steer_virtual_rad, batt_soc_pct;
    float    cmd_steer_deg, cmd_torque_nm, cmd_brake_pct;
};

enum ReplayState : int { REPLAY_IDLE = 0, REPLAY_RUNNING = 1, REPLAY_DONE = 2 };

// plant thread (hot path)
bool replay_pre_step(sim::ActuatorCmd& cmd, plant::PlantState& st, double surface_mu,
                     double batt_nominal_v);
void replay_post_step(const plant::PlantState& st, const sim::ActuatorCmd& cmd);

// shell thread
void   replay_request_start(void);
void   replay_request_stop(void);
int    replay_state(void);
size_t replay_recorded(void);
size_t replay_table_rows(void);
uint32_t replay_last_step(void);
const ReplayRec* replay_buffer(void);

#endif
