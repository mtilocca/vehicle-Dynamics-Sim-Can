// zephyr/src/plant/replay.cpp
// E2 board-side scripted replay. See docs/zephyr/E2_REPLAY.md.
// Compiled only with CONFIG_HDV_REPLAY=y.

#include "plant/replay.hpp"

#ifdef CONFIG_HDV_REPLAY

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

// ── Scenario table ───────────────────────────────────────────────────────────
// Generated from a scenario CSV by tools/e2/gen_scenario_inc.py into
// zephyr/src/plant/replay_table.inc (git-untracked; one array initialiser list
// of ReplayRow). If the file is absent a small built-in demo is used.
static const ReplayRow k_table[] = {
#if __has_include("plant/replay_table.inc")
#  include "plant/replay_table.inc"
#else
    //  step  steer  torque   brake gear en     (DEMO ONLY — not a validated scenario)
    {    0,    0.0f,     0.0f,  0.0f, 1, 1 },
    {   50,    0.0f, 30000.0f,  0.0f, 1, 1 },
    {  300,    5.0f, 30000.0f,  0.0f, 1, 1 },
    {  600,   -5.0f, 30000.0f,  0.0f, 1, 1 },
    {  800,    0.0f,     0.0f, 20.0f, 1, 1 },
    {  900,    0.0f,     0.0f, 20.0f, 1, 1 },   // last row = end of scenario
#endif
};
static constexpr size_t N_ROWS = sizeof(k_table) / sizeof(k_table[0]);

static ReplayRec  s_buf[CONFIG_HDV_REPLAY_MAX_STEPS];
static atomic_t   s_req   = ATOMIC_INIT(0);     // 1 = start, 2 = stop
static volatile int    s_state = REPLAY_IDLE;
static volatile size_t s_n     = 0;             // recorded steps
static uint32_t   s_step  = 0;                  // replay step index (plant thread only)
static size_t     s_row   = 0;

// ── shell side ───────────────────────────────────────────────────────────────
void   replay_request_start(void) { atomic_set(&s_req, 1); }
void   replay_request_stop(void)  { atomic_set(&s_req, 2); }
int    replay_state(void)         { return s_state; }
size_t replay_recorded(void)      { return s_n; }
size_t replay_table_rows(void)    { return N_ROWS; }
uint32_t replay_last_step(void)   { return k_table[N_ROWS - 1].step; }
const ReplayRec* replay_buffer(void) { return s_buf; }

// ── plant thread side ────────────────────────────────────────────────────────
bool replay_pre_step(sim::ActuatorCmd& cmd, plant::PlantState& st, double surface_mu,
                     double batt_nominal_v)
{
    const atomic_val_t req = atomic_get(&s_req);
    if (req != 0) {
        atomic_set(&s_req, 0);
        if (req == 2) {
            if (s_state == REPLAY_RUNNING) s_state = REPLAY_DONE;
        } else if (s_state != REPLAY_RUNNING) {
            // Same initial state as the host SIL (src/sim/sim_app.cpp:96-100).
            st = plant::PlantState{};
            st.batt_soc_pct          = 50.0;
            st.batt_v                = batt_nominal_v;
            st.dynamic_model_enabled = true;
            st.surface_mu            = surface_mu;
            s_step = 0;
            s_row  = 0;
            s_n    = 0;
            s_state = REPLAY_RUNNING;
        }
    }
    if (s_state != REPLAY_RUNNING) return false;

    if (s_step > k_table[N_ROWS - 1].step || s_n >= CONFIG_HDV_REPLAY_MAX_STEPS) {
        s_state = REPLAY_DONE;
        return false;
    }
    while (s_row + 1 < N_ROWS && k_table[s_row + 1].step <= s_step) s_row++;
    const ReplayRow& r = k_table[s_row];

    cmd.reset();
    cmd.system_enable       = (r.enable != 0);
    cmd.gear_position       = static_cast<sim::GearPosition>(r.gear);
    cmd.steer_cmd_deg       = r.steer_deg;
    cmd.drive_torque_cmd_nm = r.torque_nm;
    cmd.brake_cmd_pct       = r.brake_pct;
    cmd.last_update_t_s     = -1.0;
    return true;
}

void replay_post_step(const plant::PlantState& st, const sim::ActuatorCmd& cmd)
{
    if (s_state != REPLAY_RUNNING) return;
    ReplayRec& q = s_buf[s_n];
    q.step              = s_step;
    q.x_m               = st.x_m;
    q.y_m               = st.y_m;
    q.yaw_rad           = (float)st.yaw_rad;
    q.v_mps             = (float)st.v_mps;
    q.vy_mps            = (float)st.vy_mps;
    q.yaw_rate_radps    = (float)st.yaw_rate_radps;
    q.a_long_mps2       = (float)st.a_long_mps2;
    q.a_lat_mps2        = (float)st.a_lat_mps2;
    q.steer_virtual_rad = (float)st.steer_virtual_rad;
    q.batt_soc_pct      = (float)st.batt_soc_pct;
    q.cmd_steer_deg     = (float)cmd.steer_cmd_deg;
    q.cmd_torque_nm     = (float)cmd.drive_torque_cmd_nm;
    q.cmd_brake_pct     = (float)cmd.brake_cmd_pct;
    s_n = s_n + 1;
    s_step++;
}

#endif
