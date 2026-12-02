// test/test_plant_analytical.cpp
//
// Analytical VERIFICATION tests for the 3-DOF + Dugoff plant (self-consistency and
// cross-checks against closed-form theory).  These are NOT validation against measured
// vehicle data (none exists yet).
//
// Every test is instantiated for both vehicle configs:
//   config/vehicles/heavy_truck.yaml, config/vehicles/performance_ev.yaml
// The YAML is read by test/support/hdv_support.hpp (VehicleConfig::load() ignores YAML).
//
// Tolerances are fixed a priori and stated next to each check together with the reason.
// They are never loosened to make a check pass.  Checks that expose a real discrepancy
// between code and documented behaviour are kept as DISABLED_KnownFail_* tests; run them
// with  --gtest_also_run_disabled_tests --gtest_filter='*KnownFail*'  to see the numbers.
//
// Numeric results are printed as "[METRIC] <config>.<name> = <value>" for the report.

#include "support/hdv_support.hpp"
#include "plant/tyre_models/tyre_dugoff.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <random>

using namespace hdv;

#ifndef HDV_CONFIG_DIR
#error "HDV_CONFIG_DIR must be defined by CMake"
#endif

namespace {

std::string cfg_path(const std::string& name) {
    return std::string(HDV_CONFIG_DIR) + "/" + name + ".yaml";
}

void metric(const std::string& cfg, const std::string& name, double v) {
    std::printf("[METRIC] %s.%s = %.6g\n", cfg.c_str(), name.c_str(), v);
}

struct Scn {
    double v_ref;        // cruise speed for lateral tests [m/s]
    double accel_target; // longitudinal acceleration for energy test [m/s^2]
    double t_energy;     // duration of energy run [s]
    double v0_energy;    // start speed of the energy runs [m/s]
};
// Speeds are below the 8 m/s steer-limit onset for the truck and below the 18.4 m/s
// wheel-omega clamp (omega_max = 50 rad/s hard-coded) for the EV.
Scn scn_for(const std::string& cfg) {
    // v0_energy is chosen so that dt/tau_wheel < 1 (see finding F9: below ~3-4 m/s the truck's
    // wheel-slip loop is numerically unstable at dt = 10 ms).
    if (cfg == "heavy_truck") return {7.0, 0.5, 10.0, 6.0};
    return {12.0, 2.0, 6.0, 3.0};
}

// 2x2 slowest decay rate of the linear bicycle model at speed v
double slowest_rate(const Bicycle& B, double v) {
    const double a11 = -(B.Cf + B.Cr) / (B.m * v);
    const double a12 = -(B.a * B.Cf - B.b * B.Cr) / (B.m * v) - v;
    const double a21 = -(B.a * B.Cf - B.b * B.Cr) / (B.Iz * v);
    const double a22 = -(B.a * B.a * B.Cf + B.b * B.b * B.Cr) / (B.Iz * v);
    const double tr = a11 + a22, det = a11 * a22 - a12 * a21;
    const double disc = tr * tr - 4 * det;
    if (disc >= 0) {
        const double l1 = 0.5 * (tr + std::sqrt(disc)), l2 = 0.5 * (tr - std::sqrt(disc));
        return std::min(std::fabs(l1), std::fabs(l2));
    }
    return std::fabs(0.5 * tr);
}

// Wheel-slip time constant of the lightest-loaded wheel: tau_w = Iw*v / (Cx(Fz) R^2).
// The plant hard-codes Iw = 1000 kg m^2 for every vehicle (finding F3), so for the EV this
// is seconds, not milliseconds, and the steady-state windows below must cover it.
double wheel_tau(const plant::PlantModelParams& p, double v) {
    PlantHardcodes H;
    const double W = p.drive.mass_kg * kG;
    const double b = p.wheelbase_m - p.geometry.cg_to_front_m;
    const double Fz_min = 0.5 * W * std::min(b, p.geometry.cg_to_front_m) / p.wheelbase_m;
    const double Cx = H.Cx_base * std::sqrt(Fz_min / H.Fz_ref);
    const double R = p.drive.wheel_radius_m;
    return H.wheel_inertia * v / (Cx * R * R);
}

class Analytical : public ::testing::TestWithParam<std::string> {
protected:
    void SetUp() override {
        cfg = GetParam();
        lc = params_from_yaml(cfg_path(cfg));
        scn = scn_for(cfg);
        B = Bicycle::from(lc.p);
    }
    std::string cfg;
    LoadedConfig lc;
    Scn scn{};
    Bicycle B{};
    PlantHardcodes H{};
};

}  // namespace

// ===========================================================================
// 1. Steady-state cornering vs linear bicycle theory
//    r_ss = v*delta / (L + K v^2),  R = (L + K v^2)/delta,  K = m/L (b/Cf - a/Cr)
//    Cf, Cr from the plant's tyre constants at STATIC axle loads.
//    Tolerance 3 % on r_ss: neglected effects are lateral load transfer through the
//    sqrt(Fz) stiffness law (second order), Ackermann left/right angle difference,
//    per-wheel vx difference (+-r*track/2) and the one-step explicit-Euler lag.
// ===========================================================================
TEST_P(Analytical, SteadyStateCorneringMatchesBicycleTheory) {
    for (double delta_deg : {1.0, 3.0}) {
        Harness h(lc.p, scn.v_ref);
        const double t_step = 2.0;
        const double settle = std::clamp(8.0 * std::max(1.0 / slowest_rate(B, scn.v_ref), wheel_tau(lc.p, scn.v_ref)), 10.0, 300.0);
        const double t_end = t_step + settle;
        const int n = static_cast<int>(t_end / h.dt);
        const int n_avg = static_cast<int>(2.0 / h.dt);

        double r_sum = 0, vy_sum = 0, v_sum = 0, fy_sum = 0;
        std::vector<double> xs, ys, psis;
        for (int i = 0; i < n; ++i) {
            const double t = i * h.dt;
            const double T = h.speed_hold_torque(scn.v_ref);
            h.step(make_cmd(T, t >= t_step ? delta_deg : 0.0));
            if (i >= n - n_avg) {
                r_sum += h.s.yaw_rate_radps;
                vy_sum += h.s.vy_mps;
                v_sum += h.s.v_mps;
                fy_sum += (h.s.Fy_fl + h.s.Fy_fr + h.s.Fy_rl + h.s.Fy_rr) / lc.p.drive.mass_kg;
                xs.push_back(h.s.x_m);
                ys.push_back(h.s.y_m);
                psis.push_back(h.s.yaw_rad);
            }
        }
        const double r = r_sum / n_avg, vy = vy_sum / n_avg, v = v_sum / n_avg, ay_force = fy_sum / n_avg;
        const double delta = delta_deg * M_PI / 180.0;
        const double r_th = B.r_ss(v, delta);
        const double R_th = B.R_ss(v, delta);
        const double R_sim = v / r;
        // understeer gradient from the simulation: delta = L/R + K*ay, ay = v*r
        const double K_sim = (delta - B.L * r / v) / (v * r);
        // kinematic consistency: path radius from arc length / heading change
        double arc = 0;
        for (size_t k = 1; k < xs.size(); ++k) arc += std::hypot(xs[k] - xs[k - 1], ys[k] - ys[k - 1]);
        const double dpsi = std::fabs(psis.back() - psis.front());
        const double V = std::hypot(v, vy);
        const std::string tag = "ss_d" + std::to_string(static_cast<int>(delta_deg));
        metric(cfg, tag + ".v_mps", v);
        metric(cfg, tag + ".r_sim_radps", r);
        metric(cfg, tag + ".r_theory_radps", r_th);
        metric(cfg, tag + ".r_rel_err", (r - r_th) / r_th);
        metric(cfg, tag + ".R_sim_m", R_sim);
        metric(cfg, tag + ".R_theory_m", R_th);
        metric(cfg, tag + ".K_sim", K_sim);
        metric(cfg, tag + ".K_theory", B.K);
        metric(cfg, tag + ".beta_sim_rad", vy / v);
        metric(cfg, tag + ".ay_force_over_vr", ay_force / (v * r));
        if (dpsi > 1e-6) metric(cfg, tag + ".R_path_over_V_over_r", (arc / dpsi) / (V / r));

        EXPECT_NEAR(r, r_th, 0.03 * std::fabs(r_th)) << cfg << " delta=" << delta_deg;
        EXPECT_NEAR(R_sim, R_th, 0.03 * R_th) << cfg << " delta=" << delta_deg;
        // Newton consistency: sum(Fy)/m == vx*r in steady state (1 %)
        EXPECT_NEAR(ay_force, v * r, 0.01 * std::fabs(v * r)) << cfg;
        // Understeer-gradient check expressed as an error on the steer angle it implies (3 %)
        const double delta_pred = B.L * r / v + B.K * v * r;
        EXPECT_NEAR(delta_pred, delta, 0.03 * delta) << cfg;
        // Heading vs position integration consistency (1 %), needs enough arc
        if (dpsi > 0.05) EXPECT_NEAR(arc / dpsi, V / r, 0.01 * (V / r)) << cfg;
        // Understeer sign agrees with theory
        EXPECT_EQ(K_sim > 0, B.K > 0) << cfg;
    }
}

// ===========================================================================
// 2. Friction-circle bound
//    (a) Tyre level, randomised fixed-seed sweep: |F| <= mu*Fz for ALL slip/load/speed.
//        Analytic reason: for lambda<1, |F| = mu Fz (1 - lambda/2) < mu Fz; for lambda>=1,
//        |F| = sqrt(Cx^2 sx^2 + Cy^2 sy^2) <= mu Fz/2.
//    (b) Vehicle level: every wheel, every step with |v| >= 1 m/s (above the plant's
//        kinematic fallback) during a combined steer + brake + throttle schedule.
//    Tolerance: 1e-9 relative (floating point only).
// ===========================================================================
TEST_P(Analytical, FrictionCircleBoundTyreLevel) {
    plant::TyreDugoffParams tp;
    tp.mu_peak = lc.mu;
    tp.mu_slide = lc.mu * H.mu_slide_ratio;
    plant::TyreDugoff tyre(tp);
    std::mt19937 rng(12345);  // fixed seed
    std::uniform_real_distribution<double> uFz(0.02, 1.5), uV(0.6, 30.0), uSx(-1.5, 1.5), uSy(-1.0, 1.0);
    const double Fz_nom = lc.p.drive.mass_kg * kG / 4.0;
    double worst = 0.0;
    int n_sat = 0;
    for (int i = 0; i < 200000; ++i) {
        const double Fz = Fz_nom * uFz(rng);
        const double Vx = uV(rng);
        const double sx = uSx(rng), sy = uSy(rng);
        const double R = lc.p.drive.wheel_radius_m;
        // omega chosen so that sigma_x = sx (pre-clamp), Vy so that sigma_y = sy
        const double omega = (Vx + sx * Vx) / R;
        const auto f = tyre.compute_forces(omega, R, Vx, sy * Vx, Fz, 1);
        const double util = std::hypot(f.Fx, f.Fy) / (lc.mu * Fz);
        worst = std::max(worst, util);
        if (f.lambda < 1.0) ++n_sat;
        ASSERT_LE(util, 1.0 + 1e-9) << "Fz=" << Fz << " Vx=" << Vx << " sx=" << sx << " sy=" << sy;
    }
    metric(cfg, "tyre_sweep.max_util", worst);
    metric(cfg, "tyre_sweep.fraction_saturated", n_sat / 200000.0);
}

TEST_P(Analytical, FrictionCircleBoundVehicleLevel) {
    Harness h(lc.p, scn.v_ref);
    const double mu = lc.mu, W = lc.p.drive.mass_kg * kG;
    double max_util = 0.0, max_fz_err = 0.0, max_fy_util_lat = 0.0;
    int checked = 0;
    const int n = static_cast<int>(40.0 / h.dt);
    for (int i = 0; i < n; ++i) {
        const double t = i * h.dt;
        const double v_prev = h.s.v_mps;
        // schedule: hold, steer 30 deg (t 2..12), brake 100 % with steer 15 deg (12..25), throttle 30 % (25..40)
        double T = h.speed_hold_torque(scn.v_ref), steer = 0.0, brake = 0.0;
        if (t >= 2.0 && t < 12.0) steer = 30.0;
        if (t >= 12.0 && t < 25.0) { T = 0.0; brake = 100.0; steer = 15.0; }
        if (t >= 25.0) { T = 0.3 * lc.p.drive.motor_torque_max_nm; steer = -10.0; }
        h.step(make_cmd(T, steer, brake));
        const auto& s = h.s;
        const double Fx[4] = {s.Fx_fl, s.Fx_fr, s.Fx_rl, s.Fx_rr};
        const double Fy[4] = {s.Fy_fl, s.Fy_fr, s.Fy_rl, s.Fy_rr};
        const double Fz[4] = {s.Fz_fl, s.Fz_fr, s.Fz_rl, s.Fz_rr};
        bool clamped = false;
        for (double f : Fz) if (f <= 100.0 + 1e-6) clamped = true;
        if (!clamped) max_fz_err = std::max(max_fz_err, std::fabs(Fz[0] + Fz[1] + Fz[2] + Fz[3] - W) / W);
        if (std::fabs(v_prev) < H.kinematic_fallback_mps || std::fabs(s.v_mps) < H.kinematic_fallback_mps) continue;
        ++checked;
        for (int k = 0; k < 4; ++k) {
            const double u = std::hypot(Fx[k], Fy[k]) / (mu * Fz[k]);
            max_util = std::max(max_util, u);
            max_fy_util_lat = std::max(max_fy_util_lat, std::fabs(Fy[k]) / (mu * Fz[k]));
            EXPECT_LE(u, 1.0 + 1e-9) << "t=" << t << " wheel " << k;
        }
    }
    metric(cfg, "vehicle_circle.samples_checked", checked);
    metric(cfg, "vehicle_circle.max_util", max_util);
    metric(cfg, "vehicle_circle.max_Fy_over_muFz", max_fy_util_lat);
    metric(cfg, "vehicle_circle.max_sumFz_rel_err", max_fz_err);
    EXPECT_GT(checked, 1000);
    // Load-transfer bookkeeping: sum of wheel loads equals weight when no wheel is clamped
    EXPECT_LE(max_fz_err, 1e-9);
}

// KNOWN FAILURE (finding F5): below 1 m/s the wheel subsystem uses a kinematic fallback
// Fx = (tau_drive - tau_brake)/R with NO friction limit, so |F| can exceed mu*Fz.
TEST_P(Analytical, DISABLED_KnownFail_FrictionCircleBelowKinematicThreshold) {
    Harness h(lc.p, 0.0);
    double max_util = 0.0;
    for (int i = 0; i < 300; ++i) {
        h.step(make_cmd(lc.p.drive.motor_torque_max_nm, 0.0, 0.0));
        const auto& s = h.s;
        if (std::fabs(s.v_mps) >= H.kinematic_fallback_mps) break;
        const double Fx[4] = {s.Fx_fl, s.Fx_fr, s.Fx_rl, s.Fx_rr};
        const double Fz[4] = {s.Fz_fl, s.Fz_fr, s.Fz_rl, s.Fz_rr};
        for (int k = 0; k < 4; ++k) max_util = std::max(max_util, std::fabs(Fx[k]) / (lc.mu * Fz[k]));
    }
    metric(cfg, "low_speed_fallback.max_util", max_util);
    EXPECT_LE(max_util, 1.0) << "kinematic low-speed fallback applies Fx = tau/R without a friction limit";
}

// ===========================================================================
// 3. Energy balance, straight-line acceleration at constant commanded torque
//    (a) EnergyBalanceAcceleration  (wheel + vehicle subsystems, exact identity):
//          E_mech_in = dKE_vehicle + dKE_wheels + W_resistive + W_tyre_slip
//        with E_mech_in = sum(tau_drive_i * omega_i) dt (trapezoid on omega).  The explicit
//        Euler update of both wheel and vehicle is energy-exact under trapezoid quadrature,
//        so the tolerance is 0.5 % (residual: drag evaluated at the pre-step speed).
//    (b) Battery side, as coded: E_batt (from SOC) == sum(P_motor_reported) dt  (1 %).
//    (c) DISABLED_KnownFail_*: battery energy vs mechanical input (F10) and vs the documented
//        discharge efficiency (F6).
// ===========================================================================
namespace {
struct EnergyRun {
    double E_batt_J = 0, E_motor_J = 0, E_mech_in_J = 0;
    double dKE_veh = 0, dKE_wheel = 0, W_res = 0, W_slip = 0;
    double v0 = 0, v1 = 0, soc0 = 0, soc1 = 0;
};
EnergyRun run_energy(const LoadedConfig& lc, const Scn& scn) {
    const double v0 = scn.v0_energy;
    Harness h(lc.p, v0);
    const double R = lc.p.drive.wheel_radius_m;
    const double N = lc.p.drive.gear_ratio, eta = lc.p.drive.drivetrain_eff;
    const double F_res0 = lc.p.drive.roll_c + lc.p.drive.drag_c * v0 * v0;
    const double T = (scn.accel_target * lc.p.drive.mass_kg + F_res0) * R / (N * eta);
    EnergyRun e;
    e.v0 = v0;
    e.soc0 = h.s.batt_soc_pct;
    const double Iw = PlantHardcodes{}.wheel_inertia;
    double om_prev[4] = {h.s.omega_fl_radps, h.s.omega_fr_radps, h.s.omega_rl_radps, h.s.omega_rr_radps};
    const double om0 = om_prev[0];
    double v_prev = h.s.v_mps;
    const int n = static_cast<int>(scn.t_energy / h.dt);
    for (int i = 0; i < n; ++i) {
        h.step(make_cmd(T, 0.0));
        const auto& s = h.s;
        const double vbar = 0.5 * (v_prev + s.v_mps);
        const double F_res = lc.p.drive.drag_c * vbar * std::fabs(vbar) + lc.p.drive.roll_c;
        e.W_res += F_res * vbar * h.dt;
        const double Fx[4] = {s.Fx_fl, s.Fx_fr, s.Fx_rl, s.Fx_rr};
        const double tau[4] = {s.tau_drive_fl_nm, s.tau_drive_fr_nm, s.tau_drive_rl_nm, s.tau_drive_rr_nm};
        const double om[4] = {s.omega_fl_radps, s.omega_fr_radps, s.omega_rl_radps, s.omega_rr_radps};
        for (int k = 0; k < 4; ++k) {
            const double ombar = 0.5 * (om_prev[k] + om[k]);
            e.W_slip += Fx[k] * (ombar * R - vbar) * h.dt;
            e.E_mech_in_J += tau[k] * ombar * h.dt;
            om_prev[k] = om[k];
        }
        e.E_motor_J += s.motor_power_kW * 1000.0 * h.dt;
        v_prev = s.v_mps;
    }
    const auto& s = h.s;
    e.v1 = s.v_mps;
    e.soc1 = s.batt_soc_pct;
    e.E_batt_J = (e.soc0 - e.soc1) / 100.0 * lc.p.battery_params.capacity_kWh * 3.6e6;
    e.dKE_veh = 0.5 * lc.p.drive.mass_kg * (e.v1 * e.v1 - v0 * v0);
    const double om[4] = {s.omega_fl_radps, s.omega_fr_radps, s.omega_rl_radps, s.omega_rr_radps};
    for (int k = 0; k < 4; ++k) e.dKE_wheel += 0.5 * Iw * (om[k] * om[k] - om0 * om0);
    return e;
}
}  // namespace

TEST_P(Analytical, EnergyBalanceAcceleration) {
    const EnergyRun e = run_energy(lc, scn);
    const double mech = e.dKE_veh + e.dKE_wheel + e.W_res + e.W_slip;
    metric(cfg, "energy_accel.v1_mps", e.v1);
    metric(cfg, "energy_accel.E_batt_MJ", e.E_batt_J / 1e6);
    metric(cfg, "energy_accel.E_motor_reported_MJ", e.E_motor_J / 1e6);
    metric(cfg, "energy_accel.E_mech_in_MJ", e.E_mech_in_J / 1e6);
    metric(cfg, "energy_accel.mech_sum_MJ", mech / 1e6);
    metric(cfg, "energy_accel.dKE_veh_MJ", e.dKE_veh / 1e6);
    metric(cfg, "energy_accel.dKE_wheels_MJ", e.dKE_wheel / 1e6);
    metric(cfg, "energy_accel.W_res_MJ", e.W_res / 1e6);
    metric(cfg, "energy_accel.W_slip_MJ", e.W_slip / 1e6);
    metric(cfg, "energy_accel.wheel_vehicle_identity_rel_err", (e.E_mech_in_J - mech) / mech);
    ASSERT_GT(e.E_batt_J, 0.0);
    // (a) wheel + vehicle subsystems conserve energy
    EXPECT_NEAR(e.E_mech_in_J, mech, 0.005 * mech);
    // (b) battery energy equals reported motor-shaft energy (no battery efficiency applied)
    EXPECT_NEAR(e.E_batt_J, e.E_motor_J, 0.01 * e.E_motor_J);
}

// KNOWN FAILURE (finding F10): battery power is computed from T_motor * (vehicle speed / R) * N,
// not from T_motor * wheel speed * N, so the slip power at the driven wheels is never paid for:
// eta * E_batt != E_mech_in when the driven wheels slip.  Measured in this run: the slip loss is
// ~22 % of the mechanical input for the truck (Cx = 280 kN at Fz_ref gives ~37 % slip ratio at
// only 0.5 m/s^2) and ~3 % for the EV.
TEST_P(Analytical, DISABLED_KnownFail_BatteryEnergyMatchesWheelMechanicalInput) {
    const EnergyRun e = run_energy(lc, scn);
    const double eta = lc.p.drive.drivetrain_eff;
    metric(cfg, "energy_accel.eta_Ebatt_over_Emech_in", eta * e.E_batt_J / e.E_mech_in_J);
    metric(cfg, "energy_accel.slip_fraction_of_Emech_in", e.W_slip / e.E_mech_in_J);
    EXPECT_NEAR(eta * e.E_batt_J, e.E_mech_in_J, 0.01 * e.E_mech_in_J);
}

// KNOWN FAILURE (finding F6): docs (VEHICLE_DYNAMICS.md "Power Flow Directions") and the
// battery parameters say P_batt = P_motor / efficiency_discharge.  The code subtracts
// motor-shaft energy from the SOC with no battery efficiency (BatteryPlant::consume_energy).
TEST_P(Analytical, DISABLED_KnownFail_BatteryDischargeEfficiencyApplied) {
    const EnergyRun e = run_energy(lc, scn);
    const double expect = e.E_motor_J / lc.p.battery_params.efficiency_discharge;
    metric(cfg, "energy_accel.E_batt_over_expected_with_eta_dis", e.E_batt_J / expect);
    EXPECT_NEAR(e.E_batt_J, expect, 0.01 * expect);
}

// Regeneration (coast drag): second-law bound and coded efficiency.
//   E_stored (SOC gain) <= mechanical energy removed from the vehicle by the regen torque,
//   E_stored = regen_eff_active * |E_motor_shaft|   (1 % tolerance, same reason as above).
TEST_P(Analytical, EnergyBalanceRegenCoast) {
    const double v0 = scn.v_ref * 1.2;
    Harness h(lc.p, v0);
    const double R = lc.p.drive.wheel_radius_m;
    const double Iw = PlantHardcodes{}.wheel_inertia;
    const double w0 = h.s.omega_rl_radps;
    double om_prev[4] = {w0, w0, w0, w0};
    double v_prev = v0, E_motor = 0, W_res = 0, W_slip = 0, E_regen_reported = 0;
    const double soc0 = h.s.batt_soc_pct;
    const int n = static_cast<int>(8.0 / h.dt);
    for (int i = 0; i < n; ++i) {
        h.step(make_cmd(0.0, 0.0, 0.0));  // lift-off: coast regen drag path
        const auto& s = h.s;
        const double vbar = 0.5 * (v_prev + s.v_mps);
        W_res += (lc.p.drive.drag_c * vbar * std::fabs(vbar) + lc.p.drive.roll_c) * vbar * h.dt;
        const double Fx[4] = {s.Fx_fl, s.Fx_fr, s.Fx_rl, s.Fx_rr};
        const double om[4] = {s.omega_fl_radps, s.omega_fr_radps, s.omega_rl_radps, s.omega_rr_radps};
        for (int k = 0; k < 4; ++k) {
            W_slip += Fx[k] * (0.5 * (om_prev[k] + om[k]) * R - vbar) * h.dt;
            om_prev[k] = om[k];
        }
        E_motor += s.motor_power_kW * 1000.0 * h.dt;  // negative while regenerating
        E_regen_reported += s.regen_power_kW * 1000.0 * h.dt;
        v_prev = s.v_mps;
    }
    const auto& s = h.s;
    const double E_stored = (s.batt_soc_pct - soc0) / 100.0 * lc.p.battery_params.capacity_kWh * 3.6e6;
    const double dKE = 0.5 * lc.p.drive.mass_kg * (s.v_mps * s.v_mps - v0 * v0);
    double dKEw = 0;
    const double om[4] = {s.omega_fl_radps, s.omega_fr_radps, s.omega_rl_radps, s.omega_rr_radps};
    for (int k = 0; k < 4; ++k) dKEw += 0.5 * Iw * (om[k] * om[k] - w0 * w0);
    // dKE + dKEw + W_res + W_slip = -W_regen_mech   (energy removed by the regen torque)
    const double W_regen_mech = -(dKE + dKEw + W_res + W_slip);
    metric(cfg, "regen_coast.E_stored_kJ", E_stored / 1e3);
    metric(cfg, "regen_coast.W_regen_mech_kJ", W_regen_mech / 1e3);
    metric(cfg, "regen_coast.E_stored_over_W_regen_mech", E_stored / W_regen_mech);
    metric(cfg, "regen_coast.E_stored_over_abs_E_motor", E_stored / std::fabs(E_motor));
    ASSERT_GT(W_regen_mech, 0.0);
    ASSERT_GT(E_stored, 0.0) << "coast regen should raise SOC";
    EXPECT_LT(E_stored, W_regen_mech) << "second law: cannot store more than was removed";
    EXPECT_NEAR(E_stored, lc.p.drive.regen_eff_active * std::fabs(E_motor), 0.01 * E_stored);
    EXPECT_NEAR(E_stored, E_regen_reported, 0.01 * E_stored);
    // Informational (see F10): motor-shaft energy is computed from vehicle speed, not wheel speed,
    // so eta*|E_motor| differs from W_regen_mech by the driven-wheel slip energy.
    metric(cfg, "regen_coast.eta_absEmotor_over_W_regen_mech",
           lc.p.drive.drivetrain_eff * std::fabs(E_motor) / W_regen_mech);
}

// KNOWN FAILURE (finding F7): VEHICLE_DYNAMICS.md says "Braking: Regen power flows back to
// battery, SOC increases".  Friction braking via brake_cmd_pct does not feed the battery
// (DrivePlant computes brake_force_kN but never converts it to regen energy).
TEST_P(Analytical, DISABLED_KnownFail_BrakePedalRegeneratesEnergy) {
    Harness h(lc.p, scn.v_ref);
    const double soc0 = h.s.batt_soc_pct;
    for (int i = 0; i < 300; ++i) h.step(make_cmd(0.0, 0.0, 50.0));
    metric(cfg, "brake_pedal_regen.delta_soc_pct", h.s.batt_soc_pct - soc0);
    EXPECT_GT(h.s.batt_soc_pct, soc0);
}

// KNOWN FAILURE (finding F8): when the commanded torque exceeds the power limit the wheel
// torque is clamped to P_max/omega but the battery draw uses the UNCLAMPED motor torque.
TEST_P(Analytical, DISABLED_KnownFail_BatteryPowerRespectsMotorPowerLimit) {
    Harness h(lc.p, scn.v_ref);
    double p_max_kW = 0;
    for (int i = 0; i < 200; ++i) {
        h.step(make_cmd(lc.p.drive.motor_torque_max_nm, 0.0, 0.0));
        p_max_kW = std::max(p_max_kW, h.s.motor_power_kW);
    }
    metric(cfg, "power_limit.max_reported_motor_power_kW", p_max_kW);
    metric(cfg, "power_limit.motor_power_max_kW", lc.p.drive.motor_power_max_w / 1000.0);
    EXPECT_LE(p_max_kW, lc.p.drive.motor_power_max_w / 1000.0 * 1.01);
}

// ===========================================================================
// 4. Step-steer yaw-rate response vs linearised bicycle model
//    Linear model uses static-load stiffness, constant v (mean of the run) and the plant's
//    actual rate-limited virtual steer angle as input.  RK4, 1 ms substeps.
//    Tolerance: RMS error <= 5 % and peak error <= 8 % of the steady-state yaw rate.
//    Sources of legitimate difference: load-transfer stiffness change, Ackermann angle
//    split, per-wheel vx, 10 ms explicit Euler lag.
// ===========================================================================
static void step_steer_check(const std::string& cfg, const LoadedConfig& lc, const Scn& scn, const Bicycle& B, double& rms_rel, double& peak_rel) {
    const double delta_deg = 2.0;
    Harness h(lc.p, scn.v_ref);
    const double t_step = 2.0;
    const double T_run = t_step + std::clamp(5.0 * std::max(1.0 / slowest_rate(B, scn.v_ref), wheel_tau(lc.p, scn.v_ref)), 6.0, 200.0);
    const int n = static_cast<int>(T_run / h.dt);
    std::vector<double> t, r_sim, delta_in, v_log;
    for (int i = 0; i < n; ++i) {
        const double tt = i * h.dt;
        const double T = h.speed_hold_torque(scn.v_ref);
        h.step(make_cmd(T, tt >= t_step ? delta_deg : 0.0));
        t.push_back((i + 1) * h.dt);
        r_sim.push_back(h.s.yaw_rate_radps);
        delta_in.push_back(h.s.steer_virtual_rad);
        v_log.push_back(h.s.v_mps);
    }
    double v_mean = 0;
    for (double v : v_log) v_mean += v;
    v_mean /= v_log.size();
    // integrate linear model
    double vy = 0, r = 0;
    std::vector<double> r_lin;
    const int sub = 10;
    const double hh = h.dt / sub;
    for (int i = 0; i < n; ++i) {
        const double d = delta_in[i];
        for (int k = 0; k < sub; ++k) {
            double k1v, k1r, k2v, k2r, k3v, k3r, k4v, k4r;
            B.deriv(v_mean, d, vy, r, k1v, k1r);
            B.deriv(v_mean, d, vy + 0.5 * hh * k1v, r + 0.5 * hh * k1r, k2v, k2r);
            B.deriv(v_mean, d, vy + 0.5 * hh * k2v, r + 0.5 * hh * k2r, k3v, k3r);
            B.deriv(v_mean, d, vy + hh * k3v, r + hh * k3r, k4v, k4r);
            vy += hh / 6 * (k1v + 2 * k2v + 2 * k3v + k4v);
            r += hh / 6 * (k1r + 2 * k2r + 2 * k3r + k4r);
        }
        r_lin.push_back(r);
    }
    const double r_ss = B.r_ss(v_mean, delta_deg * M_PI / 180.0);
    double se = 0, peak = 0;
    int cnt = 0;
    for (int i = 0; i < n; ++i) {
        const double e = r_sim[i] - r_lin[i];
        se += e * e;
        peak = std::max(peak, std::fabs(e));
        ++cnt;
    }
    const double rms = std::sqrt(se / cnt);
    rms_rel = rms / r_ss;
    peak_rel = peak / r_ss;
    metric(cfg, "step_steer.r_ss_theory", r_ss);
    metric(cfg, "step_steer.rms_err_over_rss", rms_rel);
    metric(cfg, "step_steer.peak_err_over_rss", peak_rel);
    metric(cfg, "step_steer.slowest_rate_1ps", slowest_rate(B, v_mean));
    metric(cfg, "step_steer.wheel_tau_s", wheel_tau(lc.p, v_mean));
}

TEST_P(Analytical, StepSteerYawRateMatchesLinearModel) {
    if (cfg == "performance_ev")
        GTEST_SKIP() << "KNOWN FINDING F3 (see DISABLED_KnownFail_StepSteerYawRateMatchesLinearModel): "
                        "hard-coded wheel inertia 1000 kg m^2 gives the EV a seconds-long wheel-slip "
                        "transient that the linear bicycle model does not contain.";
    double rms, peak;
    step_steer_check(cfg, lc, scn, B, rms, peak);
    EXPECT_LE(rms, 0.05);
    EXPECT_LE(peak, 0.08);
}

TEST_P(Analytical, DISABLED_KnownFail_StepSteerYawRateMatchesLinearModel) {
    double rms, peak;
    step_steer_check(cfg, lc, scn, B, rms, peak);
    EXPECT_LE(rms, 0.05);
    EXPECT_LE(peak, 0.08);
}



INSTANTIATE_TEST_SUITE_P(Configs, Analytical,
                         ::testing::Values(std::string("heavy_truck"), std::string("performance_ev")),
                         [](const ::testing::TestParamInfo<std::string>& i) { return i.param; });
