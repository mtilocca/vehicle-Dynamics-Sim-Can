// tools/e1_runner/e1_runner.cpp
//
// Deterministic open-loop manoeuvre runner for the E1 verification experiments.
// Drives plant::PlantModel directly (the same library that runs in the Linux SIL and,
// via the same sources, on the Zephyr target), reading the vehicle YAML itself because
// config::VehicleConfig::load() ignores YAML (see experiments/REPORT_E1.md, finding F1).
//
// Usage:
//   e1_runner --vehicle config/vehicles/heavy_truck.yaml --manoeuvre step_steer
//             --v 7 --steer-deg 2 --duration 40 --dt 0.01 --out out.csv
//             [--t-step 2] [--radius 60] [--t-brake 5] [--brake-pct 100]
//             [--cg-scale 1.0] [--mu-scale 1.0] [--iz-scale 1.0] [--log-every 1]
//
// Manoeuvres:
//   step_steer    PI speed hold at --v, steering step of --steer-deg at --t-step
//   const_radius  as step_steer but steer angle from bicycle theory for --radius
//   brake         PI speed hold at --v until --t-brake, then torque 0 and --brake-pct
//   accel         constant motor torque giving --accel m/s^2 at the initial speed, from t = 0
//   coast         PI speed hold until --t-brake, then zero command (coast regen path)
//
// The CSV records the INPUTS actually applied (motor torque command, brake pct, virtual
// steer angle after the plant's rate limiter) so that an independent model can replay
// them.  No randomness anywhere: output is bit-reproducible for a given binary.

#include "support/hdv_support.hpp"
#include "utils/logging.hpp"

#include <cstdlib>
#include <iomanip>
#include <cstring>
#include <iostream>

using namespace hdv;

namespace {
struct Args {
    std::string vehicle, manoeuvre = "step_steer", out = "e1_out.csv";
    double v = 7.0, steer_deg = 2.0, duration = 40.0, dt = 0.01;
    double t_step = 2.0, radius = 60.0, t_brake = 5.0, brake_pct = 100.0;
    double cg = 1.0, mu = 1.0, iz = 1.0, accel = 0.5;
    int log_every = 1;
};

bool parse(int argc, char** argv, Args& a) {
    for (int i = 1; i < argc; ++i) {
        auto need = [&](double& d) { if (i + 1 >= argc) return false; d = std::atof(argv[++i]); return true; };
        std::string k = argv[i];
        if (k == "--vehicle" && i + 1 < argc) a.vehicle = argv[++i];
        else if (k == "--manoeuvre" && i + 1 < argc) a.manoeuvre = argv[++i];
        else if (k == "--out" && i + 1 < argc) a.out = argv[++i];
        else if (k == "--v") { if (!need(a.v)) return false; }
        else if (k == "--steer-deg") { if (!need(a.steer_deg)) return false; }
        else if (k == "--duration") { if (!need(a.duration)) return false; }
        else if (k == "--dt") { if (!need(a.dt)) return false; }
        else if (k == "--t-step") { if (!need(a.t_step)) return false; }
        else if (k == "--radius") { if (!need(a.radius)) return false; }
        else if (k == "--t-brake") { if (!need(a.t_brake)) return false; }
        else if (k == "--brake-pct") { if (!need(a.brake_pct)) return false; }
        else if (k == "--accel") { if (!need(a.accel)) return false; }
        else if (k == "--cg-scale") { if (!need(a.cg)) return false; }
        else if (k == "--mu-scale") { if (!need(a.mu)) return false; }
        else if (k == "--iz-scale") { if (!need(a.iz)) return false; }
        else if (k == "--log-every") { double d; if (!need(d)) return false; a.log_every = (int)d; }
        else { std::cerr << "unknown/incomplete arg: " << k << "\n"; return false; }
    }
    return !a.vehicle.empty();
}
}  // namespace

int main(int argc, char** argv) {
    Args a;
    if (!parse(argc, argv, a)) {
        std::cerr << "usage: e1_runner --vehicle YAML --manoeuvre step_steer|const_radius|brake|coast|accel [options]\n";
        return 2;
    }
    utils::set_level(utils::LogLevel::Off);

    Overrides ov;
    ov.cg_height_scale = a.cg;
    ov.mu_scale = a.mu;
    ov.iz_scale = a.iz;
    LoadedConfig lc = params_from_yaml(a.vehicle, ov);
    Harness h(lc.p, a.v, a.dt);

    double steer_deg = a.steer_deg;
    if (a.manoeuvre == "const_radius") {
        const Bicycle B = Bicycle::from(lc.p);
        steer_deg = (B.L + B.K * a.v * a.v) / a.radius * 180.0 / M_PI;
    }

    std::ofstream f(a.out);
    if (!f) { std::cerr << "cannot open " << a.out << "\n"; return 1; }
    f << std::setprecision(12);
    f << "# e1_runner vehicle=" << a.vehicle << " manoeuvre=" << a.manoeuvre << "\n";
    f << "# v0=" << a.v << " dt=" << a.dt << " steer_deg=" << steer_deg << " t_step=" << a.t_step
      << " t_brake=" << a.t_brake << " brake_pct=" << a.brake_pct << "\n";
    f << "# cg_scale=" << a.cg << " mu_scale=" << a.mu << " iz_scale=" << a.iz << " mu=" << lc.mu << "\n";
    for (auto& k : lc.defaulted) f << "# yaml_key_absent_struct_default_used=" << k << "\n";
    f << "t,motor_cmd_nm,brake_pct,steer_cmd_deg,steer_virtual_rad,delta_fl_rad,delta_fr_rad,"
         "x_m,y_m,yaw_rad,vx_mps,vy_mps,r_radps,a_long_mps2,a_lat_body_mps2,"
         "om_fl,om_fr,om_rl,om_rr,Fx_fl,Fx_fr,Fx_rl,Fx_rr,Fy_fl,Fy_fr,Fy_rl,Fy_rr,"
         "Fz_fl,Fz_fr,Fz_rl,Fz_rr,soc_pct,motor_power_kW,regen_power_kW\n";

    const int n = static_cast<int>(a.duration / a.dt + 0.5);
    for (int i = 0; i < n; ++i) {
        const double t = i * a.dt;
        double T = h.speed_hold_torque(a.v), steer = 0.0, brake = 0.0;
        if (a.manoeuvre == "step_steer" || a.manoeuvre == "const_radius") {
            steer = (t >= a.t_step) ? steer_deg : 0.0;
        } else if (a.manoeuvre == "brake") {
            if (t >= a.t_brake) { T = 0.0; brake = a.brake_pct; }
        } else if (a.manoeuvre == "accel") {
            const double F0 = lc.p.drive.roll_c + lc.p.drive.drag_c * a.v * a.v;
            T = (a.accel * lc.p.drive.mass_kg + F0) * lc.p.drive.wheel_radius_m
                / (lc.p.drive.gear_ratio * lc.p.drive.drivetrain_eff);
        } else if (a.manoeuvre == "coast") {
            if (t >= a.t_brake) { T = 0.0; }
        } else {
            std::cerr << "unknown manoeuvre\n";
            return 2;
        }
        h.step(make_cmd(T, steer, brake));
        if ((i % a.log_every) != 0) continue;
        const auto& s = h.s;
        f << (i + 1) * a.dt << "," << T << "," << brake << "," << steer << "," << s.steer_virtual_rad << ","
          << s.delta_fl_rad << "," << s.delta_fr_rad << ","
          << s.x_m << "," << s.y_m << "," << s.yaw_rad << "," << s.v_mps << "," << s.vy_mps << ","
          << s.yaw_rate_radps << "," << s.a_long_mps2 << "," << s.a_lat_mps2 << ","
          << s.omega_fl_radps << "," << s.omega_fr_radps << "," << s.omega_rl_radps << "," << s.omega_rr_radps << ","
          << s.Fx_fl << "," << s.Fx_fr << "," << s.Fx_rl << "," << s.Fx_rr << ","
          << s.Fy_fl << "," << s.Fy_fr << "," << s.Fy_rl << "," << s.Fy_rr << ","
          << s.Fz_fl << "," << s.Fz_fr << "," << s.Fz_rl << "," << s.Fz_rr << ","
          << s.batt_soc_pct << "," << s.motor_power_kW << "," << s.regen_power_kW << "\n";
    }
    return 0;
}
