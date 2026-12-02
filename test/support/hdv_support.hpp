// test/support/hdv_support.hpp
//
// Shared helpers for the analytical-verification tests (test_plant_analytical.cpp)
// and the E1 scenario runner (tools/e1_runner/e1_runner.cpp).
//
//  * YamlLite        : minimal nested-scalar YAML reader (no yaml-cpp dependency).
//                      NOTE: config::VehicleConfig::load() ignores the YAML file and
//                      returns hard-coded truck defaults (see experiments/REPORT_E1.md,
//                      finding F1), so the tests/runner read the YAML themselves.
//  * params_from_yaml: YAML -> plant::PlantModelParams (same field mapping as
//                      VehicleConfig::get_default()).  Keys that are absent from the YAML
//                      keep the plant struct defaults; this is reported, not hidden.
//  * Harness         : PlantModel + PlantState with an initial forward speed, plus a
//                      PI speed-hold that commands motor torque.
//  * Bicycle         : linear single-track theory using the same tyre constants.
//
// No model code is modified here.
#pragma once

#include "plant/plant_model.hpp"
#include "plant/wheel_subsystem/wheel_subsystem.hpp"
#include "sim/actuator_cmd.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace hdv {

constexpr double kG = 9.81;  // matches LoadTransferModel

// ---------------------------------------------------------------------------
// YamlLite
// ---------------------------------------------------------------------------
class YamlLite {
public:
    static YamlLite load(const std::string& path) {
        std::ifstream f(path);
        if (!f) throw std::runtime_error("cannot open " + path);
        YamlLite y;
        std::vector<std::pair<int, std::string>> stack;
        std::string line;
        while (std::getline(f, line)) {
            // strip comments (no '#' appears inside quoted values in our configs)
            auto h = line.find('#');
            if (h != std::string::npos) line = line.substr(0, h);
            // rtrim
            while (!line.empty() && (line.back() == ' ' || line.back() == '\r' || line.back() == '\t')) line.pop_back();
            if (line.empty()) continue;
            int indent = 0;
            while (indent < (int)line.size() && line[indent] == ' ') ++indent;
            std::string body = line.substr(indent);
            auto c = body.find(':');
            if (c == std::string::npos) continue;
            std::string key = body.substr(0, c);
            std::string val = body.substr(c + 1);
            while (!val.empty() && val.front() == ' ') val.erase(val.begin());
            while (!stack.empty() && stack.back().first >= indent) stack.pop_back();
            std::string path_key;
            for (auto& kv : stack) path_key += kv.second + ".";
            path_key += key;
            if (val.empty()) {
                stack.push_back({indent, key});
            } else {
                if (val.size() >= 2 && val.front() == '"' && val.back() == '"') val = val.substr(1, val.size() - 2);
                y.kv_[path_key] = val;
            }
        }
        return y;
    }
    bool has(const std::string& k) const { return kv_.count(k) != 0; }
    double num(const std::string& k, double def) const {
        auto it = kv_.find(k);
        return it == kv_.end() ? def : std::stod(it->second);
    }
    std::string str(const std::string& k, const std::string& def = "") const {
        auto it = kv_.find(k);
        return it == kv_.end() ? def : it->second;
    }
private:
    std::map<std::string, std::string> kv_;
};

// ---------------------------------------------------------------------------
// Constants hard-coded inside plant_model.cpp (not configurable via PlantModelParams).
// Mirrored here so the analytical expectations use exactly what the plant uses.
// If plant_model.cpp changes, update these and rerun.
// ---------------------------------------------------------------------------
struct PlantHardcodes {
    double Cx_base = 280000.0;
    double Cy_base = 220000.0;
    double Fz_ref = 800000.0;
    double load_exponent = 0.5;
    double wheel_inertia = 1000.0;
    double omega_max = 50.0;
    double omega_min = -10.0;
    double sigma_x_max = 0.95;
    double sigma_y_max = 0.50;
    double tyre_v_min = 0.5;
    double mu_slide_ratio = 0.90;
    double kinematic_fallback_mps = 1.0;  // wheel_subsystem.cpp
    double vy_clamp_mps = 2.0;            // vehicle_subsystem.cpp
};

struct Overrides {
    double cg_height_scale = 1.0;
    double mu_scale = 1.0;
    double iz_scale = 1.0;
};

struct LoadedConfig {
    plant::PlantModelParams p;
    std::string name;
    std::vector<std::string> defaulted;  // YAML keys that were absent -> struct default used
    double mu = 0.72;
};

inline LoadedConfig params_from_yaml(const std::string& path, const Overrides& ov = {}) {
    YamlLite y = YamlLite::load(path);
    LoadedConfig c;
    c.name = y.str("vehicle.name");
    auto& p = c.p;
    auto get = [&](const char* key, double& dst, double scale = 1.0) {
        if (y.has(key)) dst = y.num(key, dst) * scale;
        else c.defaulted.push_back(key);
    };
    get("vehicle.geometry.mass_kg", p.drive.mass_kg);
    get("vehicle.geometry.wheelbase_m", p.wheelbase_m);
    get("vehicle.geometry.track_width_m", p.track_width_m);
    get("vehicle.geometry.wheel_radius_m", p.drive.wheel_radius_m);
    get("vehicle.geometry.cg_height_m", p.geometry.cg_height_m, ov.cg_height_scale);
    if (!y.has("vehicle.geometry.cg_height_m")) p.geometry.cg_height_m *= ov.cg_height_scale;
    get("vehicle.geometry.cg_to_front_axle_m", p.geometry.cg_to_front_m);
    get("vehicle.geometry.cg_to_rear_axle_m", p.geometry.cg_to_rear_m);
    get("vehicle.geometry.yaw_inertia_kgm2", p.geometry.yaw_inertia_kgm2, ov.iz_scale);
    if (!y.has("vehicle.geometry.yaw_inertia_kgm2")) p.geometry.yaw_inertia_kgm2 *= ov.iz_scale;

    get("vehicle.drivetrain.motor_torque_max_nm", p.drive.motor_torque_max_nm);
    get("vehicle.drivetrain.motor_power_max_w", p.drive.motor_power_max_w);
    get("vehicle.drivetrain.gear_ratio", p.drive.gear_ratio);
    get("vehicle.drivetrain.efficiency", p.drive.drivetrain_eff);
    p.motor_params.max_power_kW = p.drive.motor_power_max_w / 1000.0;
    p.motor_params.max_torque_nm = p.drive.motor_torque_max_nm;
    p.motor_params.efficiency = p.drive.drivetrain_eff;

    get("vehicle.brakes.brake_torque_max_nm", p.drive.brake_torque_max_nm);
    get("vehicle.brakes.regen_efficiency_active", p.drive.regen_eff_active);
    get("vehicle.brakes.regen_efficiency_coast", p.drive.regen_eff_coast);

    get("vehicle.battery.capacity_kwh", p.battery_params.capacity_kWh);
    get("vehicle.battery.nominal_voltage_v", p.battery_params.nominal_voltage_v);
    get("vehicle.battery.max_charge_power_kw", p.battery_params.max_charge_power_kW);
    get("vehicle.battery.max_discharge_power_kw", p.battery_params.max_discharge_power_kW);
    get("vehicle.battery.efficiency_charge", p.battery_params.efficiency_charge);
    get("vehicle.battery.efficiency_discharge", p.battery_params.efficiency_discharge);
    get("vehicle.battery.min_soc", p.battery_params.min_soc);
    get("vehicle.battery.max_soc", p.battery_params.max_soc);

    get("vehicle.resistance.drag_coefficient", p.drive.drag_c);
    get("vehicle.resistance.rolling_resistance", p.drive.roll_c);
    get("vehicle.limits.v_max_mps", p.drive.v_max_mps);
    get("vehicle.limits.v_stop_eps", p.drive.v_stop_eps);

    // Surface friction: the plant takes it from dynamic_config.surface_mu (CLI --surface-mu,
    // default 0.72); the YAML tires.surface.mu_peak is used when present.
    double mu = 0.72;
    if (y.has("tires.surface.mu_peak")) mu = y.num("tires.surface.mu_peak", mu);
    else c.defaulted.push_back("tires.surface.mu_peak");
    mu *= ov.mu_scale;
    c.mu = mu;
    p.dynamic_config.enabled = true;
    p.dynamic_config.surface_mu = mu;
    // p.steer left at SteerParams defaults (same as VehicleConfig::get_default()).
    return c;
}

// ---------------------------------------------------------------------------
// Harness
// ---------------------------------------------------------------------------
struct Harness {
    plant::PlantModelParams p;
    plant::PlantModel model;
    plant::PlantState s{};
    double dt;
    double integ = 0.0;  // speed-hold integrator [N]

    Harness(const plant::PlantModelParams& params, double v0, double dt_s = 0.01)
        : p(params), model(params), dt(dt_s) {
        s.batt_soc_pct = 50.0;
        s.batt_v = p.battery_params.nominal_voltage_v;
        s.dynamic_model_enabled = true;
        s.surface_mu = p.dynamic_config.surface_mu;
        s.gear_position = sim::GearPosition::FORWARD;
        s.v_mps = v0;
        // Re-run the wheel subsystem initialiser so wheel omega = v0/R and Fz = static.
        // (PlantModel's constructor initialises everything at v = 0.)
        if (auto* w = model.subsystem_manager().find_subsystem("Wheel")) w->initialize(s);
    }

    // PI speed hold -> motor torque command [Nm]
    double speed_hold_torque(double v_ref) {
        const double m = p.drive.mass_kg, R = p.drive.wheel_radius_m;
        const double k = p.drive.gear_ratio * p.drive.drivetrain_eff / R;  // N per Nm
        const double wn = 0.8;  // rad/s closed-loop speed bandwidth
        const double e = v_ref - s.v_mps;
        integ += m * wn * wn * e * dt;
        const double F_ff = p.drive.drag_c * s.v_mps * std::fabs(s.v_mps) + p.drive.roll_c;
        double F = F_ff + 2.0 * m * wn * e + integ;
        double T = F / k;
        T = std::clamp(T, -p.drive.motor_torque_max_nm, p.drive.motor_torque_max_nm);
        return T;
    }

    void step(const sim::ActuatorCmd& cmd) { model.step(s, cmd, dt); }
};

inline sim::ActuatorCmd make_cmd(double torque_nm, double steer_deg, double brake_pct = 0.0) {
    sim::ActuatorCmd c;
    c.system_enable = true;
    c.gear_position = sim::GearPosition::FORWARD;
    c.drive_torque_cmd_nm = torque_nm;
    c.steer_cmd_deg = steer_deg;
    c.brake_cmd_pct = brake_pct;
    return c;
}

// ---------------------------------------------------------------------------
// Linear single-track (bicycle) theory using the plant's tyre constants and STATIC loads
// ---------------------------------------------------------------------------
struct Bicycle {
    double m, L, a, b, Iz, Cf, Cr, K;  // K = understeer gradient [rad/(m/s^2)]
    static Bicycle from(const plant::PlantModelParams& p, const PlantHardcodes& h = {}) {
        Bicycle B;
        B.m = p.drive.mass_kg;
        B.L = p.wheelbase_m;
        B.a = p.geometry.cg_to_front_m;
        B.b = B.L - B.a;
        B.Iz = p.geometry.yaw_inertia_kgm2;
        const double W = B.m * kG;
        const double Fzf = W * B.b / B.L / 2.0;  // per front wheel
        const double Fzr = W * B.a / B.L / 2.0;
        B.Cf = 2.0 * h.Cy_base * std::pow(Fzf / h.Fz_ref, h.load_exponent);
        B.Cr = 2.0 * h.Cy_base * std::pow(Fzr / h.Fz_ref, h.load_exponent);
        B.K = B.m / B.L * (B.b / B.Cf - B.a / B.Cr);
        return B;
    }
    double r_ss(double v, double delta) const { return v * delta / (L + K * v * v); }
    double R_ss(double v, double delta) const { return (L + K * v * v) / delta; }
    // d/dt [vy, r] under steering input delta (small-angle, constant v)
    void deriv(double v, double delta, double vy, double r, double& dvy, double& dr) const {
        const double Fyf = Cf * (delta - (vy + a * r) / v);
        const double Fyr = -Cr * (vy - b * r) / v;
        dvy = (Fyf + Fyr) / m - v * r;
        dr = (a * Fyf - b * Fyr) / Iz;
    }
};

}  // namespace hdv
