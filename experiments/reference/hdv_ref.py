"""
Independent reference implementation of the 3-DOF + Dugoff + per-wheel dynamics model.

INDEPENDENCE: written from the equations in
    docs/3DOF_Vehicle_Dynamics_Implementation.tex   (rigid body, wheel kinematics, rotation,
                                                       yaw moment, load transfer)
    docs/Vehicle Dynamics, Battery, and Sensor Models (Dugoff ... ).tex  (slip, Dugoff, wheel)
    docs/VEHICLE_DYNAMICS.md                          (drivetrain, power limit, Ackermann)
and NOT copied from the C++ plant.  Where the documents contradict each other or contradict
basic mechanics, the physically consistent reading is used and the choice is listed in
DISCREPANCIES below (and in experiments/REPORT_E1.md).  Parameters are read from the same
YAML files the simulator uses.

Integration: continuous-time ODE integrated with classical RK4 (sub-stepped), inputs held
constant over each 10 ms plant step (zero-order hold of the logged inputs).  This is a
different numerical scheme from the plant's explicit Euler, on purpose.

State vector: [x, y, psi, vx, vy, r, w_fl, w_fr, w_rl, w_rr]
"""
from __future__ import annotations

import dataclasses
import math
from typing import Dict, List

import numpy as np
import yaml

G = 9.81

# Plant struct defaults for keys that performance_ev.yaml does not provide.  These are PARAMETER
# values (not equations); they are what the simulator falls back to when a key is absent.
DEFAULTS_WHEN_YAML_SILENT = dict(
    cg_height_m=0.5,
    cg_to_front_axle_m=1.4,
    yaw_inertia_kgm2=5000.0,
    mu_peak=0.72,
    Cx_base=280000.0,
    Cy_base=220000.0,
    Fz_ref=800000.0,
    load_exponent=0.5,
    sigma_x_max=0.95,
    sigma_y_max=0.50,
    v_min=0.5,
    wheel_inertia=1000.0,
    brake_bias_front=0.40,
)


@dataclasses.dataclass
class Params:
    m: float
    L: float
    track: float
    R: float
    h: float
    a: float          # CG -> front axle
    Iz: float
    Iw: float
    drag_c: float
    roll_c: float
    N: float          # gear ratio
    eta: float        # drivetrain efficiency
    P_max: float      # W
    T_max: float      # Nm (motor)
    brake_max: float  # Nm (total vehicle)
    brake_bias: float
    v_eps: float
    Cx: float
    Cy: float
    Fz_ref: float
    expo: float
    mu: float
    sx_max: float
    sy_max: float
    v_min: float
    soc_cap_J: float = 0.0
    defaulted: List[str] = dataclasses.field(default_factory=list)

    @property
    def b(self) -> float:
        return self.L - self.a


def load_params(yaml_path: str, cg_scale=1.0, mu_scale=1.0, iz_scale=1.0) -> Params:
    with open(yaml_path) as f:
        y = yaml.safe_load(f)
    veh = y["vehicle"]
    geo, dt, br = veh["geometry"], veh["drivetrain"], veh["brakes"]
    res, lim = veh["resistance"], veh["limits"]
    tires = y.get("tires", {})
    defaulted: List[str] = []

    def pick(d, key, dflt_key):
        if d is not None and key in d:
            return float(d[key])
        defaulted.append(dflt_key)
        return float(DEFAULTS_WHEN_YAML_SILENT[dflt_key])

    slip = tires.get("slip_stiffness", None)
    limits = tires.get("slip_limits", None)
    surf = tires.get("surface", None)
    wheels = y.get("wheels", None)
    p = Params(
        m=float(geo["mass_kg"]), L=float(geo["wheelbase_m"]), track=float(geo["track_width_m"]),
        R=float(geo["wheel_radius_m"]),
        h=pick(geo, "cg_height_m", "cg_height_m") * cg_scale,
        a=pick(geo, "cg_to_front_axle_m", "cg_to_front_axle_m"),
        Iz=pick(geo, "yaw_inertia_kgm2", "yaw_inertia_kgm2") * iz_scale,
        Iw=pick(wheels, "inertia_kgm2", "wheel_inertia"),
        drag_c=float(res["drag_coefficient"]), roll_c=float(res["rolling_resistance"]),
        N=float(dt["gear_ratio"]), eta=float(dt["efficiency"]),
        P_max=float(dt["motor_power_max_w"]), T_max=float(dt["motor_torque_max_nm"]),
        brake_max=float(br["brake_torque_max_nm"]),
        brake_bias=DEFAULTS_WHEN_YAML_SILENT["brake_bias_front"],  # not in YAML; docs: 0.40
        v_eps=float(lim["v_stop_eps"]),
        Cx=pick(slip, "Cx_base", "Cx_base"), Cy=pick(slip, "Cy_base", "Cy_base"),
        Fz_ref=pick(slip, "Fz_ref", "Fz_ref"), expo=pick(slip, "load_exponent", "load_exponent"),
        mu=pick(surf, "mu_peak", "mu_peak") * mu_scale,
        sx_max=pick(limits, "sigma_x_max", "sigma_x_max"),
        sy_max=pick(limits, "sigma_y_max", "sigma_y_max"),
        v_min=pick(limits, "v_min_for_slip_calc", "v_min"),
        defaulted=defaulted,
    )
    return p


# --------------------------------------------------------------------------------------------
# Documented equations
# --------------------------------------------------------------------------------------------
# Variants for the documented-vs-code discrepancies (see REPORT_E1.md section 4).
DEFAULT_VARIANT = dict(
    sigma_denominator="docs",   # docs: max(|Vx|,|wR|,vmin)   code: max(|Vx|,vmin)
    load_transfer="physical",   # tex 3DOF eq: +-m*ay*h/w on EVERY wheel (2x total); physical: half per wheel
    tyre_scaling="yaml",        # yaml: (Fz/Fz_ref)^expo with YAML values; "tex": linear, Fz_ref=100 kN
)


def static_loads(p: Params):
    W = p.m * G
    Ff = 0.5 * W * p.b / p.L
    Fr = 0.5 * W * p.a / p.L
    return Ff, Ff, Fr, Fr


def normal_loads(p: Params, ax: float, ay: float, variant) -> np.ndarray:
    """ax: body longitudinal acceleration, ay: inertial lateral acceleration (sum Fy / m).
    Longitudinal: acceleration unloads the front axle by m*ax*h/L (total over the axle).
    Lateral: left side unloads, right side loads in a left turn (ay > 0)."""
    W = p.m * G
    d_long = p.m * ax * p.h / p.L
    d_lat_total = p.m * ay * p.h / p.track           # total lateral transfer of the vehicle
    if variant["load_transfer"] == "tex":
        d_lat_wheel = d_lat_total                    # tex: -+m ay h/w added to each wheel
    else:
        d_lat_wheel = 0.5 * d_lat_total              # shared by the two axles
    Fz_fl = 0.5 * (W * p.b / p.L - d_long) - d_lat_wheel
    Fz_fr = 0.5 * (W * p.b / p.L - d_long) + d_lat_wheel
    Fz_rl = 0.5 * (W * p.a / p.L + d_long) - d_lat_wheel
    Fz_rr = 0.5 * (W * p.a / p.L + d_long) + d_lat_wheel
    return np.maximum(np.array([Fz_fl, Fz_fr, Fz_rl, Fz_rr]), 100.0)  # lift-off floor


def dugoff(p: Params, omega, Vx, Vy, Fz, variant):
    """Wheel-frame forces (Fx, Fy) from Dugoff.  Forces oppose slip; Fx has the sign of sigma_x
    (drive force for wheel faster than ground).  See DISCREPANCIES D1 for the tex sign."""
    wR = omega * p.R
    if variant["sigma_denominator"] == "docs":
        den = max(abs(Vx), abs(wR), p.v_min)
    else:
        den = max(abs(Vx), p.v_min)
    sx = float(np.clip((wR - Vx) / den, -p.sx_max, p.sx_max))
    sy = float(np.clip(Vy / max(abs(Vx), p.v_min), -p.sy_max, p.sy_max))
    if variant["tyre_scaling"] == "tex":
        scale = Fz / 100000.0
    else:
        scale = (Fz / p.Fz_ref) ** p.expo
    Cx, Cy = p.Cx * scale, p.Cy * scale
    S = math.hypot(Cx * sx, Cy * sy)
    lam = p.mu * Fz / (2.0 * max(S, 1e-6))
    f = 1.0 if lam >= 1.0 else (2.0 - lam) * lam
    return Cx * sx * f, -Cy * sy * f


def ackermann_docs(delta: float, L: float, W: float):
    """docs/VEHICLE_DYNAMICS.md: left turn (delta>0): FL inner (larger angle), FR outer."""
    if abs(delta) < 1e-6:
        return 0.0, 0.0
    R = L / math.tan(delta)
    # R>0 left turn; inner wheel has radius R - W/2
    d_fl = math.atan(L / (R - W / 2.0))
    d_fr = math.atan(L / (R + W / 2.0))
    return d_fl, d_fr


class Vehicle:
    def __init__(self, p: Params, variant=None):
        self.p = p
        self.v = dict(DEFAULT_VARIANT)
        if variant:
            self.v.update(variant)
        self.xf = p.a
        self.xr = -p.b
        self.pos = [(self.xf, +p.track / 2), (self.xf, -p.track / 2),
                    (self.xr, +p.track / 2), (self.xr, -p.track / 2)]

    # ---- drivetrain -----------------------------------------------------------------
    def wheel_torques(self, T_cmd, brake_pct, vx, omega):
        p = self.p
        T = float(np.clip(T_cmd, -p.T_max, p.T_max))
        tau_w = T * p.N * p.eta
        om_w = max(abs(vx), p.v_eps) / p.R                    # docs: P_max / omega, floored
        tau_lim = p.P_max / om_w
        tau_w = float(np.clip(tau_w, -tau_lim, tau_lim))
        drive = np.array([0.0, 0.0, 0.5 * tau_w, 0.5 * tau_w])   # RWD, open 50/50 (docs)
        Tb = brake_pct / 100.0 * p.brake_max
        brake = np.array([p.brake_bias * Tb / 2, p.brake_bias * Tb / 2,
                          (1 - p.brake_bias) * Tb / 2, (1 - p.brake_bias) * Tb / 2])
        brake = brake * np.sign(omega)       # brake torque opposes wheel rotation
        return drive, brake

    # ---- forces ---------------------------------------------------------------------
    def forces(self, s, deltas, Fz):
        """Per-wheel vehicle-frame forces (Fx, Fy) and wheel-frame Fx for the wheel equation."""
        p = self.p
        vx, vy, r = s[3], s[4], s[5]
        om = s[6:10]
        Fx_v = np.zeros(4); Fy_v = np.zeros(4); Fx_w = np.zeros(4)
        for i, (xi, yi) in enumerate(self.pos):
            vxi = vx - r * yi
            vyi = vy + r * xi
            d = deltas[i]
            c, sn = math.cos(d), math.sin(d)
            vxw = c * vxi + sn * vyi
            vyw = -sn * vxi + c * vyi
            fx, fy = dugoff(p, om[i], vxw, vyw, Fz[i], self.v)
            Fx_w[i] = fx
            Fx_v[i] = fx * c - fy * sn
            Fy_v[i] = fx * sn + fy * c
        return Fx_v, Fy_v, Fx_w

    def deriv(self, s, u):
        p = self.p
        T_cmd, brake_pct, deltas = u
        vx, vy, r, psi = s[3], s[4], s[5], s[2]
        om = s[6:10]
        drive, brake = self.wheel_torques(T_cmd, brake_pct, vx, om)
        # load transfer is an algebraic loop (Fz -> F -> accel -> Fz): fixed-point iteration
        ax = ay = 0.0
        for _ in range(3):
            Fz = normal_loads(p, ax, ay, self.v)
            Fx_v, Fy_v, Fx_w = self.forces(s, deltas, Fz)
            drag = p.drag_c * vx * abs(vx)
            roll = p.roll_c * np.sign(vx)
            ax = (Fx_v.sum() - drag - roll) / p.m + vy * r
            ay = Fy_v.sum() / p.m
        Mz = 0.0
        for i, (xi, yi) in enumerate(self.pos):
            Mz += xi * Fy_v[i] - yi * Fx_v[i]
        dvx = ax                                       # = F/m + vy*r
        dvy = Fy_v.sum() / p.m - vx * r
        dr = Mz / p.Iz
        dom = (drive - brake - Fx_w * p.R) / p.Iw
        dx = vx * math.cos(psi) - vy * math.sin(psi)
        dy = vx * math.sin(psi) + vy * math.cos(psi)
        return np.concatenate([[dx, dy, r, dvx, dvy, dr], dom])

    # ---- integration ------------------------------------------------------------------
    def step_rk4(self, s, u, dt, n_sub=2):
        h = dt / n_sub
        for _ in range(n_sub):
            k1 = self.deriv(s, u)
            k2 = self.deriv(s + 0.5 * h * k1, u)
            k3 = self.deriv(s + 0.5 * h * k2, u)
            k4 = self.deriv(s + h * k3, u)
            s = s + h / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)
        return s

    def step_euler(self, s, u, dt):
        return s + dt * self.deriv(s, u)

    def replay(self, s0, T_cmd, brake_pct, d_fl, d_fr, dt, scheme="rk4", n_sub=2):
        """Replay logged inputs.  Row i of the inputs is applied during step i."""
        n = len(T_cmd)
        out = np.zeros((n, len(s0)))
        s = np.array(s0, dtype=float)
        for i in range(n):
            u = (T_cmd[i], brake_pct[i], (d_fl[i], d_fr[i], 0.0, 0.0))
            s = self.step_rk4(s, u, dt, n_sub) if scheme == "rk4" else self.step_euler(s, u, dt)
            out[i] = s
        return out


# --------------------------------------------------------------------------------------------
# Documented-vs-code discrepancies found while writing this file.
# Caveat on independence: the same engineer had already read the C++ before writing this file.
# The equations above are taken from the documents; the C++ was used only to (a) fill constants
# the documents do not give (brake bias, YAML-silent defaults) and (b) list the differences below.
# --------------------------------------------------------------------------------------------
DISCREPANCIES: Dict[str, str] = {
    "D1": "3DOF tex eq. fx_formula: Fx = -g_dir*Cx*sigma_x*f(lambda) and the text 'sigma_x>0 -> Fx<0 "
          "(brakes vehicle)'.  With Iw*dw/dt = tau - Fx*R this is positive feedback on wheel spin "
          "and contradicts the same document's sigma_x definition.  Code (tyre_dugoff.cpp) uses "
          "Fx = +Cx*sigma_x*f with no gear_dir factor; reference follows the code/physics sign.",
    "D2": "sigma_x denominator: tex = max(|Vx|,|wR|,vmin); code (tyre_dugoff.cpp) = max(|Vx|,vmin). "
          "Differs whenever the wheel is faster than the ground (traction).  Reference default = tex; "
          "'code' variant available.",
    "D3": "Slip stiffness scaling: Dugoff tex = linear Cx*Fz/Fz_ref with Fz_ref = 100 kN; YAML + code = "
          "(Fz/Fz_ref)^0.5 with Fz_ref = 800 kN.  Reference default = YAML ('tex' variant available). "
          "This is a ~7x difference in cornering stiffness at the truck's wheel loads.",
    "D4": "Lateral load transfer: 3DOF tex adds -+m*ay*h/w to EVERY wheel (total transfer 2x); code "
          "shares m*ay*h/w between the two axles (physical).  Longitudinal tex sign (+ on front for "
          "positive ax) is opposite to code (acceleration unloads the front).  Reference = physical.",
    "D5": "Ackermann: VEHICLE_DYNAMICS.md says delta>0 is a LEFT turn with FL inner (larger angle). "
          "steer_plant.cpp uses R_FL = R+W/2 (comment: 'right turn') so for delta>0 FL is OUTER: the "
          "inner wheel turns LESS (anti-Ackermann).  Verified in the logged delta_fl/delta_fr.",
    "D6": "Below 1 m/s the plant switches (hard, not 'smooth blending') to Fx = tau/R, Fy = 0 with no "
          "friction limit; undocumented in the tex files.  Comparisons are restricted to v > 1.5 m/s.",
    "D7": "Plant clamps |vy| <= 2 m/s and damps vy, r near standstill; not in the equations.",
    "D8": "Plant evaluates load transfer with the previous step's a_long and sum(Fy)/m (explicit "
          "lag); reference solves the algebraic loop.",
    "D9": "Wheel inertia: Dugoff tex table lists Iw = 800 (front) / 1200 (rear) kg m^2; code and YAML "
          "use 1000 for all wheels (and plant_model.cpp hard-codes it for every vehicle).",
}
