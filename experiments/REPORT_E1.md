# E1 report: host-side verification of the 3-DOF + Dugoff plant

Scope: the C++ plant that runs as Linux SIL and (same sources) on the STM32/Zephyr target. Host only, no hardware.
Terminology: **verified** = self-consistency and cross-checks (theory, independent re-implementation). **Validated** = compared with measured data. Nothing here is validated; no measured data exists yet.
Every number was produced by `bash experiments/run_e1.sh` (artefacts in `experiments/out/`, git-ignored) or `ctest` in `build-agentA/`. Run date 2026-11-10, Release build, GCC, Linux, dt = 10 ms unless stated.

## 1. Headline
* The plant agrees with closed-form single-track theory (truck: steady yaw rate within 0.3 %, step-steer transient within 0.2 % of the steady value) and with an independent Python implementation of the documented equations (truck steering manoeuvres: all vehicle states within 0.18 % of peak; EV within 1.1 %; wheel speeds under traction within 2.7 % because of D2).
* Not yet physically credible. Verification exposed about 20 findings (section 5). Most serious: YAML is not loaded by the simulator (F1); tyre parameters are very soft and the lateral friction limit is never reached, so mu has zero effect on cornering (F11, 3.4); the wheel-slip loop is numerically unstable at 10 ms below about 4 to 5 m/s (F9); the battery model ignores slip energy, discharge efficiency and the motor power limit (F6, F8, F10); Ackermann is inverted (F12); docs and code disagree in 9 places (section 4).
* The only failures in the repo's own suite are 2 existing tests (F0/F16). All failures found by the new tests are kept as disabled `KnownFail_*` tests with numbers; no tolerance was loosened.

## 2. What was run
| Item | Where | Command |
|---|---|---|
| Analytical tests (both configs) | `test/test_plant_analytical.cpp`, `test/support/hdv_support.hpp` | `ctest -R Analytical` in `build-agentA` |
| Known-fail demos | same, `DISABLED_KnownFail_*` | `build-agentA/test/test_plant_analytical --gtest_also_run_disabled_tests --gtest_filter='*KnownFail*'` |
| Scenario runner | `tools/e1_runner/e1_runner.cpp` (target `e1_runner`) | via `run_e1.sh` |
| Independent reference | `experiments/reference/hdv_ref.py`, `compare.py` | via `run_e1.sh` |
| Sensitivity / integrator / EV inertia attribution / CAN scaling | `experiments/{sensitivity,integrator_check,ev_inertia_attribution,can_scaling_check}.py` | via `run_e1.sh` |

Reproduce: `bash experiments/run_e1.sh` (~2 min; `--quick` skips the Python reference). It configures `build-agentA` with `-DCMAKE_CXX_FLAGS=-DLOG_DBG=LOG_DEBUG` (F0). Needs python3 with numpy, scipy, matplotlib, pyyaml (nothing is installed). Outputs: `reference_errors.csv`, `test_metrics.csv`, `sensitivity.csv/.png`, `integrator_*.csv/.png`, `can_scaling_*.csv`, `ackermann_check.csv`, `ev_inertia_attribution.csv`, one PNG per scenario, `summary.csv`. Determinism: plant has no randomness; `summary.csv` records `deterministic_rerun_identical=True`. Sensor seeds default to random (F20), so full SIL CSVs with sensor columns are not bit-reproducible; the harness bypasses sensors.
Configs: `heavy_truck.yaml` (218 t) and `performance_ev.yaml` (2.2 t); speed held by a PI controller on motor torque. `performance_ev.yaml` has no CG height/position, yaw inertia, tyres, wheel inertia or steering, so plant struct defaults apply (CG 0.5 m high, 1.4 m from front axle, Iz 5000 kg m^2, mu 0.72, truck's hard-coded tyre and wheel constants): EV results describe "the plant with defaults" (F2).

## 3. Results
### 3.1 Analytical tests (11 pass, 1 skipped, 12 disabled known-fail; tolerances fixed a priori)
| Test | Check and tolerance (reason) | heavy_truck | performance_ev |
|---|---|---|---|
| SteadyStateCorneringMatchesBicycleTheory | r_ss, R, implied steer within 3 %; sum Fy/m = vx r within 1 %; arc/heading 1 % (neglected: load-transfer stiffness change, Ackermann split, per-wheel vx, Euler lag) | pass; r error -0.09 % (1 deg), -0.30 % (3 deg); K_us 0.0615 vs 0.0609 rad/(m/s^2) | pass; -0.16 %, -0.19 %; K_us 0.00169 vs 0.00165 |
| FrictionCircleBoundTyreLevel (200k fixed-seed points) | hypot(Fx,Fy) <= mu Fz (1e-9) | pass; max 0.942 | pass; 0.994 |
| FrictionCircleBoundVehicleLevel (steer 30 deg, brake 100 %, throttle; v >= 1 m/s) | per wheel per step; sum Fz = m g | pass; 4000 samples, max 0.685, sum Fz err 2e-16 | pass; 0.967 |
| EnergyBalanceAcceleration | (a) tau.omega input = dKE_veh + dKE_wheels + W_res + W_slip within 0.5 % (Euler exact under trapezoid quadrature); (b) battery energy from SOC = reported motor energy within 1 % | pass; identity error 5e-7 | pass; 2e-7 |
| EnergyBalanceRegenCoast | stored = regen_efficiency_active x motor-shaft energy (1 %); stored < removed (2nd law) | pass; 0.65; stored/removed 0.76 | pass; 0.85; 0.90 |
| StepSteerYawRateMatchesLinearModel | RMS <= 5 %, peak <= 8 % of r_ss vs linearised bicycle driven by the actual rate-limited steer | pass; RMS 0.13 %, peak 0.16 % | skipped (F3): RMS 10.8 %, peak 25.6 % |

### 3.2 Known failures (disabled tests)
| Test | Expectation | Measured |
|---|---|---|
| FrictionCircleBelowKinematicThreshold (F5) | |F| <= mu Fz below 1 m/s | truck 3.14x, EV 4.49x |
| BatteryDischargeEfficiencyApplied (F6) | docs: P_batt = P_motor/eta_dis | E_batt/expected = 0.93 (truck), 0.96 (EV) = exactly eta_dis missing |
| BatteryEnergyMatchesWheelMechanicalInput (F10) | eta x E_batt = tau.omega energy | 0.781 truck (slip 21.8 % of input), 0.958 EV (3.3 %) |
| BrakePedalRegeneratesEnergy (F7) | docs: braking raises SOC | delta SOC 0.000 % |
| BatteryPowerRespectsMotorPowerLimit (F8) | motor power <= limit | truck 19 282 kW vs 2013 kW (9.6x); EV passes (470 vs 750) |
| StepSteerYawRate, EV (F3) | as 3.1 | RMS 10.8 %, peak 25.6 % |

EV attribution: replaying logged inputs through the independent reference with wheel inertia 1000/100/10/1 kg m^2 gives RMS error vs the linear model of 12.9/3.0/0.44/0.26 % of r_ss. The hard-coded Iw = 1000 (wheel-slip time constant 3.8 s at 12 m/s) is the cause.

### 3.3 Independent reference vs C++ plant (RMS / max abs; max as % of peak; windows v > 1.5 m/s, truck braking v > 4 m/s)
| Scenario | vx [m/s] | vy [m/s] | yaw rate [rad/s] | x,y max [m] |
|---|---|---|---|---|
| truck step steer 2 deg, 7 m/s | 1.5e-5/1.7e-4 | 8.5e-5/2.0e-4 (0.08 %) | 4.7e-6/9.7e-6 (0.04 %) | 0.033, 0.074 |
| truck step steer 10 deg | 2.6e-4/5.3e-4 | 4.6e-4/9.7e-4 (0.08 %) | 2.4e-5/4.8e-5 (0.04 %) | 0.20, 0.098 |
| truck const. radius 60 m, 6 m/s | 1.2e-4/2.2e-4 | 3.0e-4/7.0e-4 (0.13 %) | 2.1e-5/3.8e-5 (0.04 %) | 0.13, 0.082 |
| truck brake 100 %, 8 m/s (v > 4) | 5.3e-5/1.8e-3 (0.02 %) | n/a | n/a | 0.020 |
| truck accel 0.5 m/s^2 | 2.3e-3/2.9e-3 | n/a | n/a | 0.047; rear wheel-speed RMS 0.48 rad/s (D2) |
| EV step steer 2 deg, 12 m/s | 1.7e-4/2.8e-4 | 3.1e-4/1.9e-3 (0.56 %) | 1.1e-4/6.6e-4 (0.52 %) | 0.13, 0.15 |
| EV const. radius 60 m, 10 m/s | 2.3e-4/4.8e-4 | 3.2e-4/2.3e-3 (1.05 %) | 1.5e-4/9.7e-4 (0.60 %) | 0.16, 0.13 |
| EV brake 60 %, 14 m/s | 1.9e-4/5.8e-4 | n/a | n/a | 0.006 |

Variants on the same C++ logs: code's sigma_x denominator (D2) cuts truck-accel rear wheel-speed RMS from 0.483 to 0.016 rad/s; the Dugoff document's tyre scaling (D3) breaks the 10 deg response (yaw-rate RMS 0.070 rad/s = 54 % of peak, x error up to 111 m); the 3DOF document's lateral transfer (D4) changes yaw rate by up to 0.43 %. Independence caveat: written from the documents by an author who had already read the C++; C++ used only for constants the documents omit (brake bias 0.40, YAML-silent defaults) and to list differences.

### 3.4 Sensitivity (truck, 10 deg step steer at 7 m/s)
Baseline: r_ss 0.1277 rad/s, a_y 0.894 m/s^2, vy -1.17 m/s (clamp 2), 63 % rise 5.74 s, peak Fy/(mu Fz) 0.14.
| Parameter | change | steady yaw rate | steady lateral accel | rise time |
|---|---|---|---|---|
| CG height | -20/-10/+10/+20 % | +0.117/+0.058/-0.056/-0.110 % | same | +0.17/0/-0.17/-0.17 % |
| tyre mu | -20..+20 % | 0.000 % (identical to 15 digits) | 0.000 % | 0.000 % |
| yaw inertia | -20/-10/+10/+20 % | +0.002/+0.002/-0.005/-0.016 % | +0.004..-0.023 % | -19.7/-9.9/+9.9/+19.7 % |
Mu has no effect because the Dugoff limit is never reached laterally (F11); a mu study needs a longitudinal-saturation manoeuvre.

### 3.5 Integrator and tyre time constants
* Tyre relaxation time constant: none. Tyre forces are algebraic in slip; relaxation length is 0 by construction.
* Wheel-slip loop tau_w = Iw v/(Cx(Fz) R^2): truck at 7 m/s 7.5 ms (front), 9.2 ms (rear). Forward Euler is stable only if dt < 2 tau_w, so at 10 ms the loop is unstable below 4.67 m/s (front) and 3.81 m/s (rear). Bicycle poles at 7 m/s: -0.224 and -0.364 1/s; EV at 12 m/s: -2.69 +- 0.76j 1/s, wheel time constant 3.8 s.
* Measured stability limit matches theory (truck, straight line): at dt = 10 ms tyre-force excursions of 220 to 270 kN for v0 <= 4.5 m/s (front) and <= 3.5 m/s (rear), clean from 5 m/s; dt = 1 ms is clean from 1.5 m/s. The kinematic fallback only covers v < 1 m/s (F9).
* Accuracy at 10 ms vs 0.5 ms (step steer): truck max error 0.22 % of peak (yaw rate), 0.35 % (vy), 0.16 % (y), first order in dt; EV 3.8 %, 2.1 %, 0.38 %. The "dt < 67 ms" bound in `VEHICLE_DYNAMICS.md` is not the binding limit.
* 10 ms is adequate for cornering at >= 5 m/s; not for launch/stop-and-go (< ~4.7 m/s).

### 3.6 CAN scaling (read-only; CSV and DBC agree)
* Torque command: +-300 000 Nm (10 Nm/bit) vs truck limit 145 000 Nm (2.07x, ok). Stale comments in `actuator_cmd.hpp` and the `sim_app.cpp` fallback still say +-4000 Nm. A +-4000 Nm controller uses 2.8 % of the motor limit: 53.4 kN, about 0.20 m/s^2 net before drag. For the EV the range is 211x the limit; the map is truck-specific.
* Negative torque in REVERSE drives forward (F16).
* `wheel_radius_mm` default 1950 vs YAML 1930. `gear_ratio`, `drivetrain_eff_pct`, `wheelbase_mm`, `track_width_mm` defaults match the truck.
* `gnss_alt_m` max 8000 not representable (covers -4276.8..2276.7); `brake_temp_c` max 300 not representable (215); `motor_speed_rpm` unsigned, EV max 20 879 > 20 000; `brake_force_kn` comment "180kN max" is the Nm figure (max force 93.3 kN).
* `wheel_*_rps` declared rad/s, range +-300 (33x the 9.2 rad/s maximum); sensor chain feeds rev/s but quantises with a rad/s quantum (F15).
* F8 pushes signals out of range: motor power 19 282 kW (range +-3000), battery current about 16 kA (range +-3000 A); the packer casts to int16 without saturation.

## 4. Documentation vs code
| ID | Document | Code | Effect |
|---|---|---|---|
| D1 | 3DOF tex: Fx = -g_dir Cx sigma_x f | Fx = +Cx sigma_x f | doc sign is positive feedback; code physical |
| D2 | sigma_x denominator max(|Vx|,|wR|,vmin) | max(|Vx|,vmin) | wheel speed differs 0.48 rad/s RMS under traction |
| D3 | Dugoff tex: linear in Fz, Fz_ref 100 kN | (Fz/Fz_ref)^0.5, 800 kN | ~7x cornering stiffness |
| D4 | 3DOF tex: lateral transfer on every wheel (2x), wrong long. sign | physical | doc wrong |
| D5 | left turn: FL inner, larger angle | inner wheel turns less | anti-Ackermann (10 deg: doc FL 11.09/FR 9.10 deg, plant FL 9.10/FR 11.09 deg) |
| D6 | "smooth blending at low speed" | hard switch at 1 m/s, no friction limit | F5; README corrected |
| D7 | none | |vy| <= 2 m/s clamp, standstill damping | undocumented; clamp not reached (peak 1.17 m/s) |
| D8 | instantaneous load transfer | previous-step a_x, sum Fy/m | negligible at 10 ms |
| D9 | Iw 800 front / 1200 rear | 1000 everywhere, hard-coded | F3 |
Also: `VEHICLE_DYNAMICS.md` still describes the kinematic layer (steer rate 200 vs 45 deg/s; v_end 30 vs 25 m/s; constant 400 V). The sensor table in `docs/index.md`/`SENSOR_SYSTEM.md` was not reproduced; configured sigmas in `sim_app.cpp` differ from its "Spec" column (SOC 0.5 vs 0.2 %, current 0.2 vs 1.0 A, gyro 0.1 rad/s vs 0.1 deg/s, wheel 0.5 % vs 0.5 rad/s).

## 5. Findings
F0 host build break (`LOG_DBG`), plus 2 existing failing tests (`PlantReverse.ReverseAcceleration/ReverseSteering`, see F16). F1 `VehicleConfig::load` ignores its argument; `--vehicle` does nothing; `performance_ev.yaml` is never used. F2 EV YAML incomplete. F3 hard-coded wheel inertia, tyre constants, slip limits, omega clamp [-10, 50] rad/s (EV limited to 18.4 m/s), mu_slide = 0.9 mu. F4 `sim_main` open-loop leaves commands zero; documented `config/scenarios/*.json` and `sim_plotter.py` do not exist. F5 no friction limit below 1 m/s. F6 battery efficiency not applied. F7 pedal braking never charges the battery (coast regen constants 3 %, 15 m/s hard-coded). F8 battery draw uses unclamped motor torque (19.3 MW vs 2.013 MW). F9 wheel-slip loop unstable at 10 ms below 3.8 to 4.7 m/s. F10 slip power not paid by battery (22 % truck). F11 tyre stiffness plausibility (rule of thumb, needs a source): Cy/Fz about 0.31 /rad, Cx/Fz about 0.39 per unit slip, far below typical tyre values; consequences measured: 22 % slip loss at 0.5 m/s^2, understeer gradient 0.061 rad/(m/s^2) (~34 deg/g), sigma_y clamp keeps Fy <= 0.29 mu Fz so the friction saturation is unreachable laterally. F12 Ackermann inverted. F13 static load 60 % front although comments say "rear-heavy". F15 wheel sensor units (rev/s vs rad/s quantum: 0.131 instead of 0.0208 rev/s). F16 gear direction multiplies commanded torque (negative torque in REVERSE drives forward); two repo tests encode the opposite. F19 max pedal braking 93 kN = 0.43 m/s^2 for 218 t (brake torque used as vehicle total although header says per axle). F20 sensor seeds default random.

## 6. Unverified
Everything against measured data (tyres, friction, brakes, losses, battery); the parameters themselves look implausible (F11, F19). Combined slip near the friction limit (never reached laterally). Reverse, low-speed (< 5 m/s), standstill damping, cusp manoeuvres. Zephyr-target equivalence with the host build (Agent B). The reference shares the author's reading of the code; a second reviewer should check it against the tex files. Sensor models (RMSE table not reproduced), CAN codec timing, the controller side of the CAN map (the +-4000 Nm figure comes from the brief; the controller repo was not inspected). Performance placeholders in `VEHICLE_DYNAMICS.md` (0 to v_max, top speed, turning radius, braking distance, energy per km) are not generated yet.

## 7. Files
Created: `experiments/` (run_e1.sh, run_e1.py, e1_common.py, sensitivity.py, integrator_check.py, ev_inertia_attribution.py, can_scaling_check.py, reference/hdv_ref.py, reference/compare.py, .gitignore), `test/test_plant_analytical.cpp`, `test/support/hdv_support.hpp`, `tools/e1_runner/e1_runner.cpp`. Edited: `test/CMakeLists.txt`, `README.md`, `docs/index.md`, `docs/SENSOR_SYSTEM.md`, `docs/VEHICLE_DYNAMICS.md`, `docs/models_overview.md`. No `src/` changes.
