<p align="center">
  <img src="docs/img/logo.svg" width="190" alt="HDV Sim logo: a heavy-duty haul truck above CAN signal arcs">
</p>

<h1 align="center">HDV Sim</h1>

<p align="center">
  <a href="https://github.com/mtilocca/vehicle-Dynamics-Sim-Can/actions/workflows/cmake-CI-pipeline.yml"><img alt="CI" src="https://img.shields.io/github/actions/workflow/status/mtilocca/vehicle-Dynamics-Sim-Can/cmake-CI-pipeline.yml?logo=github&label=CI"></a>
  <a href="https://github.com/mtilocca/vehicle-Dynamics-Sim-Can/releases"><img alt="release" src="https://img.shields.io/github/v/release/mtilocca/vehicle-Dynamics-Sim-Can?label=release&color=orange"></a>
  <a href="https://mtilocca.github.io/vehicle-Dynamics-Sim-Can/"><img alt="docs" src="https://img.shields.io/badge/docs-MkDocs-2e7d32"></a>
  <a href="LICENSE"><img alt="license" src="https://img.shields.io/badge/license-Apache--2.0-0277bd"></a>
  <img alt="C++" src="https://img.shields.io/badge/C%2B%2B-17-d2691e">
  <br>
  <img alt="Zephyr" src="https://img.shields.io/badge/Zephyr-3.7-7b1fa2">
  <img alt="MCU" src="https://img.shields.io/badge/MCU-STM32H753ZI-0277bd">
  <img alt="CAN" src="https://img.shields.io/badge/CAN-FDCAN%20%C2%B7%20SocketCAN-558b2f">
  <img alt="plant" src="https://img.shields.io/badge/plant-3--DOF%20%C2%B7%20Dugoff-455a64">
  <br>
  <img alt="modes" src="https://img.shields.io/badge/modes-SIL%20%2B%20HIL-7b1fa2">
  <img alt="targets" src="https://img.shields.io/badge/targets-x86__64%20%C2%B7%20aarch64%20%C2%B7%20STM32H7-0277bd">
  <img alt="loop" src="https://img.shields.io/badge/loop-10%20ms%20hard--timed-558b2f">
  <img alt="model" src="https://img.shields.io/badge/model-verified%2C%20not%20validated-f9a825">
  <img alt="stage" src="https://img.shields.io/badge/stage-research%20preview-f9a825">
</p>

<p align="center"><b>An open plant simulator for heavy-duty electric vehicles, written once and run as Linux SIL and as a hard-timed HIL loop on an STM32, over CAN.</b></p>

HDV Sim simulates a 218 t electric mining haul truck (and a passenger EV) with a 3-DOF rigid-body model, Dugoff
tyres, per-wheel dynamics, a battery and five sensor models. The same plant sources build for Linux (software in
the loop, with InfluxDB telemetry and CSV logging) and for Zephyr on a NUCLEO-H753ZI, where a 10 ms thread
exchanges CAN frames with an external controller. The board also serves a dashboard and accepts signed OTA updates.
Think "a HIL plant that fits on a development board".

> [!NOTE]
> **Research preview.** The physics is *verified* (analytical cross-checks and an independent re-implementation),
> not *validated* against measured vehicle data, and the verification found open issues. See
> [Verification status](#verification-status). The web server has no TLS or login: use it on an isolated LAN only.

**Author:** Mario Tilocca &nbsp;·&nbsp; **[Full documentation →](https://mtilocca.github.io/vehicle-Dynamics-Sim-Can/)**

---

## Why HDV Sim

- **One plant, two targets.** The subsystem and tyre code is shared between the Linux build and the Zephyr firmware, so a controller can be tested in SIL and then against the board.
- **Deterministic loop.** The plant runs in a timer-driven 10 ms thread on the MCU; timing is measured on the target with the Cortex-M cycle counter (see [`docs/zephyr/E3_TIMING.md`](docs/zephyr/E3_TIMING.md)).
- **CAN-native.** Frames and signals come from one CAN map that generates the codec, the DBC and the firmware table.
- **Heavy-duty configuration.** A 218 t electric haul truck configuration ships next to a passenger EV.
- **Small and open.** It needs a development board and a Linux machine, with the source under Apache-2.0.

---

## Key Capabilities

- ✅ **3-DOF vehicle dynamics** — rigid-body vx / vy / yaw with centripetal coupling and load transfer
- ✅ **Dugoff tyre model** — combined-slip Fx/Fy with friction-circle saturation (quasi-static: no tyre relaxation lag)
- ✅ **Per-wheel rotational dynamics** — individual wheel ODE per corner
- ✅ **Low-speed kinematic fallback** — hard switch below 1 m/s (not a blend)
- ✅ **Gear selector via CAN** — Forward / Neutral / Reverse
- ✅ **5 sensor types** — Battery, Wheel Speed, IMU, GNSS, Radar with configurable noise models
- ✅ **CAN bus integration** — 7+ frames at 10–100 Hz
- ✅ **Real-time InfluxDB telemetry** — live time-series logging
- ✅ **ML-ready CSV output** — 90+ columns, ground truth + measurements + tyre state
- ✅ **Visitor pattern architecture** — priority-ordered subsystem execution
- ✅ **HIL — Zephyr RTOS on STM32H753ZI** — deterministic 10 ms plant loop on real hardware
- ✅ **Web UI + OTA** — TypeScript/Vite dashboard served over plain HTTP by the board, signed-image OTA updates

---

## Verification status

The physics is **verified** (analytical cross-checks and an independent Python re-implementation of the
documented equations; see [`experiments/REPORT_E1.md`](experiments/REPORT_E1.md), reproduce with
`bash experiments/run_e1.sh`). It is **not yet validated** against measured vehicle data, and the report
lists known discrepancies between the documentation and the code.

---

## Quick Start

```bash
# Dependencies (Ubuntu)
sudo apt-get install -y cmake pkg-config libyaml-cpp-dev liblua5.4-dev libcurl4-openssl-dev

# Build
cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j$(nproc)

# Run open-loop simulation
./build/src/sim/sim_main

# Run with InfluxDB telemetry
./scripts/run_closed_loop_influx.sh
```

---

## Repository Layout

```
src/           # Shared C++ plant, sensors, CAN, sim
zephyr/        # Zephyr RTOS HIL port (STM32H753ZI)
webui/         # TypeScript + Vite dashboard, embedded in the firmware
scripts/       # Build and run helper scripts
config/        # Vehicle YAML configuration
tools/         # Analysis and CAN utilities
docs/          # Source documentation (MkDocs)
```

---

## Roadmap

### Completed
- [x] 3-DOF plant model with Dugoff tyres, load transfer, per-wheel dynamics
- [x] Closed-loop Go controller (CAN-connected, separate repository)
- [x] 5-sensor simulation suite with ML-ready CSV logging
- [x] Real-time InfluxDB + Grafana telemetry
- [x] Hardware-in-the-Loop — Zephyr RTOS port on STM32H753ZI
- [x] HTTP web UI (TypeScript/Vite, no login) and MCUboot OTA updates

### Next
- [ ] WebSocket telemetry/command channel for the web UI
- [ ] DDS closed-loop control (Fast-DDS / CycloneDDS)
- [ ] ROS2 integration for sensor fusion nodes
- [ ] Full 6-DOF dynamics (roll, pitch, heave)
- [ ] Multi-vehicle simulation
