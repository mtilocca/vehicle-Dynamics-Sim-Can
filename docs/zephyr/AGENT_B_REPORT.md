# Agent B report: E3 timing prep, E2 board replay, CAN rig, controller repo, hygiene

Nothing below was flashed or run on the board. All changes are uncommitted.
Statements marked "not run" were not executed in this sandbox.

## 1. Files

Project A (`vehicle-Dynamics-Sim-Can`), new:
`zephyr/src/plant/plant_timing.{hpp,cpp}`, `zephyr/src/plant/replay.{hpp,cpp}`,
`zephyr/e2_e3.conf`, `tools/e2/{diff_states.py,gen_scenario_inc.py,extract_board_log.py,scenarios/demo_step_steer.csv}`,
`scripts/can_bringup.sh`, `docs/zephyr/{E2_REPLAY.md,E3_TIMING.md,CAN_RIG.md,AGENT_B_REPORT.md}`, `LICENSE`, `CITATION.cff`.
Modified: `zephyr/Kconfig` (options `HDV_PLANT_TIMING`, `HDV_REPLAY`, `HDV_REPLAY_MAX_STEPS`, all default `n`),
`zephyr/CMakeLists.txt` (adds the two new .cpp files; they compile to nothing when disabled),
`zephyr/src/plant/plant_thread.cpp` (hooks), `zephyr/src/shell/debug_cmds.cpp` (`timing`, `replay` commands),
`scripts/ota_flash.sh` (optional `EXTRA_CONF=` env var for an extra Kconfig fragment).

Project B (`closed-loop_ctrl_sensor_fusion`): `README.md` (rewritten), `docs/MPC_CONTROL.md` (audit note), `LICENSE`, `CITATION.cff`.

`git status` of project A also shows many changes I did NOT make (HTTP stack, `webui/`, `main.cpp`, `ota_py.py`, `gen_http_token.sh`, `CLAUDE.md`, several docs, `test/`, `experiments/`); see section 7. They appeared during the session, so the three size builds (made minutes apart) may not all contain identical `main.cpp`; I only checksummed `zephyr/src/http` and `webui`. Re-measure the delta if exactness matters.

## 2. Task 1: E3 timing instrumentation

Implementation: DWT->CYCCNT (enabled once in `plant_thread` before the timer starts, with a
10 ms `k_busy_wait` self-check of `cyc_per_sec`). Per iteration: four counter reads and one inline
`plant_timing_record()` (integer ops, 13-edge compare chain, no lock/log/alloc/float). Measures step
min/mean/max, whole-iteration min/mean/max, release-period jitter, phase offset against an ideal
10 ms grid, deadline misses (step > 10 ms), iteration overruns, coalesced releases. Histogram bins are
documented in `E3_TIMING.md`. Shell: `timing`, `timing hist`, `timing reset`. Not added to `SysStats`
(the struct is copy-declared in three files; changing it is a three-place ODR hazard).
The watchdog/IWDG code was not touched; the plant loop gained no blocking or logging.

Build results (Zephyr 3.7 workspace, board `nucleo_h753zi`, sysbuild, same source tree for all three
builds, back to back; tree checksum of the others' http/webui edits identical before and after):

| Build | FLASH (app) | RAM |
|-------|-------------|-----|
| Option off (baseline) | 348 680 B (66.51 %) | 391 672 B (74.71 %) |
| `HDV_PLANT_TIMING=y` | 350 796 B (66.91 %) | 392 312 B (74.83 %) |
| `HDV_PLANT_TIMING=y` + `HDV_REPLAY=y` (1000 steps) | 353 044 B (67.34 %) | 464 376 B (88.57 %) |

Delta timing: +2 116 B flash, +640 B RAM. Delta timing+replay: +4 364 B flash, +72 704 B RAM
(72 000 B is the state buffer). Runtime overhead on the target: NOT measured (needs the board);
`E3_TIMING.md` says how to measure it.

Build notes:
* The workspace for this project is `~/zephyr-3.7` (Zephyr 3.7.0, as in `scripts/ota_flash.sh`), not
  `~/zephyrproject` (Zephyr 4.5-rc1: devicetree fails on `scratch_partition`, so the instructed
  `env.sh` workspace cannot build this app). I used the 3.7 workspace and put build dirs under
  `/home/baloo/zephyrproject/build-agentB-{base,t,full}` as instructed.
* Because those dirs sit inside `~/zephyrproject`, the final `west sign` step picks the wrong workspace
  and fails (`No module named 'jsonschema'`). The ELF and map are complete. I signed manually from the
  3.7 workspace (same imgtool/key as the CMake rule) and it succeeded:
  `/home/baloo/zephyrproject/build-agentB-full/zephyr/zephyr/zephyr.signed.bin` (353 380 B).
  `scripts/ota_flash.sh` (build dir `~/zephyr-3.7/build`) does not have this problem.
* Compiler warnings seen in the baseline are pre-existing (`http_server.cpp` format args,
  `drive_subsystem.cpp` `%f`); none from the new files.
* `zephyr/CMakeLists.txt` points `MCUBOOT_SIGNING_KEY_FILE` at `zephyr/mcuboot_signing_key.pem`, which does not exist in the tree; the signing rule actually used `~/zephyr-3.7/bootloader/mcuboot/root-rsa-2048.pem` (MCUboot test key).

## 3. Task 2: E2 replay

Design and choice (table driven from the plant thread, indexed by step) are in `E2_REPLAY.md`, with
scenario CSV and state-log CSV formats, procedure, initial-condition caveat (subsystem internal state
cannot be reset; replay on a fresh boot), and the host-runner specification. Firmware side
implemented behind `CONFIG_HDV_REPLAY` (compiles; not run). `diff_states.py` was exercised only on
synthetic data (alias handling, interpolation, lag search, plot), not on real logs.

What Agent A or the user must provide: a deterministic host runner (spec in section 6 of `E2_REPLAY.md`)
because the simulator has no scenario-file parser and `sim_main` only takes commands over CAN.

Findings worth a look while reading code:
* Board `g_state` at boot is `PlantState{}` (battery 400 V, dynamic flag off) while the host starts at
  SOC 50 %, nominal pack voltage and dynamic on. Replay start equalises them for E2.
* `vehicle_params()` in `plant_thread.cpp` is a hand copy of the host parameters; equality with
  `config/vehicles/heavy_truck.yaml` is not verified. The CAN map default `wheel_radius_mm` is 1950
  while the firmware uses 1.93 m.

## 4. Task 3: CAN rig

`scripts/can_bringup.sh` (syntax-checked; run without a CAN interface: it builds the frame, prints
the sudo commands and skips candump; the frame bytes were checked against the firmware ID 0x18EFF021).
`docs/zephyr/CAN_RIG.md`: wiring, termination, `CONFIG_HDV_CAN_LOOPBACK=n` (prj.conf not edited),
VENTUNO Q marked **TO CHECK** with the steps to resolve it. Not run on a bus: no CAN interface exists in
the sandbox (`ip link` shows none) and root is unavailable.

**Blocker found by code reading:** the firmware drops any ACTUATOR_CMD_1 whose 16-bit sequence number
(bytes 6-7, not in `can_map.csv`) is not greater than the last one; the Go controller does not write
those bytes. Against the real board only the first frame would be accepted. Not tested on hardware.

## 5. Task 4: controller repo

`go build ./...`: OK. `go vet ./...`: OK. `go test ./...`: OK (module download worked; `./tests` has 63
passing tests, other packages have no tests; run with Go 1.24.11 as in go.mod). go.mod/go.sum unchanged.
README corrections: CAN IDs and frames (0x18EFF021 command; 0x18FF50F0/53F0/54F0 state frames,
instead of 0x100/0x300/...), CAN-map description (the controller's map is byte-identical to the
simulator's; checked with `diff`), mass (218 t from `heavy_truck.yaml` and `vehicle_params()`; 180 t not
found in any config), directory layout, control-mode names, config keys, MPC description (it is a
heuristic, not QP), test instructions, REPRODUCE section. The benchmark tables were not deleted: they are
listed as "unverified, methodology not recorded" (nothing measures solve time or CPU; no script/commit).
The REPRODUCE commands were not executed (needs vcan and a built simulator; no root). The simulator
flags in it come from `sim_main --help` text, not from a run.

## 6. Task 5: hygiene

Apache-2.0 `LICENSE` (copied from `/usr/share/common-licenses/Apache-2.0`, 11 358 bytes, matches the
standard text size) and `CITATION.cff` (author Mario Tilocca, repo URL from `git remote`, `version`,
`date-released` and `doi` left as commented TODO lines) in both repos. Not added: copyright year/holder
notices in source files, ORCID, affiliation.

## 7. Task 6: board reachability and a warning

Read-only checks from this host (192.168.1.250 on the same /24): `curl -k https://192.168.1.80/` timed
out after 5 s (port 443 not answering). `curl http://192.168.1.80/` returned `302 Found, Location: /dash`
and `/dash` returned the web UI HTML (200). ICMP ping is not permitted in the sandbox. Nothing else was sent.

So the board is currently serving plain HTTP on port 80 (not HTTPS). This matches an **uncommitted
rewrite of the HTTP stack in the working tree** (plain HTTP, no auth, `http_session.cpp` deleted, plus
`webui/` and `docs/` edits) that I did not make and that appeared while I worked. It contradicts
`CLAUDE.md` (HTTPS/bearer token) and `docs/zephyr/SECURITY_HARDENING.md`, and `scripts/ota_py.py` may not
match it. Whoever owns that change should confirm it is intended before the paper describes the system as
HTTPS/token protected. Any image built from this working tree includes it.

## 8. Flash command for your approval (NOT executed)

Both options are off in the normal build. For the E2/E3 evidence build:

```bash
cd /home/baloo/repos/vehicle-Dynamics-Sim-Can
EXTRA_CONF=$PWD/zephyr/e2_e3.conf bash scripts/ota_flash.sh
```

(builds in `~/zephyr-3.7/build` with `-Dzephyr_EXTRA_CONF_FILE=...`, then OTA-uploads through
`scripts/ota_py.py` to 192.168.1.80). Before approving, consider:
1. The image contains the uncommitted HTTP rewrite from section 7. Decide whether to stash/commit that first.
2. `ota_py.py` and `gen_http_token.sh` are also modified by someone else; I did not read or run them.
3. RAM goes to 88.6 % with the replay buffer; to flash timing only, use a fragment with
   `CONFIG_HDV_PLANT_TIMING=y` alone (RAM 74.8 %).
4. The plant loop was changed (hooks only); the watchdog and IWDG init code was not. Per the IWDG
   post-mortem a boot loop is only recoverable by power cycling, so keep the USB power cable accessible.
5. First thing to do after boot: wait ~10 s, `timing reset`, then `timing`, `timing hist`; check
   `calib_cyc_per_10ms` is near `period_cyc` (4 800 000).

## 9. Open questions

* Is the plain-HTTP rewrite intended, and who flashed it? (section 7)
* Anti-replay counter: add it to the Go encoder and `can_map.csv`, or make it optional in firmware? (section 4)
* VENTUNO Q CAN path (Linux SocketCAN vs on-board STM32H5) is unconfirmed.
* Does `vehicle_params()` equal `heavy_truck.yaml`? E2 will show, but a direct comparison would be cheaper.
* Add `zephyr/src/plant/replay_table.inc` to `.gitignore` (root `.gitignore` is outside my scope).
* Step times are unknown, so the histogram edges may need adjusting after the first measurement.
