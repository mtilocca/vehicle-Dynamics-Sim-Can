# Notes for authors (draft state: 2026-11-10)

Rules followed in the draft: "verified" = self-consistency/cross-check only; the word "validated"
is never used for a result (no measured vehicle data exist). Red `\todo{}` and blue `\needcite{}`
markers must all be gone before submission (`make todo` counts the todos).

## 1. Build status

No LaTeX toolchain is installed here (`pdflatex`, `latexmk`, `xelatex`, `lualatex`, `tectonic`,
`IEEEtran.cls` all absent), so **the paper has NOT been compiled**. What was checked instead:
brace balance, `\begin/\end` matching, `\ref`/`\label` closure, `$` parity, and unescaped underscores
(by script). TikZ figure (`sections/architecture.tex`) is untested: expect to adjust node positions.
Python part works: `python3 scripts/plot_e3.py` produced `figures/e3_step_hist.{pdf,png}` and
`generated/e3_summary.tex` (macros `\EthreeIdle...`/`\EthreeHttp...`, input from `main.tex`).
To build: install `texlive-publishers texlive-latex-extra texlive-pictures`, then `make` in `paper/`.
Bibliography is commented out in `main.tex` until `literature/refs.bib` exists and citations are verified.

## 2. Section status

| Section | File | Status | Why |
|---|---|---|---|
| Abstract | abstract.tex | drafted, with todos | E2, real-CAN, cost, final model numbers missing |
| Introduction | introduction.tex | drafted | gap statement needs literature table; contributions limited to evidence |
| Background | background.tex | skeleton | table/citations from literature agent |
| Architecture | architecture.tex | drafted | thread table docs disagree with source; frame counts from docs; SIL/MCU parity unchecked |
| Models | models.tex | drafted, descriptive only | F1, F9, F11, F12, F16, F6-F8, F10, F19; no parameter values |
| Verification | verification.tex | drafted (E1 results) | numbers as-is from REPORT_E1.md; all affected by F1/F11; reference not independently reviewed |
| Real-time (E3) | realtime.tex | drafted | one run/phase, loopback, no load-generator record, no WCET, phase offset open |
| Cost/sustainability | cost.tex | stub | nothing measured or sourced |
| Limitations | limitations.tex | drafted | must be updated as findings are fixed |
| Conclusion | conclusion.tex | stub | needs E2, real CAN, cost |

## 3. Claims NOT made, evidence needed, blocking findings

| Claim | Evidence needed | Blocked by |
|---|---|---|
| Model is validated / matches real HDEV | Measured vehicle data (tyre, brake, powertrain, battery) | no data; F11, F19 |
| Results depend on the vehicle YAML / EV results | Fix `VehicleConfig::load`, rerun E1 | F1, F2 |
| Cornering at friction limit, effect of mu | Realistic tyre stiffness + sourced values; longitudinal-saturation manoeuvre for mu study | F11, F3 |
| Low-speed / launch / stop-and-go correct at 10 ms | Semi-implicit slip integration or smaller dt; rerun integrator study | F9, F5, F3 |
| Turning geometry (Ackermann) correct | Fix inversion, test | F12, D5 |
| Reverse and braking behaviour | Fix gear/torque sign; brake torque scaling | F16, F19, F7 |
| Energy consumption, range, regen efficiency, any energy-based sustainability number | Battery fixes (discharge eff., clamp, slip power) + validation | F6, F7, F8, F10 |
| Sensor model accuracy | Fixed-seed sensor test; RMSE table; units fix | F15, F20 (E1 section 6) |
| SIL = HIL (same trajectories on host and MCU) | Run E2 on the board; compare `plant_model_zephyr.cpp`/`vehicle_params()` copy with host; boot-state difference | E2 never run; docs/zephyr/E2_REPLAY.md sec. 4 |
| Closed-loop control over real CAN | Wire rig; fix sequence-number mismatch (controller or firmware); bus test | CAN_RIG.md sec. 4; rig not wired; second node unconfirmed |
| Real-time guarantee / WCET bound | WCET analysis or much longer, stressed runs (reachable MQTT w/ TLS, OTA, real CAN errors) | E3 is observed maxima only |
| Explanation of 8.47/8.76 ms worst iteration and 9.1/12.0 ms phase | Sub-interval instrumentation, per-sample phase log, GPIO + logic analyser | open question |
| Absolute microsecond accuracy of DWT numbers | External instrument cross-check (calibration uses the same clock) | not done |
| Instrumentation overhead negligible | Build with/without option, compare | not measured |
| "HTTP load" phase definition | Record load generator, rate, endpoint | not recorded in E3 files |
| Which build produced E3 (timing-only vs timing+replay) | Record the flashed image | not recorded; sizes below |
| Cost, power, price, sustainability, competitor advantage | BOM with dated sources, measured power, sourced competitor costs | none exists |
| Novelty / "first open ..." | Verified related-work table | literature agent |

## 4. Citations needed (placeholders `\needcite{}`)

- commercial HIL platforms (intro, background)
- open vehicle simulators / autonomous-driving simulators
- HIL for electric powertrains / heavy vehicles
- commercial real-time vehicle simulators
- Dugoff tyre model; vehicle dynamics textbook (single-track theory)
- Zephyr RTOS; timing/jitter evaluation of RTOS on Cortex-M
- (not yet placeholders but likely needed) MCUboot; J1939 / SAE; DBC format; typical tyre cornering/longitudinal stiffness values (F11 plausibility must be sourced); heavy-truck tyre/brake parameters

## 5. Inconsistencies found in the repository (resolve before submission)

- Build sizes: AGENT_B_REPORT.md lists baseline flash 348,680 B (66.51%) and timing+replay 353,044 B (67.34%); the
  task brief gives 348,192 B (66.41%) and 352,532 B (67.24%). The paper uses the brief's numbers. RAM figures agree.
  Confirm which is right (rebuild).
- Thread table: CLAUDE.md (stacks, can_rx 6, watchdog 512 B/2 vs source 2048 B, plant stack 8 KB vs 16384 B, http 16 KB)
  and ZEPHYR_PORT.md (can_rx prio 3, plant 16384) disagree. The paper follows `K_THREAD_DEFINE` in source.
  The `stm_eth` and other system threads are omitted.
- Controller language: README says "closed-loop C++ controller", CAN_RIG.md says a Go controller
  (`closed_loop_ctrl_sensor_fusion`). Paper says only "Linux controller".
- CAN ID: CAN_RIG/CLAUDE.md use 0x18EFF021, ZEPHYR_PORT.md table shows 0x98EFF021 (likely a priority/flag-bit difference). Not quoted in the paper.
- The Zephyr build does not compile `src/sensors` (nothing under zephyr/src references sensors), contradicting the
  "keep: src/sensors" statement in ZEPHYR_PORT.md. The paper states sensors are host-only; confirm.
- "Single source" holds for subsystem/tyre code only; `plant_model_zephyr.cpp` and a hand-copied `vehicle_params()` differ from the host path.
- The `timing hist` output is read after the summary, so the histogram has 200 more samples than the summary (documented in Fig. 3 caption).
- E3 timing reset happened at ~3m53s uptime, not "10 s after threads start" as E3_TIMING.md suggests.

## 6. Data provenance

- `data/idle.txt`, `data/http.txt`: copied unmodified from `experiments/out/e3/20261110_201118/` (git-ignored there).
  `data/*.log`: serial logs from the same run (show the MQTT connection failures).
- E1 numbers are copied from `experiments/REPORT_E1.md` (run 2026-11-10); regenerate with `bash experiments/run_e1.sh`
  and re-check every number in `sections/verification.tex` and `sections/models.tex` if the code changes.
