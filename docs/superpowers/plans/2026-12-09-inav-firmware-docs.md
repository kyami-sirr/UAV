# INAV Firmware Deep-Dive Docs Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Write 11 deep Indonesian Markdown chapters plus a README in `docs/firmware/`. Together they explain how INAV 9.1.0 keeps a quad stable, from sensor to motor, plus navigation and waypoints, with every code claim pinned to `file:line`.

**Architecture:** Docs are plain Markdown and read-only against a pinned source checkout (`inav-src/` at tag `9.1.0`, commit `e519b69`). A small checker script (`docs/firmware/tools/check_refs.py`) is the "test": every code quote must byte-match the source lines it cites, every `path:line` reference must exist, and chapters 00–08 must carry the five required sections.

**Tech Stack:** Markdown (GitHub-flavored, `$…$` math, Mermaid/ASCII diagrams), Python 3 stdlib for the checker.

**Spec:** `docs/superpowers/specs/2026-12-09-inav-firmware-docs-design.md`

## Global Constraints

- Source of truth: `inav-src/` = INAV tag `9.1.0` (commit `e519b69`). Never edit it. Configurator references point to `configurator/` at its current `main-custom` HEAD.
- Multirotor (quad X) only. Skip fixed-wing, rover, boat, VTOL, OSD, LED, VTX, blackbox internals, and the programming framework. A shared function that has fixed-wing branches is explained for its multirotor path only, with one line saying the other branches exist.
- Language: Bahasa Indonesia. Technical terms stay in English and are explained in Indonesian the first time they appear in each chapter.
- **Reference format** (the checker enforces it):
  - Inline: `` `src/main/flight/pid.c:1234` `` or `` `src/main/flight/pid.c:1234-1250` ``. Paths are relative to `inav-src/`; configurator paths start with `configurator/`.
  - Quoted code: a fenced ```` ```c ```` block whose **first line** is `// src/main/flight/pid.c:1234-1250`, followed by exactly those source lines, verbatim. Shortening a quote means narrowing the range, never editing the lines. A quote is at most 40 lines.
- **Chapters 00–08** use exactly these H2 sections, in this order: `## Konsep`, `## Matematika`, `## Bedah kode`, `## Setting terkait`, `## Yang dicek di firmware Anda`.
  If a chapter has no real math, `## Matematika` says so in one line and explains why.
- "Yang dicek di firmware Anda" is written for a home-made ESP32 quad firmware. The owner's code is not available yet (confirmed 2026-12-09), so it stays generic: concrete checks with numbers, not advice like "make sure filtering is good".
- Settings: CLI name, default at 9.1.0, unit, and what it changes in code (cite the line). Take defaults from `src/main/fc/settings.yaml` and cite that line. Link to INAV's `docs/Settings.md` for the full list instead of copying it.
- If something the spec names is absent or named differently at 9.1.0, document what the code actually does and say so in one line. Never describe behavior you cannot cite.
- Repo: `revers-CleanFlight/` becomes a git repo with a `.gitignore` that excludes `configurator/`, `inav-src/`, and `.superpowers/`. Every commit message ends with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.

## Review Focus

1. **A quote that is correct but cut mid-statement** (e.g. an `if` without its body) misleads even though the checker passes. Expected: quotes start and end on whole statements or blocks. The reviewer spot-checks 3 quotes per chapter.
2. **Units and scales.** INAV mixes deg/s, decidegrees, centidegrees, cm, cm/s, PWM µs, and scaled PID gains (e.g. P is divided by a constant). Expected: every number in Matematika and Setting terkait states its unit and any scale factor, cited. Task 1 adds checker rule `units-hint`: a warning when a line has a number next to `P`/`I`/`D`/`rate` with no unit word nearby. It is reviewed, not fatal.
3. **Order of operations in one loop iteration** (gyro read → filters → PID → mixer → motor write) must agree between 00, 02, 04, 05, and 06. Expected: 00 contains the canonical sequence with citations, and the later chapters link back to it instead of restating it differently.
4. **Fixed-wing leakage.** Expected: a multirotor reader never has to read a fixed-wing branch to follow the logic.
5. **The ESP32 checks must be actionable.** Expected: each item names a measurable thing (loop rate in Hz, filter cutoff in Hz, PWM protocol and update rate, I-term limit), the INAV value for comparison, and how to measure it on an ESP32.

---

### Task 1: Repo, reference checker, README skeleton

**Files:**
- Create: `.gitignore`, `docs/firmware/tools/check_refs.py`, `docs/firmware/tools/test_check_refs.py`, `docs/firmware/README.md` (skeleton)

**Interfaces:**
- Produces: `python3 docs/firmware/tools/check_refs.py docs/firmware/*.md`. Exit 0 when clean, 1 with `file:line: message` lines otherwise. Rules:
  - `ref-missing`: an inline or quote-header path does not exist under `inav-src/` (or under `configurator/` for `configurator/…` paths).
  - `ref-range`: the line number (or range end) is beyond the file's length.
  - `quote-mismatch`: a quote body does not equal the cited source lines exactly (compare after stripping trailing whitespace per line).
  - `quote-too-long`: a quote is over 40 lines.
  - `sections`: in files named `0[0-8]-*.md`, the H2 list is not exactly the five required headings in order.
  - `units-hint`: warning only. It is printed but does not affect the exit code.

- [ ] **Step 1:** `git init` in `revers-CleanFlight/`. Write `.gitignore` with `configurator/`, `inav-src/`, `.superpowers/`. Expected: `git status` shows only `docs/` and `.gitignore`.
- [ ] **Step 2: Failing tests** in `test_check_refs.py` (stdlib `unittest`, using a temp dir as a fake source root with a 5-line `a.c`):
  - A good inline ref `a.c:3` gives no errors.
  - `a.c:9` gives `ref-range`.
  - `b.c:1` gives `ref-missing`.
  - A quote `// a.c:2-3` with the exact lines passes. The same quote with one changed character gives `quote-mismatch`.
  - A 41-line quote gives `quote-too-long`.
  - `03-x.md` with the sections in the wrong order gives `sections`, and `09-x.md` with no sections is fine.
  - Source root and configurator root are parameters, so tests do not touch the real checkouts.
- [ ] **Step 3:** `python3 -m unittest docs/firmware/tools/test_check_refs.py`. Expected: FAIL (module missing).
- [ ] **Step 4:** Implement `check_refs.py`: `check(md_paths, src_root, cfg_root) -> list[str]` plus a `__main__` that defaults to `inav-src/` and `configurator/` relative to the repo root. Inline refs match `` `([\w./-]+\.(?:c|h|js|yaml|md)):(\d+)(?:-(\d+))?` ``.
- [ ] **Step 5:** Run the tests. Expected: PASS.
- [ ] **Step 6:** Write the `README.md` skeleton: title, the pinned version line ("INAV 9.1.0, commit e519b69"), the reading-order list linking all 11 chapter files (links can be dead for now), a "Cara membaca rujukan kode" section explaining both reference formats, and an empty `## Glosarium`.
- [ ] **Step 7:** Commit `docs: reference checker and README skeleton`.

---

Every chapter task below has the same shape:

- **Read first:** the listed source files, plus the callers and callees of the listed functions until the data flow is clear.
- **Write:** `docs/firmware/<file>.md` with the required sections (chapters 00–08) and every "Must cover" item.
- **Verify:** `python3 docs/firmware/tools/check_refs.py docs/firmware/<file>.md`. Expected: exit 0. Read every `units-hint` warning and fix the real ones.
- **Commit:** `docs(firmware): <chapter title>`.

### Task 2: `00-gambaran-besar.md`: architecture, main loop, timing

**Read first:** `src/main/main.c`, `fc/fc_init.c` (init order only), `fc/fc_tasks.c`, `scheduler/scheduler.c`, `fc/fc_core.c` (`taskGyro`, `taskMainPidLoop`, `processRx`), `fc/config.c` (looptime/gyro sync).

**Must cover:**
- The source tree map, limited to the folders these docs use.
- Task list and priorities.
- How the scheduler picks the next task, and what "realtime" vs normal tasks mean.
- Gyro task vs PID task rates and how looptime is set (cite the default).
- **The canonical one-iteration sequence** from gyro read to motor write, as a numbered list with citations. This is the list other chapters link back to (Review Focus 3).
- A Mermaid diagram of the data path.
- Why a fixed, jitter-free loop matters for a PID with a D term. Show the math: D ≈ Δerror/Δt, so jitter in Δt becomes noise.
- ESP32 checks:
  - Measure the actual loop period and its jitter (e.g. toggle a GPIO and read it on a scope or logic analyzer, or log `esp_timer_get_time()` deltas).
  - Compare against INAV's rate.
  - Check whether WiFi or `delay()` runs inside the control loop.
  - Check whether control is pinned to one core.

### Task 3: `01-sensor-gyro-acc.md`

**Read first:** `sensors/gyro.c` (`gyroInit`, `gyroUpdate`, `gyroStartCalibration`, calibration code), `sensors/acceleration.c` (read and calibration), `drivers/accgyro/accgyro_mpu.c` (or the closest generic driver for SPI read and data-ready), `sensors/boardalignment.c`, `drivers/sensor.h` (alignment enums).

**Must cover:**
- The raw read path, SPI vs I2C, and data-ready interrupt vs polling.
- Scaling raw counts to deg/s, with the formula and units.
- Board alignment rotation (the math).
- Gyro zero-offset calibration: how many samples, the motion threshold, and what happens if the board moves.
- Accelerometer calibration (6-point) and the zero/gain math.
- Gyro full-scale range and sample rate choices.
- ESP32 checks:
  - Bus type and read time per sample (I2C at 400 kHz vs SPI).
  - Is the sample rate ≥ the loop rate?
  - Is calibration done at boot with a motion check?
  - Is the orientation correct for all 3 axes? (Tilt the board and check sign per axis.)

### Task 4: `02-filter.md`

**Read first:** `common/filter.c` and `filter.h` (PT1, PT2/PT3, biquad LPF/notch), `sensors/gyro.c` (`gyroFilter`, `gyroInitFilters`, `gyroUpdateDynamicLpf`), `flight/dynamic_gyro_notch.c`, `flight/gyroanalyse.c` (FFT peak detection), `flight/rpm_filter.c`, `flight/kalman.c`, `flight/adaptive_filter.c`, `flight/pid.c` (D-term filter setup in `pidInitFilters`).

**Must cover:**
- Why vibration destroys stability: motor and prop noise frequencies vs control bandwidth, aliasing, and the D term amplifying high frequency.
- PT1 math (discrete form, the cutoff→k formula).
- Biquad LPF and notch: transfer function, Q, and the coefficient formulas as in code.
- Phase delay as the cost of filtering (and why "more filtering" is not free).
- The exact gyro filter chain order at 9.1.0, with citations.
- The dynamic notch: FFT window, peak picking, and how the notch center updates.
- The RPM filter: needs bidirectional DShot telemetry, plus harmonic notches.
- The gyro Kalman filter and adaptive filter: what they do here.
- The D-term LPF.
- Every relevant default cutoff in Hz.
- ESP32 checks:
  - Log raw gyro at the loop rate with motors spinning (props off, then on).
  - Do an FFT offline (e.g. Python `numpy.fft`).
  - Find the motor-noise peak.
  - Compare your LPF cutoff and phase delay to INAV's defaults.
  - Check whether D uses filtered gyro (measurement), not error.

### Task 5: `03-estimasi-sikap-imu.md`

**Read first:** `flight/imu.c` (`imuMahonyAHRSupdate`, `imuCalculateEstimatedAttitude`, `imuUpdateAttitude`, the accelerometer weight functions, `imuCheckVibrationLevels`, the quaternion helpers), `common/quaternion.h`, `common/vector.h`.

**Must cover:**
- Why gyro integration drifts and accelerometer readings are noisy, and the complementary idea behind combining them.
- Quaternion basics: why not Euler angles (gimbal lock), and how the quaternion is propagated from gyro rates, with the formula as in code.
- The Mahony update step by step: error = cross(measured gravity, estimated gravity), the P and I terms, and the gains (`imu_acc_p_gain`, `imu_acc_i_gain`, etc. at 9.1.0, with defaults and units).
- Accelerometer weighting when |a| ≠ 1g or when rotating fast.
- The magnetometer/GPS heading correction (multirotor path).
- Converting the quaternion to roll/pitch/yaw for the angle controller.
- Vibration-level checks.
- ESP32 checks:
  - Does the code use a complementary/Mahony/Madgwick filter or raw accelerometer angles?
  - Gyro weight vs accelerometer weight.
  - Is the accelerometer ignored during high-g moments?
  - Test: tilt 30°, hold, and check the angle error.
  - Test: shake and check for drift.

### Task 6: `04-pid.md`

**Read first:** `flight/pid.c` (`pidController`, `pidLevel`, `computePidLevelTarget`, `pidInitFilters`, `updatePIDCoefficients`, `calculateMultirotorTPAFactor`, `applyDBoost`, `checkItermLimitingActive`, `checkItermFreezingActive`, `iTermLockApply`, and the multirotor rate controller function), `flight/pid.h`, `fc/rc_curves.c`/`fc/rc_controls.c` for rates (stick → deg/s), `flight/rate_dynamics.c`, `flight/smith_predictor.c`.

**Must cover:**
- The cascade: angle loop (outer, P on angle error → rate target) and rate loop (inner, PID on rate error), with a Mermaid diagram.
- Stick → rate target (the rates curve math).
- Each term as coded:
  - P on error.
  - I with anti-windup (limits, iterm relax/freezing at saturation).
  - D on measurement, plus D-boost.
  - Feedforward (FF).
- The internal gain scaling (the constants that divide P/I/D, cited) with units.
- TPA for multirotor.
- `mixerIsOutputSaturated` → I-term freeze.
- Heading hold on yaw.
- The Smith predictor (what it compensates).
- Default PIDs for a multirotor at 9.1.0.
- ESP32 checks:
  - Is the controller cascaded (angle → rate), or a single angle PID?
  - Is D on measurement?
  - Is there an I-term limit, and a freeze when motors saturate?
  - Is dt measured, or assumed?
  - Are the same gains used for roll and pitch on a symmetric frame?
  - Is there a yaw rate loop?

### Task 7: `05-mixer.md`

**Read first:** `flight/mixer.c` (`mixTable`, `getMotorMixRange`, `mixerIsOutputSaturated`, `mixerInit`, `loadPrimaryMotorMixer`, `writeMotors`), `flight/mixer_profile.c` (multirotor part only), the default QUADX mixer table, and `flight/power_limits.c` (multirotor part).

**Must cover:**
- The QUADX mix matrix (signs per motor and the motor numbering/rotation picture).
- From PID outputs + throttle to 4 motor commands.
- Saturation handling: range compression, throttle shift, and airmode.
- Yaw authority priority.
- Throttle tilt compensation (from `fc_core.c:applyThrottleTiltCompensation`).
- Idle and min throttle.
- Why wrong motor order or prop direction feels like "unstable".
- ESP32 checks:
  - Print the mix matrix and compare it to INAV's, motor by motor.
  - Does the code clip each motor independently (bad), or shift/scale the whole set (INAV)?
  - Test: hold the quad and tilt it; the motors on the low side must speed up.

### Task 8: `06-output-motor.md`

**Read first:** `drivers/pwm_output.c`, `drivers/pwm_mapping.c` (only what's needed), `drivers/timer.h` (concept only), the DShot encoding/telemetry code in `pwm_output.c`, and `flight/mixer.c:writeMotors`.

**Must cover:**
- PWM 50 Hz vs 490 Hz vs OneShot125 vs Multishot vs DShot: update rate, latency, and resolution, with numbers.
- The DShot frame format (11-bit throttle, telemetry bit, CRC) as coded.
- Bidirectional DShot (eRPM back, which feeds the RPM filter).
- Motor output scaling from mixer range to protocol range.
- Why a 50 Hz servo-style ESC cannot hold a quad stable (a period longer than the control loop's time constant).
- ESP32 checks:
  - Which protocol and update rate does the ESC actually get? (Measure with a scope.)
  - On ESP32: LEDC PWM frequency and resolution, or RMT for DShot.
  - Is the output updated every loop?

### Task 9: `07-navigasi-estimasi-posisi.md`

**Read first:** `navigation/navigation_pos_estimator.c` (`updatePositionEstimator`, `estimationPredict`, `updateIMUTopic`, `onNewGPSData`, `updatePositionEstimator_BaroTopic`, `updateEstimatedTopic`, EPE), `navigation/navigation_multicopter.c` (altitude controller, position controller, `getSqrtControllerVelocity`, braking), `navigation/sqrt_controller.c`, `imu.c:imuTransformVectorBodyToEarth`.

**Must cover:**
- The inertial nav idea: rotate the accelerometer to the earth frame, remove gravity, integrate, and correct with GPS (horizontal) and baro (vertical). Include the weights and the "trust" (EPE/EPV).
- Altitude hold cascade: altitude → climb-rate target (sqrt controller) → throttle.
- Position hold cascade: position error → velocity target → acceleration → tilt angle target handed to `pidLevel`.
- Units (cm, cm/s).
- Key nav settings with defaults.
- Why bad compass or GPS gives "toilet bowl".
- ESP32 checks:
  - Is there a baro, and is it fused with the accelerometer?
  - Is the GPS rate ≥ 5 Hz?
  - Is the compass calibrated and far from power wires?
  - Is the position controller cascaded to angle targets (not to motors directly)?

### Task 10: `08-waypoint.md`

**Read first:**
- `navigation/navigation.c`: the navigation FSM, waypoint states, `NAV_STATE_WAYPOINT_*`, action handling, mission storage, and `setWaypoint`/`getWaypoint`.
- `navigation/navigation.h` (the waypoint struct and action enum).
- `navigation/navigation_waypoint_logic.h`.
- `fc/fc_msp.c`: the `MSP_WP`, `MSP_SET_WP`, `MSP_WP_GETINFO`, and mission save/load handlers.
- `msp/msp_protocol.h` (codes).
- Configurator: `configurator/js/waypoint.js`, `configurator/js/waypointCollection.js`, `configurator/tabs/mission_control.js` (only the upload/download path), `configurator/js/msp/MSPHelper.js` (the WP encode/decode cases).

**Must cover:**
- The mission model: the WP struct (lat/lon in 1e-7 deg, alt in cm, p1/p2/p3, flag) and the limits (max WP count at 9.1.0, cited).
- Each multirotor-relevant action: WAYPOINT, POSHOLD_TIME (p1 = seconds), POSHOLD_UNLIM, RTH, LAND, JUMP, SET_POI, SET_HEAD.
- How the FSM moves between WPs, and how "arrived" is decided (radius setting).
- A heading and speed table for each action.
- Mission start conditions and failsafe interaction.
- The MSP byte layout of `MSP_SET_WP`/`MSP_WP` (table), the upload sequence the configurator uses, and save to EEPROM.
- The telemetry a UI needs during a mission (active WP index, nav state). Cite which MSP message carries it.
- ESP32 checks: none for stability. Instead, write "if you build your own mission logic, the minimum you need" as a checklist derived from INAV's FSM.

### Task 11: `09-setting-penting.md`

**Read first:** `src/main/fc/settings.yaml` for every setting already cited in 00–08.

**Must cover:**
- One table per chapter with these columns: CLI name, default (9.1.0), unit, effect, code line where it is used, and a link back to the chapter section.
- Only settings cited in 00–08.
- A tuning order recommendation (filters → PID → rates → nav), explained by the dependency between chapters.

### Task 12: `10-checklist-pembanding.md`

**Must cover:**
- The merged, de-duplicated list of every "Yang dicek di firmware Anda" item from 00–08. Order it by likely impact on the owner's symptom (an ESP32 quad that is unstable while an ESP32 single-rotor is stable), most likely first: loop timing → ESC protocol → filtering/vibration → mixer/motor order → PID structure → estimator → nav.
- A table with columns `#`, `Hal`, `Nilai INAV (rujukan)`, `Firmware Anda` (empty), `Cara mengukur`.
- One short section explaining why a single rotor tolerates what a quad doesn't. Give concrete reasons: dynamics speed, the coupling between axes through the mixer, and sensitivity to motor asymmetry. Cite the chapters.

### Task 13: Finish README

- [ ] Fill in `## Glosarium` with every English term explained in the chapters, one line each in Indonesian, linking to the first chapter that uses it.
- [ ] Write a "Peta satu iterasi loop" summary paragraph that links to 00's canonical sequence.
- [ ] Verify: `python3 docs/firmware/tools/check_refs.py docs/firmware/*.md` exits 0, and the README has no dead chapter links (`ls` each target).
- [ ] Commit `docs(firmware): README glossary and map`.
