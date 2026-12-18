# Stabil-ESP32: a rig stabiliser for the F450 — design

## Intent
The user wants one thing: the F450 sits on the ball-joint rig, level and still, with no oscillation.

The way to get there is to take the best stabilisation techniques from Betaflight, PX4 and ArduPilot and tune them to this airframe by measuring it, not guessing.

This replaces the GPS/ESP-NOW/dashboard design (2026-12-18-quadnav-gps-espnow-dashboard-design.md, now parked). QuadNav stays as it is.

## Hardware (fixed)
| Part | Detail |
|---|---|
| Board | ESP32-WROOM-32, CP2102 on `/dev/ttyUSB0` |
| IMU | MPU9250 (I2C 0x68) |
| ESCs | SimonK, standard PWM input |
| Motors | M1 FL CCW, M2 RL CW, M3 RR CCW, M4 FR CW on GPIO 13, 4, 14, 27 |
| Power | Bench supply 12 V / 30 A; no battery, no RC |
| Rig | Loose ball joint, stops around ±20° |

## Goals
- **Hold level on the rig at a fixed throttle**, measured over 30 s: roll and pitch rms < 0.5° and |max| < 2°. QuadNav's baseline was rms 0.7° and max ~2.5°.
- **No sustained oscillation.** The gyro spectrum must have no peak more than 10 dB above the noise floor after filtering.
- **Gains come from an on-rig autotune**, not from hand-editing.
- **Every result can be measured** from a log on the laptop.

## Non-goals
Excluded: altitude hold, GPS, navigation, waypoints, RC receiver, ESP-NOW, free-flight tuning and a GUI. Control is a text CLI over USB.

## Approaches
- **Chosen: a new firmware in `stabil-esp32/`.**
  - Its hardware layer is copied from QuadNav, which is proven on this drone: the MPU reset and verify fix, the fast LEDC motor write and the NVS settings.
  - It has a new, small, PC-tested control core built from the best-of-breed pieces below.
- **Rejected: esp-fc (Betaflight-like, ESP32).** It is already on the user's disk. It needs an RC receiver to arm, it has no autotune, and it is tuned through Betaflight Configurator, so it doesn't fit "laptop only, measure and optimise".
- **Rejected: keep tuning QuadNav.** The user asked for a new folder, and QuadNav carries navigation code that this goal does not need.

## Design (with the source each technique is adapted from)
1. **Loop and sensor**
   - The loop runs at 1 kHz: the gyro is read at 1 kHz with the MPU DLPF at 184 Hz, over 400 kHz I2C, the same as QuadNav.
   - The accelerometer feeds a Mahony AHRS (the INAV/QuadNav version, already proven).
2. **Gyro filtering (Betaflight)**
   - A static PT1 lowpass (default 100 Hz).
   - A **dynamic notch** on the roll and pitch gyro:
     - every 16 ms, run a Hann-windowed 128-point FFT of the 1 kHz gyro;
     - pick the peak between 60 and 300 Hz (the prop fundamental at rig thrust);
     - move a biquad notch (Q 3) toward it with a PT1-smoothed centre;
     - disable the notch when the peak is under the noise threshold.
   - A **D-term** lowpass (PT1, default 70 Hz).
3. **Rate PID (Betaflight)**
   - P acts on error and D acts on measurement.
   - **Feedforward** comes from the derivative of the setpoint.
   - **I-term relax** freezes I while the setpoint is changing fast (high-pass of the setpoint over 15 dps).
   - I is clamped, and I stops integrating while the mixer is saturated.
4. **Attitude loop (PX4)**
   - The quaternion error between the target (level, plus a captured yaw) and the AHRS estimate gives the error angle.
   - A P gain turns it into the rate setpoint, limited to ±200 dps for roll and pitch and ±90 dps for yaw.
5. **Mixer (PX4 airmode with priorities)**
   - Roll and pitch are never reduced. Throttle is shifted up or down first, and yaw is cut before roll/pitch if it still doesn't fit.
   - **Thrust linearisation** (Betaflight `thrust_linear` / ArduPilot `MOT_THST_EXPO`, default 0.3) runs before the PWM is written.
   - Output range is idle 1100 to `motor_max_us`, default 1600: the rig safety cap.
6. **ESC**
   - Standard PWM at `esc_rate_hz`, default 490. SimonK accepts input refresh rates of up to about 490 Hz, which is faster than QuadNav's 400.
   - Endpoints are 1000 to 2000 µs.
   - ESC throttle calibration is a manual README step, done with the props off. The firmware never runs it on its own.
7. **Autotune on the rig (ArduPilot AutoTune "twitch")**
   - Roll, then pitch, then yaw. For each step:
     - hold level;
     - inject a rate step (60 dps for 120 ms on roll/pitch, 40 dps on yaw);
     - measure the peak rate, overshoot and bounce-back;
     - repeat each twitch 4 times and take the median.
   - Tuning sequence:
     1. Raise D until the bounce-back exceeds 10% of the peak, then back off 25%.
     2. Raise P until the overshoot exceeds 10%, then back off 25%.
     3. Set I = P × 1.5 (as a frequency ratio, ArduPilot style).
     4. Set angle P from the measured rate response time.
   - Aborts:
     - Abort and restore the old gains if the tilt passes 15°, the drone hits the rig stops, or the user sends any command.
     - Abort the step if the drone hasn't settled level for 1 s.
   - Results are shown and applied, but only written by `save`.
8. **Blackbox log (Betaflight blackbox / PID Toolbox)**
   - Records 10 s at 500 Hz into RAM: time, gyro raw and filtered (3+3), setpoint (3), PID sum (3), motors (4) and notch centre, as 16-bit fixed point.
   - The `log start` / `log dump` commands transfer it over serial as a base64 block.
   - The PC tool `tools/analyse.py` (numpy and matplotlib, both installed) shows:
     - the step response by Wiener deconvolution, the PID Toolbox method;
     - the gyro spectrum before and after filtering;
     - the rms and max attitude.
9. **Safety**
   - Rig tilt over 35° → disarm.
   - IMU failure → arm refused.
   - Every armed run is time-bounded: `max_arm_s`, default 120, disarms automatically. This covers an unplugged USB cable without needing a keep-alive that a person typing in a terminal couldn't keep up.
   - Throttle ramps at 300 µs/s.
   - `kill` works at any time.
10. **CLI** (Indonesian messages, as in QuadNav)
    - `status`
    - `arm`, `disarm`, `kill`
    - `thr <us>`: target throttle, ramped
    - `hold [s]` (default 30, max 120): arm, ramp to `hover_thr_us`, hold level, report rms/max, disarm
      - `hover_thr_us` is the physical PWM, default 1300. QuadNav's rig hover was command ~1400 minus its 150 µs rig offset ≈ 1250. This firmware has no offset, so it writes the physical PWM directly.
    - `autotune [roll|pitch|yaw|all]`
    - `log start|dump`
    - `set`, `get`, `dump`, `save`, `defaults`
    - `calib level`
    - `motor test`
    - `tele <hz>|off`

## Testing
- **PC unit tests:**
  - the filters (PT1 and biquad notch, against known responses);
  - the FFT peak finder on a synthetic sine plus noise;
  - the dynamic notch tracking a moving tone;
  - the PID features: FF, I-relax, anti-windup;
  - quaternion attitude error;
  - mixer priority: yaw is cut before roll/pitch, and throttle shifts;
  - thrust linearisation, including its inverse;
  - the autotune state machine against a simulated rigid body with motor lag and noise. It must converge to stable gains, and the aborts must work;
  - log encode/decode.
- **Closed-loop simulation:** a rig model (inertia, motor lag of 30–50 ms for SimonK + F450 props, an 80–120 Hz vibration tone, sensor noise) holds level within the goal numbers with the autotuned gains.
- **Hardware:**
  1. Props off: motor test, plus a notch check against the measured spectrum with motors only.
  2. Props on: `hold 30` with the default gains, then `autotune all`, then `hold 30` again.
  3. Pass when the goal numbers are met and `analyse.py` shows no oscillation peak.

## Left to the builder
- Internal file split.
- The fixed-point log layout.
- The simulation constants, within the ranges above.
