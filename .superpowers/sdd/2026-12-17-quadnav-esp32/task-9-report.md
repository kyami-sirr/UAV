# Task 9 report
Implemented AltController and PosController (quadnav/fc_navctrl.h/.cpp), 7 tests in test/test_navctrl.cpp (6 brief + alt_reset_is_bumpless). No NavPid change needed: i_term is public, reset() sets it directly.
RED: not captured; tests were written alongside the implementation (process deviation).
GREEN: ALL TESTS PASSED (68).
Alt: I clamped to +-250, anti-windup by undoing the step's I on throttle saturation. Reset assumes tilt 1.
Pos: per-axis NavPid, accel vector limited to g*tan(bank), heading rotation, pitch=-atan(fwd/g).
Concerns: setVelocityFeedForward persists until reset/changed; speed_limit default 2.

## Fix round 1
- PosController::reset now sets primed=false (first update seeds prev_meas). Test pos_reset_while_moving_no_kick fails with primed=true, passes with the fix (verified).
- Alt anti-windup replaced by conditional integration: sat_ (direction last thr was clamped) -> freeze_i when error pushes further; no hand-copied constants.
- Tests added/strengthened: pos_bank_limited (==-20), roll sign, heading-south, speed limit, descent clamp, throttle clamp idle/max, tilt floor.
- Command: make -C quadnav-esp32/test -> ALL TESTS PASSED (75). test_pid.cpp unchanged.
