"""Verify native C conditional integration, unchanged defaults and recovery records."""

import ctypes
import math

from closed_loop_p import CONTROL_PERIOD_S, MODEL_STEP_S, STEP_TIME_S
from closed_loop_pi import SpeedI, simulate_pi
from closed_loop_pi_aw import (
    RECOVERY_DURATION_S, TARGET_DROP_TIME_S, load_aw_controllers, recovery_metrics, simulate_aw,
)


def check_rows(rows, duration, drop=None):
    if len(rows) != round(duration / MODEL_STEP_S) + 1:
        raise AssertionError("Wrong sample count")
    control_steps = round(CONTROL_PERIOD_S / MODEL_STEP_S)
    for index, row in enumerate(rows):
        if not all(math.isfinite(value) for value in row) or abs(row[5]) > 1.0:
            raise AssertionError("Non-finite state or actual voltage beyond capability")
        if not math.isclose(row[0], index * MODEL_STEP_S, abs_tol=1e-12):
            raise AssertionError("Wrong model time grid")
        expected_target = 1.0 if row[0] >= STEP_TIME_S and (drop is None or row[0] < drop) else 0.0
        if row[2] != expected_target or row[8] != int(index % control_steps == 0):
            raise AssertionError("Wrong target profile/control tick")
        if not math.isclose(row[9], row[12] + row[13], rel_tol=2e-7, abs_tol=1e-6):
            raise AssertionError("Requested voltage differs from logged P+I")
        if row[10] != int(row[5] != row[9]):
            raise AssertionError("Wrong saturation flag")
        if not row[8] and any(row[col] != rows[index-1][col] for col in (5, 9, 10, 12, 13)):
            raise AssertionError("Output/state changed between control ticks")


def main():
    proportional, ordinary, conditional, limiter = load_aw_controllers()
    for initial, target, measured, kp, ki, dt, expected_request, expected_i in (
        (0.0, 1.0, 0.75, 2.0, 4.0, 0.25, 0.75, 0.25),
        (0.25, 1.0, 0.75, 2.0, 8.0, 0.25, 0.75, 0.25),
        (3.0, 0.75, 1.0, 2.0, 4.0, 0.25, 2.25, 2.75),
    ):
        state = SpeedI(initial)
        result = conditional(ctypes.byref(state), target, measured, kp, ki, dt, -1.0, 1.0)
        if not math.isclose(result, expected_request, abs_tol=1e-6) or not math.isclose(state.integral_v, expected_i, abs_tol=1e-6):
            raise AssertionError("Native C AW pointer/parameter boundary failed")
    wide = simulate_aw(proportional, conditional, limiter, 2.0, 8.0, 6.0)
    if wide != simulate_pi(proportional, ordinary, limiter, 2.0, 8.0, 6.0):
        raise AssertionError("Non-saturating AW changed the ordinary PI response")
    hold_pi = simulate_pi(proportional, ordinary, limiter, 2.0, 8.0, 1.0)
    hold_aw = simulate_aw(proportional, conditional, limiter, 2.0, 8.0, 1.0)
    check_rows(hold_pi, 5.0)
    check_rows(hold_aw, 5.0)
    if any(row[13] != 0.0 for row in hold_aw):
        raise AssertionError("Expected all positive integration blocked in this 1 V scenario")
    if [r[3] for r in hold_aw] != [r[3] for r in hold_pi]:
        raise AssertionError("Expected the same saturated speed response")
    if hold_pi[-1][13] <= 20.0:
        raise AssertionError("Expected ordinary PI windup in the chosen scenario")
    print("PASS: native AW ABI, non-saturating equivalence, fresh state, held outputs, windup prevention")

    options = {"simulation_time_s": RECOVERY_DURATION_S, "target_drop_time_s": TARGET_DROP_TIME_S}
    recovery_pi = simulate_pi(proportional, ordinary, limiter, 2.0, 8.0, 1.0, **options)
    recovery_aw = simulate_aw(proportional, conditional, limiter, 2.0, 8.0, 1.0, **options)
    check_rows(recovery_pi, RECOVERY_DURATION_S, TARGET_DROP_TIME_S)
    check_rows(recovery_aw, RECOVERY_DURATION_S, TARGET_DROP_TIME_S)
    pi_metrics = recovery_metrics(recovery_pi, 1.0)
    aw_metrics = recovery_metrics(recovery_aw, 1.0)
    if pi_metrics["release_upper_delay_s"] is None or aw_metrics["release_upper_delay_s"] != 0.0:
        raise AssertionError("Expected immediate AW release and recorded ordinary PI release")
    if pi_metrics["release_upper_delay_s"] <= aw_metrics["release_upper_delay_s"]:
        raise AssertionError("Unexpected release ordering in this scenario")
    if (pi_metrics["stop_band_delay_s"] is None or aw_metrics["stop_band_delay_s"] is None
            or pi_metrics["stop_band_delay_s"] <= aw_metrics["stop_band_delay_s"]):
        raise AssertionError("Unexpected stop-band ordering in this scenario")
    print(f"PASS: target drop on control tick, {len(recovery_aw)} samples/controller, release and stop-band metrics")
    zero = simulate_aw(proportional, conditional, limiter, 2.0, 8.0, 0.0)
    if any(row[3] != 0.0 or row[5] != 0.0 or row[13] != 0.0 for row in zero):
        raise AssertionError("Unexpected output/integration at zero capability")
    for bad in (-1.0, math.nan, math.inf):
        for kp, ki, limit in ((bad, 8.0, 1.0), (2.0, bad, 1.0), (2.0, 8.0, bad)):
            try:
                simulate_aw(proportional, conditional, limiter, kp, ki, limit)
            except ValueError:
                pass
            else:
                raise AssertionError("Invalid AW parameter accepted")
    for options in ({"simulation_time_s": 0.0}, {"simulation_time_s": 1e-13}, {"simulation_time_s": 2.5005},
                    {"target_drop_time_s": 0.505}, {"target_drop_time_s": 0.5},
                    {"target_drop_time_s": 6.0}, {"target_drop_time_s": math.nan}):
        try:
            simulate_aw(proportional, conditional, limiter, 2.0, 8.0, 1.0, **options)
        except ValueError:
            pass
        else:
            raise AssertionError("Invalid duration/target-drop timing accepted")
    print("PASS: zero capability, invalid gains/capability/duration/event timing rejected")


if __name__ == "__main__":
    main()
