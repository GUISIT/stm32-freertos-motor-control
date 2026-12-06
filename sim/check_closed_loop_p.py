"""Check the native C boundary, sampled output hold, and P-loop equilibrium."""

import math

from closed_loop_p import (
    CONTROL_PERIOD_S,
    MODEL_STEP_S,
    SIMULATION_TIME_S,
    STEP_TIME_S,
    load_controller,
    simulate,
    theoretical_steady_speed,
)
from motor_model import MotorParameters


def main():
    controller, limiter = load_controller()
    if not math.isclose(controller(1.0, 0.73, 2.0), 0.54, abs_tol=1e-6):
        raise AssertionError("C float argument/return boundary check failed")

    final_errors = {}
    for kp in (0.0, 2.0, 4.0):
        rows = simulate(controller, kp)
        expected_count = round(SIMULATION_TIME_S / MODEL_STEP_S) + 1
        control_steps = round(CONTROL_PERIOD_S / MODEL_STEP_S)
        step_index = round(STEP_TIME_S / MODEL_STEP_S)
        if len(rows) != expected_count:
            raise AssertionError("Wrong sample count")
        for index, row in enumerate(rows):
            if not all(math.isfinite(value) for value in row):
                raise AssertionError("Non-finite recorded state")
            if not math.isclose(row[0], index * MODEL_STEP_S, abs_tol=1e-12):
                raise AssertionError("Wrong model time grid")
            if row[8] != int(index % control_steps == 0):
                raise AssertionError("Wrong control tick")
            if index % control_steps != 0 and row[5] != rows[index - 1][5]:
                raise AssertionError("Output changed between control ticks")
            if index < step_index and any(row[column] != 0.0 for column in range(2, 8)):
                raise AssertionError("Motion before the target step")
        if not math.isclose(rows[step_index][5], kp, abs_tol=1e-6):
            raise AssertionError("Initial control voltage does not come from the C controller")
        if not math.isclose(rows[-1][3], theoretical_steady_speed(kp), abs_tol=1e-6):
            raise AssertionError("Final speed differs from the independent equilibrium calculation")
        if kp == 0 and any(row[3] != 0.0 for row in rows):
            raise AssertionError("Zero gain should leave the motor stationary")
        final_errors[kp] = rows[-1][4]
        print(f"PASS Kp={kp:g}: {len(rows)} samples, output hold, final speed={rows[-1][3]:.9f} rad/s")
    if not 0 < final_errors[4.0] < final_errors[2.0]:
        raise AssertionError("Expected a smaller positive steady error for Kp=4 in this model")
    for invalid in (-1.0, math.nan, math.inf):
        try:
            simulate(controller, invalid)
        except ValueError:
            pass
        else:
            raise AssertionError("Invalid gain was accepted")
    print("PASS: native C calls, time grid, output hold, equilibrium, gain comparison, invalid gain rejection")

    limited = simulate(controller, 20.0, limiter, 6.0)
    step_index = round(STEP_TIME_S / MODEL_STEP_S)
    if limited[step_index][9] != 20.0 or limited[step_index][5] != 6.0:
        raise AssertionError("Initial request/applied voltage are not 20 V / 6 V")
    if limited[step_index][10] != 1:
        raise AssertionError("Initial clipping flag is missing")
    for index, row in enumerate(limited):
        if not all(math.isfinite(value) for value in row) or abs(row[5]) > 6.0:
            raise AssertionError("Invalid limited voltage/state")
        if row[10] != int(row[9] != row[5]):
            raise AssertionError("Clipping flag does not match request/applied difference")
        if index % control_steps != 0 and row[5] != limited[index - 1][5]:
            raise AssertionError("Limited output changed between control ticks")
    if not math.isclose(limited[-1][3], theoretical_steady_speed(20.0), abs_tol=1e-6):
        raise AssertionError("Unsaturated final operating point changed unexpectedly")
    if any(row[5] != 0.0 or row[3] != 0.0 for row in simulate(controller, 20.0, limiter, 0.0)):
        raise AssertionError("Zero voltage capability should leave the motor stationary")
    low_limit = simulate(controller, 20.0, limiter, 1.0)
    p = MotorParameters()
    speed_at_one_volt = p.torque_constant_nm_per_a / (
        p.resistance_ohm * p.damping_nm_per_rad_s
        + p.torque_constant_nm_per_a * p.back_emf_v_per_rad_s)
    if not math.isclose(low_limit[-1][3], speed_at_one_volt, abs_tol=1e-6):
        raise AssertionError("Continuously saturated equilibrium is wrong")
    for invalid in (-1.0, math.nan, math.inf):
        try:
            simulate(controller, 20.0, limiter, invalid)
        except ValueError:
            pass
        else:
            raise AssertionError("Invalid voltage capability was accepted")
    print("PASS: C voltage limiter, request/applied logging, output hold, 6 V / 1 V / 0 V capability")


if __name__ == "__main__":
    main()
