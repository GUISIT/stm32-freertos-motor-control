"""Check the C struct ABI, PI scheduling, fresh state and actuator capability."""

import ctypes
import math

from closed_loop_p import (
    CONTROL_PERIOD_S, MODEL_STEP_S, SIMULATION_TIME_S, STEP_TIME_S,
    simulate as simulate_p,
)
from closed_loop_pi import SpeedI, load_pi_controller, simulate_pi
from motor_model import MotorParameters


def main():
    proportional, controller, limiter = load_pi_controller()
    state = SpeedI(integral_v=0.0)
    for expected_request, expected_integral in ((0.404, 0.004), (0.408, 0.008)):
        actual = controller(ctypes.byref(state), 1.0, 0.8, 2.0, 2.0, 0.01)
        if not math.isclose(actual, expected_request, abs_tol=1e-6):
            raise AssertionError("C pointer/float return boundary failed")
        if not math.isclose(state.integral_v, expected_integral, abs_tol=1e-6):
            raise AssertionError("C did not update the Python-owned struct")
    print("PASS: native C struct pointer and float ABI, persistent state")

    baseline = simulate_p(proportional, 2.0, limiter, 6.0)
    zero_ki = simulate_pi(proportional, controller, limiter, 2.0, 0.0, 6.0)
    if [row[:11] for row in zero_ki] != baseline or any(row[13] != 0.0 for row in zero_ki):
        raise AssertionError("Ki=0 with zero initial state must match P")
    rows = simulate_pi(proportional, controller, limiter, 2.0, 8.0, 6.0)
    if len(rows) != round(SIMULATION_TIME_S / MODEL_STEP_S) + 1:
        raise AssertionError("Wrong sample count")
    control_steps = round(CONTROL_PERIOD_S / MODEL_STEP_S)
    step_index = round(STEP_TIME_S / MODEL_STEP_S)
    for index, row in enumerate(rows):
        if not all(math.isfinite(value) for value in row) or abs(row[5]) > 6.0:
            raise AssertionError("Non-finite state or voltage beyond capability")
        if not math.isclose(row[0], index * MODEL_STEP_S, abs_tol=1e-12):
            raise AssertionError("Wrong time grid")
        if row[8] != int(index % control_steps == 0):
            raise AssertionError("Wrong control tick")
        if not math.isclose(row[9], row[12] + row[13], rel_tol=2e-7, abs_tol=1e-6):
            raise AssertionError("Logged P/I do not add to the C request")
        if row[10] != int(row[5] != row[9]):
            raise AssertionError("Saturation flag is inconsistent")
        if not row[8] and any(row[column] != rows[index - 1][column] for column in (5, 9, 10, 12, 13)):
            raise AssertionError("Output or controller state changed between ticks")
        if index < step_index and any(row[column] != 0.0 for column in (3, 5, 6, 7, 9, 12, 13)):
            raise AssertionError("Motion/integration before the target step")
    if not math.isclose(rows[step_index][13], 0.08, abs_tol=1e-6):
        raise AssertionError("First integration increment did not use the 10 ms period once")
    if abs(rows[-1][4]) >= 0.005:
        raise AssertionError("PI error at 5 s exceeds the 0.005 rad/s teaching check")
    p = MotorParameters()
    required_v = p.resistance_ohm * p.damping_nm_per_rad_s / p.torque_constant_nm_per_a + p.back_emf_v_per_rad_s
    if not math.isclose(rows[-1][13], required_v, abs_tol=0.03):
        raise AssertionError("I output is not near the independent equilibrium voltage")
    if simulate_pi(proportional, controller, limiter, 2.0, 8.0, 6.0) != rows:
        raise AssertionError("A new simulation retained old integral state")
    print(f"PASS: Ki=0 matches P, {len(rows)} finite samples, control hold, fresh state, final error={rows[-1][4]:.9f}")

    limited = simulate_pi(proportional, controller, limiter, 2.0, 8.0, 1.0)
    speed_at_one_volt = p.torque_constant_nm_per_a / (
        p.resistance_ohm * p.damping_nm_per_rad_s
        + p.torque_constant_nm_per_a * p.back_emf_v_per_rad_s)
    if not math.isclose(limited[-1][3], speed_at_one_volt, abs_tol=1e-6):
        raise AssertionError("PI incorrectly overcame the 1 V actuator capability")
    if limited[-1][13] <= limited[-1001][13]:
        raise AssertionError("Expected unprotected integral growth during persistent saturation")
    zero_capability = simulate_pi(proportional, controller, limiter, 2.0, 8.0, 0.0)
    if any(row[5] != 0.0 or row[3] != 0.0 for row in zero_capability):
        raise AssertionError("Zero capability must leave the motor stationary")
    for invalid in (-1.0, math.nan, math.inf):
        for kp, ki, capability in ((invalid, 8.0, 6.0), (2.0, invalid, 6.0), (2.0, 8.0, invalid)):
            try:
                simulate_pi(proportional, controller, limiter, kp, ki, capability)
            except ValueError:
                pass
            else:
                raise AssertionError("Invalid simulation parameter accepted")
    print("PASS: actuator 1 V / 0 V boundaries, unprotected windup observed, invalid inputs rejected")


if __name__ == "__main__":
    main()
