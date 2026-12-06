"""Small model checks; deliberately independent of plotting and any controller."""

import math
import unittest

from motor_model import DCMotor, MotorParameters, MotorState


def run(voltage, duration=5.0, dt=0.001, load=0.0):
    motor = DCMotor()
    for _ in range(round(duration / dt)):
        motor.step(voltage, dt, load)
    return motor.state


def analytical_step(voltage, time_s):
    # Closed-form zero-state step response, derived from the transfer denominator.
    p = MotorParameters()
    a = p.inductance_h * p.inertia_kg_m2
    b = p.inductance_h * p.damping_nm_per_rad_s + p.resistance_ohm * p.inertia_kg_m2
    c = p.resistance_ohm * p.damping_nm_per_rad_s + p.torque_constant_nm_per_a * p.back_emf_v_per_rad_s
    r1 = (-b + math.sqrt(b * b - 4 * a * c)) / (2 * a)
    r2 = (-b - math.sqrt(b * b - 4 * a * c)) / (2 * a)
    e1, e2 = math.exp(r1 * time_s), math.exp(r2 * time_s)
    steady_speed = voltage * p.torque_constant_nm_per_a / c
    speed = steady_speed * (1 + (r2 * e1 - r1 * e2) / (r1 - r2))
    position = steady_speed * (
        time_s + (r2 * math.expm1(r1 * time_s) / r1
                  - r1 * math.expm1(r2 * time_s) / r2) / (r1 - r2)
    )
    acceleration = steady_speed * r1 * r2 * (e1 - e2) / (r1 - r2)
    current = (p.inertia_kg_m2 * acceleration + p.damping_nm_per_rad_s * speed) / p.torque_constant_nm_per_a
    return MotorState(current, speed, position)


class ModelChecks(unittest.TestCase):
    def test_zero_input_stays_at_rest(self):
        self.assertEqual(run(0.0), MotorState())

    def test_full_transient_matches_analytical_solution(self):
        motor = DCMotor()
        max_error = 0.0
        for index in range(1, 5001):
            actual = motor.step(6.0, 0.001)
            expected = analytical_step(6.0, index * 0.001)
            for name in ("current_a", "speed_rad_s", "position_rad"):
                max_error = max(max_error, abs(getattr(actual, name) - getattr(expected, name)))
        self.assertLess(max_error, 1e-8)
        print(f"Maximum transient absolute error (A, rad/s, rad): {max_error:.3e}")

    def test_negative_voltage_reverses_all_states(self):
        forward, reverse = run(6.0), run(-6.0)
        for name in ("current_a", "speed_rad_s", "position_rad"):
            self.assertAlmostEqual(getattr(forward, name), -getattr(reverse, name), places=12)

    def test_load_changes_steady_speed_and_torque_balance(self):
        p = MotorParameters()
        voltage, load = 6.0, 0.1
        state = run(voltage, load=load)
        expected_speed = (
            p.torque_constant_nm_per_a * voltage - p.resistance_ohm * load
        ) / (p.resistance_ohm * p.damping_nm_per_rad_s
             + p.torque_constant_nm_per_a * p.back_emf_v_per_rad_s)
        self.assertAlmostEqual(state.speed_rad_s, expected_speed, places=7)
        self.assertAlmostEqual(p.torque_constant_nm_per_a * state.current_a,
                               p.damping_nm_per_rad_s * state.speed_rad_s + load, places=7)

    def test_smaller_step_reduces_numerical_error(self):
        expected = analytical_step(6.0, 0.1).speed_rad_s
        coarse_error = abs(run(6.0, duration=0.1, dt=0.01).speed_rad_s - expected)
        fine_error = abs(run(6.0, duration=0.1, dt=0.001).speed_rad_s - expected)
        self.assertLess(fine_error, coarse_error / 100)

    def test_rejects_invalid_parameters_and_inputs(self):
        with self.assertRaises(ValueError):
            MotorParameters(inductance_h=0)
        motor = DCMotor()
        for dt in (0, -0.001, math.nan, math.inf):
            with self.assertRaises(ValueError):
                motor.step(6.0, dt)
        with self.assertRaises(ValueError):
            motor.step(math.nan, 0.001)


if __name__ == "__main__":
    unittest.main(verbosity=2)
