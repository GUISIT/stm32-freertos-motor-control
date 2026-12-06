"""Ideal brushed DC motor for teaching, not an identified 130 motor."""

from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class MotorParameters:
    resistance_ohm: float = 2.0
    inductance_h: float = 0.5
    torque_constant_nm_per_a: float = 0.1
    back_emf_v_per_rad_s: float = 0.1
    inertia_kg_m2: float = 0.02
    damping_nm_per_rad_s: float = 0.2

    def __post_init__(self):
        positive = (
            self.resistance_ohm,
            self.inductance_h,
            self.torque_constant_nm_per_a,
            self.back_emf_v_per_rad_s,
            self.inertia_kg_m2,
        )
        if any(not isfinite(value) or value <= 0 for value in positive):
            raise ValueError("Motor electrical constants and inertia must be finite and positive")
        if not isfinite(self.damping_nm_per_rad_s) or self.damping_nm_per_rad_s < 0:
            raise ValueError("Motor damping must be finite and nonnegative")


@dataclass
class MotorState:
    current_a: float = 0.0
    speed_rad_s: float = 0.0
    position_rad: float = 0.0


class DCMotor:
    def __init__(self, parameters: MotorParameters | None = None):
        self.parameters = parameters or MotorParameters()
        self.state = MotorState()

    def step(self, voltage_v: float, dt_s: float, load_torque_nm: float = 0.0):
        """Hold inputs constant for dt_s; return state at the END of that interval."""
        if not isfinite(dt_s) or dt_s <= 0:
            raise ValueError("dt_s must be finite and positive")
        if not isfinite(voltage_v) or not isfinite(load_torque_nm):
            raise ValueError("Motor inputs must be finite")

        p = self.parameters

        def derivatives(values):
            current, speed, _ = values
            return (
                (voltage_v - p.resistance_ohm * current - p.back_emf_v_per_rad_s * speed)
                / p.inductance_h,
                (p.torque_constant_nm_per_a * current - p.damping_nm_per_rad_s * speed
                 - load_torque_nm) / p.inertia_kg_m2,
                speed,
            )

        # RK4 integrates the plant; dt_s is simulated time, never a wall-clock sleep.
        values = (self.state.current_a, self.state.speed_rad_s, self.state.position_rad)
        k1 = derivatives(values)
        k2 = derivatives(tuple(x + dt_s * k / 2 for x, k in zip(values, k1)))
        k3 = derivatives(tuple(x + dt_s * k / 2 for x, k in zip(values, k2)))
        k4 = derivatives(tuple(x + dt_s * k for x, k in zip(values, k3)))
        updated = tuple(
            x + dt_s * (a + 2 * b + 2 * c + d) / 6
            for x, a, b, c, d in zip(values, k1, k2, k3, k4)
        )
        if not all(isfinite(value) for value in updated):
            raise ArithmeticError("Non-finite motor state: check parameters and integration step")
        self.state = MotorState(*updated)
        return self.state
