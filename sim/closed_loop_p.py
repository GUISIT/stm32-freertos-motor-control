"""Sampled speed feedback using the student's compiled C proportional controller."""

import argparse
import csv
import ctypes
import math
import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]
OUTPUT_DIR = ROOT / "output"
os.environ.setdefault("MPLCONFIGDIR", str(OUTPUT_DIR / ".matplotlib"))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from motor_model import DCMotor, MotorParameters


TARGET_SPEED_RAD_S = 1.0
STEP_TIME_S = 0.5
SIMULATION_TIME_S = 5.0
MODEL_STEP_S = 0.001
CONTROL_PERIOD_S = 0.010


def load_library(target="speed_p_controller"):
    """Build a native C target; the default preserves earlier controller demos."""
    build_dir = ROOT / "build"
    cache_file = build_dir / "CMakeCache.txt"
    if not cache_file.exists():
        raise FileNotFoundError("Missing build/CMakeCache.txt; configure CMake in the root build directory first.")
    tools = {}
    for line in cache_file.read_text(encoding="utf-8").splitlines():
        if line.startswith(("CMAKE_COMMAND:", "CMAKE_C_COMPILER:")):
            key, value = line.split("=", 1)
            tools[key.split(":", 1)[0]] = value
    environment = os.environ.copy()
    environment["PATH"] = str(Path(tools["CMAKE_C_COMPILER"]).parent) + os.pathsep + environment.get("PATH", "")
    subprocess.run(
        [tools["CMAKE_COMMAND"], "--build", str(build_dir), "--target", target],
        check=True,
        env=environment,
    )
    return ctypes.CDLL(str(build_dir / f"{target}.dll"))


def load_controller():
    library = load_library()
    controller = library.speed_p_output
    controller.argtypes = [ctypes.c_float, ctypes.c_float, ctypes.c_float]
    controller.restype = ctypes.c_float
    limiter = library.voltage_limit
    limiter.argtypes = [ctypes.c_float, ctypes.c_float, ctypes.c_float]
    limiter.restype = ctypes.c_float
    return controller, limiter


def simulate(controller, kp, limiter=None, voltage_limit_v=None, *,
             simulation_time_s=SIMULATION_TIME_S, target_drop_time_s=None):
    if not math.isfinite(kp) or kp < 0:
        raise ValueError("kp must be finite and nonnegative")
    if voltage_limit_v is not None:
        if not math.isfinite(voltage_limit_v) or voltage_limit_v < 0:
            raise ValueError("voltage_limit_v must be finite and nonnegative")
        if limiter is None:
            raise ValueError("A C voltage limiter is required when a limit is specified")
    if not math.isfinite(simulation_time_s) or simulation_time_s <= 0:
        raise ValueError("simulation_time_s must be finite and positive")
    model_steps = round(simulation_time_s / MODEL_STEP_S)
    if model_steps < 1 or not math.isclose(model_steps * MODEL_STEP_S, simulation_time_s, abs_tol=1e-12):
        raise ValueError("Simulation duration must align with the model time grid")
    control_steps = round(CONTROL_PERIOD_S / MODEL_STEP_S)
    step_index = round(STEP_TIME_S / MODEL_STEP_S)
    if control_steps < 1 or not math.isclose(control_steps * MODEL_STEP_S, CONTROL_PERIOD_S):
        raise ValueError("The control period must be an integer multiple of the model step")
    if step_index % control_steps != 0:
        raise ValueError("The target step must coincide with a control tick")
    drop_index = None
    if target_drop_time_s is not None:
        if (not math.isfinite(target_drop_time_s)
                or not STEP_TIME_S < target_drop_time_s <= simulation_time_s):
            raise ValueError("Target drop must be after the rising step and within the simulation")
        drop_index = round(target_drop_time_s / MODEL_STEP_S)
        if (not math.isclose(drop_index * MODEL_STEP_S, target_drop_time_s, abs_tol=1e-12)
                or drop_index % control_steps != 0):
            raise ValueError("The target drop must coincide with a control tick")

    motor = DCMotor()
    requested_v = 0.0
    voltage_v = 0.0
    saturated = 0
    rows = []
    for index in range(model_steps + 1):
        time_s = index * MODEL_STEP_S
        target = TARGET_SPEED_RAD_S if index >= step_index else 0.0
        if drop_index is not None and index >= drop_index:
            target = 0.0
        state = motor.state
        control_tick = index % control_steps == 0
        if control_tick:
            requested_v = float(controller(target, state.speed_rad_s, kp))
            if not math.isfinite(requested_v):
                raise ArithmeticError("C controller returned a non-finite voltage")
            voltage_v = requested_v
            if voltage_limit_v is not None:
                voltage_v = float(limiter(requested_v, -voltage_limit_v, voltage_limit_v))
                if not math.isfinite(voltage_v):
                    raise ArithmeticError("C voltage limiter returned a non-finite voltage")
            saturated = int(voltage_v != requested_v)
        # shortcut: ideal feedback and average voltage; add encoder and driver dynamics later.
        rows.append((time_s, kp, target, state.speed_rad_s, target - state.speed_rad_s,
                     voltage_v, state.current_a, state.position_rad, int(control_tick),
                     requested_v, saturated))
        if index < model_steps:
            motor.step(voltage_v, MODEL_STEP_S)
    return rows


def theoretical_steady_speed(kp):
    p = MotorParameters()
    dc_gain = p.torque_constant_nm_per_a / (
        p.resistance_ohm * p.damping_nm_per_rad_s
        + p.torque_constant_nm_per_a * p.back_emf_v_per_rad_s
    )
    return TARGET_SPEED_RAD_S * kp * dc_gain / (1 + kp * dc_gain)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kp", type=float, default=2.0, help="C controller proportional gain (default: 2)")
    parser.add_argument("--voltage-limit", type=float, default=None,
                        help="Symmetric voltage bound in V; omitted means unlimited")
    args = parser.parse_args()
    if not math.isfinite(args.kp) or args.kp < 0:
        parser.error("--kp must be finite and nonnegative")
    if args.voltage_limit is not None and (not math.isfinite(args.voltage_limit) or args.voltage_limit < 0):
        parser.error("--voltage-limit must be finite and nonnegative")

    controller, limiter = load_controller()
    rows = simulate(controller, args.kp, limiter, args.voltage_limit)
    OUTPUT_DIR.mkdir(exist_ok=True)
    stem = f"closed_loop_p_kp{args.kp:g}"
    if args.voltage_limit is not None:
        stem += f"_limit{args.voltage_limit:g}"
    csv_path = OUTPUT_DIR / f"{stem}.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("time_s", "kp", "target_rad_s", "speed_rad_s", "error_rad_s",
                         "voltage_v", "current_a", "position_rad", "control_tick",
                         "requested_voltage_v", "saturated"))
        writer.writerows(rows)

    times, _, targets, speeds, errors, voltages, _, _, _, requests, _ = zip(*rows)
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(10, 8), layout="constrained")
    limit_label = "" if args.voltage_limit is None else f" | limit +/-{args.voltage_limit:g} V"
    fig.suptitle(f"C P speed loop | Kp={args.kp:g}{limit_label} | Teaching model")
    axes[0].step(times, targets, where="post", color="#64748b", linestyle="--", label="Target")
    axes[0].plot(times, speeds, color="#0369a1", linewidth=2, label="Actual")
    axes[0].set_ylabel("Speed (rad/s)")
    axes[0].legend(loc="right")
    axes[1].plot(times, errors, color="#7e22ce", linewidth=2)
    axes[1].set_ylabel("Error (rad/s)")
    if args.voltage_limit is not None:
        axes[2].step(times, requests, where="post", color="#64748b", linestyle="--", label="Requested")
    axes[2].step(times, voltages, where="post", color="#b45309", linewidth=2, label="Applied")
    axes[2].set_ylabel("Voltage (V)")
    axes[2].set_xlabel("Simulated time (s)")
    axes[2].legend(loc="upper right")
    for axis in axes:
        axis.grid(True, alpha=0.25)
        axis.axvline(STEP_TIME_S, color="#64748b", linestyle=":", linewidth=1)
    png_path = OUTPUT_DIR / f"{stem}.png"
    fig.savefig(png_path, dpi=150)
    plt.close(fig)

    print("MODEL SIMULATION ONLY - uses the user's compiled C functions, no integral")
    print(f"Kp: {args.kp:g}; control period: {CONTROL_PERIOD_S:g} s; model step: {MODEL_STEP_S:g} s")
    print(f"Voltage limit: {'none' if args.voltage_limit is None else str(args.voltage_limit) + ' V'}")
    print(f"Final speed: {speeds[-1]:.9f} rad/s; unlimited P equilibrium (reference): {theoretical_steady_speed(args.kp):.9f} rad/s")
    print(f"Final error: {errors[-1]:.9f} rad/s; final voltage: {voltages[-1]:.9f} V")
    print(f"Peak speed: {max(speeds):.9f} rad/s; maximum applied voltage magnitude: {max(abs(v) for v in voltages):.9f} V")
    print(f"CSV: {csv_path}")
    print(f"Plot: {png_path}")


if __name__ == "__main__":
    main()
