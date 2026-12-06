"""Lesson 01: a fixed voltage step, CSV recording, and three response plots."""

import csv
import os
from pathlib import Path

OUTPUT_DIR = Path(__file__).resolve().parents[1] / "output"
# Keep the plotting cache in the project, including on restricted Windows setups.
os.environ.setdefault("MPLCONFIGDIR", str(OUTPUT_DIR / ".matplotlib"))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from motor_model import DCMotor


# First exercise: change only INPUT_VOLTAGE_V, keeping the time grid unchanged.
INPUT_VOLTAGE_V = 3.0
STEP_TIME_S = 0.5
SIMULATION_TIME_S = 5.0
MODEL_STEP_S = 0.001

def main():
    motor = DCMotor()
    sample_count = round(SIMULATION_TIME_S / MODEL_STEP_S)
    step_index = round(STEP_TIME_S / MODEL_STEP_S)
    rows = []

    for index in range(sample_count + 1):
        time_s = index * MODEL_STEP_S
        voltage_v = INPUT_VOLTAGE_V if index >= step_index else 0.0
        # shortcut: ideal state feedback; add encoder quantization in the feedback lesson.
        state = motor.state
        rows.append((time_s, voltage_v, state.current_a, state.speed_rad_s, state.position_rad))
        if index < sample_count:
            motor.step(voltage_v, MODEL_STEP_S)

    OUTPUT_DIR.mkdir(exist_ok=True)
    csv_path = OUTPUT_DIR / "open_loop.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("time_s", "voltage_v", "current_a", "speed_rad_s", "position_rad"))
        writer.writerows(rows)

    times, voltages, _, speeds, positions = zip(*rows)
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(10, 8), layout="constrained")
    fig.suptitle("Lesson 01 | Open-loop DC motor | Teaching model, not hardware data")
    axes[0].step(times, voltages, where="post", color="#b45309", linewidth=2)
    axes[0].set_ylabel("Voltage (V)")
    axes[1].plot(times, speeds, color="#0369a1", linewidth=2)
    axes[1].set_ylabel("Speed (rad/s)")
    axes[2].plot(times, positions, color="#047857", linewidth=2)
    axes[2].set_ylabel("Position (rad)")
    axes[2].set_xlabel("Simulated time (s)")
    for axis in axes:
        axis.grid(True, alpha=0.25)
        axis.axvline(STEP_TIME_S, color="#64748b", linestyle=":", linewidth=1)
    png_path = OUTPUT_DIR / "open_loop.png"
    fig.savefig(png_path, dpi=150)
    plt.close(fig)

    p = motor.parameters
    steady_speed = (
        p.torque_constant_nm_per_a * INPUT_VOLTAGE_V
        / (p.resistance_ohm * p.damping_nm_per_rad_s
           + p.torque_constant_nm_per_a * p.back_emf_v_per_rad_s)
    )
    print("MODEL SIMULATION ONLY - not measurements of the 130 motor")
    print(f"Samples: {len(rows)}; model step: {MODEL_STEP_S:g} s")
    print(f"Voltage step: 0 -> {INPUT_VOLTAGE_V:g} V at {STEP_TIME_S:g} s")
    print(f"Final speed: {speeds[-1]:.9f} rad/s; theoretical steady speed: {steady_speed:.9f} rad/s")
    print(f"Final position: {positions[-1]:.9f} rad")
    print(f"CSV: {csv_path}")
    print(f"Plot: {png_path}")


if __name__ == "__main__":
    main()
