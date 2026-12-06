"""Offline motor simulation using the user's native C PI, without anti-windup."""

import argparse
import csv
import ctypes
import math

from closed_loop_p import (
    CONTROL_PERIOD_S,
    MODEL_STEP_S,
    OUTPUT_DIR,
    SIMULATION_TIME_S,
    STEP_TIME_S,
    load_library,
    simulate as simulate_p,
)

import matplotlib.pyplot as plt


class SpeedI(ctypes.Structure):
    _fields_ = [("integral_v", ctypes.c_float)]


def load_pi_controller():
    library = load_library()
    return bind_pi_functions(library)


def bind_pi_functions(library):
    proportional = library.speed_p_output
    proportional.argtypes = [ctypes.c_float] * 3
    proportional.restype = ctypes.c_float
    controller = library.speed_pi_update
    controller.argtypes = [ctypes.POINTER(SpeedI)] + [ctypes.c_float] * 5
    controller.restype = ctypes.c_float
    limiter = library.voltage_limit
    limiter.argtypes = [ctypes.c_float] * 3
    limiter.restype = ctypes.c_float
    return proportional, controller, limiter


def simulate_pi(proportional, controller, limiter, kp, ki, voltage_limit_v=6.0, *,
                simulation_time_s=SIMULATION_TIME_S, target_drop_time_s=None):
    if not math.isfinite(ki) or ki < 0:
        raise ValueError("ki must be finite and nonnegative")
    integral = SpeedI(integral_v=0.0)
    terms = []

    def update(target, measured, gain):
        requested = float(controller(ctypes.byref(integral), target, measured,
                                     gain, ki, CONTROL_PERIOD_S))
        # P is pure: call it for logging; never call the stateful PI twice per tick.
        p_v = float(proportional(target, measured, gain))
        if not math.isfinite(p_v) or not math.isfinite(integral.integral_v):
            raise ArithmeticError("Non-finite C P/I state")
        terms.append((p_v, float(integral.integral_v)))
        return requested

    base_rows = simulate_p(update, kp, limiter, voltage_limit_v,
                           simulation_time_s=simulation_time_s,
                           target_drop_time_s=target_drop_time_s)
    rows = []
    term_index = -1
    for row in base_rows:
        if row[8]:
            term_index += 1
        rows.append(row + (ki, *terms[term_index]))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kp", type=float, default=2.0)
    parser.add_argument("--ki", type=float, default=8.0)
    parser.add_argument("--voltage-limit", type=float, default=6.0,
                        help="Symmetric capability in V (default: 6)")
    args = parser.parse_args()
    for name, value in (("kp", args.kp), ("ki", args.ki), ("voltage-limit", args.voltage_limit)):
        if not math.isfinite(value) or value < 0:
            parser.error(f"--{name} must be finite and nonnegative")

    proportional, controller, limiter = load_pi_controller()
    rows = simulate_pi(proportional, controller, limiter, args.kp, args.ki, args.voltage_limit)
    reference = simulate_p(proportional, args.kp, limiter, args.voltage_limit)
    OUTPUT_DIR.mkdir(exist_ok=True)
    stem = f"closed_loop_pi_kp{args.kp:g}_ki{args.ki:g}_limit{args.voltage_limit:g}"
    csv_path = OUTPUT_DIR / f"{stem}.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("time_s", "kp", "target_rad_s", "speed_rad_s", "error_rad_s",
                         "voltage_v", "current_a", "position_rad", "control_tick",
                         "requested_voltage_v", "saturated", "ki", "p_voltage_v",
                         "i_voltage_v", "p_reference_speed_rad_s"))
        writer.writerows(row + (baseline[3],) for row, baseline in zip(rows, reference))

    times, _, targets, speeds, errors, applied, _, _, _, requests, _, _, p_terms, i_terms = zip(*rows)
    reference_speeds = [row[3] for row in reference]
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(10, 10), layout="constrained")
    fig.suptitle("Native C PI speed loop | Teaching model, not hardware data\n"
                 f"Kp={args.kp:g}, Ki={args.ki:g}, limit +/-{args.voltage_limit:g} V | No anti-windup")
    axes[0].step(times, targets, where="post", color="#64748b", linestyle="--", label="Target")
    axes[0].plot(times, reference_speeds, color="#94a3b8", label="P (same voltage limit)")
    axes[0].plot(times, speeds, color="#0369a1", linewidth=2, label="PI")
    axes[0].set_ylabel("Speed (rad/s)")
    axes[0].legend(loc="right")
    axes[1].plot(times, [row[4] for row in reference], color="#94a3b8", label="P error")
    axes[1].plot(times, errors, color="#7e22ce", linewidth=2, label="PI error")
    axes[1].set_ylabel("Error (rad/s)")
    axes[1].legend(loc="right")
    axes[2].step(times, p_terms, where="post", color="#0369a1", label="P term")
    axes[2].step(times, i_terms, where="post", color="#047857", linewidth=2, label="I term")
    axes[2].set_ylabel("P and I (V)")
    axes[2].legend(loc="right")
    axes[3].step(times, requests, where="post", color="#64748b", linestyle="--", label="Requested")
    axes[3].step(times, applied, where="post", color="#b45309", label="Applied")
    axes[3].set_ylabel("Voltage (V)")
    axes[3].set_xlabel("Simulated time (s)")
    axes[3].legend(loc="right")
    for axis in axes:
        axis.grid(True, alpha=0.25)
        axis.axvline(STEP_TIME_S, color="#64748b", linestyle=":", linewidth=1)
    png_path = OUTPUT_DIR / f"{stem}.png"
    fig.savefig(png_path, dpi=150)
    plt.close(fig)

    print("MODEL SIMULATION ONLY - native user C P/I/PI/limiter; no anti-windup")
    print(f"Kp={args.kp:g}, Ki={args.ki:g}; control period={CONTROL_PERIOD_S:g} s; model step={MODEL_STEP_S:g} s")
    print(f"P reference final speed (same limit): {reference[-1][3]:.9f} rad/s")
    print(f"PI final speed: {speeds[-1]:.9f} rad/s; error: {errors[-1]:.9f} rad/s")
    print(f"Final P: {p_terms[-1]:.9f} V; I: {i_terms[-1]:.9f} V; applied: {applied[-1]:.9f} V")
    print(f"Peak speed: {max(speeds):.9f} rad/s; maximum applied magnitude: {max(abs(v) for v in applied):.9f} V")
    print(f"Saturated control ticks: {sum(row[10] for row in rows if row[8])}")
    print(f"CSV: {csv_path}")
    print(f"Plot: {png_path}")


if __name__ == "__main__":
    main()
