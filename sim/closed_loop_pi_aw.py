"""Compare the user's ordinary C PI and C conditional integration in two scenarios."""

import argparse
import csv
import ctypes
import math

from closed_loop_p import (
    CONTROL_PERIOD_S, MODEL_STEP_S, OUTPUT_DIR, SIMULATION_TIME_S, STEP_TIME_S,
    load_library,
)
from closed_loop_pi import SpeedI, bind_pi_functions, simulate_pi

import matplotlib.pyplot as plt


TARGET_DROP_TIME_S = 5.0
RECOVERY_DURATION_S = 25.0
STOP_BAND_RAD_S = 0.01


def load_aw_controllers():
    library = load_library()
    proportional, ordinary, limiter = bind_pi_functions(library)
    conditional = library.speed_pi_aw_update
    conditional.argtypes = [ctypes.POINTER(SpeedI)] + [ctypes.c_float] * 7
    conditional.restype = ctypes.c_float
    return proportional, ordinary, conditional, limiter


def simulate_aw(proportional, conditional, limiter, kp, ki, voltage_limit_v=1.0, *,
                simulation_time_s=SIMULATION_TIME_S, target_drop_time_s=None):
    if not math.isfinite(voltage_limit_v) or voltage_limit_v < 0:
        raise ValueError("voltage_limit_v must be finite and nonnegative")

    def update(state, target, measured, gain, integral_gain, period):
        return conditional(state, target, measured, gain, integral_gain, period,
                           -voltage_limit_v, voltage_limit_v)

    return simulate_pi(proportional, update, limiter, kp, ki, voltage_limit_v,
                       simulation_time_s=simulation_time_s,
                       target_drop_time_s=target_drop_time_s)


def recovery_metrics(rows, voltage_limit_v):
    drop_index = round(TARGET_DROP_TIME_S / MODEL_STEP_S)
    tail = rows[drop_index:]
    if not tail or tail[0][0] != TARGET_DROP_TIME_S or tail[0][2] != 0.0:
        raise ValueError("Expected the recovery scenario with a zero target at the drop")
    released = next((row[0] - TARGET_DROP_TIME_S for row in tail
                     if voltage_limit_v > 0 and row[5] < voltage_limit_v - 1e-6), None)
    outside = [index for index, row in enumerate(tail) if abs(row[3]) > STOP_BAND_RAD_S]
    if not outside:
        settled = 0.0
    elif outside[-1] == len(tail) - 1:
        settled = None
    else:
        settled = tail[outside[-1] + 1][0] - TARGET_DROP_TIME_S
    return {
        "i_before_drop_v": rows[drop_index - 1][13],
        "i_at_drop_v": tail[0][13],
        "applied_at_drop_v": tail[0][5],
        "release_upper_delay_s": released,
        "stop_band_delay_s": settled,
        "minimum_speed_after_drop_rad_s": min(row[3] for row in tail),
        "final_speed_rad_s": tail[-1][3],
    }


def export_comparison(scenario, ordinary, conditional, kp, ki, voltage_limit_v):
    OUTPUT_DIR.mkdir(exist_ok=True)
    stem = f"closed_loop_pi_aw_{scenario}_kp{kp:g}_ki{ki:g}_limit{voltage_limit_v:g}"
    csv_path = OUTPUT_DIR / f"{stem}.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("time_s", "target_rad_s", "pi_speed_rad_s", "aw_speed_rad_s",
                         "pi_error_rad_s", "aw_error_rad_s", "pi_p_voltage_v", "aw_p_voltage_v",
                         "pi_i_voltage_v", "aw_i_voltage_v", "pi_requested_voltage_v",
                         "aw_requested_voltage_v", "pi_voltage_v", "aw_voltage_v",
                         "pi_saturated", "aw_saturated", "control_tick", "kp", "ki", "voltage_limit_v"))
        for pi, aw in zip(ordinary, conditional, strict=True):
            writer.writerow((pi[0], pi[2], pi[3], aw[3], pi[4], aw[4], pi[12], aw[12],
                             pi[13], aw[13], pi[9], aw[9], pi[5], aw[5], pi[10], aw[10],
                             pi[8], kp, ki, voltage_limit_v))

    times = [row[0] for row in ordinary]
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(10, 10), layout="constrained")
    fig.suptitle("Native C PI vs conditional integration | Teaching model\n"
                 f"{scenario} | Kp={kp:g}, Ki={ki:g}, limit +/-{voltage_limit_v:g} V")
    axes[0].step(times, [r[2] for r in ordinary], where="post", color="#64748b", linestyle="--", label="Target")
    for rows, color, label in ((ordinary, "#b45309", "Ordinary PI"),
                               (conditional, "#0369a1", "Conditional PI")):
        axes[0].plot(times, [r[3] for r in rows], color=color, linewidth=2, label=label)
        axes[1].step(times, [r[13] for r in rows], where="post", color=color, label=label)
        axes[2].step(times, [r[9] for r in rows], where="post", color=color, label=label)
        axes[3].step(times, [r[5] for r in rows], where="post", color=color, label=label)
    for axis, ylabel in zip(axes, ("Speed (rad/s)", "I term (V)", "Requested (V)", "Applied (V)")):
        axis.set_ylabel(ylabel)
        axis.grid(True, alpha=0.25)
        axis.axvline(STEP_TIME_S, color="#64748b", linestyle=":", linewidth=1)
        if scenario == "recovery":
            axis.axvline(TARGET_DROP_TIME_S, color="#475569", linestyle=":", linewidth=1)
        axis.legend(loc="upper right")
    axes[3].set_xlabel("Simulated time (s)")
    png_path = OUTPUT_DIR / f"{stem}.png"
    fig.savefig(png_path, dpi=150)
    plt.close(fig)
    print(f"CSV: {csv_path}")
    print(f"Plot: {png_path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kp", type=float, default=2.0)
    parser.add_argument("--ki", type=float, default=8.0)
    parser.add_argument("--voltage-limit", type=float, default=1.0)
    args = parser.parse_args()
    for name, value in (("kp", args.kp), ("ki", args.ki), ("voltage-limit", args.voltage_limit)):
        if not math.isfinite(value) or value < 0:
            parser.error(f"--{name} must be finite and nonnegative")
    proportional, ordinary, conditional, limiter = load_aw_controllers()
    print("MODEL SIMULATION ONLY - user's C algorithms unchanged")
    print(f"Control period={CONTROL_PERIOD_S:g} s; model step={MODEL_STEP_S:g} s")
    for scenario, duration, drop in (("hold", SIMULATION_TIME_S, None),
                                     ("recovery", RECOVERY_DURATION_S, TARGET_DROP_TIME_S)):
        options = {"simulation_time_s": duration, "target_drop_time_s": drop}
        pi_rows = simulate_pi(proportional, ordinary, limiter, args.kp, args.ki, args.voltage_limit, **options)
        aw_rows = simulate_aw(proportional, conditional, limiter, args.kp, args.ki, args.voltage_limit, **options)
        print(f"Scenario: {scenario}, duration={duration:g} simulated seconds")
        print(f"Final speed PI/AW: {pi_rows[-1][3]:.9f} / {aw_rows[-1][3]:.9f} rad/s")
        print(f"Final I PI/AW: {pi_rows[-1][13]:.9f} / {aw_rows[-1][13]:.9f} V")
        if drop is not None:
            print(f"Target drops to zero at {drop:g} s; stop band +/-{STOP_BAND_RAD_S:g} rad/s")
            for name, rows in (("PI", pi_rows), ("AW", aw_rows)):
                print(f"{name} recovery metrics: {recovery_metrics(rows, args.voltage_limit)}")
        export_comparison(scenario, pi_rows, aw_rows, args.kp, args.ki, args.voltage_limit)


if __name__ == "__main__":
    main()
