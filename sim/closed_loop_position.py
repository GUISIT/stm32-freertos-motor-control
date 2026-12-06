"""Offline position loop using the student's C controller and a teaching motor."""

import argparse
import csv
import ctypes
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import sys

from closed_loop_p import CONTROL_PERIOD_S, MODEL_STEP_S, OUTPUT_DIR, ROOT, load_library
from closed_loop_pi import SpeedI
from motor_model import DCMotor, MotorParameters


class PositionConfig(ctypes.Structure):
    # Keep field order and the existing C spelling identical to the public header.
    _fields_ = [(name, ctypes.c_float) for name in (
        "kp_position_per_s", "kp_speed", "ki_speed", "speeed_limit_rad_s",
        "voltage_limit_v", "dt_s",
    )]


class PositionController(ctypes.Structure):
    _fields_ = [("config", PositionConfig), ("speed_integrator", SpeedI)]


class PositionOutput(ctypes.Structure):
    _fields_ = [(name, ctypes.c_float) for name in (
        "position_error_rad", "speed_requested_rad_s", "speed_reference_rad_s",
        "speed_error_rad_s", "p_voltage_v", "i_voltage_v",
        "voltage_requested_v", "voltage_applied_v",
    )] + [("speed_limited", ctypes.c_bool), ("voltage_limited", ctypes.c_bool)]


@dataclass(frozen=True)
class Scenario:
    name: str
    duration_s: float
    targets: tuple
    voltage_limit_v: float = 6.0
    loads: tuple = ((0.0, 0.0),)


SCENARIOS = {
    "positive_step": Scenario("positive_step", 15.0, ((0.0, 0.0), (0.5, 1.0))),
    "negative_step": Scenario("negative_step", 15.0, ((0.0, 0.0), (0.5, -1.0))),
    "target_reverse": Scenario("target_reverse", 30.0, ((0.0, 0.0), (0.5, 1.0), (10.0, -1.0))),
    "voltage_6v": Scenario("voltage_6v", 30.0, ((0.0, 0.0), (0.5, 3.0))),
    "voltage_1v": Scenario("voltage_1v", 30.0, ((0.0, 0.0), (0.5, 3.0)), 1.0),
    "load_recovery": Scenario("load_recovery", 30.0, ((0.0, 0.0), (0.5, 1.0)),
                              loads=((0.0, 0.0), (12.0, 0.01), (18.0, 0.0))),
}


def make_config(voltage_limit_v=6.0):
    return PositionConfig(0.5, 2.0, 8.0, 0.8, voltage_limit_v, CONTROL_PERIOD_S)


def load_position_controller():
    library = load_library()
    library.position_controller_init.argtypes = [ctypes.POINTER(PositionController), ctypes.POINTER(PositionConfig)]
    library.position_controller_init.restype = ctypes.c_bool
    library.position_controller_update.argtypes = [
        ctypes.POINTER(PositionController), ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.POINTER(PositionOutput),
    ]
    library.position_controller_update.restype = ctypes.c_bool
    library.position_controller_reset.argtypes = [ctypes.POINTER(PositionController)]
    library.position_controller_reset.restype = None
    return library


def grid_index(value, label):
    if not math.isfinite(value) or value < 0:
        raise ValueError(f"{label} must be finite and nonnegative")
    index = round(value / MODEL_STEP_S)
    if not math.isclose(index * MODEL_STEP_S, value, rel_tol=0, abs_tol=1e-12):
        raise ValueError(f"{label} must align with the model grid")
    return index


def prepare(scenario, config):
    for name, _ in PositionConfig._fields_:
        value = getattr(config, name)
        if not math.isfinite(value) or value < 0:
            raise ValueError(f"{name} must be finite and nonnegative")
    # Compare the canonical grid period after the same float32 conversion as C.
    control_steps = round(float(config.dt_s) / MODEL_STEP_S)
    if control_steps < 1 or ctypes.c_float(control_steps * MODEL_STEP_S).value != config.dt_s:
        raise ValueError("dt_s must be positive and align with the model grid")
    steps = grid_index(scenario.duration_s, "duration")
    if steps < 1:
        raise ValueError("duration must contain at least one model step")
    profiles = []
    for label, events in (("target", scenario.targets), ("load", scenario.loads)):
        if not events or events[0][0] != 0.0:
            raise ValueError(f"{label} profile must start at zero")
        converted = []
        for time_s, value in events:
            index = grid_index(time_s, label)
            if not math.isfinite(value) or index > steps or (converted and index <= converted[-1][0]):
                raise ValueError(f"Invalid {label} profile")
            if label == "target" and index % control_steps:
                raise ValueError("Target changes must coincide with control ticks")
            converted.append((index, value))
        profiles.append(converted)
    return steps, control_steps, *profiles


def simulate_position(library, scenario, config=None):
    config = make_config(scenario.voltage_limit_v) if config is None else config
    steps, control_steps, targets, loads = prepare(scenario, config)
    controller = PositionController()
    output = PositionOutput()
    if not library.position_controller_init(ctypes.byref(controller), ctypes.byref(config)):
        raise RuntimeError(f"{scenario.name}: C initialization failed")
    motor = DCMotor()
    target_index = load_index = 0
    rows = []
    for index in range(steps + 1):
        while target_index + 1 < len(targets) and index >= targets[target_index + 1][0]:
            target_index += 1
        while load_index + 1 < len(loads) and index >= loads[load_index + 1][0]:
            load_index += 1
        target, load = targets[target_index][1], loads[load_index][1]
        time_s = index * MODEL_STEP_S
        state = motor.state
        control_tick = index % control_steps == 0
        if control_tick:
            ok = library.position_controller_update(
                ctypes.byref(controller), target, state.position_rad,
                state.speed_rad_s, ctypes.byref(output))
            if not ok:
                raise RuntimeError(f"{scenario.name}: C update failed at t={time_s:.6f}s")
        # Snapshot fields are held between ticks; tracking_error uses current feedback.
        row = {
            "time_s": time_s, "target_position_rad": target,
            "position_rad": state.position_rad, "speed_rad_s": state.speed_rad_s,
            "current_a": state.current_a, "load_torque_nm": load,
            "control_tick": int(control_tick),
            "tracking_error_rad": target - state.position_rad,
        }
        row.update({name: int(getattr(output, name)) if kind is ctypes.c_bool else float(getattr(output, name))
                    for name, kind in PositionOutput._fields_})
        if not all(math.isfinite(value) for value in row.values()):
            raise ArithmeticError(f"{scenario.name}: non-finite state/output at t={time_s:.6f}s")
        rows.append(row)
        if index < steps:
            # shortcut: ideal feedback and average voltage; encoder/driver dynamics are later work.
            motor.step(output.voltage_applied_v, MODEL_STEP_S, load)
    return rows


def segment_metrics(rows, event_time_s):
    last_bad = -1
    for index, row in enumerate(rows):
        if abs(row["tracking_error_rad"]) > 0.01 or abs(row["speed_rad_s"]) > 0.01:
            last_bad = index
    stable_start = last_bad + 1
    delay = None
    if stable_start < len(rows) and rows[-1]["time_s"] - rows[stable_start]["time_s"] >= 1.0 - 1e-12:
        delay = rows[stable_start]["time_s"] - event_time_s
    return {
        "event_time_s": event_time_s,
        "settling_delay_s": delay,
        "final_position_error_rad": rows[-1]["tracking_error_rad"],
        "peak_abs_speed_rad_s": max(abs(row["speed_rad_s"]) for row in rows),
        "peak_above_target_rad": max(0.0, max(-row["tracking_error_rad"] for row in rows)),
        "peak_below_target_rad": max(0.0, max(row["tracking_error_rad"] for row in rows)),
    }


def assess_position(rows, scenario, config, *, require_settled=True):
    steps, control_steps, targets, loads = prepare(scenario, config)

    def require(condition, field, row):
        if not condition:
            raise AssertionError(f"{scenario.name} at t={row['time_s']:.6f}s: {field}")

    if len(rows) != steps + 1:
        raise AssertionError(f"{scenario.name}: wrong sample count")
    for index, row in enumerate(rows):
        require(all(math.isfinite(value) for value in row.values()), "non-finite value", row)
        require(math.isclose(row["time_s"], index * MODEL_STEP_S, rel_tol=0, abs_tol=1e-12), "time grid", row)
        require(row["control_tick"] == int(index % control_steps == 0), "control tick", row)
        require(row["target_position_rad"] == [value for tick, value in targets if tick <= index][-1],
                "target profile", row)
        require(row["load_torque_nm"] == [value for tick, value in loads if tick <= index][-1],
                "load profile", row)
        require(math.isclose(row["tracking_error_rad"], row["target_position_rad"] - row["position_rad"],
                             rel_tol=0, abs_tol=1e-9), "tracking error", row)
        require(abs(row["speed_reference_rad_s"]) <= config.speeed_limit_rad_s + 1e-6, "speed reference bound", row)
        require(abs(row["voltage_applied_v"]) <= config.voltage_limit_v + 1e-6, "applied voltage bound", row)
        require(math.isclose(row["voltage_requested_v"], row["p_voltage_v"] + row["i_voltage_v"],
                             rel_tol=1e-6, abs_tol=1e-6), "requested voltage must equal P+I", row)
        require(row["speed_limited"] == int(abs(row["speed_requested_rad_s"]) > config.speeed_limit_rad_s),
                "speed limit flag", row)
        require(row["voltage_limited"] == int(abs(row["voltage_requested_v"]) > config.voltage_limit_v),
                "voltage limit flag", row)
        if row["control_tick"]:
            require(math.isclose(row["position_error_rad"], row["tracking_error_rad"], abs_tol=1e-6),
                    "control position error", row)
            require(math.isclose(row["speed_error_rad_s"], row["speed_reference_rad_s"] - row["speed_rad_s"],
                                 abs_tol=1e-6), "control speed error", row)
        elif index:
            require(all(row[name] == rows[index - 1][name] for name, _ in PositionOutput._fields_),
                    "snapshot changed between control ticks", row)
    event_times = sorted({time for time, _ in scenario.targets + scenario.loads if time > 0}) or [0.0]
    segments = []
    for index, start in enumerate(event_times):
        end = event_times[index + 1] if index + 1 < len(event_times) else scenario.duration_s + MODEL_STEP_S
        selected = [row for row in rows if start <= row["time_s"] < end]
        metrics = segment_metrics(selected, start)
        if require_settled and metrics["settling_delay_s"] is None:
            raise AssertionError(f"{scenario.name}: no final 1s joint settling after event at {start:g}s")
        segments.append(metrics)
    return {
        "sample_count": len(rows),
        "control_updates": sum(row["control_tick"] for row in rows),
        "max_abs_applied_voltage_v": max(abs(row["voltage_applied_v"]) for row in rows),
        "voltage_limited_ticks": sum(row["voltage_limited"] for row in rows if row["control_tick"]),
        "speed_limited_ticks": sum(row["speed_limited"] for row in rows if row["control_tick"]),
        "segments": segments,
    }


def write_artifacts(rows, scenario, folder, plots=True):
    with (folder / f"{scenario.name}.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    if not plots:
        return
    import matplotlib.pyplot as plt
    times = [row["time_s"] for row in rows]
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(10, 10), layout="constrained")
    fig.suptitle(f"Native C position loop | {scenario.name}\nTeaching model, not hardware data")
    for axis, names, unit in (
        (axes[0], ("target_position_rad", "position_rad"), "Position (rad)"),
        (axes[1], ("speed_reference_rad_s", "speed_rad_s"), "Speed (rad/s)"),
        (axes[2], ("p_voltage_v", "i_voltage_v"), "P / I (V)"),
        (axes[3], ("voltage_requested_v", "voltage_applied_v"), "Voltage (V)"),
    ):
        for name in names:
            axis.plot(times, [row[name] for row in rows], label=name)
        axis.set_ylabel(unit)
        axis.grid(True, alpha=0.25)
        axis.legend(loc="best")
        for event in sorted({time for time, _ in scenario.targets + scenario.loads if time > 0}):
            axis.axvline(event, color="#64748b", linestyle=":", linewidth=1)
    axes[-1].set_xlabel("Simulated time (s)")
    fig.savefig(folder / f"{scenario.name}.png", dpi=150)
    plt.close(fig)


def source_hashes():
    paths = [ROOT / "CMakeLists.txt", *sorted((ROOT / "src").glob("*.[ch]"))]
    paths += sorted((ROOT / "tests").glob("*.c"))
    paths += [ROOT / "sim" / name for name in (
        "closed_loop_position.py", "check_closed_loop_position.py",
        "closed_loop_p.py", "closed_loop_pi.py", "motor_model.py",
    )]
    return {path.relative_to(ROOT).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in paths if path.is_file()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    choice = parser.add_mutually_exclusive_group()
    choice.add_argument("--scenario", choices=SCENARIOS, default="positive_step")
    choice.add_argument("--all", action="store_true", help="Run the six agreed dynamic scenarios")
    parser.add_argument("--output-dir", type=Path, help="New result directory; existing directories are not overwritten")
    parser.add_argument("--no-plots", action="store_true")
    args = parser.parse_args()
    folder = args.output_dir or OUTPUT_DIR / "position" / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    folder.mkdir(parents=True, exist_ok=False)
    library = load_position_controller()
    report = {
        "schema_version": 1, "kind": "teaching_model_only",
        "created_at_utc": datetime.now(timezone.utc).isoformat(),
        "python": sys.version, "model": asdict(MotorParameters()),
        "model_step_s": MODEL_STEP_S, "source_sha256": source_hashes(), "cases": [],
    }
    for scenario in SCENARIOS.values() if args.all else (SCENARIOS[args.scenario],):
        config = make_config(scenario.voltage_limit_v)
        result = {"scenario": asdict(scenario), "config": {name: getattr(config, name) for name, _ in config._fields_}}
        try:
            rows = simulate_position(library, scenario, config)
            write_artifacts(rows, scenario, folder, plots=not args.no_plots)
            result["metrics"] = assess_position(rows, scenario, config)
            result["passed"] = True
            print(f"[PASS] {scenario.name}: settling delays {[m['settling_delay_s'] for m in result['metrics']['segments']]}")
        except (AssertionError, ArithmeticError, RuntimeError, ValueError) as error:
            result.update(passed=False, error=str(error))
            print(f"[FAIL] {error}")
        report["cases"].append(result)
    report["passed"] = all(case["passed"] for case in report["cases"])
    (folder / "summary.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
    print(f"MODEL ONLY; results: {folder.resolve()}")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
