"""固定的通信/反馈异常场景：观察真实 C 应用的故障锁存与显式恢复。"""

import argparse
import csv
import ctypes
from dataclasses import asdict
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

from closed_loop_p import CONTROL_PERIOD_S, MODEL_STEP_S, OUTPUT_DIR, ROOT
from closed_loop_position import make_config, source_hashes
from motion_app_demo import MotionApp, app_snapshot, load_app
from motor_model import DCMotor, MotorParameters

# 固定一个场景。第三项是命令的预期结果，拒绝也可以是正确行为。
DURATION_S, TARGET_RAD = 17.0, 1.0
START_S, FAULT_S, HEALTHY_S, CLEAR_S, RESTART_S = 0.5, 1.0, 2.0, 3.0, 4.0
EVENTS = (
    (START_S, "set_target", True), (START_S, "start", True),
    (FAULT_S, "communication_lost", True), (1.5, "clear_fault", False),
    (HEALTHY_S, "communication_restored", True), (2.5, "start", False),
    (CLEAR_S, "clear_fault", True), (RESTART_S, "start", True),
)
STOPPED, RUNNING, FAULT = 0, 1, 2
COMM_TIMEOUT = 1
FEEDBACK_INVALID = 2
SCENARIOS = {
    "communication": {
        "duration_s": DURATION_S, "healthy_s": HEALTHY_S, "clear_s": CLEAR_S,
        "restart_s": RESTART_S, "fault_code": COMM_TIMEOUT, "events": EVENTS,
    },
    "feedback": {
        "duration_s": 16.0, "healthy_s": 1.01, "clear_s": 2.0,
        "restart_s": 3.0, "fault_code": FEEDBACK_INVALID,
        "events": (
            (START_S, "set_target", True), (START_S, "start", True),
            (FAULT_S, "feedback_invalid", True), (1.01, "feedback_restored", True),
            (1.5, "start", False), (2.0, "clear_fault", True), (3.0, "start", True),
        ),
    },
}


def load_fault_app():
    library = load_app()
    library.motion_app_clear_fault.argtypes = [
        ctypes.POINTER(MotionApp), ctypes.c_float, ctypes.c_float, ctypes.c_bool,
    ]
    library.motion_app_clear_fault.restype = ctypes.c_bool
    return library


def simulate(library, case="communication"):
    scenario = SCENARIOS[case]
    scheduled_events = scenario["events"]
    config, app, motor = make_config(), MotionApp(), DCMotor()
    if not library.motion_app_init(ctypes.byref(app), ctypes.byref(config)):
        raise RuntimeError("C application initialization failed")
    steps = round(scenario["duration_s"] / MODEL_STEP_S)
    period = round(CONTROL_PERIOD_S / MODEL_STEP_S)
    event_ticks = [round(event[0] / MODEL_STEP_S) for event in scheduled_events]
    if event_ticks != sorted(event_ticks) or any(
        tick < 0 or tick > steps or tick % period or
        not math.isclose(tick * MODEL_STEP_S, event[0], rel_tol=0, abs_tol=1e-12)
        for tick, event in zip(event_ticks, scheduled_events)
    ):
        raise ValueError("Events must align with ordered control ticks")
    rows, events, next_event = [], [], 0
    communication_ok, step_ok = True, True
    feedback_invalid = False
    measured_position, measured_speed = 0.0, 0.0
    for index in range(steps + 1):
        control_tick = index % period == 0
        if control_tick:
            while next_event < len(scheduled_events) and event_ticks[next_event] == index:
                time_s, command, _ = scheduled_events[next_event]
                before, model_before = app_snapshot(app), asdict(motor.state)
                before_bytes = bytes(app)
                if command == "set_target":
                    accepted = library.motion_app_set_target(ctypes.byref(app), TARGET_RAD)
                elif command in ("start", "clear_fault"):
                    function = getattr(library, "motion_app_" + command)
                    position = math.nan if feedback_invalid else motor.state.position_rad
                    accepted = function(ctypes.byref(app), position,
                                        motor.state.speed_rad_s, communication_ok)
                elif command in ("communication_lost", "communication_restored"):
                    # 仅改变外部输入；状态转换与归零由随后这一次 C step 完成。
                    communication_ok = command == "communication_restored"
                    accepted = True
                elif command in ("feedback_invalid", "feedback_restored"):
                    # 只破坏送给 C 的测量值，不能给真实模型状态写入 NaN。
                    feedback_invalid = command == "feedback_invalid"
                    accepted = True
                else:
                    raise ValueError(f"Unknown event: {command}")
                events.append({
                    "time_s": time_s, "command": command, "accepted": bool(accepted),
                    "communication_ok": communication_ok,
                    "app_before": before, "app_after": app_snapshot(app),
                    "app_unchanged": before_bytes == bytes(app),
                    "model_before": model_before, "model_after": asdict(motor.state),
                })
                next_event += 1
            # FAULT 下 false 是预期返回；先记录，不能一律当成脚本出错。
            measured_position = math.nan if feedback_invalid else ctypes.c_float(motor.state.position_rad).value
            measured_speed = ctypes.c_float(motor.state.speed_rad_s).value
            step_ok = library.motion_app_step(ctypes.byref(app), measured_position,
                                             measured_speed, communication_ok)
        row = {
            "time_s": index * MODEL_STEP_S, "control_tick": int(control_tick),
            "communication_ok": int(communication_ok), "step_ok": int(step_ok),
            "position_rad": motor.state.position_rad, "speed_rad_s": motor.state.speed_rad_s,
            "current_a": motor.state.current_a,
        }
        row.update(app_snapshot(app))
        if case == "feedback":
            # 空值明确表示注入的 NaN，另用有效标志解释，JSON 不写非标准 NaN。
            row.update(feedback_valid=int(not feedback_invalid),
                       feedback_position_rad=None if feedback_invalid else measured_position,
                       feedback_speed_rad_s=measured_speed)
        if not all(math.isfinite(value) for key, value in row.items() if key != "feedback_position_rad"):
            raise ArithmeticError(f"Non-finite trace at t={row['time_s']:g}s")
        rows.append(row)
        if index < steps:
            # shortcut: 平均端电压与指定的输入注入；不是传感器或硬件仿真。
            # 故障和停止时仍推进模型，不清零位置、速度或电流。
            motor.step(app.voltage_applied_v, MODEL_STEP_S)
    return rows, events, config


def assess(rows, events, config, case="communication"):
    scenario = SCENARIOS[case]
    def require(condition, message):
        if not condition:
            raise AssertionError(message)

    steps = round(scenario["duration_s"] / MODEL_STEP_S)
    period = round(CONTROL_PERIOD_S / MODEL_STEP_S)
    start, fault, healthy, clear, restart = [
        round(time_s / MODEL_STEP_S) for time_s in
        (START_S, FAULT_S, scenario["healthy_s"], scenario["clear_s"], scenario["restart_s"])
    ]
    require(len(rows) == steps + 1, "wrong sample count")
    require([(e["time_s"], e["command"], e["accepted"]) for e in events] == list(scenario["events"]),
            "unexpected event result")
    held_fields = ("communication_ok", "step_ok", "state", "fault", "target_position_rad",
                   "voltage_applied_v", "integral_v")
    if case == "feedback":
        held_fields += ("feedback_valid", "feedback_position_rad", "feedback_speed_rad_s")
    for index, row in enumerate(rows):
        label = f"t={row['time_s']:.3f}s"
        state = FAULT if fault <= index < clear else (
            RUNNING if start <= index < fault or index >= restart else STOPPED)
        require(all(math.isfinite(value) for key, value in row.items() if key != "feedback_position_rad"),
                label + ": non-finite data")
        require(math.isclose(row["time_s"], index * MODEL_STEP_S, rel_tol=0, abs_tol=1e-12),
                label + ": time grid")
        require(row["control_tick"] == int(index % period == 0), label + ": control tick")
        communication_ok = case == "feedback" or not fault <= index < healthy
        require(row["communication_ok"] == int(communication_ok), label + ": health")
        require(row["state"] == state, label + ": state/latch")
        require(row["fault"] == (scenario["fault_code"] if state == FAULT else 0), label + ": fault reason")
        require(row["step_ok"] == int(state != FAULT), label + ": step return")
        require(row["target_position_rad"] == (TARGET_RAD if index >= start else 0), label + ": target")
        require(abs(row["voltage_applied_v"]) <= config.voltage_limit_v + 1e-6, label + ": voltage bound")
        if case == "feedback":
            valid = not fault <= index < healthy
            require(row["feedback_valid"] == int(valid), label + ": feedback validity")
            if not valid:
                require(row["feedback_position_rad"] is None, label + ": NaN encoding")
            else:
                # 日志中的测量值是送入 C 的 float32，并在两次采样之间保持。
                sampled = rows[index - index % period]
                require(row["feedback_position_rad"] ==
                        ctypes.c_float(sampled["position_rad"]).value, label + ": measured position")
            require(row["feedback_speed_rad_s"] ==
                    ctypes.c_float(rows[index - index % period]["speed_rad_s"]).value,
                    label + ": measured speed")
        if state != RUNNING:
            require(row["voltage_applied_v"] == 0 and row["integral_v"] == 0,
                    label + ": disabled output/integral")
        if index and not row["control_tick"]:
            require(all(row[key] == rows[index - 1][key] for key in held_fields),
                    label + ": changed between control ticks")
    for event in events:
        require(event["model_before"] == event["model_after"], "event changed physical model")
        row = rows[round(event["time_s"] / MODEL_STEP_S)]
        require(all(event["model_after"][key] == row[key]
                    for key in ("position_rad", "speed_rad_s", "current_a")),
                "event/trace physical snapshot mismatch")
        if not event["accepted"]:
            require(event["app_unchanged"], "rejected command changed application")
        if event["accepted"] and event["command"] in ("start", "clear_fault"):
            require(event["app_after"]["voltage_applied_v"] == 0 and
                    event["app_after"]["integral_v"] == 0, "command published trial output")
    previous = rows[fault - period]
    require(abs(previous["voltage_applied_v"]) > 0.01 and abs(previous["integral_v"]) > 0.01,
            "fault must start from nonzero controller state")
    require(abs(rows[fault]["speed_rad_s"]) > 0.01, "fault did not occur during motion")
    displacement = rows[restart]["position_rad"] - rows[fault]["position_rad"]
    require(abs(displacement) > 1e-6, "physical model did not continue after fault")
    tail = [row for row in rows if row["time_s"] >= scenario["duration_s"] - 1.0]
    require(all(abs(TARGET_RAD - row["position_rad"]) <= 0.01 and abs(row["speed_rad_s"]) <= 0.01
                for row in tail), "final joint position/speed band")
    metrics = {
        "sample_count": len(rows), "control_updates": sum(row["control_tick"] for row in rows),
        "fault_detected_at_s": rows[fault]["time_s"],
        "voltage_before_fault_v": previous["voltage_applied_v"],
        "integral_before_fault_v": previous["integral_v"],
        "position_at_fault_rad": rows[fault]["position_rad"],
        "speed_at_fault_rad_s": rows[fault]["speed_rad_s"],
        "position_at_restart_rad": rows[restart]["position_rad"],
        "disabled_displacement_rad": displacement,
        "max_abs_disabled_voltage_v": max(abs(row["voltage_applied_v"]) for row in rows[fault:restart]),
        "final_position_error_rad": TARGET_RAD - rows[-1]["position_rad"],
        "final_speed_rad_s": rows[-1]["speed_rad_s"],
    }
    if case == "feedback":
        bad_samples = sum(row["control_tick"] and not row["feedback_valid"] for row in rows)
        require(bad_samples == 1, "expected exactly one invalid control sample")
        metrics["invalid_feedback_control_samples"] = bad_samples
        metrics["feedback_restored_at_s"] = rows[healthy]["time_s"]
    return metrics


def write_artifacts(rows, folder, case="communication"):
    scenario = SCENARIOS[case]
    with (folder / "trace.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    import matplotlib.pyplot as plt
    times = [row["time_s"] for row in rows]
    fig, axes = plt.subplots(5, 1, sharex=True, figsize=(11, 12))
    fig.subplots_adjust(left=0.13, right=0.98, bottom=0.07, top=0.92, hspace=0.18)
    title = ("C MotionApp: injected communication fault and explicit recovery\n"
             "Teaching model; communication_ok is injected, not a real bus timeout")
    if case == "feedback":
        title = ("C MotionApp: one NaN position sample and explicit recovery\n"
                 "Teaching model; true motor state stays finite; communication remains healthy")
    fig.suptitle(title)
    panels = (
        (("target_position_rad", "position_rad"), "Position (rad)"),
        (("speed_rad_s",), "Speed (rad/s)"),
        (("voltage_applied_v", "integral_v"), "Voltage (V)"),
        ((("feedback_valid" if case == "feedback" else "communication_ok"),),
         "Feedback" if case == "feedback" else "Communication"),
        (("state",), "Application"),
    )
    for axis, (names, unit) in zip(axes, panels):
        for name in names:
            if name in ("position_rad", "speed_rad_s"):
                axis.plot(times, [row[name] for row in rows], label=name)
            else:
                axis.step(times, [row[name] for row in rows], where="post", label=name)
        axis.set_ylabel(unit)
        axis.grid(True, alpha=0.25)
        axis.axvspan(FAULT_S, scenario["clear_s"], color="#ef4444", alpha=0.12)
        axis.axvspan(scenario["clear_s"], scenario["restart_s"], color="#64748b", alpha=0.12)
        for time_s in (START_S, FAULT_S, scenario["healthy_s"], scenario["clear_s"], scenario["restart_s"]):
            axis.axvline(time_s, color="#64748b", linestyle=":", linewidth=1)
        axis.legend(loc="upper right")
    axes[3].set_yticks([0, 1], ["NaN", "VALID"] if case == "feedback" else ["BAD", "GOOD"])
    axes[3].set_ylim(-0.15, 1.15)
    if case == "feedback":
        axes[3].scatter([FAULT_S], [0], color="#dc2626", zorder=4)
        axes[3].annotate("one NaN sample at 1.00 s; valid again at 1.01 s",
                         xy=(FAULT_S, 0), xytext=(1.35, 0.3), fontsize=8,
                         arrowprops={"arrowstyle": "->", "color": "#dc2626"})
    axes[4].set_yticks([STOPPED, RUNNING, FAULT], ["STOPPED", "RUNNING", "FAULT"])
    axes[4].set_ylim(-0.2, 2.3)
    labels = []
    markers = ((START_S, "START"), (FAULT_S, "NaN"),
               (scenario["clear_s"], "CLEAR"), (scenario["restart_s"], "START")) if case == "feedback" else (
                   (START_S, "START"), (FAULT_S, "BAD"), (HEALTHY_S, "GOOD"),
                   (CLEAR_S, "CLEAR"), (RESTART_S, "START"))
    for time_s, label in markers:
        labels.append(axes[4].text(time_s + 0.03, 2.15, label, fontsize=8, visible=False))
    axes[-1].set_xlabel("Simulated time (s); red = fault latched, gray = stopped")
    axes[-1].set_xlim(0, scenario["duration_s"])
    fig.savefig(folder / "trace.png", dpi=150)
    axes[-1].set_xlim(0, scenario["restart_s"] + 0.6)
    for label in labels:
        label.set_visible(True)
    fig.savefig(folder / "events_zoom.png", dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=SCENARIOS, default="communication",
                        help="Fixed scenario; communication preserves the original default")
    parser.add_argument("--output-dir", type=Path, help="New directory; existing data is not overwritten")
    args = parser.parse_args()
    scenario = SCENARIOS[args.case]
    output_name = "motion_app_feedback" if args.case == "feedback" else "motion_app_fault"
    folder = args.output_dir or OUTPUT_DIR / output_name / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    folder.mkdir(parents=True, exist_ok=False)
    hashes = source_hashes()
    for name in ("motion_app_demo.py", "motion_app_fault_demo.py", "check_motion_app_fault_demo.py",
                 "check_motion_app_feedback_demo.py"):
        hashes["sim/" + name] = hashlib.sha256((ROOT / "sim" / name).read_bytes()).hexdigest()
    report = {
        "schema_version": 2, "kind": "teaching_model_only", "python": sys.version, "case": args.case,
        "created_at_utc": datetime.now(timezone.utc).isoformat(), "model": asdict(MotorParameters()),
        "model_step_s": MODEL_STEP_S, "control_period_s": CONTROL_PERIOD_S,
        "duration_s": scenario["duration_s"], "source_sha256": hashes,
        "communication_source": "always healthy" if args.case == "feedback" else
                                "injected boolean; no UART/CAN or timeout timer",
    }
    if args.case == "feedback":
        report["feedback_injection"] = {
            "value": "NaN position", "at_s": FAULT_S, "restored_at_s": scenario["healthy_s"],
            "trace_encoding": "CSV blank/JSON null position plus feedback_valid=0; C receives actual NaN",
        }
    try:
        rows, events, config = simulate(load_fault_app(), args.case)
        report["config"] = {name: getattr(config, name) for name, _ in config._fields_}
        report["events"] = events
        write_artifacts(rows, folder, args.case)
        report["metrics"] = assess(rows, events, config, args.case)
        report["passed"] = True
        print(f"[PASS] {args.case} fault -> latch -> clear -> explicit restart")
        print(json.dumps(report["metrics"], indent=2))
    except (AssertionError, ArithmeticError, RuntimeError, ValueError, OSError, subprocess.CalledProcessError) as error:
        report.update(passed=False, error=str(error))
        print(f"[FAIL] {error}")
    (folder / "summary.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
    print(f"MODEL ONLY; results: {folder.resolve()}")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
