"""启动—停止—再启动：真实 C 应用 + Python 教学电机模型。"""

import argparse
import csv
import ctypes
from dataclasses import asdict
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import sys
import subprocess

from closed_loop_p import CONTROL_PERIOD_S, MODEL_STEP_S, OUTPUT_DIR, ROOT, load_library
from closed_loop_position import PositionConfig, PositionController, make_config, source_hashes
from motor_model import DCMotor, MotorParameters

# 1. 实验配置：同一时刻先设目标，再启动；全部事件落在控制周期上。
DURATION_S = 15.0
START_S, STOP_S, RESTART_S = 0.5, 1.0, 2.0
TARGET_RAD = 1.0
EVENTS = ((START_S, "set_target", TARGET_RAD), (START_S, "start", None),
          (STOP_S, "stop", None), (RESTART_S, "start", None))
STOPPED, RUNNING = 0, 1


# 2. 语言桥接：字段类型、顺序和对齐与 motion_app.h 保持一致。
class MotionSample(ctypes.Structure):
    _fields_ = [
        ("measured_position_rad", ctypes.c_float),
        ("measured_speed_rad_s", ctypes.c_float),
        ("voltage_requested_v", ctypes.c_float),
        ("feedback_valid", ctypes.c_bool),
    ]


class MotionStatus(ctypes.Structure):
    _fields_ = [("state", ctypes.c_int), ("fault", ctypes.c_int)] + [
        (name, ctypes.c_float) for name in (
            "target_position_rad", "measured_position_rad", "measured_speed_rad_s",
            "voltage_requested_v", "voltage_applied_v",
        )
    ] + [("feedback_valid", ctypes.c_bool)]


class MotionApp(ctypes.Structure):
    _fields_ = [("controller", PositionController), ("state", ctypes.c_int),
                ("fault", ctypes.c_int), ("target_position_rad", ctypes.c_float),
                ("voltage_applied_v", ctypes.c_float), ("sample", MotionSample)]


def load_app():
    library = load_library("motion_app_host")
    pointer = ctypes.POINTER(MotionApp)
    library.motion_app_init.argtypes = [pointer, ctypes.POINTER(PositionConfig)]
    library.motion_app_init.restype = ctypes.c_bool
    library.motion_app_set_target.argtypes = [pointer, ctypes.c_float]
    library.motion_app_set_target.restype = ctypes.c_bool
    for name in ("motion_app_start", "motion_app_step"):
        function = getattr(library, name)
        function.argtypes = [pointer, ctypes.c_float, ctypes.c_float, ctypes.c_bool]
        function.restype = ctypes.c_bool
    library.motion_app_stop.argtypes = [pointer]
    library.motion_app_stop.restype = None
    library.motion_app_get_status.argtypes = [pointer, ctypes.POINTER(MotionStatus)]
    library.motion_app_get_status.restype = ctypes.c_bool
    return library


def app_snapshot(app):
    # 只读已有状态；为了记录数据不能再计算一拍控制器。
    return {"state": app.state, "fault": app.fault,
            "target_position_rad": float(app.target_position_rad),
            "voltage_applied_v": float(app.voltage_applied_v),
            "integral_v": float(app.controller.speed_integrator.integral_v)}


# 3. 场景命令：调用 C 的公开接口，绝不直接改 app.state 或模型运动状态。
def apply_event(library, app, motor, event):
    time_s, command, value = event
    before_app, before_model = app_snapshot(app), asdict(motor.state)
    pointer, feedback = ctypes.byref(app), motor.state
    if command == "set_target":
        accepted = library.motion_app_set_target(pointer, value)
    elif command == "start":
        accepted = library.motion_app_start(pointer, feedback.position_rad, feedback.speed_rad_s, True)
    elif command == "stop":
        library.motion_app_stop(pointer)
        accepted = True  # stop 返回 void；非空对象调用完成即可。
    else:
        raise ValueError(f"Unknown command: {command}")
    if not accepted:
        raise RuntimeError(f"Command rejected at t={time_s:g}s: {command}")
    return {"time_s": time_s, "command": command, "value": value, "accepted": True,
            "app_before": before_app, "app_after": app_snapshot(app),
            "model_before": before_model, "model_after": asdict(motor.state)}


# 4. 仿真调度：1 ms 推模型，10 ms 算控制；模拟时间不使用 sleep。
def simulate(library):
    config, app, motor = make_config(), MotionApp(), DCMotor()
    if not library.motion_app_init(ctypes.byref(app), ctypes.byref(config)):
        raise RuntimeError("C application initialization failed")
    steps = round(DURATION_S / MODEL_STEP_S)
    control_steps = round(CONTROL_PERIOD_S / MODEL_STEP_S)
    event_ticks = [round(event[0] / MODEL_STEP_S) for event in EVENTS]
    if any(tick < 0 or tick > steps or tick % control_steps or
           not math.isclose(tick * MODEL_STEP_S, event[0], rel_tol=0, abs_tol=1e-12)
           for tick, event in zip(event_ticks, EVENTS)):
        raise ValueError("Events must coincide with control ticks within the simulation")
    if event_ticks != sorted(event_ticks):
        raise ValueError("Events must be in chronological order")
    rows, event_log, next_event = [], [], 0
    for index in range(steps + 1):
        control_tick = index % control_steps == 0
        if control_tick:
            while next_event < len(EVENTS) and event_ticks[next_event] == index:
                event_log.append(apply_event(library, app, motor, EVENTS[next_event]))
                next_event += 1
            feedback = motor.state
            # 本 demo 通信一直健康；异常通信场景另做，不能冒充真实超时检测。
            ok = library.motion_app_step(ctypes.byref(app), feedback.position_rad, feedback.speed_rad_s, True)
            if not ok:
                raise RuntimeError(f"Unexpected control failure at t={index * MODEL_STEP_S:g}s")
        state = motor.state
        row = {"time_s": index * MODEL_STEP_S, "control_tick": int(control_tick),
               "position_rad": state.position_rad, "speed_rad_s": state.speed_rad_s,
               "current_a": state.current_a}
        row.update(app_snapshot(app))
        rows.append(row)
        if index < steps:
            # shortcut: 理想反馈与平均电压；不含编码器、PWM 和真实驱动动态。
            # 停止时仍推进模型；控制积分 V 与模型电流 A 是不同状态。
            motor.step(app.voltage_applied_v, MODEL_STEP_S)
    return rows, event_log, config


# 5. 自动验收：场景的预期与采集的数据分开检查，失败给出时刻和字段。
def assess(rows, event_log, config):
    def require(condition, message):
        if not condition:
            raise AssertionError(message)

    steps = round(DURATION_S / MODEL_STEP_S)
    period = round(CONTROL_PERIOD_S / MODEL_STEP_S)
    start, stop, restart = [round(t / MODEL_STEP_S) for t in (START_S, STOP_S, RESTART_S)]
    require(len(rows) == steps + 1, "wrong sample count")
    require([(e["time_s"], e["command"]) for e in event_log] ==
            [(t, command) for t, command, _ in EVENTS], "wrong command sequence")
    for index, row in enumerate(rows):
        label = f"t={row['time_s']:.3f}s"
        expected_state = RUNNING if start <= index < stop or index >= restart else STOPPED
        require(all(math.isfinite(value) for value in row.values()), label + ": non-finite data")
        require(math.isclose(row["time_s"], index * MODEL_STEP_S, rel_tol=0, abs_tol=1e-12), label + ": time grid")
        require(row["control_tick"] == int(index % period == 0), label + ": control tick")
        require(row["state"] == expected_state and row["fault"] == 0, label + ": state/fault")
        require(row["target_position_rad"] == (TARGET_RAD if index >= start else 0.0), label + ": target")
        require(abs(row["voltage_applied_v"]) <= config.voltage_limit_v + 1e-6, label + ": voltage bound")
        if expected_state == STOPPED:
            require(row["voltage_applied_v"] == 0.0 and row["integral_v"] == 0.0, label + ": stopped output")
        if index and not row["control_tick"]:
            require(all(row[name] == rows[index - 1][name] for name in
                        ("state", "fault", "target_position_rad", "voltage_applied_v", "integral_v")),
                    label + ": application changed between control ticks")
    for event in event_log:
        require(event["accepted"], "command was not accepted")
        require(event["model_before"] == event["model_after"], "command directly changed motor state")
        index = round(event["time_s"] / MODEL_STEP_S)
        require(all(event["model_after"][key] == rows[index][key]
                    for key in ("position_rad", "speed_rad_s", "current_a")),
                "event and trace snapshots disagree")
        if event["command"] in ("start", "stop"):
            after = event["app_after"]
            require(after["voltage_applied_v"] == 0.0 and after["integral_v"] == 0.0,
                    "command must zero output before the next control update")
    stop_event = event_log[2]
    require(abs(stop_event["model_before"]["speed_rad_s"]) > 0.01, "stop did not occur during motion")
    coast = rows[restart]["position_rad"] - rows[stop]["position_rad"]
    require(abs(coast) > 1e-6, "model did not advance during stop")
    require(math.isclose(rows[start]["integral_v"], 0.04, abs_tol=1e-6) and
            math.isclose(rows[start]["voltage_applied_v"], 1.04, abs_tol=1e-6), "first C control tick")
    tail = [row for row in rows if row["time_s"] >= DURATION_S - 1.0]
    require(all(abs(TARGET_RAD - row["position_rad"]) <= 0.01 and abs(row["speed_rad_s"]) <= 0.01
                for row in tail), "final 1s did not meet joint position/speed bands")
    return {"sample_count": len(rows), "control_updates": sum(row["control_tick"] for row in rows),
            "speed_at_stop_rad_s": rows[stop]["speed_rad_s"],
            "position_at_stop_rad": rows[stop]["position_rad"],
            "stopped_displacement_rad": coast,
            "final_position_error_rad": TARGET_RAD - rows[-1]["position_rad"],
            "final_speed_rad_s": rows[-1]["speed_rad_s"],
            "max_abs_voltage_v": max(abs(row["voltage_applied_v"]) for row in rows)}


# 6. 结果输出：CSV 是原始数据；曲线用于理解，不能代替上面的自动判据。
def write_artifacts(rows, folder):
    with (folder / "trace.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    import matplotlib.pyplot as plt
    times = [row["time_s"] for row in rows]
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(11, 10), layout="constrained")
    fig.suptitle("C MotionApp: start - stop - restart | Teaching model, not hardware data")
    panels = ((("target_position_rad", "position_rad"), "Position (rad)"),
              (("speed_rad_s",), "Speed (rad/s)"),
              (("voltage_applied_v", "integral_v"), "Voltage (V)"),
              (("state",), "Application state"))
    for axis, (names, unit) in zip(axes, panels):
        for name in names:
            values = [row[name] for row in rows]
            if name in ("position_rad", "speed_rad_s"):
                axis.plot(times, values, label=name)
            else:
                axis.step(times, values, where="post", label=name)
        axis.set_ylabel(unit)
        axis.grid(True, alpha=0.25)
        axis.axvspan(STOP_S, RESTART_S, color="#64748b", alpha=0.15)
        for time_s in (START_S, STOP_S, RESTART_S):
            axis.axvline(time_s, color="#64748b", linestyle=":", linewidth=1)
        axis.legend(loc="best")
    axes[3].set_yticks([STOPPED, RUNNING], ["STOPPED", "RUNNING"])
    axes[3].set_ylim(-0.15, 1.15)
    axes[-1].set_xlabel("Simulated time (s); shaded interval = stopped")
    fig.savefig(folder / "trace.png", dpi=150)
    plt.close(fig)


# 7. 程序入口：依次组装以上各部分，最后保存可追溯的 JSON 报告。
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, help="New output directory; existing data is not overwritten")
    args = parser.parse_args()
    folder = args.output_dir or OUTPUT_DIR / "motion_app_demo" / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    folder.mkdir(parents=True, exist_ok=False)
    hashes = source_hashes()
    for name in ("motion_app_demo.py", "check_motion_app_demo.py"):
        path = ROOT / "sim" / name
        hashes[f"sim/{name}"] = hashlib.sha256(path.read_bytes()).hexdigest()
    report = {"schema_version": 1, "kind": "teaching_model_only", "python": sys.version,
              "created_at_utc": datetime.now(timezone.utc).isoformat(),
              "model": asdict(MotorParameters()), "model_step_s": MODEL_STEP_S,
              "control_period_s": CONTROL_PERIOD_S, "duration_s": DURATION_S,
              "source_sha256": hashes}
    try:
        library = load_app()
        rows, events, config = simulate(library)
        report["config"] = {name: getattr(config, name) for name, _ in config._fields_}
        report["events"] = events
        write_artifacts(rows, folder)
        report["metrics"] = assess(rows, events, config)
        report["passed"] = True
        print("[PASS] start -> stop -> restart")
        print(json.dumps(report["metrics"], indent=2))
    except (AssertionError, ArithmeticError, RuntimeError, ValueError, OSError, subprocess.CalledProcessError) as error:
        report.update(passed=False, error=str(error))
        print(f"[FAIL] {error}")
    (folder / "summary.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
    print(f"MODEL ONLY; results: {folder.resolve()}")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

