#!/usr/bin/env python3
"""PID_Motor_ContolSystem V1-D01 一键全量回归脚本。

依次执行：
  1. PC 主机 C11 构建（MinGW / CMake，检查 0 警告）
  2. 全部 20 个 PC C 单元测试与协议/状态机/CAN 回归目标
  3. 全部 9 个 Python 动力学模型、闭环仿真与板级工具离线检查
  4. ARM Cortex-M3 固件增量构建与 CAN 源码交叉编译语法检查（可用 --skip-arm 跳过）

每次运行在 output/pc_regression/<timestamp>/summary.json 保存机器可读摘要，
不覆盖历史结果；任一项失败立即标明命令与输出并以退出码 1 结束。
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
from typing import Any


PROJECT_ROOT = Path(__file__).resolve().parent.parent
PC_BUILD_DIR = PROJECT_ROOT / "build"
FW_BUILD_DIR = (
    PROJECT_ROOT / "firmware" / "PID_Motor_ContolSystem" / "build" / "Debug"
)
DEFAULT_CMAKE_EXE = Path(
    r"D:\develop\CLion 2026.2.3.1\bin\cmake\win\x64\bin\cmake.exe"
)
DEFAULT_ARM_GCC_EXE = Path(
    r"D:\develop\env\DevEnv\GNU-tools-for-STM32\bin\arm-none-eabi-gcc.exe"
)
OUTPUT_BASE = PROJECT_ROOT / "output" / "pc_regression"

C_DEMO_TARGETS = [
    "speed_p_demo",
    "voltage_limit_demo",
    "speed_i_demo",
    "speed_pi_demo",
    "speed_pi_aw_demo",
    "position_p_demo",
    "position_controller_demo",
    "motion_app_demo",
    "uart_protocol_demo",
    "uart_stream_demo",
    "uart_command_demo",
    "uart_position_demo",
    "uart_dispatch_demo",
    "uart_ack_demo",
    "motion_status_demo",
    "uart_status_demo",
    "comm_watchdog_demo",
    "uart_service_demo",
    "can_protocol_demo",
    "can_command_demo",
]

PYTHON_CHECK_SCRIPTS = [
    "sim/check_model.py",
    "sim/check_closed_loop_p.py",
    "sim/check_closed_loop_pi.py",
    "sim/check_closed_loop_pi_aw.py",
    "sim/check_closed_loop_position.py",
    "sim/check_motion_app_demo.py",
    "sim/check_motion_app_fault_demo.py",
    "sim/check_motion_app_feedback_demo.py",
    "tools/check_stm32_board_tool.py",
]


def resolve_tool(preferred: Path, fallback_name: str) -> str:
    if preferred.exists():
        return str(preferred)
    found = shutil.which(fallback_name)
    if found:
        return found
    return str(preferred)


def run_step(
    name: str,
    category: str,
    cmd: list[str],
    cwd: Path,
    env: dict[str, str],
    forbid_warnings: bool = False,
) -> dict[str, Any]:
    t0 = time.perf_counter()
    try:
        proc = subprocess.run(
            cmd,
            cwd=str(cwd),
            env=env,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
        )
        elapsed_s = round(time.perf_counter() - t0, 3)
        combined = (proc.stdout or "") + ("\n" + proc.stderr if proc.stderr else "")
        has_warning = forbid_warnings and ("warning:" in combined.lower())
        passed = (proc.returncode == 0) and not has_warning
        lines = [ln.strip() for ln in combined.splitlines() if ln.strip()]
        summary_line = lines[-1] if lines else ""
        if has_warning:
            summary_line = "检测到编译器 warning（要求 0 警告）"
        return {
            "name": name,
            "category": category,
            "passed": passed,
            "returncode": proc.returncode,
            "has_warning": has_warning,
            "elapsed_s": elapsed_s,
            "command": cmd,
            "summary": summary_line,
            "output_tail": lines[-10:] if not passed else [],
        }
    except Exception as exc:
        elapsed_s = round(time.perf_counter() - t0, 3)
        return {
            "name": name,
            "category": category,
            "passed": False,
            "returncode": -1,
            "has_warning": False,
            "elapsed_s": elapsed_s,
            "command": cmd,
            "summary": f"{type(exc).__name__}: {exc}",
            "output_tail": [f"{type(exc).__name__}: {exc}"],
        }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="PID_Motor_ContolSystem 一键全量 PC 回归验收（V1-D01）"
    )
    parser.add_argument(
        "--skip-python",
        action="store_true",
        help="跳过 Python 动力学模型与工具检查（仅跑 C 回归）",
    )
    parser.add_argument(
        "--skip-arm",
        action="store_true",
        help="跳过 ARM 固件构建与交叉编译检查",
    )
    parser.add_argument(
        "--output-dir",
        type=str,
        default=None,
        help="自定义报告输出目录（默认新建 output/pc_regression/<timestamp>）",
    )
    args = parser.parse_args()

    cmake_exe = resolve_tool(DEFAULT_CMAKE_EXE, "cmake")
    arm_gcc_exe = resolve_tool(DEFAULT_ARM_GCC_EXE, "arm-none-eabi-gcc")
    python_exe = sys.executable

    env = os.environ.copy()
    mpl_dir = PROJECT_ROOT / "output" / ".matplotlib"
    mpl_dir.mkdir(parents=True, exist_ok=True)
    env["MPLCONFIGDIR"] = str(mpl_dir)

    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = Path(args.output_dir) if args.output_dir else (OUTPUT_BASE / ts)
    out_dir.mkdir(parents=True, exist_ok=True)

    results: list[dict[str, Any]] = []
    t_all = time.perf_counter()

    print("=== PID_Motor_ContolSystem 一键全量回归 (V1-D01) ===")
    print(f"项目根目录 : {PROJECT_ROOT}")
    print(f"Python     : {python_exe}")
    print(f"报告输出   : {out_dir / 'summary.json'}\n")

    # 1. PC C11 Build
    r_build = run_step(
        "pc_cmake_build",
        "build",
        [cmake_exe, "--build", str(PC_BUILD_DIR), "--parallel", "4"],
        cwd=PROJECT_ROOT,
        env=env,
        forbid_warnings=True,
    )
    results.append(r_build)
    print(
        f"[{'PASS' if r_build['passed'] else 'FAIL'}] PC C11 构建 "
        f"({r_build['elapsed_s']:.2f}s) - {r_build['summary']}"
    )

    # 2. All 20 PC C demos
    if r_build["passed"]:
        for target in C_DEMO_TARGETS:
            exe_path = PC_BUILD_DIR / f"{target}.exe"
            r = run_step(
                target,
                "c_demo",
                [str(exe_path)],
                cwd=PROJECT_ROOT,
                env=env,
            )
            results.append(r)
            print(
                f"[{'PASS' if r['passed'] else 'FAIL'}] C/{target:<26} "
                f"({r['elapsed_s']:.2f}s) - {r['summary']}"
            )

    # 3. All 9 Python check suites
    if not args.skip_python:
        for rel_script in PYTHON_CHECK_SCRIPTS:
            script_path = PROJECT_ROOT / rel_script
            r = run_step(
                rel_script,
                "python_check",
                [python_exe, str(script_path)],
                cwd=PROJECT_ROOT,
                env=env,
            )
            results.append(r)
            print(
                f"[{'PASS' if r['passed'] else 'FAIL'}] PY/{rel_script:<38} "
                f"({r['elapsed_s']:.2f}s) - {r['summary']}"
            )

    # 4. ARM Cortex-M3 build + CAN cross syntax check
    if not args.skip_arm:
        r_fw = run_step(
            "arm_firmware_build",
            "arm_check",
            [cmake_exe, "--build", str(FW_BUILD_DIR), "--parallel", "4"],
            cwd=PROJECT_ROOT,
            env=env,
            forbid_warnings=True,
        )
        results.append(r_fw)
        print(
            f"[{'PASS' if r_fw['passed'] else 'FAIL'}] ARM/firmware_debug_build      "
            f"({r_fw['elapsed_s']:.2f}s) - {r_fw['summary']}"
        )

        r_can_arm = run_step(
            "arm_can_cross_syntax",
            "arm_check",
            [
                arm_gcc_exe,
                "-std=c11",
                "-mcpu=cortex-m3",
                "-mthumb",
                "-Wall",
                "-Wextra",
                "-Wpedantic",
                "-fsyntax-only",
                f"-I{PROJECT_ROOT / 'src'}",
                str(PROJECT_ROOT / "src" / "can_protocol.c"),
                str(PROJECT_ROOT / "src" / "can_command.c"),
            ],
            cwd=PROJECT_ROOT,
            env=env,
            forbid_warnings=True,
        )
        results.append(r_can_arm)
        print(
            f"[{'PASS' if r_can_arm['passed'] else 'FAIL'}] ARM/can_cross_syntax          "
            f"({r_can_arm['elapsed_s']:.2f}s) - {r_can_arm['summary'] or '0 warnings'}"
        )

    total_elapsed_s = round(time.perf_counter() - t_all, 3)
    passed_count = sum(1 for item in results if item["passed"])
    failed_items = [item for item in results if not item["passed"]]
    overall_passed = len(failed_items) == 0

    summary_payload = {
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "project_root": str(PROJECT_ROOT),
        "python": python_exe,
        "overall_passed": overall_passed,
        "total_steps": len(results),
        "passed_steps": passed_count,
        "failed_steps": len(failed_items),
        "total_elapsed_s": total_elapsed_s,
        "steps": results,
    }
    summary_path = out_dir / "summary.json"
    summary_path.write_text(
        json.dumps(summary_payload, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )

    print("\n================ 回归汇总 ================")
    print(f"  总步骤 : {passed_count}/{len(results)} 通过 | 总耗时: {total_elapsed_s:.2f} s")
    print(f"  报告   : {summary_path}")
    print(f"  判定   : {'ALL PASS' if overall_passed else 'FAILED'}")
    if failed_items:
        print("\n失败明细:")
        for item in failed_items:
            print(f"  - {item['name']} (exit={item['returncode']}): {item['summary']}")
            for ln in item["output_tail"]:
                print(f"      {ln}")
    print("==========================================")
    return 0 if overall_passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
