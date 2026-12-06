#!/usr/bin/env python3
"""Offline unit & integration checks for tools/stm32_board_tool.py.

Never touches ST-Link hardware or opens any real COM port.
"""

from __future__ import annotations

import csv
import ctypes
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import stm32_board_tool as sbt


class VirtualClock:
    def __init__(self, start: float = 0.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        if seconds > 0:
            self.now += seconds


class MockStm32Transport:
    """In-memory STM32 firmware simulator for offline acceptance tests."""

    def __init__(self, clock: VirtualClock, watchdog_timeout_s: float = 5.0) -> None:
        self._clock = clock
        self._watchdog_timeout_s = watchdog_timeout_s
        self._parser = sbt.UartStreamParser()
        self._rx_buf = bytearray()

        self.state = sbt.UART_STATUS_STATE_STOPPED
        self.fault = sbt.UART_STATUS_FAULT_NONE
        self.feedback_valid = True
        self.target_rad = 0.0
        self.pos_rad = 0.0
        self.speed_rad_s = 0.0
        self.v_req = 0.0
        self.v_app = 0.0

        self._last_valid_t: float | None = None
        self._last_step_t = clock()

    def _comm_ok(self, now: float) -> bool:
        if self._last_valid_t is None:
            return False
        return (now - self._last_valid_t) <= self._watchdog_timeout_s

    def _advance_physics(self, now: float) -> None:
        dt_total = max(0.0, now - self._last_step_t)
        self._last_step_t = now
        steps = max(1, int(round(dt_total / 0.01))) if dt_total > 0 else 0
        dt = dt_total / steps if steps > 0 else 0.0
        for i in range(steps):
            t_cur = now - dt_total + (i + 1) * dt
            if self.state == sbt.UART_STATUS_STATE_RUNNING:
                if not self._comm_ok(t_cur):
                    self.state = sbt.UART_STATUS_STATE_FAULT
                    self.fault = sbt.UART_STATUS_FAULT_COMM_TIMEOUT
                    self.v_req = 0.0
                    self.v_app = 0.0
                    self.speed_rad_s *= 0.5
                    continue
                err = self.target_rad - self.pos_rad
                cmd_speed = max(-0.8, min(0.8, 0.5 * err))
                # Fast inner speed loop approximation
                self.speed_rad_s += (cmd_speed - self.speed_rad_s) * min(1.0, 12.0 * dt)
                self.pos_rad += self.speed_rad_s * dt
                self.v_req = max(-6.0, min(6.0, 2.5 * self.speed_rad_s + 1.5 * (cmd_speed - self.speed_rad_s)))
                self.v_app = self.v_req
            else:
                self.v_req = 0.0
                self.v_app = 0.0
                self.speed_rad_s *= max(0.0, 1.0 - 10.0 * dt)

    def _handle_frame(self, req: sbt.UartFrame) -> bytes | None:
        now = self._clock()
        self._advance_physics(now)
        if req.command in (sbt.UART_RESPONSE_ACK, sbt.UART_RESPONSE_STATUS):
            return None

        comm_ok = self._comm_ok(now)
        reply: sbt.UartFrame

        if req.command == sbt.UART_COMMAND_GET_STATUS and len(req.payload) == 0:
            flags = sbt.UART_STATUS_FLAG_FEEDBACK_VALID if self.feedback_valid else 0
            payload = struct.pack(
                "<BBB5f",
                self.state,
                self.fault,
                flags,
                self.target_rad,
                self.pos_rad,
                self.speed_rad_s,
                self.v_req,
                self.v_app,
            )
            reply = sbt.UartFrame(
                sequence=req.sequence,
                command=sbt.UART_RESPONSE_STATUS,
                payload=payload,
            )
            self._last_valid_t = now
            return sbt.encode_frame(reply)

        status_code = sbt.UART_ACK_STATUS_INVALID
        if req.command == sbt.UART_COMMAND_START and len(req.payload) == 0:
            if (
                self.state == sbt.UART_STATUS_STATE_STOPPED
                and self.fault == sbt.UART_STATUS_FAULT_NONE
                and comm_ok
            ):
                self.state = sbt.UART_STATUS_STATE_RUNNING
                status_code = sbt.UART_ACK_STATUS_OK
            else:
                status_code = sbt.UART_ACK_STATUS_REJECTED
        elif req.command == sbt.UART_COMMAND_STOP and len(req.payload) == 0:
            if self.state != sbt.UART_STATUS_STATE_FAULT:
                self.state = sbt.UART_STATUS_STATE_STOPPED
            self.v_req = 0.0
            self.v_app = 0.0
            status_code = sbt.UART_ACK_STATUS_OK
        elif req.command == sbt.UART_COMMAND_SET_POSITION and len(req.payload) == 4:
            mrad = struct.unpack("<i", req.payload)[0]
            if -10000 <= mrad <= 10000:
                if self.state == sbt.UART_STATUS_STATE_FAULT:
                    status_code = sbt.UART_ACK_STATUS_REJECTED
                else:
                    self.target_rad = mrad / 1000.0
                    status_code = sbt.UART_ACK_STATUS_OK
            else:
                status_code = sbt.UART_ACK_STATUS_INVALID
        elif req.command == sbt.UART_COMMAND_CLEAR_FAULT and len(req.payload) == 0:
            if self.state == sbt.UART_STATUS_STATE_FAULT and comm_ok:
                self.state = sbt.UART_STATUS_STATE_STOPPED
                self.fault = sbt.UART_STATUS_FAULT_NONE
                self.v_req = 0.0
                self.v_app = 0.0
                status_code = sbt.UART_ACK_STATUS_OK
            else:
                status_code = sbt.UART_ACK_STATUS_REJECTED
        elif req.command == sbt.UART_COMMAND_HEARTBEAT and len(req.payload) == 0:
            status_code = sbt.UART_ACK_STATUS_OK

        reply = sbt.UartFrame(
            sequence=req.sequence,
            command=sbt.UART_RESPONSE_ACK,
            payload=bytes([req.command, status_code]),
        )
        if status_code in (sbt.UART_ACK_STATUS_OK, sbt.UART_ACK_STATUS_REJECTED):
            self._last_valid_t = now
        return sbt.encode_frame(reply)

    def write(self, data: bytes) -> int:
        for frame, _ in self._parser.feed(data):
            resp = self._handle_frame(frame)
            if resp:
                self._rx_buf.extend(resp)
        return len(data)

    def read(self, size: int = 256, timeout_s: float = 0.05) -> bytes:
        if not self._rx_buf:
            self._clock.sleep(timeout_s)
            return b""
        chunk = bytes(self._rx_buf[:size])
        del self._rx_buf[:size]
        return chunk

    def flush_input(self) -> None:
        self._rx_buf.clear()

    def close(self) -> None:
        pass

    def __enter__(self) -> "MockStm32Transport":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()


class TestProtocolCodec(unittest.TestCase):
    def test_golden_get_status_frame(self) -> None:
        raw = sbt.build_get_status_frame(0x2A)
        self.assertEqual(raw, bytes.fromhex("AA 55 01 00 2A 06 9F 7B"))
        self.assertEqual(sbt.format_hex(raw), "AA 55 01 00 2A 06 9F 7B")
        decoded = sbt.decode_frame(raw)
        self.assertEqual(decoded.sequence, 0x2A)
        self.assertEqual(decoded.command, sbt.UART_COMMAND_GET_STATUS)
        self.assertEqual(decoded.payload, b"")

    def test_all_commands_roundtrip(self) -> None:
        for seq, builder, expected_cmd in (
            (1, sbt.build_start_frame, sbt.UART_COMMAND_START),
            (2, sbt.build_stop_frame, sbt.UART_COMMAND_STOP),
            (3, sbt.build_clear_fault_frame, sbt.UART_COMMAND_CLEAR_FAULT),
            (4, sbt.build_heartbeat_frame, sbt.UART_COMMAND_HEARTBEAT),
            (5, sbt.build_get_status_frame, sbt.UART_COMMAND_GET_STATUS),
        ):
            raw = builder(seq)
            self.assertEqual(len(raw), 8)
            frame = sbt.decode_frame(raw)
            self.assertEqual(frame.sequence, seq)
            self.assertEqual(frame.command, expected_cmd)
            self.assertEqual(frame.payload, b"")

    def test_set_position_encoding_and_bounds(self) -> None:
        raw_pos = sbt.build_set_position_mrad_frame(0x10, 1000)
        f_pos = sbt.decode_frame(raw_pos)
        self.assertEqual(f_pos.command, sbt.UART_COMMAND_SET_POSITION)
        self.assertEqual(struct.unpack("<i", f_pos.payload)[0], 1000)

        raw_neg = sbt.build_set_position_rad_frame(0x11, -1.0)
        f_neg = sbt.decode_frame(raw_neg)
        self.assertEqual(f_neg.payload, bytes.fromhex("18 FC FF FF"))
        self.assertEqual(struct.unpack("<i", f_neg.payload)[0], -1000)

        # Boundary endpoints allowed
        self.assertEqual(len(sbt.build_set_position_mrad_frame(1, 10000)), 12)
        self.assertEqual(len(sbt.build_set_position_mrad_frame(2, -10000)), 12)
        # Out of bounds rejected
        with self.assertRaises(ValueError):
            sbt.build_set_position_mrad_frame(3, 10001)
        with self.assertRaises(ValueError):
            sbt.build_set_position_mrad_frame(4, -10001)

    def test_ack_and_status_payload_decoding(self) -> None:
        for code, name in (
            (sbt.UART_ACK_STATUS_OK, "OK"),
            (sbt.UART_ACK_STATUS_INVALID, "INVALID"),
            (sbt.UART_ACK_STATUS_REJECTED, "REJECTED"),
        ):
            raw = sbt.encode_frame(
                sbt.UartFrame(
                    sequence=0x33,
                    command=sbt.UART_RESPONSE_ACK,
                    payload=bytes([sbt.UART_COMMAND_START, code]),
                )
            )
            self.assertEqual(len(raw), 10)
            ack = sbt.decode_ack_frame(sbt.decode_frame(raw))
            self.assertEqual(ack.sequence, 0x33)
            self.assertEqual(ack.request_command, sbt.UART_COMMAND_START)
            self.assertEqual(ack.status_name, name)

        status_payload = struct.pack(
            "<BBB5f",
            sbt.UART_STATUS_STATE_RUNNING,
            sbt.UART_STATUS_FAULT_NONE,
            sbt.UART_STATUS_FLAG_FEEDBACK_VALID,
            1.0,
            0.75,
            0.25,
            1.5,
            1.25,
        )
        self.assertEqual(len(status_payload), 23)
        raw_status = sbt.encode_frame(
            sbt.UartFrame(
                sequence=0x2A,
                command=sbt.UART_RESPONSE_STATUS,
                payload=status_payload,
            )
        )
        self.assertEqual(len(raw_status), 31)
        snap = sbt.decode_status_frame(sbt.decode_frame(raw_status))
        self.assertEqual(snap.sequence, 0x2A)
        self.assertEqual(snap.state_name, "RUNNING")
        self.assertEqual(snap.fault_name, "NONE")
        self.assertTrue(snap.feedback_valid)
        self.assertAlmostEqual(snap.target_position_rad, 1.0, places=6)
        self.assertAlmostEqual(snap.measured_position_rad, 0.75, places=6)
        self.assertAlmostEqual(snap.measured_speed_rad_s, 0.25, places=6)
        self.assertAlmostEqual(snap.voltage_requested_v, 1.5, places=6)
        self.assertAlmostEqual(snap.voltage_applied_v, 1.25, places=6)

        fault_payload = struct.pack(
            "<BBB5f",
            sbt.UART_STATUS_STATE_FAULT,
            sbt.UART_STATUS_FAULT_COMM_TIMEOUT,
            0x00,
            -1.0,
            -0.99,
            0.0,
            0.0,
            0.0,
        )
        snap_f = sbt.decode_status_frame(
            sbt.decode_frame(
                sbt.encode_frame(
                    sbt.UartFrame(0x2B, sbt.UART_RESPONSE_STATUS, fault_payload)
                )
            )
        )
        self.assertEqual(snap_f.state_name, "FAULT")
        self.assertEqual(snap_f.fault_name, "COMM_TIMEOUT")
        self.assertFalse(snap_f.feedback_valid)

    def test_crc_and_header_rejection(self) -> None:
        good = bytearray(sbt.build_get_status_frame(0x2A))
        # Flip CRC byte
        bad_crc = bytearray(good)
        bad_crc[-1] ^= 0x01
        with self.assertRaises(ValueError):
            sbt.decode_frame(bad_crc)
        # Flip SOF
        bad_sof = bytearray(good)
        bad_sof[0] = 0xAB
        with self.assertRaises(ValueError):
            sbt.decode_frame(bad_sof)
        # Flip version
        bad_ver = bytearray(good)
        bad_ver[2] = 0x02
        with self.assertRaises(ValueError):
            sbt.decode_frame(bad_ver)
        # Truncated frame
        with self.assertRaises(ValueError):
            sbt.decode_frame(good[:-1])

    def test_stream_parser_split_concat_and_noise(self) -> None:
        parser = sbt.UartStreamParser()
        f1 = sbt.build_get_status_frame(0x2A)
        f2 = sbt.build_set_position_mrad_frame(0x2B, -1000)
        bad = bytearray(sbt.build_get_status_frame(0x2C))
        bad[-2] ^= 0xFF
        f3 = sbt.build_stop_frame(0x2D)

        # Feed byte-by-byte with noisy prefixes: garbage, AA AA 55, AA 55 AA 55, bad CRC, then concat
        stream = (
            b"\x00\xFF\xAA"
            + f1  # tests AA AA 55 recovery
            + b"\xAA\x55"
            + f2  # tests AA 55 AA 55 recovery
            + bytes(bad)  # corrupted CRC dropped cleanly
            + f3
        )
        decoded_list: list[sbt.UartFrame] = []
        for b in stream:
            res = parser.feed_byte(b)
            if res is not None:
                decoded_list.append(res[0])

        self.assertEqual(len(decoded_list), 3)
        self.assertEqual(
            [(f.sequence, f.command) for f in decoded_list],
            [
                (0x2A, sbt.UART_COMMAND_GET_STATUS),
                (0x2B, sbt.UART_COMMAND_SET_POSITION),
                (0x2D, sbt.UART_COMMAND_STOP),
            ],
        )


class TestGdbAndBuildParsers(unittest.TestCase):
    def test_parse_control_timing_single_and_multiline(self) -> None:
        single_line = (
            "$1 = {clock_hz = 72000000, expected_period_cycles = 720000, "
            "target_samples = 6000, sample_count = 6000, period_count = 5999, "
            "running_samples = 0, stopped_samples = 6000, fault_samples = 0, "
            "period_min_cycles = 705296, period_max_cycles = 720000, "
            "execution_min_cycles = 14413, execution_max_cycles = 14686, "
            "jitter_max_cycles = 14704, execution_overrun_count = 0, "
            "period_total_cycles = 4319265296, execution_total_cycles = 88115727, "
            "period_min_us = 9795.77832, period_max_us = 10000, "
            "period_mean_us = 9999.96582, execution_min_us = 200.180557, "
            "execution_max_us = 203.972229, execution_mean_us = 203.971603, "
            "jitter_max_us = 204.222229, ready = true}"
        )
        parsed = sbt.parse_gdb_struct(single_line)
        self.assertEqual(parsed["clock_hz"], 72000000)
        self.assertEqual(parsed["period_total_cycles"], 4319265296)
        self.assertEqual(parsed["execution_total_cycles"], 88115727)
        self.assertAlmostEqual(parsed["period_min_us"], 9795.77832, places=5)
        self.assertEqual(parsed["period_max_us"], 10000)
        self.assertIs(parsed["ready"], True)

        pretty_multiline = """$1 = (volatile ControlTimingStats) {
          clock_hz = 0x44aa200,
          expected_period_cycles = 720000,
          sample_count = 1234,
          target_samples = 6000,
          execution_mean_us = 2.03971603e+02,
          ready = false
        }"""
        parsed_multi = sbt.parse_gdb_struct(pretty_multiline)
        self.assertEqual(parsed_multi["clock_hz"], 72000000)
        self.assertEqual(parsed_multi["sample_count"], 1234)
        self.assertAlmostEqual(parsed_multi["execution_mean_us"], 203.971603, places=6)
        self.assertIs(parsed_multi["ready"], False)

    def test_parse_full_inspect_output_and_summary(self) -> None:
        gdb_output = """
===BEGIN control_timing===
$1 = {clock_hz = 72000000, expected_period_cycles = 720000, target_samples = 6000, sample_count = 6000, period_count = 5999, running_samples = 6000, stopped_samples = 0, fault_samples = 0, period_min_cycles = 719800, period_max_cycles = 720200, execution_min_cycles = 14413, execution_max_cycles = 18500, jitter_max_cycles = 200, execution_overrun_count = 0, period_total_cycles = 4319280000, execution_total_cycles = 96000000, period_min_us = 9997.22266, period_max_us = 10002.7773, period_mean_us = 10000, execution_min_us = 200.180557, execution_max_us = 256.944458, execution_mean_us = 222.222229, jitter_max_us = 2.77777791, ready = true}
===END control_timing===
===BEGIN system_resources===
$2 = {
  update_count = 120,
  heap_total_bytes = 6144,
  heap_free_bytes = 2520,
  heap_min_ever_free_bytes = 2520,
  heap_max_used_bytes = 3624,
  control_stack_total_bytes = 2048,
  control_stack_min_free_bytes = 1260,
  control_stack_max_used_bytes = 788,
  uart_tx_stack_total_bytes = 1024,
  uart_tx_stack_min_free_bytes = 700,
  uart_tx_stack_max_used_bytes = 324
}
===END system_resources===
===BEGIN tx_failure_count===
$3 = 0
===END tx_failure_count===
"""
        parsed = sbt.parse_gdb_inspect_output(gdb_output)
        self.assertIn("control_timing", parsed)
        self.assertIn("system_resources", parsed)
        self.assertEqual(parsed["tx_failure_count"], 0)
        self.assertEqual(parsed["system_resources"]["heap_max_used_bytes"], 3624)

        derived = sbt.compute_inspect_derived(parsed)
        self.assertAlmostEqual(
            derived["system_resources"]["heap_max_used_pct"], 58.98, places=2
        )
        self.assertAlmostEqual(
            derived["system_resources"]["control_stack_max_used_pct"], 38.48, places=2
        )
        self.assertAlmostEqual(
            derived["system_resources"]["uart_tx_stack_max_used_pct"], 31.64, places=2
        )
        summary_text = sbt.format_inspect_summary(parsed)
        self.assertIn("control_timing", summary_text)
        self.assertIn("system_resources", summary_text)
        self.assertIn("58.98%", summary_text)
        self.assertIn("tx_failure_count = 0", summary_text)

    def test_memory_usage_and_stlink_diagnostics(self) -> None:
        ld_out = """
Memory region         Used Size  Region Size  %age Used
             RAM:       14672 B        20 KB     71.64%
           FLASH:       33600 B        64 KB     51.27%
"""
        usage = sbt.parse_memory_usage(ld_out)
        self.assertEqual(usage["RAM"]["used_bytes"], 14672)
        self.assertEqual(usage["RAM"]["total_bytes"], 20480)
        self.assertAlmostEqual(usage["FLASH"]["percent"], 51.27, places=2)
        self.assertIn("71.64%", sbt.format_memory_usage_summary(usage))

        size_out = """
   text    data     bss     dec     hex filename
  33456     144   14528   48128    bc00 PID_Motor_ContolSystem.elf
"""
        fb = sbt.parse_arm_size_output(size_out)
        self.assertEqual(fb["FLASH"]["used_bytes"], 33600)
        self.assertEqual(fb["RAM"]["used_bytes"], 14672)

        hint = sbt.format_stlink_failure_hint("Error: libusb_open() failed with LIBUSB_ERROR_ACCESS")
        self.assertIn("CLion", hint)


class TestWin32StructuresAndOfflineAcceptance(unittest.TestCase):
    def test_win32_struct_sizes(self) -> None:
        self.assertEqual(ctypes.sizeof(sbt._DCB), 28)
        self.assertEqual(ctypes.sizeof(sbt._COMMTIMEOUTS), 20)

    def test_smoke_closed_loop_and_timing_load_offline(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_str:
            tmp = Path(tmp_str)
            mpl_dir = tmp / ".matplotlib"

            # 1. Smoke acceptance
            clk1 = VirtualClock()
            mock1 = MockStm32Transport(clk1)
            client1 = sbt.UartClient(mock1, clock=clk1, sleeper=clk1.sleep)
            smoke_dir = tmp / "smoke"
            smoke_dir.mkdir()
            smoke_summary = sbt.run_smoke_acceptance(client1, output_dir=smoke_dir)
            self.assertTrue(smoke_summary["overall_passed"], smoke_summary)
            self.assertEqual(len(smoke_summary["checks"]), 4)
            self.assertTrue((smoke_dir / "frames.json").is_file())
            self.assertTrue((smoke_dir / "status.csv").is_file())
            self.assertTrue((smoke_dir / "summary.json").is_file())

            # 2. Closed-loop + fault recovery acceptance
            clk2 = VirtualClock()
            mock2 = MockStm32Transport(clk2)
            client2 = sbt.UartClient(mock2, clock=clk2, sleeper=clk2.sleep)
            cl_dir = tmp / "closed_loop"
            cl_dir.mkdir()
            cl_summary = sbt.run_closed_loop_acceptance(
                client2,
                output_dir=cl_dir,
                with_fault=True,
                poll_interval_s=0.1,
                settle_timeout_s=25.0,
                timeout_wait_s=5.5,
                mpl_config_dir=mpl_dir,
            )
            self.assertTrue(cl_summary["overall_passed"], cl_summary)
            self.assertTrue(cl_summary["phases"]["step_pos_1"]["settled"])
            self.assertTrue(cl_summary["phases"]["step_neg_1"]["settled"])
            self.assertLessEqual(abs(cl_summary["phases"]["step_pos_1"]["final_error_rad"]), 0.01)
            self.assertLessEqual(abs(cl_summary["phases"]["step_neg_1"]["final_error_rad"]), 0.01)

            # Verify artifacts exist and PNG/CSV/JSON are valid
            for fname in ("frames.json", "status.csv", "summary.json", "response.png"):
                fpath = cl_dir / fname
                self.assertTrue(fpath.is_file(), f"Missing artifact: {fname}")
                self.assertGreater(fpath.stat().st_size, 0)
            png_magic = (cl_dir / "response.png").read_bytes()[:8]
            self.assertEqual(png_magic, b"\x89PNG\r\n\x1a\n")

            with (cl_dir / "status.csv").open("r", encoding="utf-8") as fh:
                rows = list(csv.DictReader(fh))
            self.assertGreater(len(rows), 20)
            states_seen = {r["state"] for r in rows}
            self.assertIn("RUNNING", states_seen)
            self.assertIn("STOPPED", states_seen)
            self.assertIn("FAULT", states_seen)

            # 3. Timing-load acceptance (20s virtual run)
            clk3 = VirtualClock()
            mock3 = MockStm32Transport(clk3)
            client3 = sbt.UartClient(mock3, clock=clk3, sleeper=clk3.sleep)
            tl_dir = tmp / "timing_load"
            tl_dir.mkdir()
            tl_summary = sbt.run_timing_load_acceptance(
                client3,
                output_dir=tl_dir,
                duration_s=20.0,
                poll_interval_s=0.1,
                step_interval_s=6.0,
                mpl_config_dir=mpl_dir,
            )
            self.assertTrue(tl_summary["overall_passed"], tl_summary)
            self.assertGreaterEqual(tl_summary["toggle_count"], 3)
            self.assertEqual((tl_dir / "response.png").read_bytes()[:8], b"\x89PNG\r\n\x1a\n")


class TestCliOfflineCommands(unittest.TestCase):
    def _run_cli(self, *args: str) -> subprocess.CompletedProcess[str]:
        script = TOOLS_DIR / "stm32_board_tool.py"
        return subprocess.run(
            [sys.executable, str(script), *args],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=20,
        )

    def test_help_for_main_and_all_subcommands(self) -> None:
        proc = self._run_cli("--help")
        self.assertEqual(proc.returncode, 0, proc.stderr)
        for sub in ("ports", "build", "flash", "inspect", "status", "accept"):
            self.assertIn(sub, proc.stdout)
            sub_proc = self._run_cli(sub, "--help")
            self.assertEqual(sub_proc.returncode, 0, f"{sub} --help failed: {sub_proc.stderr}")

    def test_ports_read_only_command(self) -> None:
        proc_txt = self._run_cli("ports")
        self.assertEqual(proc_txt.returncode, 0, proc_txt.stderr)
        proc_json = self._run_cli("ports", "--json")
        self.assertEqual(proc_json.returncode, 0, proc_json.stderr)
        parsed = json.loads(proc_json.stdout)
        self.assertIsInstance(parsed, list)


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__])
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    raise SystemExit(0 if result.wasSuccessful() else 1)
