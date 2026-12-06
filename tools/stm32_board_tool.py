#!/usr/bin/env python3
"""Path A STM32 CLI automation toolkit for PID_Motor_ContolSystem.

Supports:
  - ports   : Enumerate Windows COM ports via winreg (read-only)
  - build   : Build STM32 Debug ELF via CMake and print RAM/Flash usage
  - flash   : Flash ELF via OpenOCD with ST-Link contention diagnostics
  - inspect : Attach OpenOCD + arm-none-eabi-gdb --batch to dump
              control_timing, system_resources, and tx_failure_count
  - status  : Query one GET_STATUS frame over UART and decode STATUS reply
  - accept  : Automated UART acceptance tests (smoke, closed-loop, timing-load)
"""

from __future__ import annotations

import argparse
import csv
import ctypes
from ctypes import wintypes
from dataclasses import asdict, dataclass
from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import socket
import struct
import subprocess
import sys
import time
from typing import Any, Callable, Protocol, Sequence

try:
    import winreg  # type: ignore[import-not-found]
except ImportError:
    winreg = None  # type: ignore[assignment]


# ---------------------------------------------------------------------------
# Project defaults (verified against workspace layout)
# ---------------------------------------------------------------------------

PROJECT_ROOT = Path(r"D:\develop\FreeRTOS\PID_Motor_ContolSystem")
DEFAULT_BUILD_DIR = (
    PROJECT_ROOT / "firmware" / "PID_Motor_ContolSystem" / "build" / "Debug"
)
DEFAULT_ELF_PATH = DEFAULT_BUILD_DIR / "PID_Motor_ContolSystem.elf"
DEFAULT_CMAKE_EXE = Path(
    r"D:\develop\CLion 2026.2.3.1\bin\cmake\win\x64\bin\cmake.exe"
)
DEFAULT_OPENOCD_EXE = Path(
    r"D:\develop\env\DevEnv\openocd-v0.12.0-i686-w64-mingw32\bin\openocd.exe"
)
DEFAULT_OPENOCD_CFG = Path(r"D:\develop\env\DevEnv\stm32f1_stlink.cfg")
DEFAULT_GDB_EXE = Path(
    r"D:\develop\env\DevEnv\GNU-tools-for-STM32\bin\arm-none-eabi-gdb.exe"
)
DEFAULT_ARM_SIZE_EXE = Path(
    r"D:\develop\env\DevEnv\GNU-tools-for-STM32\bin\arm-none-eabi-size.exe"
)
DEFAULT_OUTPUT_BASE = PROJECT_ROOT / "output" / "board_acceptance"
DEFAULT_MPLCONFIGDIR = PROJECT_ROOT / "output" / ".matplotlib"

STM32F103C8_RAM_BYTES = 20 * 1024
STM32F103C8_FLASH_BYTES = 64 * 1024


# ---------------------------------------------------------------------------
# UART protocol constants (exact match with src/uart_protocol.h & uart_command.h)
# ---------------------------------------------------------------------------

UART_PROTOCOL_SOF_0 = 0xAA
UART_PROTOCOL_SOF_1 = 0x55
UART_PROTOCOL_VERSION = 0x01
UART_PROTOCOL_MAX_PAYLOAD = 32
UART_PROTOCOL_OVERHEAD = 8
UART_PROTOCOL_MAX_FRAME = UART_PROTOCOL_OVERHEAD + UART_PROTOCOL_MAX_PAYLOAD

UART_COMMAND_START = 0x01
UART_COMMAND_STOP = 0x02
UART_COMMAND_SET_POSITION = 0x03
UART_COMMAND_CLEAR_FAULT = 0x04
UART_COMMAND_HEARTBEAT = 0x05
UART_COMMAND_GET_STATUS = 0x06

UART_RESPONSE_ACK = 0x80
UART_ACK_PAYLOAD_LENGTH = 2
UART_ACK_STATUS_OK = 0x00
UART_ACK_STATUS_INVALID = 0x01
UART_ACK_STATUS_REJECTED = 0x02

UART_RESPONSE_STATUS = 0x81
UART_STATUS_PAYLOAD_LENGTH = 23
UART_STATUS_FLAG_FEEDBACK_VALID = 0x01

UART_STATUS_STATE_STOPPED = 0x00
UART_STATUS_STATE_RUNNING = 0x01
UART_STATUS_STATE_FAULT = 0x02

UART_STATUS_FAULT_NONE = 0x00
UART_STATUS_FAULT_COMM_TIMEOUT = 0x01
UART_STATUS_FAULT_FEEDBACK_INVALID = 0x02
UART_STATUS_FAULT_CONTROL_FAILED = 0x03

DEFAULT_MAX_ABS_POSITION_MRAD = 10000

COMMAND_NAMES: dict[int, str] = {
    UART_COMMAND_START: "START",
    UART_COMMAND_STOP: "STOP",
    UART_COMMAND_SET_POSITION: "SET_POSITION",
    UART_COMMAND_CLEAR_FAULT: "CLEAR_FAULT",
    UART_COMMAND_HEARTBEAT: "HEARTBEAT",
    UART_COMMAND_GET_STATUS: "GET_STATUS",
    UART_RESPONSE_ACK: "ACK",
    UART_RESPONSE_STATUS: "STATUS",
}

ACK_STATUS_NAMES: dict[int, str] = {
    UART_ACK_STATUS_OK: "OK",
    UART_ACK_STATUS_INVALID: "INVALID",
    UART_ACK_STATUS_REJECTED: "REJECTED",
}

MOTION_STATE_NAMES: dict[int, str] = {
    UART_STATUS_STATE_STOPPED: "STOPPED",
    UART_STATUS_STATE_RUNNING: "RUNNING",
    UART_STATUS_STATE_FAULT: "FAULT",
}

MOTION_FAULT_NAMES: dict[int, str] = {
    UART_STATUS_FAULT_NONE: "NONE",
    UART_STATUS_FAULT_COMM_TIMEOUT: "COMM_TIMEOUT",
    UART_STATUS_FAULT_FEEDBACK_INVALID: "FEEDBACK_INVALID",
    UART_STATUS_FAULT_CONTROL_FAILED: "CONTROL_FAILED",
}


# ---------------------------------------------------------------------------
# Protocol codecs & stream parser
# ---------------------------------------------------------------------------


def crc16_ccitt(data: bytes | bytearray | memoryview) -> int:
    """CRC16-CCITT: poly=0x1021, init=0xFFFF, MSB-first, no reflect, no final XOR."""
    crc = 0xFFFF
    for byte in data:
        crc ^= (byte & 0xFF) << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass(frozen=True)
class UartFrame:
    sequence: int
    command: int
    payload: bytes = b""

    @property
    def payload_length(self) -> int:
        return len(self.payload)

    @property
    def command_name(self) -> str:
        return COMMAND_NAMES.get(self.command, f"UNKNOWN(0x{self.command:02X})")


@dataclass(frozen=True)
class AckReply:
    sequence: int
    request_command: int
    status_code: int

    @property
    def request_command_name(self) -> str:
        return COMMAND_NAMES.get(
            self.request_command, f"UNKNOWN(0x{self.request_command:02X})"
        )

    @property
    def status_name(self) -> str:
        return ACK_STATUS_NAMES.get(
            self.status_code, f"UNKNOWN(0x{self.status_code:02X})"
        )


@dataclass(frozen=True)
class StatusSnapshot:
    sequence: int
    state_code: int
    fault_code: int
    flags: int
    target_position_rad: float
    measured_position_rad: float
    measured_speed_rad_s: float
    voltage_requested_v: float
    voltage_applied_v: float

    @property
    def state_name(self) -> str:
        return MOTION_STATE_NAMES.get(
            self.state_code, f"UNKNOWN(0x{self.state_code:02X})"
        )

    @property
    def fault_name(self) -> str:
        return MOTION_FAULT_NAMES.get(
            self.fault_code, f"UNKNOWN(0x{self.fault_code:02X})"
        )

    @property
    def feedback_valid(self) -> bool:
        return bool(self.flags & UART_STATUS_FLAG_FEEDBACK_VALID)


def encode_frame(frame: UartFrame) -> bytes:
    """Encode UartFrame to wire bytes: AA 55 VER LEN SEQ CMD PAYLOAD CRC_LO CRC_HI."""
    if not (0 <= frame.sequence <= 0xFF):
        raise ValueError(f"Invalid sequence byte: {frame.sequence}")
    if not (0 <= frame.command <= 0xFF):
        raise ValueError(f"Invalid command byte: {frame.command}")
    if len(frame.payload) > UART_PROTOCOL_MAX_PAYLOAD:
        raise ValueError(
            f"Payload too long ({len(frame.payload)} > {UART_PROTOCOL_MAX_PAYLOAD})"
        )
    body = bytes(
        [
            UART_PROTOCOL_VERSION,
            len(frame.payload),
            frame.sequence & 0xFF,
            frame.command & 0xFF,
        ]
    ) + bytes(frame.payload)
    crc = crc16_ccitt(body)
    return (
        bytes([UART_PROTOCOL_SOF_0, UART_PROTOCOL_SOF_1])
        + body
        + struct.pack("<H", crc)
    )


def decode_frame(raw: bytes | bytearray) -> UartFrame:
    """Decode one exact wire frame, verifying SOF, version, length, and CRC16."""
    data = bytes(raw)
    if len(data) < UART_PROTOCOL_OVERHEAD or len(data) > UART_PROTOCOL_MAX_FRAME:
        raise ValueError(f"Invalid frame length: {len(data)}")
    if data[0] != UART_PROTOCOL_SOF_0 or data[1] != UART_PROTOCOL_SOF_1:
        raise ValueError(f"Invalid SOF: {data[0]:02X} {data[1]:02X}")
    if data[2] != UART_PROTOCOL_VERSION:
        raise ValueError(f"Unsupported protocol version: 0x{data[2]:02X}")
    payload_len = data[3]
    expected_len = payload_len + UART_PROTOCOL_OVERHEAD
    if len(data) != expected_len:
        raise ValueError(
            f"Frame length mismatch: got {len(data)}, expected {expected_len}"
        )
    expected_crc = crc16_ccitt(data[2 : 6 + payload_len])
    actual_crc = struct.unpack("<H", data[-2:])[0]
    if actual_crc != expected_crc:
        raise ValueError(
            f"CRC mismatch: got 0x{actual_crc:04X}, expected 0x{expected_crc:04X}"
        )
    return UartFrame(
        sequence=data[4],
        command=data[5],
        payload=data[6 : 6 + payload_len],
    )


def build_command_frame(
    command: int, sequence: int, payload: bytes = b""
) -> bytes:
    return encode_frame(
        UartFrame(sequence=sequence & 0xFF, command=command & 0xFF, payload=payload)
    )


def build_start_frame(sequence: int) -> bytes:
    return build_command_frame(UART_COMMAND_START, sequence)


def build_stop_frame(sequence: int) -> bytes:
    return build_command_frame(UART_COMMAND_STOP, sequence)


def build_clear_fault_frame(sequence: int) -> bytes:
    return build_command_frame(UART_COMMAND_CLEAR_FAULT, sequence)


def build_heartbeat_frame(sequence: int) -> bytes:
    return build_command_frame(UART_COMMAND_HEARTBEAT, sequence)


def build_get_status_frame(sequence: int) -> bytes:
    return build_command_frame(UART_COMMAND_GET_STATUS, sequence)


def build_set_position_mrad_frame(
    sequence: int,
    position_mrad: int,
    max_abs_mrad: int = DEFAULT_MAX_ABS_POSITION_MRAD,
) -> bytes:
    if max_abs_mrad <= 0:
        raise ValueError("max_abs_mrad must be positive")
    if position_mrad < -max_abs_mrad or position_mrad > max_abs_mrad:
        raise ValueError(
            f"position_mrad {position_mrad} out of bounds [-{max_abs_mrad}, +{max_abs_mrad}]"
        )
    payload = struct.pack("<i", int(position_mrad))
    return build_command_frame(UART_COMMAND_SET_POSITION, sequence, payload)


def build_set_position_rad_frame(
    sequence: int,
    position_rad: float,
    max_abs_mrad: int = DEFAULT_MAX_ABS_POSITION_MRAD,
) -> bytes:
    if not math.isfinite(position_rad):
        raise ValueError("position_rad must be finite")
    mrad = int(round(position_rad * 1000.0))
    return build_set_position_mrad_frame(sequence, mrad, max_abs_mrad=max_abs_mrad)


def decode_ack_frame(frame: UartFrame) -> AckReply:
    if frame.command != UART_RESPONSE_ACK:
        raise ValueError(
            f"Expected ACK (0x{UART_RESPONSE_ACK:02X}), got 0x{frame.command:02X}"
        )
    if len(frame.payload) != UART_ACK_PAYLOAD_LENGTH:
        raise ValueError(
            f"Invalid ACK payload length: {len(frame.payload)} (expected {UART_ACK_PAYLOAD_LENGTH})"
        )
    return AckReply(
        sequence=frame.sequence,
        request_command=frame.payload[0],
        status_code=frame.payload[1],
    )


def decode_status_frame(frame: UartFrame) -> StatusSnapshot:
    if frame.command != UART_RESPONSE_STATUS:
        raise ValueError(
            f"Expected STATUS (0x{UART_RESPONSE_STATUS:02X}), got 0x{frame.command:02X}"
        )
    if len(frame.payload) != UART_STATUS_PAYLOAD_LENGTH:
        raise ValueError(
            f"Invalid STATUS payload length: {len(frame.payload)} "
            f"(expected {UART_STATUS_PAYLOAD_LENGTH})"
        )
    state_code = frame.payload[0]
    fault_code = frame.payload[1]
    flags = frame.payload[2]
    target, pos, speed, v_req, v_app = struct.unpack("<5f", frame.payload[3:23])
    return StatusSnapshot(
        sequence=frame.sequence,
        state_code=state_code,
        fault_code=fault_code,
        flags=flags,
        target_position_rad=target,
        measured_position_rad=pos,
        measured_speed_rad_s=speed,
        voltage_requested_v=v_req,
        voltage_applied_v=v_app,
    )


def format_hex(data: bytes | bytearray) -> str:
    return " ".join(f"{b:02X}" for b in data)


class UartStreamParser:
    """Byte-by-byte stream parser matching src/uart_protocol.c with noisy-prefix resync."""

    def __init__(self) -> None:
        self._buf = bytearray()

    def reset(self) -> None:
        self._buf.clear()

    def feed_byte(self, byte: int) -> tuple[UartFrame, bytes] | None:
        b = byte & 0xFF
        used = len(self._buf)
        if used >= UART_PROTOCOL_MAX_FRAME:
            self._buf.clear()
            used = 0

        if used == 0:
            if b == UART_PROTOCOL_SOF_0:
                self._buf.append(b)
            return None

        if used == 1:
            if b == UART_PROTOCOL_SOF_1:
                self._buf.append(b)
            elif b == UART_PROTOCOL_SOF_0:
                # Keep second 0xAA as candidate SOF_0 (AA AA 55 ...).
                pass
            else:
                self._buf.clear()
            return None

        if used == 2:
            if b == UART_PROTOCOL_VERSION:
                self._buf.append(b)
            elif b == UART_PROTOCOL_SOF_0:
                # Recover immediately on patterns like AA 55 AA 55 01 ...
                self._buf[:] = bytes([UART_PROTOCOL_SOF_0])
            else:
                self._buf.clear()
            return None

        if used == 3:
            if b <= UART_PROTOCOL_MAX_PAYLOAD:
                self._buf.append(b)
            elif b == UART_PROTOCOL_SOF_0:
                self._buf[:] = bytes([UART_PROTOCOL_SOF_0])
            else:
                self._buf.clear()
            return None

        self._buf.append(b)
        total_len = self._buf[3] + UART_PROTOCOL_OVERHEAD
        if len(self._buf) < total_len:
            return None

        candidate = bytes(self._buf)
        self._buf.clear()
        try:
            frame = decode_frame(candidate)
        except ValueError:
            return None
        return frame, candidate

    def feed(self, chunk: bytes | bytearray) -> list[tuple[UartFrame, bytes]]:
        frames: list[tuple[UartFrame, bytes]] = []
        for b in chunk:
            parsed = self.feed_byte(b)
            if parsed is not None:
                frames.append(parsed)
        return frames


# ---------------------------------------------------------------------------
# Serial port enumeration & zero-dependency Win32 serial transport
# ---------------------------------------------------------------------------


def _com_sort_key(port_name: str) -> tuple[int, int, str]:
    match = re.fullmatch(r"COM(\d+)", port_name.strip().upper())
    if match:
        return (0, int(match.group(1)), port_name)
    return (1, 0, port_name)


def list_serial_ports() -> list[dict[str, str]]:
    """Read-only enumeration of Windows COM ports via HKLM\\HARDWARE\\DEVICEMAP\\SERIALCOMM."""
    ports: list[dict[str, str]] = []
    if winreg is not None:
        key_path = r"HARDWARE\DEVICEMAP\SERIALCOMM"
        try:
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, key_path) as key:
                index = 0
                while True:
                    try:
                        device_name, port_name, _ = winreg.EnumValue(key, index)
                        ports.append(
                            {
                                "port": str(port_name),
                                "device": str(device_name),
                                "source": "winreg",
                            }
                        )
                        index += 1
                    except OSError:
                        break
        except FileNotFoundError:
            pass
    else:
        try:
            from serial.tools import list_ports  # type: ignore[import-not-found]

            for info in list_ports.comports():
                ports.append(
                    {
                        "port": info.device,
                        "device": info.description or "",
                        "source": "pyserial",
                    }
                )
        except Exception:
            pass

    ports.sort(key=lambda item: _com_sort_key(item["port"]))
    return ports


class SerialTransport(Protocol):
    def write(self, data: bytes) -> int: ...
    def read(self, size: int = 256, timeout_s: float = 0.1) -> bytes: ...
    def flush_input(self) -> None: ...
    def close(self) -> None: ...
    def __enter__(self) -> "SerialTransport": ...
    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None: ...


class _DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wintypes.DWORD),
        ("BaudRate", wintypes.DWORD),
        ("fBitFields", wintypes.DWORD),
        ("wReserved", wintypes.WORD),
        ("XonLim", wintypes.WORD),
        ("XoffLim", wintypes.WORD),
        ("ByteSize", wintypes.BYTE),
        ("Parity", wintypes.BYTE),
        ("StopBits", wintypes.BYTE),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", wintypes.WORD),
    ]


class _COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


_GENERIC_READ = 0x80000000
_GENERIC_WRITE = 0x40000000
_OPEN_EXISTING = 3
_FILE_ATTRIBUTE_NORMAL = 0x00000080
_INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
_MAXDWORD = 0xFFFFFFFF
_PURGE_TXABORT = 0x0001
_PURGE_RXABORT = 0x0002
_PURGE_TXCLEAR = 0x0004
_PURGE_RXCLEAR = 0x0008
_NOPARITY = 0
_ONESTOPBIT = 0


def _load_kernel32() -> Any:
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)  # type: ignore[attr-defined]
    k32.CreateFileW.argtypes = [
        wintypes.LPCWSTR,
        wintypes.DWORD,
        wintypes.DWORD,
        wintypes.LPVOID,
        wintypes.DWORD,
        wintypes.DWORD,
        wintypes.HANDLE,
    ]
    k32.CreateFileW.restype = wintypes.HANDLE

    k32.GetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(_DCB)]
    k32.GetCommState.restype = wintypes.BOOL

    k32.SetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(_DCB)]
    k32.SetCommState.restype = wintypes.BOOL

    k32.SetCommTimeouts.argtypes = [wintypes.HANDLE, ctypes.POINTER(_COMMTIMEOUTS)]
    k32.SetCommTimeouts.restype = wintypes.BOOL

    k32.SetupComm.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.DWORD]
    k32.SetupComm.restype = wintypes.BOOL

    k32.PurgeComm.argtypes = [wintypes.HANDLE, wintypes.DWORD]
    k32.PurgeComm.restype = wintypes.BOOL

    k32.ReadFile.argtypes = [
        wintypes.HANDLE,
        wintypes.LPVOID,
        wintypes.DWORD,
        ctypes.POINTER(wintypes.DWORD),
        wintypes.LPVOID,
    ]
    k32.ReadFile.restype = wintypes.BOOL

    k32.WriteFile.argtypes = [
        wintypes.HANDLE,
        wintypes.LPCVOID,
        wintypes.DWORD,
        ctypes.POINTER(wintypes.DWORD),
        wintypes.LPVOID,
    ]
    k32.WriteFile.restype = wintypes.BOOL

    k32.CloseHandle.argtypes = [wintypes.HANDLE]
    k32.CloseHandle.restype = wintypes.BOOL
    return k32


class Win32SerialTransport:
    """Zero-dependency Windows COM transport via kernel32 ctypes (8N1 binary, no flow control)."""

    def __init__(self, port: str, baud: int = 115200, read_timeout_s: float = 0.05) -> None:
        if os.name != "nt":
            raise RuntimeError("Win32SerialTransport is only supported on Windows.")
        self.port = port
        self.baud = int(baud)
        self._k32 = _load_kernel32()
        self._handle: int | None = None
        self._current_timeout_ms: int = -1

        device_path = port if port.startswith("\\\\.\\") else f"\\\\.\\{port}"
        handle = self._k32.CreateFileW(
            device_path,
            _GENERIC_READ | _GENERIC_WRITE,
            0,
            None,
            _OPEN_EXISTING,
            _FILE_ATTRIBUTE_NORMAL,
            None,
        )
        if not handle or handle == _INVALID_HANDLE_VALUE:
            err = ctypes.get_last_error()
            raise OSError(
                err,
                f"无法打开串口 {port} (Win32 error {err}): {ctypes.FormatError(err).strip()}。"
                "请确认串口号正确且未被串口助手等程序占用。",
            )
        self._handle = handle
        try:
            self._k32.SetupComm(self._handle, 4096, 4096)
            dcb = _DCB()
            dcb.DCBlength = ctypes.sizeof(_DCB)
            if not self._k32.GetCommState(self._handle, ctypes.byref(dcb)):
                err = ctypes.get_last_error()
                raise OSError(err, f"GetCommState failed ({err})")
            dcb.BaudRate = self.baud
            # fBinary=1, no parity check, no CTS/DSR/XON/XOFF flow control,
            # DTR/RTS disabled, fAbortOnError=0.
            dcb.fBitFields = 0x00000001
            dcb.ByteSize = 8
            dcb.Parity = _NOPARITY
            dcb.StopBits = _ONESTOPBIT
            if not self._k32.SetCommState(self._handle, ctypes.byref(dcb)):
                err = ctypes.get_last_error()
                raise OSError(err, f"SetCommState({self.baud} 8N1) failed ({err})")

            self._set_read_timeout(read_timeout_s)
            self.flush_input()
        except Exception:
            self.close()
            raise

    def _set_read_timeout(self, timeout_s: float) -> None:
        if self._handle is None:
            raise OSError("Serial port is closed")
        timeout_ms = max(1, min(int(round(timeout_s * 1000.0)), 60000))
        if timeout_ms == self._current_timeout_ms:
            return
        timeouts = _COMMTIMEOUTS()
        # Return immediately if bytes are already buffered; otherwise wait up to timeout_ms
        # for at least one byte to arrive.
        timeouts.ReadIntervalTimeout = _MAXDWORD
        timeouts.ReadTotalTimeoutMultiplier = _MAXDWORD
        timeouts.ReadTotalTimeoutConstant = timeout_ms
        timeouts.WriteTotalTimeoutMultiplier = 0
        timeouts.WriteTotalTimeoutConstant = 1000
        if not self._k32.SetCommTimeouts(self._handle, ctypes.byref(timeouts)):
            err = ctypes.get_last_error()
            raise OSError(err, f"SetCommTimeouts failed ({err})")
        self._current_timeout_ms = timeout_ms

    def flush_input(self) -> None:
        if self._handle is None:
            raise OSError("Serial port is closed")
        flags = _PURGE_RXCLEAR | _PURGE_RXABORT | _PURGE_TXCLEAR | _PURGE_TXABORT
        if not self._k32.PurgeComm(self._handle, flags):
            err = ctypes.get_last_error()
            raise OSError(err, f"PurgeComm failed ({err})")

    def write(self, data: bytes) -> int:
        if self._handle is None:
            raise OSError("Serial port is closed")
        if not data:
            return 0
        total_written = 0
        view = memoryview(data)
        while total_written < len(data):
            chunk = bytes(view[total_written:])
            written = wintypes.DWORD(0)
            ok = self._k32.WriteFile(
                self._handle,
                chunk,
                len(chunk),
                ctypes.byref(written),
                None,
            )
            if not ok:
                err = ctypes.get_last_error()
                raise OSError(err, f"WriteFile failed ({err})")
            if written.value == 0:
                raise TimeoutError(f"串口 {self.port} 写入超时")
            total_written += written.value
        return total_written

    def read(self, size: int = 256, timeout_s: float = 0.05) -> bytes:
        if self._handle is None:
            raise OSError("Serial port is closed")
        if size <= 0:
            return b""
        self._set_read_timeout(timeout_s)
        buf = ctypes.create_string_buffer(size)
        bytes_read = wintypes.DWORD(0)
        ok = self._k32.ReadFile(
            self._handle,
            buf,
            size,
            ctypes.byref(bytes_read),
            None,
        )
        if not ok:
            err = ctypes.get_last_error()
            raise OSError(err, f"ReadFile failed ({err})")
        return buf.raw[: bytes_read.value]

    def close(self) -> None:
        if self._handle is not None:
            handle = self._handle
            self._handle = None
            self._k32.CloseHandle(handle)

    def __enter__(self) -> "Win32SerialTransport":
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()


class PySerialTransport:
    """Optional pyserial fallback transport if pyserial is installed."""

    def __init__(self, port: str, baud: int = 115200, read_timeout_s: float = 0.05) -> None:
        import serial  # type: ignore[import-not-found]

        self._ser = serial.Serial(
            port=port,
            baudrate=int(baud),
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=read_timeout_s,
            write_timeout=1.0,
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
        )
        self.flush_input()

    def flush_input(self) -> None:
        self._ser.reset_input_buffer()
        self._ser.reset_output_buffer()

    def write(self, data: bytes) -> int:
        return int(self._ser.write(data))

    def read(self, size: int = 256, timeout_s: float = 0.05) -> bytes:
        self._ser.timeout = max(0.001, float(timeout_s))
        return bytes(self._ser.read(size))

    def close(self) -> None:
        if self._ser.is_open:
            self._ser.close()

    def __enter__(self) -> "PySerialTransport":
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()


def open_serial_transport(
    port: str, baud: int = 115200, backend: str = "auto"
) -> SerialTransport:
    """Open serial transport: zero-dependency Win32 on Windows, optional pyserial fallback."""
    if backend == "win32":
        return Win32SerialTransport(port, baud=baud)
    if backend == "pyserial":
        return PySerialTransport(port, baud=baud)
    if os.name == "nt":
        return Win32SerialTransport(port, baud=baud)
    return PySerialTransport(port, baud=baud)


# ---------------------------------------------------------------------------
# UART client session (frame logging + request/response helpers)
# ---------------------------------------------------------------------------


class UartClient:
    """Protocol-aware UART session with monotonic timestamps and raw frame logging."""

    def __init__(
        self,
        transport: SerialTransport,
        start_seq: int = 1,
        clock: Callable[[], float] | None = None,
        sleeper: Callable[[float], None] | None = None,
    ) -> None:
        self.transport = transport
        self._seq = start_seq & 0xFF
        self._clock = clock or time.monotonic
        self._sleep = sleeper or time.sleep
        self._t0 = self._clock()
        self._parser = UartStreamParser()
        self._rx_queue: list[tuple[UartFrame, bytes, float]] = []
        self.frame_log: list[dict[str, Any]] = []

    def elapsed_s(self) -> float:
        return self._clock() - self._t0

    def next_seq(self) -> int:
        seq = self._seq
        self._seq = (self._seq + 1) & 0xFF
        return seq

    def _log_frame(
        self,
        direction: str,
        raw: bytes,
        phase: str,
        frame: UartFrame | None = None,
        note: str = "",
        timestamp_s: float | None = None,
    ) -> None:
        entry: dict[str, Any] = {
            "t_s": round(
                self.elapsed_s() if timestamp_s is None else timestamp_s, 6
            ),
            "direction": direction,
            "phase": phase,
            "length": len(raw),
            "hex": format_hex(raw),
        }
        if frame is not None:
            entry["seq"] = frame.sequence
            entry["cmd"] = f"0x{frame.command:02X}"
            entry["cmd_name"] = frame.command_name
            if frame.command == UART_RESPONSE_ACK and len(frame.payload) == 2:
                ack = decode_ack_frame(frame)
                entry["ack_req_cmd"] = ack.request_command_name
                entry["ack_status"] = ack.status_name
            elif (
                frame.command == UART_RESPONSE_STATUS
                and len(frame.payload) == UART_STATUS_PAYLOAD_LENGTH
            ):
                st = decode_status_frame(frame)
                entry["status"] = {
                    "state": st.state_name,
                    "fault": st.fault_name,
                    "feedback_valid": st.feedback_valid,
                    "target_rad": round(st.target_position_rad, 6),
                    "position_rad": round(st.measured_position_rad, 6),
                    "speed_rad_s": round(st.measured_speed_rad_s, 6),
                    "voltage_requested_v": round(st.voltage_requested_v, 6),
                    "voltage_applied_v": round(st.voltage_applied_v, 6),
                }
        if note:
            entry["note"] = note
        self.frame_log.append(entry)

    def send_raw(
        self,
        raw: bytes,
        phase: str = "",
        note: str = "",
        parsed_frame: UartFrame | None = None,
    ) -> None:
        if parsed_frame is None:
            try:
                parsed_frame = decode_frame(raw)
            except ValueError:
                parsed_frame = None
        self._log_frame("TX", raw, phase=phase, frame=parsed_frame, note=note)
        self.transport.write(raw)

    def read_next_frame(
        self, timeout_s: float = 0.5, phase: str = ""
    ) -> tuple[UartFrame, bytes, float] | None:
        if self._rx_queue:
            return self._rx_queue.pop(0)
        deadline = self._clock() + timeout_s
        while True:
            remaining = deadline - self._clock()
            if remaining <= 0:
                return None
            slice_timeout = min(0.05, remaining)
            chunk = self.transport.read(256, timeout_s=slice_timeout)
            if not chunk:
                continue
            now_s = self.elapsed_s()
            parsed = self._parser.feed(chunk)
            for frame, raw in parsed:
                self._log_frame("RX", raw, phase=phase, frame=frame, timestamp_s=now_s)
                self._rx_queue.append((frame, raw, now_s))
            if self._rx_queue:
                return self._rx_queue.pop(0)

    def drain_frames(self, wait_s: float = 0.15, phase: str = "") -> list[UartFrame]:
        collected: list[UartFrame] = []
        deadline = self._clock() + wait_s
        while True:
            remaining = deadline - self._clock()
            if remaining <= 0:
                break
            item = self.read_next_frame(timeout_s=remaining, phase=phase)
            if item is None:
                break
            collected.append(item[0])
        return collected

    def request_status(
        self,
        seq: int | None = None,
        timeout_s: float = 1.0,
        phase: str = "status",
    ) -> tuple[StatusSnapshot, bytes, bytes, float]:
        use_seq = self.next_seq() if seq is None else (seq & 0xFF)
        tx_raw = build_get_status_frame(use_seq)
        self.send_raw(tx_raw, phase=phase)
        deadline = self._clock() + timeout_s
        while True:
            remaining = deadline - self._clock()
            if remaining <= 0:
                raise TimeoutError(
                    f"等待 STATUS 应答超时 (seq=0x{use_seq:02X}, timeout={timeout_s:.2f}s)"
                )
            item = self.read_next_frame(timeout_s=remaining, phase=phase)
            if item is None:
                raise TimeoutError(
                    f"等待 STATUS 应答超时 (seq=0x{use_seq:02X}, timeout={timeout_s:.2f}s)"
                )
            frame, rx_raw, rx_t = item
            if frame.command == UART_RESPONSE_STATUS and frame.sequence == use_seq:
                return decode_status_frame(frame), tx_raw, rx_raw, rx_t

    def request_ack(
        self,
        command: int,
        payload: bytes = b"",
        seq: int | None = None,
        timeout_s: float = 1.0,
        phase: str = "cmd",
    ) -> tuple[AckReply, bytes, bytes, float]:
        use_seq = self.next_seq() if seq is None else (seq & 0xFF)
        tx_raw = build_command_frame(command, use_seq, payload=payload)
        self.send_raw(tx_raw, phase=phase)
        deadline = self._clock() + timeout_s
        while True:
            remaining = deadline - self._clock()
            if remaining <= 0:
                raise TimeoutError(
                    f"等待 ACK 应答超时 (cmd=0x{command:02X}, seq=0x{use_seq:02X})"
                )
            item = self.read_next_frame(timeout_s=remaining, phase=phase)
            if item is None:
                raise TimeoutError(
                    f"等待 ACK 应答超时 (cmd=0x{command:02X}, seq=0x{use_seq:02X})"
                )
            frame, rx_raw, rx_t = item
            if frame.command == UART_RESPONSE_ACK and frame.sequence == use_seq:
                ack = decode_ack_frame(frame)
                if ack.request_command != command:
                    raise ValueError(
                        f"ACK 原命令不匹配: expected 0x{command:02X}, got 0x{ack.request_command:02X}"
                    )
                return ack, tx_raw, rx_raw, rx_t


# ---------------------------------------------------------------------------
# Build output & ARM size parsers
# ---------------------------------------------------------------------------


_UNIT_MULTIPLIERS = {
    "B": 1,
    "KB": 1024,
    "MB": 1024 * 1024,
    "GB": 1024 * 1024 * 1024,
}


def _to_bytes(value_str: str, unit_str: str) -> int:
    mult = _UNIT_MULTIPLIERS[unit_str.upper()]
    return int(round(float(value_str) * mult))


def parse_memory_usage(output_text: str) -> dict[str, dict[str, Any]]:
    """Parse GCC linker -Wl,--print-memory-usage lines (RAM / FLASH)."""
    pattern = re.compile(
        r"^\s*(RAM|FLASH)\s*:\s*([\d.]+)\s*(B|KB|MB|GB)\s+"
        r"([\d.]+)\s*(B|KB|MB|GB)\s+([\d.]+)%\s*$",
        re.MULTILINE | re.IGNORECASE,
    )
    result: dict[str, dict[str, Any]] = {}
    for match in pattern.finditer(output_text):
        region = match.group(1).upper()
        used_bytes = _to_bytes(match.group(2), match.group(3))
        total_bytes = _to_bytes(match.group(4), match.group(5))
        pct = float(match.group(6))
        result[region] = {
            "used_bytes": used_bytes,
            "total_bytes": total_bytes,
            "percent": pct,
            "source": "ld --print-memory-usage",
        }
    return result


def parse_arm_size_output(
    output_text: str,
    ram_total_bytes: int = STM32F103C8_RAM_BYTES,
    flash_total_bytes: int = STM32F103C8_FLASH_BYTES,
) -> dict[str, dict[str, Any]]:
    """Parse Berkeley-format arm-none-eabi-size output as fallback when build is up-to-date."""
    pattern = re.compile(
        r"^\s*(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+[0-9a-fA-F]+\s+(.+?)\s*$",
        re.MULTILINE,
    )
    match = pattern.search(output_text)
    if not match:
        return {}
    text_b = int(match.group(1))
    data_b = int(match.group(2))
    bss_b = int(match.group(3))
    flash_used = text_b + data_b
    ram_used = data_b + bss_b
    return {
        "RAM": {
            "used_bytes": ram_used,
            "total_bytes": ram_total_bytes,
            "percent": round((ram_used / ram_total_bytes) * 100.0, 2)
            if ram_total_bytes
            else 0.0,
            "source": "arm-none-eabi-size (data+bss)",
        },
        "FLASH": {
            "used_bytes": flash_used,
            "total_bytes": flash_total_bytes,
            "percent": round((flash_used / flash_total_bytes) * 100.0, 2)
            if flash_total_bytes
            else 0.0,
            "source": "arm-none-eabi-size (text+data)",
        },
        "SECTIONS": {
            "text": text_b,
            "data": data_b,
            "bss": bss_b,
        },
    }


def format_memory_usage_summary(usage: dict[str, dict[str, Any]]) -> str:
    if not usage:
        return "[WARN] 未解析到 RAM/Flash 占用数据。"
    lines = ["=== STM32 固件存储占用 ==="]
    for region in ("RAM", "FLASH"):
        if region in usage:
            item = usage[region]
            used = item["used_bytes"]
            total = item["total_bytes"]
            pct = item["percent"]
            src = item.get("source", "")
            lines.append(
                f"  {region:<5}: {used:>7d} / {total:>6d} B ({pct:5.2f}%)  [{src}]"
            )
    if "SECTIONS" in usage:
        sec = usage["SECTIONS"]
        lines.append(
            f"  段明细: text={sec['text']} B, data={sec['data']} B, bss={sec['bss']} B"
        )
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# GDB output parsing & summary formatting (pure, unit-testable)
# ---------------------------------------------------------------------------


def _split_top_level(body: str) -> list[str]:
    parts: list[str] = []
    current: list[str] = []
    depth = 0
    in_quote: str | None = None
    escape = False
    for ch in body:
        if escape:
            current.append(ch)
            escape = False
            continue
        if in_quote is not None:
            current.append(ch)
            if ch == "\\":
                escape = True
            elif ch == in_quote:
                in_quote = None
            continue
        if ch in ("'", '"'):
            in_quote = ch
            current.append(ch)
            continue
        if ch == "{":
            depth += 1
            current.append(ch)
            continue
        if ch == "}":
            depth = max(0, depth - 1)
            current.append(ch)
            continue
        if ch == "," and depth == 0:
            part = "".join(current).strip()
            if part:
                parts.append(part)
            current.clear()
            continue
        current.append(ch)
    tail = "".join(current).strip()
    if tail:
        parts.append(tail)
    return parts


def parse_gdb_value(raw_value: str) -> Any:
    val = raw_value.strip()
    if not val:
        return ""
    if val.startswith("{") and val.endswith("}"):
        return parse_gdb_struct(val)
    # Strip trailing C char display like "1 '\001'" or "0 '\000'"
    char_annotated = re.fullmatch(
        r"(0[xX][0-9a-fA-F]+|[+-]?\d+)\s+'(?:\\.|[^'])*'", val
    )
    if char_annotated:
        token = char_annotated.group(1)
        return int(token, 16) if token.lower().startswith("0x") else int(token)
    low = val.lower()
    if low == "true":
        return True
    if low == "false":
        return False
    if re.fullmatch(r"[+-]?0[xX][0-9a-fA-F]+", val):
        return int(val, 16)
    if re.fullmatch(r"[+-]?\d+", val):
        return int(val)
    if re.fullmatch(
        r"[+-]?(?:\d+\.\d*|\.\d+)(?:[eE][+-]?\d+)?|[+-]?\d+[eE][+-]?\d+", val
    ):
        return float(val)
    if low in ("nan", "-nan", "+nan") or low.startswith(("nan(", "-nan(", "+nan(")):
        return float("nan")
    if low in ("inf", "+inf", "infinity", "+infinity"):
        return float("inf")
    if low in ("-inf", "-infinity"):
        return float("-inf")
    return val


def parse_gdb_struct(text: str) -> dict[str, Any]:
    """Parse a GDB C-struct print output (single-line or pretty-printed) into a dict."""
    start = text.find("{")
    if start == -1:
        raise ValueError(f"未在 GDB 输出中找到结构体花括号: {text!r}")
    depth = 0
    end = -1
    in_quote: str | None = None
    escape = False
    for idx in range(start, len(text)):
        ch = text[idx]
        if escape:
            escape = False
            continue
        if in_quote is not None:
            if ch == "\\":
                escape = True
            elif ch == in_quote:
                in_quote = None
            continue
        if ch in ("'", '"'):
            in_quote = ch
        elif ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                end = idx
                break
    if end == -1:
        raise ValueError(f"GDB 结构体花括号未闭合: {text!r}")

    inner = text[start + 1 : end]
    parsed: dict[str, Any] = {}
    for entry in _split_top_level(inner):
        if "=" not in entry:
            continue
        key_part, val_part = entry.split("=", 1)
        key = key_part.strip()
        if not key:
            continue
        parsed[key] = parse_gdb_value(val_part)
    return parsed


def parse_gdb_scalar(text: str) -> Any:
    """Parse a GDB scalar print line like '$3 = 0' or '$3 = 0x0'."""
    match = re.search(r"\$\d+\s*=\s*(.+)", text)
    if not match:
        raise ValueError(f"未在 GDB 输出中找到标量赋值: {text!r}")
    return parse_gdb_value(match.group(1).strip())


def parse_gdb_inspect_output(text: str) -> dict[str, Any]:
    """Parse marked GDB --batch output containing control_timing, system_resources, tx_failure_count."""
    result: dict[str, Any] = {}
    for symbol in ("control_timing", "system_resources", "tx_failure_count"):
        pattern = re.compile(
            rf"===BEGIN {symbol}===\s*(.*?)\s*===END {symbol}===",
            re.DOTALL,
        )
        match = pattern.search(text)
        if not match:
            continue
        block = match.group(1).strip()
        if symbol == "tx_failure_count":
            result[symbol] = parse_gdb_scalar(block)
        else:
            result[symbol] = parse_gdb_struct(block)
    return result


def compute_inspect_derived(data: dict[str, Any]) -> dict[str, Any]:
    derived: dict[str, Any] = {}
    ct = data.get("control_timing")
    if isinstance(ct, dict):
        clock_hz = float(ct.get("clock_hz", 0) or 0)
        exp_cycles = float(ct.get("expected_period_cycles", 0) or 0)
        exp_period_us = (exp_cycles * 1_000_000.0 / clock_hz) if clock_hz > 0 else 0.0
        exec_max_us = float(ct.get("execution_max_us", 0.0) or 0.0)
        exec_mean_us = float(ct.get("execution_mean_us", 0.0) or 0.0)
        if exec_max_us == 0.0 and clock_hz > 0 and ct.get("execution_max_cycles"):
            exec_max_us = float(ct["execution_max_cycles"]) * 1_000_000.0 / clock_hz
        derived["control_timing"] = {
            "clock_mhz": round(clock_hz / 1_000_000.0, 3) if clock_hz > 0 else 0.0,
            "expected_period_us": round(exp_period_us, 3),
            "expected_period_ms": round(exp_period_us / 1000.0, 3),
            "execution_max_pct_of_period": round(
                (exec_max_us / exp_period_us) * 100.0, 3
            )
            if exp_period_us > 0
            else 0.0,
            "execution_mean_pct_of_period": round(
                (exec_mean_us / exp_period_us) * 100.0, 3
            )
            if exp_period_us > 0
            else 0.0,
        }

    sr = data.get("system_resources")
    if isinstance(sr, dict):
        def _pct(used: Any, total: Any) -> float:
            t = float(total or 0)
            u = float(used or 0)
            return round((u / t) * 100.0, 2) if t > 0 else 0.0

        derived["system_resources"] = {
            "heap_max_used_pct": _pct(
                sr.get("heap_max_used_bytes"), sr.get("heap_total_bytes")
            ),
            "control_stack_max_used_pct": _pct(
                sr.get("control_stack_max_used_bytes"),
                sr.get("control_stack_total_bytes"),
            ),
            "uart_tx_stack_max_used_pct": _pct(
                sr.get("uart_tx_stack_max_used_bytes"),
                sr.get("uart_tx_stack_total_bytes"),
            ),
        }
    return derived


def format_inspect_summary(data: dict[str, Any]) -> str:
    derived = compute_inspect_derived(data)
    lines: list[str] = ["=== STM32 调试符号快照 (OpenOCD + ARM GDB) ==="]

    ct = data.get("control_timing")
    if isinstance(ct, dict):
        d_ct = derived.get("control_timing", {})
        ready_val = bool(ct.get("ready", False))
        lines.append("[control_timing]")
        lines.append(
            f"  采集状态 : ready={ready_val} | sample={ct.get('sample_count', 0)}/{ct.get('target_samples', 0)} "
            f"(RUNNING={ct.get('running_samples', 0)}, STOPPED={ct.get('stopped_samples', 0)}, FAULT={ct.get('fault_samples', 0)})"
        )
        lines.append(
            f"  主频/周期: {d_ct.get('clock_mhz', 0):.3f} MHz | 目标周期={d_ct.get('expected_period_ms', 0):.3f} ms "
            f"({ct.get('expected_period_cycles', 0)} cycles)"
        )
        if ready_val:
            lines.append(
                f"  控制周期 : min={float(ct.get('period_min_us', 0)):.3f} us | "
                f"mean={float(ct.get('period_mean_us', 0)):.3f} us | "
                f"max={float(ct.get('period_max_us', 0)):.3f} us | "
                f"jitter_max={float(ct.get('jitter_max_us', 0)):.3f} us"
            )
            lines.append(
                f"  执行耗时 : min={float(ct.get('execution_min_us', 0)):.3f} us | "
                f"mean={float(ct.get('execution_mean_us', 0)):.3f} us ({d_ct.get('execution_mean_pct_of_period', 0):.2f}%) | "
                f"max={float(ct.get('execution_max_us', 0)):.3f} us ({d_ct.get('execution_max_pct_of_period', 0):.2f}%) | "
                f"overrun={ct.get('execution_overrun_count', 0)}"
            )
        else:
            clock_hz = float(ct.get("clock_hz", 0) or 0)
            us_per_cyc = (1_000_000.0 / clock_hz) if clock_hz > 0 else 0.0
            e_max_us = float(ct.get("execution_max_cycles", 0) or 0) * us_per_cyc
            j_max_us = float(ct.get("jitter_max_cycles", 0) or 0) * us_per_cyc
            lines.append(
                "  [提示] 尚未采满冻结 (ready=False)，以下为当前周期累计值估算:"
            )
            lines.append(
                f"  当前峰值 : exec_max={e_max_us:.3f} us ({ct.get('execution_max_cycles', 0)} cyc) | "
                f"jitter_max={j_max_us:.3f} us ({ct.get('jitter_max_cycles', 0)} cyc) | "
                f"overrun={ct.get('execution_overrun_count', 0)}"
            )

    sr = data.get("system_resources")
    if isinstance(sr, dict):
        d_sr = derived.get("system_resources", {})
        lines.append("[system_resources]")
        lines.append(f"  采样次数 : update_count={sr.get('update_count', 0)}")
        lines.append(
            f"  FreeRTOS 堆 : 最大已用 {sr.get('heap_max_used_bytes', 0)}/{sr.get('heap_total_bytes', 0)} B "
            f"({d_sr.get('heap_max_used_pct', 0):.2f}%) | 当前剩余={sr.get('heap_free_bytes', 0)} B | "
            f"历史最小剩余={sr.get('heap_min_ever_free_bytes', 0)} B"
        )
        lines.append(
            f"  ControlTask 栈 : 最大已用 {sr.get('control_stack_max_used_bytes', 0)}/{sr.get('control_stack_total_bytes', 0)} B "
            f"({d_sr.get('control_stack_max_used_pct', 0):.2f}%) | 最小剩余={sr.get('control_stack_min_free_bytes', 0)} B"
        )
        lines.append(
            f"  UartTxTask 栈  : 最大已用 {sr.get('uart_tx_stack_max_used_bytes', 0)}/{sr.get('uart_tx_stack_total_bytes', 0)} B "
            f"({d_sr.get('uart_tx_stack_max_used_pct', 0):.2f}%) | 最小剩余={sr.get('uart_tx_stack_min_free_bytes', 0)} B"
        )

    if "tx_failure_count" in data:
        lines.append(f"[uart_tx] tx_failure_count = {data['tx_failure_count']}")

    return "\n".join(lines)


# ---------------------------------------------------------------------------
# ST-Link diagnostic helper
# ---------------------------------------------------------------------------


def format_stlink_failure_hint(output_text: str) -> str:
    low = output_text.lower()
    contention_markers = (
        "libusb_error_access",
        "libusb_error_busy",
        "open failed",
        "in_handler",
        "unable to open",
        "stlink",
        "init mode failed",
        "error: open failed",
        "cannot connect",
    )
    if any(marker in low for marker in contention_markers):
        return (
            "[诊断提示] 无法访问 ST-Link 调试器。常见原因：\n"
            "  1. CLion 当前仍处于 Debug/OpenOCD 连接状态，请先在 CLion 中点击 Stop 结束调试会话；\n"
            "  2. 其他程序（如 STM32CubeProgrammer 或残留 openocd.exe）占用了 ST-Link；\n"
            "  3. ST-Link USB 线松动或目标板未上电。"
        )
    return "[诊断提示] OpenOCD 执行失败，请检查上述原始输出以及 ELF/配置文件路径。"


# ---------------------------------------------------------------------------
# Acceptance metrics, artifact writers & plotting
# ---------------------------------------------------------------------------


@dataclass
class StatusSampleRow:
    t_s: float
    phase: str
    seq: int
    state: str
    fault: str
    feedback_valid: bool
    target_rad: float
    position_rad: float
    speed_rad_s: float
    voltage_requested_v: float
    voltage_applied_v: float

    @classmethod
    def from_snapshot(
        cls, t_s: float, phase: str, snap: StatusSnapshot
    ) -> "StatusSampleRow":
        return cls(
            t_s=round(t_s, 6),
            phase=phase,
            seq=snap.sequence,
            state=snap.state_name,
            fault=snap.fault_name,
            feedback_valid=snap.feedback_valid,
            target_rad=snap.target_position_rad,
            position_rad=snap.measured_position_rad,
            speed_rad_s=snap.measured_speed_rad_s,
            voltage_requested_v=snap.voltage_requested_v,
            voltage_applied_v=snap.voltage_applied_v,
        )


def evaluate_step_phase(
    rows: Sequence[StatusSampleRow],
    target_rad: float,
    pos_tol_rad: float = 0.01,
    speed_tol_rad_s: float = 0.01,
    dwell_s: float = 1.0,
) -> dict[str, Any]:
    """Compute step-response metrics and settled status over one phase's status rows."""
    if not rows:
        return {
            "sample_count": 0,
            "target_rad": target_rad,
            "settled": False,
            "settle_time_s": None,
            "overshoot_rad": None,
            "final_error_rad": None,
            "peak_abs_speed_rad_s": None,
            "peak_abs_voltage_requested_v": None,
            "peak_abs_voltage_applied_v": None,
        }

    t_start = rows[0].t_s
    start_pos = rows[0].position_rad
    step_dir = 1.0 if target_rad >= start_pos else -1.0

    in_band_since: float | None = None
    settled_at: float | None = None
    for row in rows:
        pos_err = abs(row.position_rad - target_rad)
        spd_abs = abs(row.speed_rad_s)
        if pos_err <= pos_tol_rad and spd_abs <= speed_tol_rad_s:
            if in_band_since is None:
                in_band_since = row.t_s
            elif (row.t_s - in_band_since) >= dwell_s and settled_at is None:
                settled_at = row.t_s
        else:
            in_band_since = None

    if step_dir >= 0:
        overshoot = max(0.0, max(r.position_rad for r in rows) - target_rad)
    else:
        overshoot = max(0.0, target_rad - min(r.position_rad for r in rows))

    final_err = rows[-1].position_rad - target_rad
    return {
        "sample_count": len(rows),
        "target_rad": round(target_rad, 6),
        "duration_s": round(rows[-1].t_s - t_start, 3),
        "settled": settled_at is not None,
        "settle_time_s": round(settled_at - t_start, 3)
        if settled_at is not None
        else None,
        "overshoot_rad": round(overshoot, 6),
        "final_error_rad": round(final_err, 6),
        "final_position_rad": round(rows[-1].position_rad, 6),
        "final_speed_rad_s": round(rows[-1].speed_rad_s, 6),
        "peak_abs_speed_rad_s": round(max(abs(r.speed_rad_s) for r in rows), 6),
        "peak_abs_voltage_requested_v": round(
            max(abs(r.voltage_requested_v) for r in rows), 6
        ),
        "peak_abs_voltage_applied_v": round(
            max(abs(r.voltage_applied_v) for r in rows), 6
        ),
    }


def write_status_csv(path: Path, rows: Sequence[StatusSampleRow]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "t_s",
        "phase",
        "seq",
        "state",
        "fault",
        "feedback_valid",
        "target_rad",
        "position_rad",
        "speed_rad_s",
        "voltage_requested_v",
        "voltage_applied_v",
    ]
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(asdict(row))


def write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as fh:
        json.dump(payload, fh, indent=2, ensure_ascii=False)


def generate_response_plot(
    rows: Sequence[StatusSampleRow],
    out_png: Path,
    title: str = "STM32 Closed-Loop UART Acceptance Response",
    mpl_config_dir: Path = DEFAULT_MPLCONFIGDIR,
) -> bool:
    """Generate a clean 3-panel response figure (position, speed, voltage) into out_png."""
    if not rows:
        return False
    mpl_config_dir.mkdir(parents=True, exist_ok=True)
    os.environ["MPLCONFIGDIR"] = str(mpl_config_dir)

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = [r.t_s for r in rows]
    target = [r.target_rad for r in rows]
    pos = [r.position_rad for r in rows]
    spd = [r.speed_rad_s for r in rows]
    v_req = [r.voltage_requested_v for r in rows]
    v_app = [r.voltage_applied_v for r in rows]
    states = [r.state for r in rows]

    fig, axes = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True)
    fig.suptitle(title, fontsize=12, fontweight="bold")

    # Shade FAULT intervals in light red and STOPPED in light gray.
    def _shade_states(ax: Any) -> None:
        if len(t) < 2:
            return
        seg_start = 0
        for i in range(1, len(t) + 1):
            if i == len(t) or states[i] != states[seg_start]:
                st = states[seg_start]
                x0 = t[seg_start]
                x1 = t[i - 1] if i == len(t) else t[i]
                if st == "FAULT":
                    ax.axvspan(x0, x1, color="#f8d7da", alpha=0.45, lw=0)
                elif st == "STOPPED":
                    ax.axvspan(x0, x1, color="#e9ecef", alpha=0.35, lw=0)
                seg_start = i

    ax0, ax1, ax2 = axes
    for ax in axes:
        _shade_states(ax)
        ax.grid(True, linestyle="--", alpha=0.4)

    ax0.plot(t, target, linestyle="--", linewidth=1.6, label="Target [rad]")
    ax0.plot(t, pos, linewidth=1.8, label="Measured [rad]")
    ax0.set_ylabel("Position (rad)")
    ax0.legend(loc="best", fontsize=9)

    ax1.plot(t, spd, linewidth=1.6, color="#2ca02c", label="Measured Speed [rad/s]")
    ax1.axhline(0.0, color="#666666", linewidth=0.8, alpha=0.6)
    ax1.set_ylabel("Speed (rad/s)")
    ax1.legend(loc="best", fontsize=9)

    ax2.plot(t, v_req, linestyle="--", linewidth=1.4, color="#ff7f0e", label="Requested [V]")
    ax2.plot(t, v_app, linewidth=1.6, color="#d62728", label="Applied [V]")
    ax2.axhline(0.0, color="#666666", linewidth=0.8, alpha=0.6)
    ax2.set_ylabel("Voltage (V)")
    ax2.set_xlabel("Elapsed Time (s)")
    ax2.legend(loc="best", fontsize=9)

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.96))
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=150)
    plt.close(fig)
    return True


def make_acceptance_output_dir(
    mode: str,
    output_dir: Path | None = None,
    base_dir: Path = DEFAULT_OUTPUT_BASE,
) -> Path:
    if output_dir is not None:
        output_dir.mkdir(parents=True, exist_ok=True)
        return output_dir
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    target = base_dir / f"{stamp}_{mode}"
    target.mkdir(parents=True, exist_ok=True)
    return target


# ---------------------------------------------------------------------------
# Acceptance workflows (transport-injected so offline unit tests cover them)
# ---------------------------------------------------------------------------


def run_smoke_acceptance(
    client: UartClient,
    output_dir: Path,
    split_delay_s: float = 0.05,
    timeout_s: float = 1.0,
) -> dict[str, Any]:
    checks: list[dict[str, Any]] = []
    status_rows: list[StatusSampleRow] = []

    def _record(name: str, passed: bool, detail: str) -> None:
        checks.append({"name": name, "passed": passed, "detail": detail})

    # 1. Normal GET_STATUS
    try:
        st, _, _, rx_t = client.request_status(timeout_s=timeout_s, phase="smoke_normal")
        status_rows.append(StatusSampleRow.from_snapshot(rx_t, "smoke_normal", st))
        _record(
            "normal_get_status",
            True,
            f"seq=0x{st.sequence:02X}, state={st.state_name}, fault={st.fault_name}",
        )
    except Exception as exc:
        _record("normal_get_status", False, str(exc))

    # 2. Split-packet GET_STATUS (4B + delay + 4B)
    try:
        seq = client.next_seq()
        tx_raw = build_get_status_frame(seq)
        client.send_raw(tx_raw[:4], phase="smoke_split", note="part1 (4B)")
        client._sleep(split_delay_s)
        client.send_raw(tx_raw[4:], phase="smoke_split", note="part2 (4B)")
        item = client.read_next_frame(timeout_s=timeout_s, phase="smoke_split")
        if item is None:
            raise TimeoutError("分包发送后未收到 STATUS 应答")
        frame, _, rx_t = item
        st = decode_status_frame(frame)
        if st.sequence != seq:
            raise ValueError(f"分包应答 seq 不匹配: 0x{st.sequence:02X} != 0x{seq:02X}")
        status_rows.append(StatusSampleRow.from_snapshot(rx_t, "smoke_split", st))
        _record("split_packet_get_status", True, f"4B+{split_delay_s*1000:.0f}ms+4B OK (seq=0x{seq:02X})")
    except Exception as exc:
        _record("split_packet_get_status", False, str(exc))

    # 3. Back-to-back 2x GET_STATUS (16B single write)
    try:
        seq_a = client.next_seq()
        seq_b = client.next_seq()
        tx_pair = build_get_status_frame(seq_a) + build_get_status_frame(seq_b)
        client.send_raw(tx_pair, phase="smoke_back_to_back", note="2x GET_STATUS (16B)")
        item_a = client.read_next_frame(timeout_s=timeout_s, phase="smoke_back_to_back")
        item_b = client.read_next_frame(timeout_s=timeout_s, phase="smoke_back_to_back")
        if item_a is None or item_b is None:
            raise TimeoutError("连发 2 帧后未收齐 2 帧 STATUS 应答")
        st_a = decode_status_frame(item_a[0])
        st_b = decode_status_frame(item_b[0])
        if st_a.sequence != seq_a or st_b.sequence != seq_b:
            raise ValueError(
                f"连发应答 seq 不匹配: got (0x{st_a.sequence:02X}, 0x{st_b.sequence:02X}), "
                f"expected (0x{seq_a:02X}, 0x{seq_b:02X})"
            )
        status_rows.append(StatusSampleRow.from_snapshot(item_a[2], "smoke_back_to_back", st_a))
        status_rows.append(StatusSampleRow.from_snapshot(item_b[2], "smoke_back_to_back", st_b))
        _record(
            "back_to_back_2x_get_status",
            True,
            f"16B 连发收到 2 帧 STATUS (seq=0x{seq_a:02X}, 0x{seq_b:02X})",
        )
    except Exception as exc:
        _record("back_to_back_2x_get_status", False, str(exc))

    # 4. Bad-CRC frame followed by valid GET_STATUS
    try:
        bad_seq = client.next_seq()
        bad_raw = bytearray(build_get_status_frame(bad_seq))
        bad_raw[-1] ^= 0xFF
        client.send_raw(bytes(bad_raw), phase="smoke_bad_crc", note="corrupted CRC")
        spurious = client.drain_frames(wait_s=0.12, phase="smoke_bad_crc")
        if spurious:
            raise ValueError(f"坏 CRC 帧不应产生应答，但收到 {len(spurious)} 帧")
        good_seq = client.next_seq()
        st, _, _, rx_t = client.request_status(
            seq=good_seq, timeout_s=timeout_s, phase="smoke_bad_crc_recovery"
        )
        status_rows.append(StatusSampleRow.from_snapshot(rx_t, "smoke_bad_crc_recovery", st))
        _record(
            "bad_crc_reject_and_recover",
            True,
            f"坏 CRC 无应答，后续有效帧恢复正常 (seq=0x{good_seq:02X})",
        )
    except Exception as exc:
        _record("bad_crc_reject_and_recover", False, str(exc))

    overall_pass = all(c["passed"] for c in checks)
    summary = {
        "mode": "smoke",
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "overall_passed": overall_pass,
        "checks": checks,
        "status_samples": len(status_rows),
        "frame_count": len(client.frame_log),
    }
    write_json(output_dir / "frames.json", client.frame_log)
    write_status_csv(output_dir / "status.csv", status_rows)
    write_json(output_dir / "summary.json", summary)
    return summary


def run_closed_loop_acceptance(
    client: UartClient,
    output_dir: Path,
    with_fault: bool = True,
    poll_interval_s: float = 0.1,
    settle_timeout_s: float = 25.0,
    settle_pos_tol_rad: float = 0.01,
    settle_speed_tol_rad_s: float = 0.01,
    settle_dwell_s: float = 1.0,
    timeout_wait_s: float = 5.5,
    reply_timeout_s: float = 1.0,
    mpl_config_dir: Path = DEFAULT_MPLCONFIGDIR,
) -> dict[str, Any]:
    checks: list[dict[str, Any]] = []
    status_rows: list[StatusSampleRow] = []
    phases: dict[str, Any] = {}

    def _record(name: str, passed: bool, detail: str) -> None:
        checks.append({"name": name, "passed": passed, "detail": detail})

    def _poll_until_settled(phase: str, target_rad: float) -> tuple[bool, list[StatusSampleRow], dict[str, Any]]:
        phase_rows: list[StatusSampleRow] = []
        deadline = client._clock() + settle_timeout_s
        in_band_since: float | None = None
        settled = False
        while client._clock() <= deadline:
            loop_start = client._clock()
            st, _, _, rx_t = client.request_status(timeout_s=reply_timeout_s, phase=phase)
            row = StatusSampleRow.from_snapshot(rx_t, phase, st)
            status_rows.append(row)
            phase_rows.append(row)
            if st.state_code != UART_STATUS_STATE_RUNNING:
                break
            if (
                abs(st.measured_position_rad - target_rad) <= settle_pos_tol_rad
                and abs(st.measured_speed_rad_s) <= settle_speed_tol_rad_s
            ):
                if in_band_since is None:
                    in_band_since = rx_t
                elif (rx_t - in_band_since) >= settle_dwell_s:
                    settled = True
                    break
            else:
                in_band_since = None
            elapsed = client._clock() - loop_start
            if elapsed < poll_interval_s:
                client._sleep(poll_interval_s - elapsed)
        metrics = evaluate_step_phase(
            phase_rows,
            target_rad=target_rad,
            pos_tol_rad=settle_pos_tol_rad,
            speed_tol_rad_s=settle_speed_tol_rad_s,
            dwell_s=settle_dwell_s,
        )
        return settled and metrics["settled"], phase_rows, metrics

    try:
        # 1. Initial GET_STATUS (establishes keepalive)
        init_st, _, _, init_t = client.request_status(
            timeout_s=reply_timeout_s, phase="init"
        )
        status_rows.append(StatusSampleRow.from_snapshot(init_t, "init", init_st))
        _record(
            "initial_status",
            init_st.feedback_valid,
            f"state={init_st.state_name}, fault={init_st.fault_name}, "
            f"pos={init_st.measured_position_rad:.4f} rad, fb_valid={init_st.feedback_valid}",
        )
        # Normalize board to STOPPED before step +1.0 if it was previously RUNNING/FAULT
        if init_st.state_code == UART_STATUS_STATE_FAULT:
            ack_cf, _, _, _ = client.request_ack(
                UART_COMMAND_CLEAR_FAULT, timeout_s=reply_timeout_s, phase="init_normalize"
            )
            _record(
                "init_clear_existing_fault",
                ack_cf.status_code == UART_ACK_STATUS_OK,
                f"初始为 FAULT，已执行 CLEAR_FAULT -> {ack_cf.status_name}",
            )
        elif init_st.state_code == UART_STATUS_STATE_RUNNING:
            ack_st, _, _, _ = client.request_ack(
                UART_COMMAND_STOP, timeout_s=reply_timeout_s, phase="init_normalize"
            )
            _record(
                "init_stop_existing_run",
                ack_st.status_code == UART_ACK_STATUS_OK,
                f"初始为 RUNNING，已执行 STOP -> {ack_st.status_name}",
            )

        # 2. SET_POSITION(+1.0 rad) + START -> poll until settled
        ack_set1, _, _, _ = client.request_ack(
            UART_COMMAND_SET_POSITION,
            payload=struct.pack("<i", 1000),
            timeout_s=reply_timeout_s,
            phase="step_pos_1",
        )
        ack_start, _, _, _ = client.request_ack(
            UART_COMMAND_START, timeout_s=reply_timeout_s, phase="step_pos_1"
        )
        _record(
            "start_step_pos_1",
            ack_set1.status_code == UART_ACK_STATUS_OK
            and ack_start.status_code == UART_ACK_STATUS_OK,
            f"SET_POSITION(+1.0)={ack_set1.status_name}, START={ack_start.status_name}",
        )
        settled_1, _, metrics_1 = _poll_until_settled("step_pos_1", 1.0)
        phases["step_pos_1"] = metrics_1
        _record(
            "settle_pos_1",
            settled_1,
            f"settled={settled_1}, t={metrics_1['settle_time_s']}s, "
            f"final_err={metrics_1['final_error_rad']} rad, overshoot={metrics_1['overshoot_rad']} rad",
        )

        # 3. SET_POSITION(-1.0 rad) -> poll until settled
        ack_set2, _, _, _ = client.request_ack(
            UART_COMMAND_SET_POSITION,
            payload=struct.pack("<i", -1000),
            timeout_s=reply_timeout_s,
            phase="step_neg_1",
        )
        _record(
            "command_step_neg_1",
            ack_set2.status_code == UART_ACK_STATUS_OK,
            f"SET_POSITION(-1.0)={ack_set2.status_name}",
        )
        settled_2, _, metrics_2 = _poll_until_settled("step_neg_1", -1.0)
        phases["step_neg_1"] = metrics_2
        _record(
            "settle_neg_1",
            settled_2,
            f"settled={settled_2}, t={metrics_2['settle_time_s']}s, "
            f"final_err={metrics_2['final_error_rad']} rad, overshoot={metrics_2['overshoot_rad']} rad",
        )

        # 4. STOP -> verify STOPPED + zero requested/applied voltage
        ack_stop, _, _, _ = client.request_ack(
            UART_COMMAND_STOP, timeout_s=reply_timeout_s, phase="stop_check"
        )
        stop_st, _, _, stop_t = client.request_status(
            timeout_s=reply_timeout_s, phase="stop_check"
        )
        status_rows.append(StatusSampleRow.from_snapshot(stop_t, "stop_check", stop_st))
        stop_ok = (
            ack_stop.status_code == UART_ACK_STATUS_OK
            and stop_st.state_code == UART_STATUS_STATE_STOPPED
            and stop_st.fault_code == UART_STATUS_FAULT_NONE
            and stop_st.voltage_requested_v == 0.0
            and stop_st.voltage_applied_v == 0.0
        )
        _record(
            "stop_and_zero_voltage",
            stop_ok,
            f"STOP={ack_stop.status_name}, state={stop_st.state_name}, fault={stop_st.fault_name}, "
            f"v_req={stop_st.voltage_requested_v:.4f}V, v_app={stop_st.voltage_applied_v:.4f}V",
        )

        # 5. Optional COMM_TIMEOUT fault injection & recovery
        if with_fault:
            # COMM_TIMEOUT only triggers while RUNNING (see motion_app.c & freertos.c).
            ack_reenter, _, _, _ = client.request_ack(
                UART_COMMAND_START, timeout_s=reply_timeout_s, phase="fault_arm"
            )
            arm_st, _, _, arm_t = client.request_status(
                timeout_s=reply_timeout_s, phase="fault_arm"
            )
            status_rows.append(StatusSampleRow.from_snapshot(arm_t, "fault_arm", arm_st))
            _record(
                "fault_arm_running",
                ack_reenter.status_code == UART_ACK_STATUS_OK
                and arm_st.state_code == UART_STATUS_STATE_RUNNING,
                f"START={ack_reenter.status_name}, state={arm_st.state_name}",
            )

            # Stop keepalive for >5s watchdog window
            client._sleep(timeout_wait_s)

            fault_st, _, _, fault_t = client.request_status(
                timeout_s=reply_timeout_s, phase="fault_verify"
            )
            status_rows.append(
                StatusSampleRow.from_snapshot(fault_t, "fault_verify", fault_st)
            )
            fault_ok = (
                fault_st.state_code == UART_STATUS_STATE_FAULT
                and fault_st.fault_code == UART_STATUS_FAULT_COMM_TIMEOUT
                and fault_st.voltage_requested_v == 0.0
                and fault_st.voltage_applied_v == 0.0
            )
            _record(
                "fault_comm_timeout_latched",
                fault_ok,
                f"静默 {timeout_wait_s:.2f}s 后 state={fault_st.state_name}, fault={fault_st.fault_name}, "
                f"v_req={fault_st.voltage_requested_v:.4f}V, v_app={fault_st.voltage_applied_v:.4f}V",
            )

            # Verify START is REJECTED while fault is latched
            ack_rej, _, _, _ = client.request_ack(
                UART_COMMAND_START, timeout_s=reply_timeout_s, phase="fault_reject_start"
            )
            _record(
                "fault_blocks_start",
                ack_rej.status_code == UART_ACK_STATUS_REJECTED,
                f"故障锁存时 START -> {ack_rej.status_name} (期望 REJECTED)",
            )

            # CLEAR_FAULT -> OK -> verify STOPPED
            ack_clr, _, _, _ = client.request_ack(
                UART_COMMAND_CLEAR_FAULT, timeout_s=reply_timeout_s, phase="fault_clear"
            )
            clr_st, _, _, clr_t = client.request_status(
                timeout_s=reply_timeout_s, phase="fault_clear"
            )
            status_rows.append(
                StatusSampleRow.from_snapshot(clr_t, "fault_clear", clr_st)
            )
            clear_ok = (
                ack_clr.status_code == UART_ACK_STATUS_OK
                and clr_st.state_code == UART_STATUS_STATE_STOPPED
                and clr_st.fault_code == UART_STATUS_FAULT_NONE
                and clr_st.voltage_requested_v == 0.0
                and clr_st.voltage_applied_v == 0.0
            )
            _record(
                "clear_fault_to_stopped",
                clear_ok,
                f"CLEAR_FAULT={ack_clr.status_name}, state={clr_st.state_name}, fault={clr_st.fault_name}",
            )

            # START -> OK -> STOP -> STOPPED
            ack_rec_start, _, _, _ = client.request_ack(
                UART_COMMAND_START, timeout_s=reply_timeout_s, phase="fault_recover"
            )
            rec_st, _, _, rec_t = client.request_status(
                timeout_s=reply_timeout_s, phase="fault_recover"
            )
            status_rows.append(
                StatusSampleRow.from_snapshot(rec_t, "fault_recover", rec_st)
            )
            ack_rec_stop, _, _, _ = client.request_ack(
                UART_COMMAND_STOP, timeout_s=reply_timeout_s, phase="fault_recover_stop"
            )
            end_st, _, _, end_t = client.request_status(
                timeout_s=reply_timeout_s, phase="fault_recover_stop"
            )
            status_rows.append(
                StatusSampleRow.from_snapshot(end_t, "fault_recover_stop", end_st)
            )
            recover_ok = (
                ack_rec_start.status_code == UART_ACK_STATUS_OK
                and rec_st.state_code == UART_STATUS_STATE_RUNNING
                and ack_rec_stop.status_code == UART_ACK_STATUS_OK
                and end_st.state_code == UART_STATUS_STATE_STOPPED
                and end_st.voltage_applied_v == 0.0
            )
            _record(
                "recover_start_and_stop",
                recover_ok,
                f"START={ack_rec_start.status_name}({rec_st.state_name}) -> "
                f"STOP={ack_rec_stop.status_name}({end_st.state_name})",
            )
    except Exception as exc:
        _record("runtime_exception", False, f"{type(exc).__name__}: {exc}")

    overall_pass = bool(checks) and all(c["passed"] for c in checks)
    plot_path = output_dir / "response.png"
    plot_ok = generate_response_plot(
        status_rows,
        plot_path,
        title="STM32 Closed-Loop & Fault Recovery Acceptance",
        mpl_config_dir=mpl_config_dir,
    )
    summary = {
        "mode": "closed-loop",
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "overall_passed": overall_pass,
        "config": {
            "with_fault": with_fault,
            "poll_interval_s": poll_interval_s,
            "settle_timeout_s": settle_timeout_s,
            "settle_pos_tol_rad": settle_pos_tol_rad,
            "settle_speed_tol_rad_s": settle_speed_tol_rad_s,
            "settle_dwell_s": settle_dwell_s,
            "timeout_wait_s": timeout_wait_s,
        },
        "checks": checks,
        "phases": phases,
        "status_samples": len(status_rows),
        "frame_count": len(client.frame_log),
        "artifacts": {
            "frames_json": str(output_dir / "frames.json"),
            "status_csv": str(output_dir / "status.csv"),
            "summary_json": str(output_dir / "summary.json"),
            "response_png": str(plot_path) if plot_ok else None,
        },
    }
    write_json(output_dir / "frames.json", client.frame_log)
    write_status_csv(output_dir / "status.csv", status_rows)
    write_json(output_dir / "summary.json", summary)
    return summary


def run_timing_load_acceptance(
    client: UartClient,
    output_dir: Path,
    duration_s: float = 65.0,
    poll_interval_s: float = 0.1,
    step_interval_s: float = 8.0,
    reply_timeout_s: float = 1.0,
    mpl_config_dir: Path = DEFAULT_MPLCONFIGDIR,
) -> dict[str, Any]:
    checks: list[dict[str, Any]] = []
    status_rows: list[StatusSampleRow] = []
    toggle_count = 0

    def _record(name: str, passed: bool, detail: str) -> None:
        checks.append({"name": name, "passed": passed, "detail": detail})

    try:
        init_st, _, _, init_t = client.request_status(
            timeout_s=reply_timeout_s, phase="timing_init"
        )
        status_rows.append(StatusSampleRow.from_snapshot(init_t, "timing_init", init_st))
        if init_st.state_code == UART_STATUS_STATE_FAULT:
            client.request_ack(
                UART_COMMAND_CLEAR_FAULT, timeout_s=reply_timeout_s, phase="timing_init"
            )
        elif init_st.state_code == UART_STATUS_STATE_RUNNING:
            client.request_ack(
                UART_COMMAND_STOP, timeout_s=reply_timeout_s, phase="timing_init"
            )

        current_target_mrad = 1000
        ack_pos, _, _, _ = client.request_ack(
            UART_COMMAND_SET_POSITION,
            payload=struct.pack("<i", current_target_mrad),
            timeout_s=reply_timeout_s,
            phase="timing_start",
        )
        ack_start, _, _, _ = client.request_ack(
            UART_COMMAND_START, timeout_s=reply_timeout_s, phase="timing_start"
        )
        _record(
            "start_timing_load",
            ack_pos.status_code == UART_ACK_STATUS_OK
            and ack_start.status_code == UART_ACK_STATUS_OK,
            f"SET_POSITION(+1.0)={ack_pos.status_name}, START={ack_start.status_name}",
        )

        start_t = client._clock()
        next_toggle_t = start_t + step_interval_s
        running_samples = 0
        non_running_samples = 0

        while (client._clock() - start_t) < duration_s:
            loop_start = client._clock()
            if loop_start >= next_toggle_t:
                current_target_mrad = -current_target_mrad
                ack_tog, _, _, _ = client.request_ack(
                    UART_COMMAND_SET_POSITION,
                    payload=struct.pack("<i", current_target_mrad),
                    timeout_s=reply_timeout_s,
                    phase="timing_toggle",
                )
                if ack_tog.status_code != UART_ACK_STATUS_OK:
                    raise RuntimeError(
                        f"定时切换目标失败: mrad={current_target_mrad}, status={ack_tog.status_name}"
                    )
                toggle_count += 1
                next_toggle_t += step_interval_s

            st, _, _, rx_t = client.request_status(
                timeout_s=reply_timeout_s, phase="timing_load"
            )
            status_rows.append(StatusSampleRow.from_snapshot(rx_t, "timing_load", st))
            if st.state_code == UART_STATUS_STATE_RUNNING:
                running_samples += 1
            else:
                non_running_samples += 1

            elapsed = client._clock() - loop_start
            if elapsed < poll_interval_s:
                client._sleep(poll_interval_s - elapsed)

        _record(
            "sustained_running_load",
            running_samples > 0 and non_running_samples == 0,
            f"持续 {duration_s:.1f}s: RUNNING 样本={running_samples}, 非 RUNNING={non_running_samples}, "
            f"目标切换次数={toggle_count}",
        )

        ack_stop, _, _, _ = client.request_ack(
            UART_COMMAND_STOP, timeout_s=reply_timeout_s, phase="timing_stop"
        )
        end_st, _, _, end_t = client.request_status(
            timeout_s=reply_timeout_s, phase="timing_stop"
        )
        status_rows.append(StatusSampleRow.from_snapshot(end_t, "timing_stop", end_st))
        _record(
            "final_stop",
            ack_stop.status_code == UART_ACK_STATUS_OK
            and end_st.state_code == UART_STATUS_STATE_STOPPED
            and end_st.voltage_applied_v == 0.0,
            f"STOP={ack_stop.status_name}, state={end_st.state_name}, v_app={end_st.voltage_applied_v:.4f}V",
        )
    except Exception as exc:
        _record("runtime_exception", False, f"{type(exc).__name__}: {exc}")

    overall_pass = bool(checks) and all(c["passed"] for c in checks)
    plot_path = output_dir / "response.png"
    plot_ok = generate_response_plot(
        status_rows,
        plot_path,
        title="STM32 Timing-Load Acceptance (RUNNING + UART Keepalive)",
        mpl_config_dir=mpl_config_dir,
    )
    summary = {
        "mode": "timing-load",
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "overall_passed": overall_pass,
        "config": {
            "duration_s": duration_s,
            "poll_interval_s": poll_interval_s,
            "step_interval_s": step_interval_s,
        },
        "toggle_count": toggle_count,
        "checks": checks,
        "status_samples": len(status_rows),
        "frame_count": len(client.frame_log),
        "artifacts": {
            "frames_json": str(output_dir / "frames.json"),
            "status_csv": str(output_dir / "status.csv"),
            "summary_json": str(output_dir / "summary.json"),
            "response_png": str(plot_path) if plot_ok else None,
        },
    }
    write_json(output_dir / "frames.json", client.frame_log)
    write_status_csv(output_dir / "status.csv", status_rows)
    write_json(output_dir / "summary.json", summary)
    return summary


# ---------------------------------------------------------------------------
# Subcommand handlers
# ---------------------------------------------------------------------------


def cmd_ports(args: argparse.Namespace) -> int:
    ports = list_serial_ports()
    if args.json:
        print(json.dumps(ports, indent=2, ensure_ascii=False))
        return 0
    if not ports:
        print("[INFO] 当前未在注册表检测到可用 COM 串口。")
        return 0
    print("=== 可用 Windows 串口列表 (只读查询) ===")
    for item in ports:
        print(f"  {item['port']:<8} <- {item['device']}")
    return 0


def cmd_build(args: argparse.Namespace) -> int:
    cmake_exe = Path(args.cmake)
    build_dir = Path(args.build_dir)
    elf_path = Path(args.elf)
    arm_size_exe = Path(args.arm_size)

    if not cmake_exe.exists():
        print(f"[FAIL] 找不到 CMake 可执行文件: {cmake_exe}")
        return 1
    if not build_dir.exists():
        print(f"[FAIL] 找不到固件构建目录: {build_dir}")
        return 1

    cmd = [
        str(cmake_exe),
        "--build",
        str(build_dir),
        "--parallel",
        str(args.parallel),
    ]
    if args.target:
        cmd.extend(["--target", args.target])
    if args.clean_first:
        cmd.append("--clean-first")

    print(f"[INFO] 执行编译: {' '.join(cmd)}")
    proc = subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    combined = (proc.stdout or "") + ("\n" + proc.stderr if proc.stderr else "")
    if proc.returncode != 0:
        print(combined.strip())
        print(f"[FAIL] ARM Debug 编译失败 (exit={proc.returncode})")
        return proc.returncode

    if args.verbose:
        print(combined.strip())

    usage = parse_memory_usage(combined)
    if not usage and elf_path.exists() and arm_size_exe.exists():
        size_proc = subprocess.run(
            [str(arm_size_exe), str(elf_path)],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
        )
        if size_proc.returncode == 0:
            usage = parse_arm_size_output(size_proc.stdout)

    print("[PASS] ARM Debug 编译成功。")
    print(format_memory_usage_summary(usage))
    if elf_path.exists():
        print(f"  ELF 文件 : {elf_path} ({elf_path.stat().st_size} B)")
    return 0


def cmd_flash(args: argparse.Namespace) -> int:
    openocd_exe = Path(args.openocd)
    openocd_cfg = Path(args.openocd_cfg)
    elf_path = Path(args.elf)

    for label, path in (
        ("OpenOCD", openocd_exe),
        ("OpenOCD 配置", openocd_cfg),
        ("ELF 固件", elf_path),
    ):
        if not path.exists():
            print(f"[FAIL] 找不到 {label}: {path}")
            return 1

    cmd = [
        str(openocd_exe),
        "-f",
        openocd_cfg.as_posix(),
        "-c",
        f"program {elf_path.as_posix()} verify reset exit",
    ]
    print(f"[INFO] 正在烧录固件: {elf_path}")
    proc = subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    combined = (proc.stdout or "") + ("\n" + proc.stderr if proc.stderr else "")
    if proc.returncode != 0:
        print(combined.strip())
        print(f"[FAIL] 烧录失败 (exit={proc.returncode})")
        print(format_stlink_failure_hint(combined))
        return proc.returncode

    if args.verbose:
        print(combined.strip())
    print("[PASS] 固件烧录、校验并复位运行成功。")
    return 0


def _wait_for_tcp_port(host: str, port: int, proc: subprocess.Popen[str], timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            return False
        try:
            with socket.create_connection((host, port), timeout=0.2):
                return True
        except OSError:
            time.sleep(0.1)
    return False


def run_inspect_session(
    openocd_exe: Path,
    openocd_cfg: Path,
    gdb_exe: Path,
    elf_path: Path,
    gdb_port: int = 3333,
    wait_seconds: float = 0.0,
    reset_first: bool = False,
    include_tx_failure: bool = True,
    timeout_s: float = 15.0,
    save_json: Path | None = None,
) -> tuple[int, dict[str, Any] | None]:
    for label, path in (
        ("OpenOCD", openocd_exe),
        ("OpenOCD 配置", openocd_cfg),
        ("ARM GDB", gdb_exe),
        ("ELF 固件", elf_path),
    ):
        if not path.exists():
            print(f"[FAIL] 找不到 {label}: {path}")
            return 1, None

    ocd_cmd = [
        str(openocd_exe),
        "-f",
        openocd_cfg.as_posix(),
        "-c",
        f"gdb_port {gdb_port}",
        "-c",
        "tcl_port disabled",
        "-c",
        "telnet_port disabled",
        "-c",
        "init",
    ]
    if reset_first:
        ocd_cmd.extend(["-c", "reset run"])

    print(f"[INFO] 启动后台 OpenOCD (gdb_port={gdb_port}, reset={reset_first})...")
    ocd_proc = subprocess.Popen(
        ocd_cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    try:
        if not _wait_for_tcp_port("127.0.0.1", gdb_port, ocd_proc, timeout_s=10.0):
            ocd_out, ocd_err = ocd_proc.communicate(timeout=3.0)
            combined = (ocd_out or "") + "\n" + (ocd_err or "")
            print(combined.strip())
            print("[FAIL] OpenOCD 未能就绪。")
            print(format_stlink_failure_hint(combined))
            return 1, None

        if wait_seconds > 0:
            print(f"[INFO] 等待目标运行 {wait_seconds:.1f} s 以采集统计数据...")
            time.sleep(wait_seconds)

        gdb_cmd = [
            str(gdb_exe),
            "--batch",
            "-ex",
            "set pagination off",
            "-ex",
            "set print pretty off",
            "-ex",
            "set print repeats 0",
            "-ex",
            f"target extended-remote 127.0.0.1:{gdb_port}",
            "-ex",
            "monitor halt",
            "-ex",
            'printf "===BEGIN control_timing===\\n"',
            "-ex",
            "print control_timing",
            "-ex",
            'printf "===END control_timing===\\n"',
            "-ex",
            'printf "===BEGIN system_resources===\\n"',
            "-ex",
            "print system_resources",
            "-ex",
            'printf "===END system_resources===\\n"',
        ]
        if include_tx_failure:
            gdb_cmd.extend(
                [
                    "-ex",
                    'printf "===BEGIN tx_failure_count===\\n"',
                    "-ex",
                    "print tx_failure_count",
                    "-ex",
                    'printf "===END tx_failure_count===\\n"',
                ]
            )
        gdb_cmd.extend(
            [
                "-ex",
                "monitor resume",
                "-ex",
                "detach",
                "-ex",
                "quit",
                str(elf_path),
            ]
        )

        gdb_proc = subprocess.run(
            gdb_cmd,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=timeout_s,
        )
        gdb_combined = (gdb_proc.stdout or "") + (
            "\n" + gdb_proc.stderr if gdb_proc.stderr else ""
        )
        if gdb_proc.returncode != 0:
            print(gdb_combined.strip())
            print(f"[FAIL] ARM GDB 读取符号失败 (exit={gdb_proc.returncode})")
            return gdb_proc.returncode, None

        parsed = parse_gdb_inspect_output(gdb_combined)
        if not parsed:
            print(gdb_combined.strip())
            print("[FAIL] 未能从 GDB 输出解析出 control_timing / system_resources。")
            return 1, None

        payload = {
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "elf": str(elf_path),
            "wait_seconds": wait_seconds,
            "reset_first": reset_first,
            "values": parsed,
            "derived": compute_inspect_derived(parsed),
        }
        print(format_inspect_summary(parsed))
        if save_json is not None:
            write_json(save_json, payload)
            print(f"[INFO] 调试符号快照已保存: {save_json}")
        return 0, payload
    finally:
        if ocd_proc.poll() is None:
            ocd_proc.terminate()
            try:
                ocd_proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                ocd_proc.kill()
                ocd_proc.wait(timeout=3.0)


def cmd_inspect(args: argparse.Namespace) -> int:
    rc, _ = run_inspect_session(
        openocd_exe=Path(args.openocd),
        openocd_cfg=Path(args.openocd_cfg),
        gdb_exe=Path(args.gdb),
        elf_path=Path(args.elf),
        gdb_port=args.gdb_port,
        wait_seconds=args.wait_seconds,
        reset_first=args.reset,
        include_tx_failure=not args.no_tx_failure,
        timeout_s=args.timeout_s,
        save_json=Path(args.save_json) if args.save_json else None,
    )
    return rc


def cmd_status(args: argparse.Namespace) -> int:
    seq = int(args.seq, 0) & 0xFF
    try:
        with open_serial_transport(args.port, baud=args.baud, backend=args.serial_backend) as ser:
            client = UartClient(ser, start_seq=seq)
            snap, tx_raw, rx_raw, _ = client.request_status(
                seq=seq, timeout_s=args.timeout_s
            )
    except Exception as exc:
        print(f"[FAIL] 状态查询失败: {exc}")
        return 1

    if args.json:
        print(
            json.dumps(
                {
                    "port": args.port,
                    "baud": args.baud,
                    "seq": snap.sequence,
                    "tx_hex": format_hex(tx_raw),
                    "rx_hex": format_hex(rx_raw),
                    "state": snap.state_name,
                    "fault": snap.fault_name,
                    "feedback_valid": snap.feedback_valid,
                    "target_position_rad": snap.target_position_rad,
                    "measured_position_rad": snap.measured_position_rad,
                    "measured_speed_rad_s": snap.measured_speed_rad_s,
                    "voltage_requested_v": snap.voltage_requested_v,
                    "voltage_applied_v": snap.voltage_applied_v,
                },
                indent=2,
                ensure_ascii=False,
            )
        )
        return 0

    print(f"=== STM32 UART 状态查询 ({args.port} @ {args.baud}) ===")
    print(f"  TX ({len(tx_raw):2d}B) : {format_hex(tx_raw)}")
    print(f"  RX ({len(rx_raw):2d}B) : {format_hex(rx_raw)}")
    print(
        f"  状态/故障 : state={snap.state_name} (0x{snap.state_code:02X}) | "
        f"fault={snap.fault_name} (0x{snap.fault_code:02X}) | "
        f"feedback_valid={snap.feedback_valid}"
    )
    print(
        f"  目标/位置 : target={snap.target_position_rad:+.4f} rad | "
        f"position={snap.measured_position_rad:+.4f} rad | "
        f"speed={snap.measured_speed_rad_s:+.4f} rad/s"
    )
    print(
        f"  控制电压  : requested={snap.voltage_requested_v:+.4f} V | "
        f"applied={snap.voltage_applied_v:+.4f} V"
    )
    return 0


def cmd_accept(args: argparse.Namespace) -> int:
    out_dir = make_acceptance_output_dir(
        mode=args.mode,
        output_dir=Path(args.output_dir) if args.output_dir else None,
    )
    print(f"[INFO] 验收模式={args.mode} | 串口={args.port} @ {args.baud} | 输出目录={out_dir}")
    try:
        with open_serial_transport(args.port, baud=args.baud, backend=args.serial_backend) as ser:
            client = UartClient(ser, start_seq=1)
            if args.mode == "smoke":
                summary = run_smoke_acceptance(
                    client,
                    output_dir=out_dir,
                    timeout_s=args.reply_timeout_s,
                )
            elif args.mode == "closed-loop":
                summary = run_closed_loop_acceptance(
                    client,
                    output_dir=out_dir,
                    with_fault=args.with_fault,
                    poll_interval_s=args.poll_interval_ms / 1000.0,
                    settle_timeout_s=args.settle_timeout_s,
                    timeout_wait_s=args.timeout_wait_s,
                    reply_timeout_s=args.reply_timeout_s,
                )
            elif args.mode == "timing-load":
                summary = run_timing_load_acceptance(
                    client,
                    output_dir=out_dir,
                    duration_s=args.duration_s,
                    poll_interval_s=args.poll_interval_ms / 1000.0,
                    step_interval_s=args.step_interval_s,
                    reply_timeout_s=args.reply_timeout_s,
                )
            else:
                print(f"[FAIL] 未知验收模式: {args.mode}")
                return 2
    except Exception as exc:
        print(f"[FAIL] 串口验收执行失败: {exc}")
        return 1

    if args.mode == "timing-load" and args.inspect_after:
        inspect_json = out_dir / "inspect_after.json"
        rc, inspect_payload = run_inspect_session(
            openocd_exe=Path(args.openocd),
            openocd_cfg=Path(args.openocd_cfg),
            gdb_exe=Path(args.gdb),
            elf_path=Path(args.elf),
            gdb_port=args.gdb_port,
            wait_seconds=0.0,
            reset_first=False,
            save_json=inspect_json,
        )
        summary["inspect_after"] = {
            "returncode": rc,
            "json_path": str(inspect_json) if rc == 0 else None,
            "summary": inspect_payload.get("derived") if inspect_payload else None,
        }
        if rc != 0:
            summary["overall_passed"] = False
        write_json(out_dir / "summary.json", summary)

    print(f"\n=== 验收结果汇总 ({args.mode}) ===")
    for chk in summary.get("checks", []):
        tag = "[PASS]" if chk["passed"] else "[FAIL]"
        print(f"  {tag} {chk['name']}: {chk['detail']}")
    print(f"  输出目录 : {out_dir}")
    print(
        f"  最终判定 : {'PASS' if summary.get('overall_passed') else 'FAIL'}"
    )
    return 0 if summary.get("overall_passed") else 1


# ---------------------------------------------------------------------------
# CLI argument parser
# ---------------------------------------------------------------------------


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="stm32_board_tool.py",
        description="PID_Motor_ContolSystem STM32 命令行编译、烧录、调试读取与 UART 验收工具",
    )
    subparsers = parser.add_subparsers(dest="subcommand", required=True)

    # 1. ports
    p_ports = subparsers.add_parser(
        "ports", help="只读列出当前 Windows 注册表中的可用 COM 串口"
    )
    p_ports.add_argument("--json", action="store_true", help="以 JSON 格式输出")
    p_ports.set_defaults(func=cmd_ports)

    # 2. build
    p_build = subparsers.add_parser(
        "build", help="调用 CMake 编译 STM32 Debug 固件并汇总 RAM/Flash 占用"
    )
    p_build.add_argument("--cmake", default=str(DEFAULT_CMAKE_EXE), help="CMake 路径")
    p_build.add_argument(
        "--build-dir", default=str(DEFAULT_BUILD_DIR), help="固件 CMake 构建目录"
    )
    p_build.add_argument("--elf", default=str(DEFAULT_ELF_PATH), help="输出 ELF 路径")
    p_build.add_argument(
        "--arm-size", default=str(DEFAULT_ARM_SIZE_EXE), help="arm-none-eabi-size 路径"
    )
    p_build.add_argument("--parallel", type=int, default=4, help="并行编译线程数")
    p_build.add_argument("--target", default="", help="可选 CMake 构建目标")
    p_build.add_argument("--clean-first", action="store_true", help="编译前清理")
    p_build.add_argument("--verbose", action="store_true", help="打印完整构建日志")
    p_build.set_defaults(func=cmd_build)

    # 3. flash
    p_flash = subparsers.add_parser(
        "flash", help="通过 OpenOCD 烧录并校验 ELF 固件（含 ST-Link 冲突诊断）"
    )
    p_flash.add_argument(
        "--openocd", default=str(DEFAULT_OPENOCD_EXE), help="OpenOCD 路径"
    )
    p_flash.add_argument(
        "--openocd-cfg", default=str(DEFAULT_OPENOCD_CFG), help="OpenOCD 配置文件路径"
    )
    p_flash.add_argument("--elf", default=str(DEFAULT_ELF_PATH), help="待烧录 ELF 路径")
    p_flash.add_argument("--verbose", action="store_true", help="打印完整 OpenOCD 输出")
    p_flash.set_defaults(func=cmd_flash)

    # 4. inspect
    p_inspect = subparsers.add_parser(
        "inspect",
        help="通过后台 OpenOCD + ARM GDB 读取 control_timing 与 system_resources",
    )
    p_inspect.add_argument(
        "--wait-seconds",
        type=float,
        default=0.0,
        help="连接前等待目标运行的秒数（默认 0）",
    )
    p_inspect.add_argument(
        "--reset",
        action="store_true",
        help="OpenOCD 启动后先复位运行（用于重新采集 6000 拍样本）",
    )
    p_inspect.add_argument(
        "--save-json", default="", help="可选：保存结构化 JSON 快照到指定路径"
    )
    p_inspect.add_argument(
        "--gdb-port", type=int, default=3333, help="OpenOCD GDB 端口（默认 3333）"
    )
    p_inspect.add_argument(
        "--no-tx-failure", action="store_true", help="不读取 tx_failure_count"
    )
    p_inspect.add_argument(
        "--timeout-s", type=float, default=15.0, help="GDB 执行超时秒数"
    )
    p_inspect.add_argument(
        "--openocd", default=str(DEFAULT_OPENOCD_EXE), help="OpenOCD 路径"
    )
    p_inspect.add_argument(
        "--openocd-cfg", default=str(DEFAULT_OPENOCD_CFG), help="OpenOCD 配置文件路径"
    )
    p_inspect.add_argument("--gdb", default=str(DEFAULT_GDB_EXE), help="ARM GDB 路径")
    p_inspect.add_argument("--elf", default=str(DEFAULT_ELF_PATH), help="ELF 符号文件路径")
    p_inspect.set_defaults(func=cmd_inspect)

    # 5. status
    p_status = subparsers.add_parser(
        "status", help="发送单帧 GET_STATUS 并解码 31 字节 STATUS 应答"
    )
    p_status.add_argument("--port", required=True, help="串口号，例如 COM3")
    p_status.add_argument("--baud", type=int, default=115200, help="波特率（默认 115200）")
    p_status.add_argument(
        "--seq", default="0x2A", help="请求序号，支持十进制或 0x 十六进制（默认 0x2A）"
    )
    p_status.add_argument(
        "--timeout-s", type=float, default=1.0, help="等待应答超时秒数"
    )
    p_status.add_argument(
        "--serial-backend",
        choices=("auto", "win32", "pyserial"),
        default="auto",
        help="串口后端（默认 auto，Windows 下零依赖 Win32 ctypes）",
    )
    p_status.add_argument("--json", action="store_true", help="以 JSON 格式输出")
    p_status.set_defaults(func=cmd_status)

    # 6. accept
    p_accept = subparsers.add_parser(
        "accept", help="运行自动化 UART 板级验收（smoke / closed-loop / timing-load）"
    )
    p_accept.add_argument("--port", required=True, help="串口号，例如 COM3")
    p_accept.add_argument("--baud", type=int, default=115200, help="波特率（默认 115200）")
    p_accept.add_argument(
        "--mode",
        choices=("smoke", "closed-loop", "timing-load"),
        default="smoke",
        help="验收模式（默认 smoke）",
    )
    p_accept.add_argument(
        "--output-dir",
        default="",
        help="可选：自定义产物输出目录（默认 output/board_acceptance/<timestamp>_<mode>/）",
    )
    p_accept.add_argument(
        "--with-fault",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="closed-loop 模式下是否执行通信超时故障注入与恢复验证（默认开启）",
    )
    p_accept.add_argument(
        "--timeout-wait-s",
        type=float,
        default=5.5,
        help="故障注入静默等待秒数（默认 5.5s，大于 5s 看门狗）",
    )
    p_accept.add_argument(
        "--poll-interval-ms",
        type=float,
        default=100.0,
        help="GET_STATUS 轮询保活周期（毫秒，默认 100ms）",
    )
    p_accept.add_argument(
        "--settle-timeout-s",
        type=float,
        default=25.0,
        help="closed-loop 单段阶跃收敛超时秒数（默认 25s）",
    )
    p_accept.add_argument(
        "--duration-s",
        type=float,
        default=65.0,
        help="timing-load 模式总运行秒数（默认 65s，覆盖 6000 拍 60s 采样）",
    )
    p_accept.add_argument(
        "--step-interval-s",
        type=float,
        default=8.0,
        help="timing-load 模式目标位置 +1/-1 rad 切换间隔（秒，默认 8s）",
    )
    p_accept.add_argument(
        "--reply-timeout-s",
        type=float,
        default=1.0,
        help="单帧 UART 应答超时秒数（默认 1.0s）",
    )
    p_accept.add_argument(
        "--inspect-after",
        action="store_true",
        help="timing-load 完成后自动调用 inspect 读取运行态 control_timing 与 system_resources",
    )
    p_accept.add_argument(
        "--serial-backend",
        choices=("auto", "win32", "pyserial"),
        default="auto",
        help="串口后端",
    )
    p_accept.add_argument("--openocd", default=str(DEFAULT_OPENOCD_EXE), help="OpenOCD 路径")
    p_accept.add_argument(
        "--openocd-cfg", default=str(DEFAULT_OPENOCD_CFG), help="OpenOCD 配置路径"
    )
    p_accept.add_argument("--gdb", default=str(DEFAULT_GDB_EXE), help="ARM GDB 路径")
    p_accept.add_argument("--elf", default=str(DEFAULT_ELF_PATH), help="ELF 文件路径")
    p_accept.add_argument("--gdb-port", type=int, default=3333, help="OpenOCD GDB 端口")
    p_accept.set_defaults(func=cmd_accept)

    return parser


def main(argv: Sequence[str] | None = None) -> int:
    # Avoid UnicodeEncodeError on GBK Windows terminals.
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            try:
                stream.reconfigure(errors="replace")
            except Exception:
                pass
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
