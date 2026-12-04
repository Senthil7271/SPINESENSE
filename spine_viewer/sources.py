"""Telemetry sources for BGK-RA6E2 (SEGGER RTT, Serial COM, and Simulator)."""

from __future__ import annotations

import ctypes
import math
import os
import re
import subprocess
import tempfile
import threading
import time
from pathlib import Path
from typing import Iterator, List, Optional, Tuple

import numpy as np

from core import quat_from_y_angle, quat_mult, quat_to_rotmat

ACCEL_SENSITIVITY = 16384.0
GYRO_SENSITIVITY = 131.0


def _find_jlink_tool(filename: str, fallback: str) -> str:
    """Locate a SEGGER J-Link executable/DLL across installed versions on Windows."""
    for base in (r"C:\Program Files\SEGGER", r"C:\Program Files (x86)\SEGGER"):
        p_base = Path(base)
        if p_base.exists():
            matches = sorted(p_base.glob(f"JLink*/{filename}"), reverse=True)
            if matches:
                return str(matches[0])
    return fallback


DEFAULT_JLINK_LOGGER = _find_jlink_tool(
    "JLinkRTTLogger.exe", r"C:\Program Files\SEGGER\JLink_V948\JLinkRTTLogger.exe"
)
DEFAULT_JLINK_DLL = _find_jlink_tool(
    "JLink_x64.dll", r"C:\Program Files\SEGGER\JLink_V948\JLink_x64.dll"
)
DEFAULT_MAP_PATH = (
    Path(__file__).resolve().parent.parent
    / "e2studio"
    / "Debug"
    / "sci_i2c_master_ek_ra6e2_ep.map"
)

SpineFrame = Tuple[float, int, List[Optional[np.ndarray]], List[Optional[np.ndarray]]]


def parse_rtt_address_from_map(map_path: Path = DEFAULT_MAP_PATH) -> str:
    """Read _SEGGER_RTT address from the compiled e2studio .map file."""
    if not map_path.exists():
        return "0x20002b04"
    text = map_path.read_text(encoding="utf-8", errors="ignore")
    m = re.search(r"(0x[0-9a-fA-F]+)\s+_SEGGER_RTT\b", text)
    return m.group(1) if m else "0x20002b04"


def parse_spine_line(line: str) -> Optional[SpineFrame]:
    """Parse `SPINE,t_ms,mask,ax1,ay1,az1,gx1,gy1,gz1,...` into (t_s, mask, accels_g, gyros_dps)."""
    line = line.strip()
    if not line.startswith("SPINE,"):
        return None
    parts = line.split(",")
    if len(parts) != 21:
        return None
    try:
        t_s = int(parts[1]) * 0.001
        mask = int(parts[2])
        vals = [int(v) for v in parts[3:]]
    except ValueError:
        return None

    accels: List[Optional[np.ndarray]] = []
    gyros: List[Optional[np.ndarray]] = []
    for i in range(3):
        if mask & (1 << i):
            base = i * 6
            accels.append(np.array(vals[base : base + 3], dtype=np.float64) / ACCEL_SENSITIVITY)
            gyros.append(np.array(vals[base + 3 : base + 6], dtype=np.float64) / GYRO_SENSITIVITY)
        else:
            accels.append(None)
            gyros.append(None)
    return t_s, mask, accels, gyros


class RttSource:
    """Streams live `SPINE,...` frames from BGK-RA6E2 over USB J-Link SEGGER RTT.

    Uses JLink_x64.dll when available for full-duplex RTT (syncing viewer haptic/reset
    commands back to D10/P301 and LED2), falling back to read-only JLinkRTTLogger.exe.
    """

    def __init__(
        self,
        rtt_logger_exe: str = DEFAULT_JLINK_LOGGER,
        device: str = "R7FA6E2BB",
        rtt_address: Optional[str] = None,
        speed_khz: int = 4000,
        jlink_dll_path: str = DEFAULT_JLINK_DLL,
    ) -> None:
        self.rtt_logger_exe = rtt_logger_exe
        self.jlink_dll_path = jlink_dll_path
        self.device = device
        self.rtt_address = rtt_address or parse_rtt_address_from_map()
        self.speed_khz = speed_khz
        self.bidirectional = False
        self._proc: Optional[subprocess.Popen] = None
        self._log_path: Optional[Path] = None
        self._dll: Optional[ctypes.CDLL] = None
        self._dll_lock = threading.Lock()
        self._stop = False

    def send_command(self, cmd: bytes) -> bool:
        """Write command bytes (e.g. b'1', b'0', b'C', b'A') to MCU RTT Down-Channel 0."""
        if not self.bidirectional or self._dll is None:
            return False
        with self._dll_lock:
            if not self.bidirectional or self._dll is None:
                return False
            try:
                buf = ctypes.create_string_buffer(cmd, len(cmd))
                written = self._dll.JLINK_RTTERMINAL_Write(0, buf, len(cmd))
                return written >= 0
            except Exception:
                return False

    def _open_dll_rtt(self) -> Optional[ctypes.CDLL]:
        if not Path(self.jlink_dll_path).exists():
            return None
        dll = ctypes.CDLL(self.jlink_dll_path)
        dll.JLINKARM_Open.restype = ctypes.c_char_p
        dll.JLINKARM_ExecCommand.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int]
        dll.JLINKARM_ExecCommand.restype = ctypes.c_int
        dll.JLINKARM_TIF_Select.argtypes = [ctypes.c_int]
        dll.JLINKARM_TIF_Select.restype = ctypes.c_int
        dll.JLINKARM_SetSpeed.argtypes = [ctypes.c_uint]
        dll.JLINKARM_Connect.restype = ctypes.c_int
        dll.JLINK_RTTERMINAL_Control.argtypes = [ctypes.c_uint, ctypes.c_void_p]
        dll.JLINK_RTTERMINAL_Control.restype = ctypes.c_int
        dll.JLINK_RTTERMINAL_Read.argtypes = [ctypes.c_uint, ctypes.c_char_p, ctypes.c_uint]
        dll.JLINK_RTTERMINAL_Read.restype = ctypes.c_int
        dll.JLINK_RTTERMINAL_Write.argtypes = [ctypes.c_uint, ctypes.c_char_p, ctypes.c_uint]
        dll.JLINK_RTTERMINAL_Write.restype = ctypes.c_int

        err_msg = dll.JLINKARM_Open()
        if err_msg:
            return None
        err_buf = ctypes.create_string_buffer(256)
        dll.JLINKARM_ExecCommand(f"device = {self.device}".encode("ascii"), err_buf, 256)
        dll.JLINKARM_ExecCommand(f"SetRTTAddr = {self.rtt_address}".encode("ascii"), err_buf, 256)
        dll.JLINKARM_TIF_Select(1)  # SWD
        dll.JLINKARM_SetSpeed(self.speed_khz)
        if dll.JLINKARM_Connect() < 0:
            dll.JLINKARM_Close()
            return None
        if dll.JLINK_RTTERMINAL_Control(0, None) < 0:
            dll.JLINKARM_Close()
            return None
        return dll

    def _frames_dll(self) -> Optional[Iterator[SpineFrame]]:
        try:
            dll = self._open_dll_rtt()
        except Exception:
            dll = None
        if dll is None:
            return None

        self._dll = dll
        self.bidirectional = True
        print(f"[RTT] Bidirectional JLink DLL connected ({self.rtt_address}) - D10/LED2 synced with viewer")
        return self._read_dll_loop()

    def _read_dll_loop(self) -> Iterator[SpineFrame]:
        assert self._dll is not None
        buf = ctypes.create_string_buffer(4096)
        pending = ""
        try:
            while not self._stop:
                with self._dll_lock:
                    n = self._dll.JLINK_RTTERMINAL_Read(0, buf, 4096)
                if n > 0:
                    pending += buf.raw[:n].decode("utf-8", errors="ignore")
                    while "\n" in pending:
                        line, pending = pending.split("\n", 1)
                        parsed = parse_spine_line(line)
                        if parsed is not None:
                            yield parsed
                        else:
                            msg = line.strip()
                            if msg.startswith("[") or msg.startswith("SPINE_STREAM_START"):
                                print(f"[MCU] {msg}")
                else:
                    time.sleep(0.005)
        finally:
            self.close()

    def frames(self) -> Iterator[SpineFrame]:
        dll_iter = self._frames_dll()
        if dll_iter is not None:
            yield from dll_iter
            return

        print("[RTT] Using read-only JLinkRTTLogger fallback (close other J-Link sessions for bidirectional sync)")
        fd, tmp = tempfile.mkstemp(prefix="bgk_ra6e2_rtt_", suffix=".log")
        os.close(fd)
        self._log_path = Path(tmp)

        cmd = [
            self.rtt_logger_exe,
            "-Device", self.device,
            "-If", "SWD",
            "-Speed", str(self.speed_khz),
            "-RTTAddress", self.rtt_address,
            "-RTTChannel", "0",
            str(self._log_path),
        ]
        creation_flags = subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0
        self._proc = subprocess.Popen(
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            creationflags=creation_flags,
        )

        try:
            with self._log_path.open("r", encoding="utf-8", errors="ignore") as f:
                while self._proc.poll() is None and not self._stop:
                    line = f.readline()
                    if not line:
                        time.sleep(0.005)
                        continue
                    parsed = parse_spine_line(line)
                    if parsed is not None:
                        yield parsed
                    else:
                        msg = line.strip()
                        if msg.startswith("[") or msg.startswith("SPINE_STREAM_START"):
                            print(f"[MCU] {msg}")
        finally:
            self.close()

    def close(self) -> None:
        self._stop = True
        if self._dll is not None:
            with self._dll_lock:
                if self._dll is not None:
                    try:
                        buf = ctypes.create_string_buffer(b"A", 1)
                        self._dll.JLINK_RTTERMINAL_Write(0, buf, 1)
                    except Exception:
                        pass
                    try:
                        self._dll.JLINK_RTTERMINAL_Control(1, None)
                    except Exception:
                        pass
                    try:
                        self._dll.JLINKARM_Close()
                    except Exception:
                        pass
                    self._dll = None
            self.bidirectional = False
        if self._proc is not None and self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self._proc.kill()
        if self._log_path is not None and self._log_path.exists():
            try:
                self._log_path.unlink()
            except OSError:
                pass


class SerialSource:
    """Streams `SPINE,...` frames from a COM port (optional USB-UART bridge)."""

    def __init__(self, port: str, baudrate: int = 115200) -> None:
        self.port = port
        self.baudrate = baudrate

    def frames(self) -> Iterator[SpineFrame]:
        import serial

        with serial.Serial(self.port, self.baudrate, timeout=0.1) as ser:
            while True:
                raw = ser.readline().decode("utf-8", errors="ignore")
                if not raw:
                    continue
                parsed = parse_spine_line(raw)
                if parsed is not None:
                    yield parsed


class SimSource:
    """Generates realistic 50 Hz 3-IMU spine motion (neutral -> flexion -> lateral -> twist)."""

    def __init__(self, hz: float = 50.0, realtime: bool = True) -> None:
        self.hz = hz
        self.dt = 1.0 / hz
        self.realtime = realtime

    @staticmethod
    def _euler_body_quat(flex_deg: float, lat_deg: float, twist_deg: float) -> np.ndarray:
        # Flexion forward = -X rotation, Lateral right = -Z rotation, Twist = +Y rotation
        fx = math.radians(-flex_deg) * 0.5
        lz = math.radians(-lat_deg) * 0.5
        qx = np.array([math.cos(fx), math.sin(fx), 0.0, 0.0], dtype=np.float64)
        qz = np.array([math.cos(lz), 0.0, 0.0, math.sin(lz)], dtype=np.float64)
        qy = quat_from_y_angle(math.radians(twist_deg))
        return quat_mult(quat_mult(qy, qx), qz)

    def frames(self) -> Iterator[SpineFrame]:
        t = 0.0
        prev_qs = [np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)] * 3
        while True:
            # Smooth cyclic spine exercise over 16s
            phase = t % 16.0
            if phase < 2.0:
                f, l, tw = 0.0, 0.0, 0.0
            elif phase < 6.0:
                s = math.sin((phase - 2.0) / 4.0 * math.pi)
                f, l, tw = 32.0 * s, 0.0, 0.0
            elif phase < 10.0:
                s = math.sin((phase - 6.0) / 4.0 * 2.0 * math.pi)
                f, l, tw = 0.0, 20.0 * s, 0.0
            elif phase < 14.0:
                s = math.sin((phase - 10.0) / 4.0 * 2.0 * math.pi)
                f, l, tw = 0.0, 0.0, 26.0 * s
            else:
                f, l, tw = 0.0, 0.0, 0.0

            qs = [
                self._euler_body_quat(0.25 * f, 0.25 * l, 0.1 * tw),
                self._euler_body_quat(0.65 * f, 0.65 * l, 0.55 * tw),
                self._euler_body_quat(1.00 * f, 1.00 * l, 1.00 * tw),
            ]

            accels: List[Optional[np.ndarray]] = []
            gyros: List[Optional[np.ndarray]] = []
            for i in range(3):
                R = quat_to_rotmat(qs[i])
                a_body = R[1, :]  # world +Y gravity reaction in body frame
                dq = quat_mult(np.array([prev_qs[i][0], -prev_qs[i][1], -prev_qs[i][2], -prev_qs[i][3]]), qs[i])
                if dq[0] < 0.0:
                    dq = -dq
                ang = 2.0 * math.acos(min(1.0, max(-1.0, float(dq[0]))))
                if ang > 1e-8 and t > 0.0:
                    axis = dq[1:] / math.sin(0.5 * ang)
                    omega_dps = axis * (ang / self.dt) * (180.0 / math.pi)
                else:
                    omega_dps = np.zeros(3, dtype=np.float64)
                accels.append(a_body)
                gyros.append(omega_dps)
            prev_qs = qs

            yield t, 7, accels, gyros
            t += self.dt
            if self.realtime:
                time.sleep(self.dt)
