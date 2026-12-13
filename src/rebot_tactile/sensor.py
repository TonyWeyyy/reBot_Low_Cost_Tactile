"""Hardware and mock sensor drivers for the DFRobot SEN0705 (4x8) tactile array."""

from __future__ import annotations

import threading
import time
from abc import ABC, abstractmethod
from typing import Optional, Tuple

import numpy as np

from .modbus import (
    BAUD_TO_CODE,
    HOLDINGREG_ADDR,
    HOLDINGREG_BAUDRATE,
    HOLDINGREG_RESET,
    HOLDINGREG_SAMPLE_RATE,
    HOLDINGREG_THLD,
    INPUTREG_DEVSTATE,
    INPUTREG_GETDATAS,
    INPUTREG_MODEL,
    INPUTREG_PID,
    INPUTREG_VERSION,
    INPUTREG_VID,
    ModbusError,
    SampleRateCode,
    build_read_input_registers,
    build_write_holding_le16,
    parse_read_input_registers_response,
    parse_write_holding_response,
)
from .types import DeviceInfo


class TactileSensor(ABC):
    """Abstract base class for a single-finger 4x8 tactile array sensor."""

    shape: Tuple[int, int] = (4, 8)

    @abstractmethod
    def connect(self) -> None:
        """Open hardware connection and configure sensor parameters."""

    @abstractmethod
    def disconnect(self) -> None:
        """Close hardware connection cleanly."""

    @abstractmethod
    def read_raw(self) -> np.ndarray:
        """Read one (4, 8) float32 raw ADC matrix in [0..4095]."""

    @abstractmethod
    def get_device_info(self) -> DeviceInfo:
        """Query VID, PID, firmware version, and model."""

    @property
    @abstractmethod
    def is_connected(self) -> bool:
        """Return True if the sensor is open and ready."""

    def __enter__(self) -> "TactileSensor":
        self.connect()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.disconnect()


class SEN0705Sensor(TactileSensor):
    """DFRobot SEN0705 (4x8) UART Modbus RTU hardware driver.

    Communicates directly over a USB-to-TTL serial port (e.g. `/dev/tactile_left`,
    `/dev/ttyACM2` for CH343P, `/dev/ttyUSB0` for CP2102, or `COM3`)
    with zero dependency on `modbus_tk` or Raspberry Pi hardcoded ports.
    """

    def __init__(
        self,
        port: str,
        addr: int = 1,
        baudrate: int = 115200,
        sample_rate_hz: int = 50,
        threshold: Optional[int] = 20,
        timeout: float = 0.15,
        flip_length: bool = False,
        flip_width: bool = False,
        verify_model: bool = True,
    ) -> None:
        """
        Args:
            port: Serial port path (e.g. '/dev/tactile_left', '/dev/ttyACM2', '/dev/ttyUSB0', '/dev/serial/by-id/...', 'COM3').
            addr: Modbus RTU slave address [1..255] (factory default: 1).
            baudrate: UART baudrate (9600, 57600, 115200, 921600; factory default: 115200).
            sample_rate_hz: Sensor internal scan frequency (20 or 50; recommended: 50).
            threshold: Hardware noise gate [0..4095] written on connect (None keeps device setting).
            timeout: Serial read timeout in seconds.
            flip_length: Flip the 8-column length axis so col 0 = fingertip on your mount.
            flip_width: Flip the 4-row width axis for left/right mirror symmetry.
            verify_model: Check INPUTREG_MODEL == 0 (SEN0705 4x8) on connect.
        """
        self.port = port
        self.addr = addr
        self.baudrate = baudrate
        self.sample_rate_hz = sample_rate_hz
        self.threshold = threshold
        self.timeout = timeout
        self.flip_length = flip_length
        self.flip_width = flip_width
        self.verify_model = verify_model
        self._ser = None
        self._lock = threading.Lock()

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and bool(self._ser.is_open)

    def connect(self) -> None:
        if self.is_connected:
            return
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise ImportError(
                "pyserial is required for SEN0705Sensor hardware access. Install with: pip install pyserial"
            ) from exc

        self._ser = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            bytesize=8,
            parity="N",
            stopbits=1,
            timeout=self.timeout,
            write_timeout=self.timeout,
        )
        time.sleep(0.05)
        self._ser.reset_input_buffer()

        if self.verify_model:
            model = self._read_input_regs(INPUTREG_MODEL, 1)[0]
            if model != 0:
                self.disconnect()
                raise ModbusError(
                    f"Expected SEN0705 (4x8, model=0) on {self.port}, got model={model}"
                )

        self.set_sample_rate(self.sample_rate_hz)
        if self.threshold is not None:
            self.set_threshold(self.threshold)

    def disconnect(self) -> None:
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                finally:
                    self._ser = None

    def _read_exact(self, nbytes: int) -> bytes:
        assert self._ser is not None
        buf = bytearray()
        deadline = time.monotonic() + self.timeout
        while len(buf) < nbytes:
            chunk = self._ser.read(nbytes - len(buf))
            if chunk:
                buf.extend(chunk)
            elif time.monotonic() >= deadline:
                break
        return bytes(buf)

    def _read_input_regs(self, start_reg: int, count: int):
        if not self.is_connected:
            raise RuntimeError(f"SEN0705Sensor ({self.port}) is not connected")
        req = build_read_input_registers(self.addr, start_reg, count)
        expected_len = 5 + 2 * count
        with self._lock:
            assert self._ser is not None
            self._ser.reset_input_buffer()
            self._ser.write(req)
            self._ser.flush()
            resp = self._read_exact(expected_len)
        return parse_read_input_registers_response(resp, self.addr, count)

    def _write_holding_le16(self, start_reg: int, value: int, expect_reply: bool = True) -> None:
        if not self.is_connected:
            raise RuntimeError(f"SEN0705Sensor ({self.port}) is not connected")
        req = build_write_holding_le16(self.addr, start_reg, [value])
        with self._lock:
            assert self._ser is not None
            self._ser.reset_input_buffer()
            self._ser.write(req)
            self._ser.flush()
            if expect_reply:
                resp = self._read_exact(8)
                parse_write_holding_response(resp, self.addr, start_reg, 1)
        time.sleep(0.05)

    def get_device_info(self) -> DeviceInfo:
        vid = self._read_input_regs(INPUTREG_VID, 1)[0]
        pid = self._read_input_regs(INPUTREG_PID, 1)[0]
        version = self._read_input_regs(INPUTREG_VERSION, 1)[0]
        model = self._read_input_regs(INPUTREG_MODEL, 1)[0]
        return DeviceInfo(vid=vid, pid=pid, version=version, model=model)

    def get_device_state(self) -> bool:
        return self._read_input_regs(INPUTREG_DEVSTATE, 1)[0] == 1

    def set_sample_rate(self, hz: int) -> None:
        code = SampleRateCode.HZ_50 if hz >= 50 else SampleRateCode.HZ_20
        self._write_holding_le16(HOLDINGREG_SAMPLE_RATE, int(code))
        self.sample_rate_hz = 50 if code == SampleRateCode.HZ_50 else 20

    def set_threshold(self, threshold: int) -> None:
        clamped = max(0, min(4095, int(threshold)))
        self._write_holding_le16(HOLDINGREG_THLD, clamped)
        self.threshold = clamped

    def set_device_address(self, new_addr: int) -> None:
        """Persist a new Modbus RTU slave address [1..255] to the module."""
        if not (1 <= new_addr <= 255):
            raise ValueError("Modbus device address must be in [1..255]")
        self._write_holding_le16(HOLDINGREG_ADDR, new_addr, expect_reply=False)
        self.addr = new_addr

    def set_device_baudrate(self, new_baudrate: int) -> None:
        """Change the module's UART baudrate (9600, 57600, 115200, or 921600)."""
        if new_baudrate not in BAUD_TO_CODE:
            raise ValueError(f"Unsupported baudrate {new_baudrate}; choose from {sorted(BAUD_TO_CODE)}")
        self._write_holding_le16(HOLDINGREG_BAUDRATE, int(BAUD_TO_CODE[new_baudrate]), expect_reply=False)
        self.baudrate = new_baudrate

    def restore_factory_defaults(self) -> None:
        """Reset threshold, address (1), baudrate (115200), and sample rate (20 Hz)."""
        self._write_holding_le16(HOLDINGREG_RESET, 0x0000, expect_reply=False)

    def read_raw(self) -> np.ndarray:
        """Read one 4x8 matrix via a single 32-register Modbus RTU request."""
        regs = self._read_input_regs(INPUTREG_GETDATAS, 32)
        # Match DFRobot's official row ordering: row 0 corresponds to highest register block
        mat = np.asarray(regs, dtype=np.float32).reshape(4, 8)[::-1, :].copy()
        if self.flip_width:
            mat = mat[::-1, :]
        if self.flip_length:
            mat = mat[:, ::-1]
        return mat


class MockSEN0705Sensor(TactileSensor):
    """Physics-friendly synthetic SEN0705 (4x8) sensor for offline development & tests.

    Generates a smooth 2D Gaussian pressure patch on the 4x8 grid with configurable
    contact force, center of pressure, contact width, static baseline, and sensor noise.
    """

    def __init__(
        self,
        name: str = "mock",
        baseline_offset: float = 15.0,
        noise_std: float = 2.0,
        seed: Optional[int] = 42,
    ) -> None:
        self.name = name
        self.baseline_offset = float(baseline_offset)
        self.noise_std = float(noise_std)
        self._rng = np.random.default_rng(seed)
        self._connected = False
        self._lock = threading.Lock()
        self._total_force = 0.0
        self._cop_width = 1.5
        self._cop_length = 3.5
        self._sigma_w = 1.0
        self._sigma_l = 1.4
        self._grid_w, self._grid_l = np.meshgrid(
            np.arange(4, dtype=np.float32),
            np.arange(8, dtype=np.float32),
            indexing="ij",
        )

    @property
    def is_connected(self) -> bool:
        return self._connected

    def connect(self) -> None:
        self._connected = True

    def disconnect(self) -> None:
        self._connected = False

    def get_device_info(self) -> DeviceInfo:
        return DeviceInfo(vid=0x3343, pid=0x3343, version=0x0100, model=0)

    def set_contact(
        self,
        total_force: float,
        cop_width: float = 1.5,
        cop_length: float = 3.5,
        sigma_w: float = 1.0,
        sigma_l: float = 1.4,
    ) -> None:
        """Update simulated contact load and pressure patch location."""
        with self._lock:
            self._total_force = max(0.0, float(total_force))
            self._cop_width = float(cop_width)
            self._cop_length = float(cop_length)
            self._sigma_w = max(0.25, float(sigma_w))
            self._sigma_l = max(0.25, float(sigma_l))

    def read_raw(self) -> np.ndarray:
        if not self._connected:
            raise RuntimeError(f"MockSEN0705Sensor ({self.name}) is not connected")
        with self._lock:
            total = self._total_force
            cw, cl = self._cop_width, self._cop_length
            sw, sl = self._sigma_w, self._sigma_l

        mat = np.full((4, 8), self.baseline_offset, dtype=np.float32)
        if total > 0.0:
            patch = np.exp(
                -0.5 * (((self._grid_w - cw) / sw) ** 2 + ((self._grid_l - cl) / sl) ** 2)
            )
            patch_sum = float(patch.sum())
            if patch_sum > 1e-6:
                mat += (patch / patch_sum) * total
        if self.noise_std > 0.0:
            mat += self._rng.normal(0.0, self.noise_std, size=(4, 8)).astype(np.float32)
        return np.clip(mat, 0.0, 4095.0).astype(np.float32)
