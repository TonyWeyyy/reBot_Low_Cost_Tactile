"""Zero-dependency Modbus RTU codec and DFRobot SEN0705/SEN0704 register map.

Matches the exact wire protocol implemented in:
https://github.com/DFRobot/DFRobot_TactileSensor (V1.0.0)
"""

from __future__ import annotations

import struct
from enum import IntEnum
from typing import List, Sequence


# ---------------------------------------------------------------------------
# DFRobot SEN0705 / SEN0704 Modbus RTU Register Map
# ---------------------------------------------------------------------------

BROADCAST_ADDR = 0x00

# Input Registers (Function Code 0x04 - Read Input Registers)
INPUTREG_VID = 0x0000
INPUTREG_PID = 0x0001          # Fixed 0x3343
INPUTREG_VERSION = 0x0005
INPUTREG_DEVSTATE = 0x0006     # 1 = OK
INPUTREG_GETDATAS = 0x0007     # 32 regs for 4x8 (SEN0705), 36 regs for 6x6 (SEN0704)
INPUTREG_MODEL = 0x002B        # 0 = 4x8 (SEN0705), 1 = 6x6 (SEN0704)

# Holding Registers (Function Code 0x10 - Write Multiple Registers)
HOLDINGREG_ADDR = 0x0002
HOLDINGREG_BAUDRATE = 0x0003
HOLDINGREG_VERIFY_AND_STOP = 0x0004
HOLDINGREG_THLD = 0x0006       # Hardware noise threshold [0..4095], default 50
HOLDINGREG_RESET = 0x0007      # Write 0x0000 to factory reset
HOLDINGREG_SAMPLE_RATE = 0x0008  # 0 = 20 Hz, 1 = 50 Hz

FC_READ_INPUT_REGISTERS = 0x04
FC_WRITE_MULTIPLE_REGISTERS = 0x10


class BaudCode(IntEnum):
    BAUD_9600 = 0x0003
    BAUD_57600 = 0x0007
    BAUD_115200 = 0x0008
    BAUD_921600 = 0x0009


BAUD_TO_CODE = {
    9600: BaudCode.BAUD_9600,
    57600: BaudCode.BAUD_57600,
    115200: BaudCode.BAUD_115200,
    921600: BaudCode.BAUD_921600,
}


class SampleRateCode(IntEnum):
    HZ_20 = 0
    HZ_50 = 1


class ModbusError(RuntimeError):
    """Raised on Modbus RTU CRC mismatch, timeout, or exception response."""


def modbus_crc16(data: bytes) -> int:
    """Compute standard Modbus RTU CRC-16 (poly 0xA001, init 0xFFFF)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def append_crc(payload: bytes) -> bytes:
    """Append little-endian Modbus CRC-16 to a PDU frame."""
    return payload + struct.pack("<H", modbus_crc16(payload))


def verify_crc(frame: bytes) -> bool:
    """Return True if frame has at least 4 bytes and a valid trailing CRC-16."""
    if len(frame) < 4:
        return False
    expected = modbus_crc16(frame[:-2])
    received = struct.unpack("<H", frame[-2:])[0]
    return expected == received


def build_read_input_registers(addr: int, start_reg: int, count: int) -> bytes:
    """Build a Function Code 0x04 (Read Input Registers) request frame (8 bytes)."""
    if not (0 <= addr <= 255):
        raise ValueError(f"Invalid Modbus address: {addr}")
    if not (1 <= count <= 125):
        raise ValueError(f"Invalid register count: {count}")
    pdu = struct.pack(">BBHH", addr, FC_READ_INPUT_REGISTERS, start_reg, count)
    return append_crc(pdu)


def parse_read_input_registers_response(
    frame: bytes, expected_addr: int, expected_count: int
) -> List[int]:
    """Validate and decode a Function Code 0x04 response into unsigned 16-bit ints."""
    if len(frame) < 5:
        raise ModbusError(f"Short Modbus response ({len(frame)} bytes)")
    if not verify_crc(frame):
        raise ModbusError("Modbus CRC-16 check failed")
    addr, fc = frame[0], frame[1]
    if addr != expected_addr:
        raise ModbusError(f"Address mismatch: expected {expected_addr}, got {addr}")
    if fc == (FC_READ_INPUT_REGISTERS | 0x80):
        raise ModbusError(f"Modbus exception response: code=0x{frame[2]:02X}")
    if fc != FC_READ_INPUT_REGISTERS:
        raise ModbusError(f"Unexpected function code: 0x{fc:02X}")
    byte_count = frame[2]
    expected_bytes = expected_count * 2
    if byte_count != expected_bytes or len(frame) != 5 + expected_bytes:
        raise ModbusError(
            f"Unexpected payload size: byte_count={byte_count}, len={len(frame)}, expected_bytes={expected_bytes}"
        )
    return list(struct.unpack(f">{expected_count}H", frame[3 : 3 + expected_bytes]))


def build_write_holding_le16(addr: int, start_reg: int, values_le16: Sequence[int]) -> bytes:
    """Build Function Code 0x10 request matching DFRobot SEN0705 little-endian register writes.

    Note: In DFRobot_TactileSensor.cpp & DFRobot_Tactile_Sensor.py, single-register writes
    (threshold, address, baudrate, sample_rate) send the low byte first (`<H` per register).
    """
    if not (0 <= addr <= 255):
        raise ValueError(f"Invalid Modbus address: {addr}")
    count = len(values_le16)
    if count < 1:
        raise ValueError("Must write at least one register")
    byte_count = count * 2
    header = struct.pack(">BBHHB", addr, FC_WRITE_MULTIPLE_REGISTERS, start_reg, count, byte_count)
    body = b"".join(struct.pack("<H", int(v) & 0xFFFF) for v in values_le16)
    return append_crc(header + body)


def parse_write_holding_response(
    frame: bytes, expected_addr: int, expected_reg: int, expected_count: int
) -> None:
    """Validate a Function Code 0x10 response frame (8 bytes)."""
    if len(frame) < 5:
        raise ModbusError(f"Short Modbus write response ({len(frame)} bytes)")
    if not verify_crc(frame):
        raise ModbusError("Modbus write response CRC-16 check failed")
    addr, fc = frame[0], frame[1]
    if addr != expected_addr:
        raise ModbusError(f"Write response address mismatch: expected {expected_addr}, got {addr}")
    if fc == (FC_WRITE_MULTIPLE_REGISTERS | 0x80):
        raise ModbusError(f"Modbus write exception: code=0x{frame[2]:02X}")
    if fc != FC_WRITE_MULTIPLE_REGISTERS or len(frame) != 8:
        raise ModbusError(f"Unexpected write response: fc=0x{fc:02X}, len={len(frame)}")
    reg, count = struct.unpack(">HH", frame[2:6])
    if reg != expected_reg or count != expected_count:
        raise ModbusError(
            f"Write echo mismatch: reg=0x{reg:04X} (expected 0x{expected_reg:04X}), count={count}"
        )
