"""Unit tests for the pure-Python Modbus RTU codec and DFRobot SEN0705 wire framing."""

import struct
import pytest

from rebot_tactile.modbus import (
    HOLDINGREG_SAMPLE_RATE,
    HOLDINGREG_THLD,
    INPUTREG_GETDATAS,
    ModbusError,
    append_crc,
    build_read_input_registers,
    build_write_holding_le16,
    modbus_crc16,
    parse_read_input_registers_response,
    parse_write_holding_response,
    verify_crc,
)


def test_modbus_crc16_known_vector():
    # Standard Modbus RTU read request: addr=1, fc=0x04, reg=0x0007, count=32 (0x0020)
    frame = build_read_input_registers(addr=1, start_reg=INPUTREG_GETDATAS, count=32)
    assert len(frame) == 8
    assert frame[:6] == bytes([0x01, 0x04, 0x00, 0x07, 0x00, 0x20])
    assert verify_crc(frame)
    # Flip a single bit -> CRC must fail
    corrupted = bytearray(frame)
    corrupted[3] ^= 0x01
    assert not verify_crc(bytes(corrupted))


def test_read_input_registers_roundtrip():
    values = [i * 100 for i in range(32)]
    payload = struct.pack(">BBB", 1, 0x04, 64) + struct.pack(">32H", *values)
    resp = append_crc(payload)
    parsed = parse_read_input_registers_response(resp, expected_addr=1, expected_count=32)
    assert parsed == values


def test_read_input_registers_errors():
    # Corrupted CRC
    bad = b"\x01\x04\x02\x00\x05\x00\x00"
    with pytest.raises(ModbusError, match="CRC"):
        parse_read_input_registers_response(bad, expected_addr=1, expected_count=1)

    # Modbus exception response (0x84)
    exc_frame = append_crc(bytes([0x01, 0x84, 0x02]))
    with pytest.raises(ModbusError, match="exception"):
        parse_read_input_registers_response(exc_frame, expected_addr=1, expected_count=1)

    # Wrong address
    wrong_addr = append_crc(struct.pack(">BBBH", 2, 0x04, 2, 0x3343))
    with pytest.raises(ModbusError, match="Address mismatch"):
        parse_read_input_registers_response(wrong_addr, expected_addr=1, expected_count=1)


def test_dfrobot_little_endian_holding_writes():
    # Verify exact DFRobot wire byte order: threshold=50 (0x0032) -> [0x32, 0x00]
    req_thld = build_write_holding_le16(addr=1, start_reg=HOLDINGREG_THLD, values_le16=[50])
    assert req_thld[:7] == bytes([0x01, 0x10, 0x00, 0x06, 0x00, 0x01, 0x02])
    assert req_thld[7:9] == bytes([0x32, 0x00])
    assert verify_crc(req_thld)

    # Verify sample_rate=50Hz (code 1) -> [0x01, 0x00]
    req_rate = build_write_holding_le16(addr=1, start_reg=HOLDINGREG_SAMPLE_RATE, values_le16=[1])
    assert req_rate[7:9] == bytes([0x01, 0x00])
    assert verify_crc(req_rate)

    # Valid write echo response
    resp = append_crc(struct.pack(">BBHH", 1, 0x10, HOLDINGREG_SAMPLE_RATE, 1))
    parse_write_holding_response(resp, expected_addr=1, expected_reg=HOLDINGREG_SAMPLE_RATE, expected_count=1)
