"""Unit tests for DualTactileReader async polling, tare, and SEN0705 serial parsing."""

import struct
import time
import numpy as np
import pytest

from rebot_tactile.modbus import (
    HOLDINGREG_SAMPLE_RATE,
    HOLDINGREG_THLD,
    INPUTREG_GETDATAS,
    INPUTREG_MODEL,
    append_crc,
    verify_crc,
)
from rebot_tactile.reader import DualTactileReader
from rebot_tactile.sensor import MockSEN0705Sensor, SEN0705Sensor


def test_dual_reader_tare_and_contact():
    left = MockSEN0705Sensor("left", baseline_offset=45.0, noise_std=0.5, seed=1)
    right = MockSEN0705Sensor("right", baseline_offset=35.0, noise_std=0.5, seed=2)

    callbacks = []
    with DualTactileReader(
        left=left,
        right=right,
        sample_rate_hz=100.0,
        on_reading=lambda r: callbacks.append(r),
    ) as reader:
        reader.tare(samples=5)
        r_idle = reader.wait_next(timeout=0.5)
        assert r_idle.total_force < 25.0
        assert not r_idle.any_contact

        left.set_contact(total_force=900.0, cop_width=1.5, cop_length=2.0)
        right.set_contact(total_force=900.0, cop_width=1.5, cop_length=2.0)
        time.sleep(0.05)
        r_touch = reader.wait_next(timeout=0.5)
        assert r_touch.both_contact is True
        assert 1500.0 < r_touch.total_force < 2100.0
        assert abs(r_touch.contact_balance) < 0.15
        assert len(callbacks) >= 1


def test_single_finger_reader():
    left = MockSEN0705Sensor("left", baseline_offset=20.0, noise_std=0.0)
    with DualTactileReader(left=left, right=None, sample_rate_hz=100.0) as reader:
        reader.tare(samples=3)
        left.set_contact(total_force=600.0)
        time.sleep(0.03)
        r = reader.wait_next(timeout=0.5)
        assert r.left is not None and r.right is None
        assert r.any_contact is True
        assert r.both_contact is True  # single active finger -> both_contact == any_contact
        assert r.contact_balance == 0.0


class _FakeSerial:
    """In-memory serial stub speaking the exact DFRobot SEN0705 Modbus RTU protocol."""

    def __init__(self):
        self.is_open = True
        self._rx = bytearray()
        self.model = 0
        self.sample_rate = 0
        self.threshold = 50
        self.matrix_regs = [0] * 32
        # Set raw[24] = 1234 -> row 0, col 0 after DFRobot row flip!
        self.matrix_regs[24] = 1234

    def reset_input_buffer(self):
        self._rx.clear()

    def flush(self):
        pass

    def close(self):
        self.is_open = False

    def write(self, data: bytes):
        assert verify_crc(data)
        addr, fc = data[0], data[1]
        if fc == 0x04:
            reg, cnt = struct.unpack(">HH", data[2:6])
            if reg == INPUTREG_MODEL and cnt == 1:
                vals = [self.model]
            elif reg == INPUTREG_GETDATAS and cnt == 32:
                vals = self.matrix_regs
            else:
                vals = [0] * cnt
            resp = append_crc(struct.pack(">BBB", addr, fc, cnt * 2) + struct.pack(f">{cnt}H", *vals))
            self._rx.extend(resp)
        elif fc == 0x10:
            reg, cnt, bc = struct.unpack(">HHB", data[2:7])
            val = struct.unpack("<H", data[7:9])[0]
            if reg == HOLDINGREG_SAMPLE_RATE:
                self.sample_rate = val
            elif reg == HOLDINGREG_THLD:
                self.threshold = val
            resp = append_crc(struct.pack(">BBHH", addr, fc, reg, cnt))
            self._rx.extend(resp)
        return len(data)

    def read(self, n: int) -> bytes:
        out = bytes(self._rx[:n])
        del self._rx[:n]
        return out


def test_sen0705_sensor_driver_with_fake_serial():
    fake = _FakeSerial()
    sensor = SEN0705Sensor(port="/dev/fake", addr=1, sample_rate_hz=50, threshold=15)
    sensor._ser = fake

    sensor.set_sample_rate(50)
    sensor.set_threshold(15)
    assert fake.sample_rate == 1
    assert fake.threshold == 15

    mat = sensor.read_raw()
    assert mat.shape == (4, 8)
    assert mat[0, 0] == pytest.approx(1234.0)

    sensor.flip_length = True
    mat_flipped = sensor.read_raw()
    assert mat_flipped[0, 7] == pytest.approx(1234.0)
