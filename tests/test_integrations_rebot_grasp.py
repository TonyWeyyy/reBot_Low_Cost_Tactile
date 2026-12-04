"""Tests for `rebot_tactile.integrations.rebot_grasp`."""

from __future__ import annotations

import threading
import time
import numpy as np

from rebot_tactile import (
    DualTactileReader,
    GraspConfig,
    GraspPreset,
    MockSEN0705Sensor,
    RebotGraspGripperAdapter,
    TactileGraspDriverWrapper,
    TactileSystemConfig,
    draw_tactile_overlay,
)


class _StubGraspDriver:
    """Stub replicating `rebot_grasp.drivers.robot.grasp_driver.GraspDriver` (RS & DM modes)."""

    MAX_DISTANCE_M = 0.09

    def __init__(
        self,
        left_s: MockSEN0705Sensor,
        right_s: MockSEN0705Sensor,
        *,
        arm_type: str = "rs",
        obj_width_mm: float = 42.0,
    ) -> None:
        self._left = left_s
        self._right = right_s
        self._obj_width_mm = obj_width_mm
        if arm_type == "rs":
            self._angle_open = 5.0
            self._open_sign = 1.0
            self._hard_stop_angle = -0.65
            self._close_sign = -1.0
        else:
            self._angle_open = -5.0
            self._open_sign = -1.0
            self._hard_stop_angle = -0.05
            self._close_sign = 1.0

        self._pos_rad = 0.9 * self._angle_open  # ~81 mm open
        self._torq_nm = 0.0
        self._running = False
        self._fallback_grasp_called = 0
        self._stop_args = None
        self._lock = threading.Lock()
        self._slip_cop_shift = 0.0
        self._slip_force_scale = 1.0

    def start(self) -> None:
        self._running = True

    def stop(self, *, safe_home: bool = True, release: bool = False) -> None:
        self._stop_args = (safe_home, release)
        self._running = False

    def _update_contact(self) -> None:
        width_mm = max(0.0, (self._pos_rad / self._angle_open) * (self.MAX_DISTANCE_M * 1000.0))
        comp = max(0.0, (self._obj_width_mm - width_mm) / 2.0)
        # Signed motor torque matching real B601-RS / B601-DM polarity
        self._torq_nm = self._close_sign * (comp * 2.0) * 0.45
        cop_l = max(0.2, 3.5 - self._slip_cop_shift)
        self._left.set_contact(comp * 650.0 * self._slip_force_scale, cop_width=1.5, cop_length=cop_l)
        self._right.set_contact(comp * 650.0 * self._slip_force_scale, cop_width=1.5, cop_length=cop_l)

    def inject_slip(self) -> None:
        with self._lock:
            self._slip_cop_shift = 0.9
            self._slip_force_scale = 0.65
            self._update_contact()

    def drop_object(self) -> None:
        with self._lock:
            self._left.set_contact(0.0)
            self._right.set_contact(0.0)

    def get_gripper_state(self):
        with self._lock:
            return (self._pos_rad, 0.0, self._torq_nm)

    def set_gripper_distance_async(self, distance_m: float = 0.0) -> None:
        with self._lock:
            d = float(np.clip(distance_m, 0.0, self.MAX_DISTANCE_M))
            new_pos = (d / self.MAX_DISTANCE_M) * self._angle_open
            if self._open_sign * new_pos < self._open_sign * self._pos_rad - 0.005 and self._slip_force_scale < 1.0:
                self._slip_force_scale = min(1.0, self._slip_force_scale + 0.2)
                self._slip_cop_shift *= 0.4
            self._pos_rad = new_pos
            self._update_contact()

    def open_gripper(self, distance_m: float = 0.09, timeout: float = 3.0) -> None:
        del timeout
        self.set_gripper_distance_async(distance_m)

    def release_gripper(self, timeout: float = 4.0) -> None:
        del timeout
        self.open_gripper(0.09)

    def is_holding(self, margin_rad: float = 0.05) -> bool:
        return (self._open_sign * self._pos_rad) > (self._open_sign * self._hard_stop_angle + margin_rad)

    def grasp(self, force=None, timeout: float = 5.0) -> bool:
        del force, timeout
        self._fallback_grasp_called += 1
        return True

    def get_tcp_pose(self) -> np.ndarray:
        return np.eye(4, dtype=np.float64)


def test_rebot_grasp_adapter_rs_and_dm_mapping():
    l_s, r_s = MockSEN0705Sensor("l"), MockSEN0705Sensor("r")
    l_s.connect()
    r_s.connect()

    # RS convention: angle_open = +5.0 rad -> 90 mm
    drv_rs = _StubGraspDriver(l_s, r_s, arm_type="rs")
    adp_rs = RebotGraspGripperAdapter(drv_rs)
    adp_rs.command_position(45.0)
    st = adp_rs.get_state()
    assert abs(st.position_mm - 45.0) < 0.2
    assert st.torque_nm >= 0.0  # abs() applied to signed RS torque

    # DM convention: angle_open = -5.0 rad -> 90 mm
    drv_dm = _StubGraspDriver(l_s, r_s, arm_type="dm")
    adp_dm = RebotGraspGripperAdapter(drv_dm)
    adp_dm.command_position(36.0)
    assert abs(adp_dm.get_state().position_mm - 36.0) < 0.2


def test_tactile_grasp_driver_wrapper_full_lifecycle_and_slip_guard():
    l_s = MockSEN0705Sensor("left", noise_std=0.5)
    r_s = MockSEN0705Sensor("right", noise_std=0.5)
    base = _StubGraspDriver(l_s, r_s, arm_type="rs", obj_width_mm=44.0)
    reader = DualTactileReader(left=l_s, right=r_s, sample_rate_hz=80.0)

    slip_events = []
    wrapper = TactileGraspDriverWrapper(
        base,
        reader=reader,
        grasp_config=GraspConfig.from_preset(GraspPreset.FRAGILE),
        enable_slip_guard=True,
        on_slip=lambda ev, rd: slip_events.append(ev),
    )

    wrapper.start()
    try:
        assert wrapper.tactile_active is True
        wrapper.open_gripper()
        ok = wrapper.grasp(timeout=4.0)
        assert ok is True
        assert base._fallback_grasp_called == 0
        assert wrapper.last_grasp_result is not None
        assert wrapper.last_grasp_result.success is True
        assert wrapper.is_holding() is True

        # Trigger slip while background 50 Hz guard is running
        pos_before_slip = base.get_gripper_state()[0]
        base.inject_slip()
        time.sleep(0.25)
        pos_after_slip = base.get_gripper_state()[0]
        assert len(slip_events) >= 1
        assert pos_after_slip < pos_before_slip  # Auto-tightened in RS direction!

        # Simulate object completely dropped -> is_holding() MUST immediately turn False!
        wrapper._stop_slip_guard()
        base.drop_object()
        reader.wait_next(timeout=0.3)
        assert wrapper.is_holding() is False

        # Release & TCP proxy check
        wrapper.release_gripper()
        assert wrapper.get_tcp_pose().shape == (4, 4)
    finally:
        wrapper.stop(safe_home=True, release=False)

    assert base._stop_args == (True, False)
    assert not reader.is_running


def test_wrapper_fallback_when_disabled_or_unhealthy():
    l_s, r_s = MockSEN0705Sensor("l"), MockSEN0705Sensor("r")
    base = _StubGraspDriver(l_s, r_s)
    cfg = TactileSystemConfig(enabled=False)
    wrapper = TactileGraspDriverWrapper.from_config(base, cfg)
    wrapper.start()
    try:
        assert wrapper.tactile_active is False
        assert wrapper.grasp() is True
        assert base._fallback_grasp_called == 1
    finally:
        wrapper.stop(safe_home=True, release=False)


def test_draw_tactile_overlay_bgr():
    l_s = MockSEN0705Sensor("left", noise_std=0.0)
    r_s = MockSEN0705Sensor("right", noise_std=0.0)
    with DualTactileReader(left=l_s, right=r_s, sample_rate_hz=80.0) as reader:
        l_s.set_contact(1200.0)
        r_s.set_contact(1200.0)
        reader.wait_next(timeout=0.3)
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        out = draw_tactile_overlay(img, reader.read_latest(), corner="top_right")
        assert out is img
        assert out.shape == (480, 640, 3)
        assert int(out.sum()) > 0
