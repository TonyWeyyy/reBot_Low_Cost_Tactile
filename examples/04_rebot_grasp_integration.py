#!/usr/bin/env python3
"""Example 04: Drop-in integration with `rebot_grasp`.

Demonstrates how `TactileGraspDriverWrapper` wraps `rebot_grasp`'s `GraspDriver` with ZERO
changes to `execute_grasp_sequence()` or `execute_pick_and_place_sequence()`:
  - `open_gripper()` / `grasp()` / `is_holding()` / `release_gripper()` match `GraspDriver`
  - Automatically runs Route 1 closed-loop tactile grasping + background 50 Hz slip guard
  - Renders live 4x8 heatmap HUD onto OpenCV BGR frames via `draw_tactile_overlay()`

Run directly offline (no hardware needed):
    python3 examples/04_rebot_grasp_integration.py
"""

from __future__ import annotations

import threading
import time
import numpy as np

from rebot_tactile import (
    DualTactileReader,
    GraspConfig,
    GraspPreset,
    MockSEN0705Sensor,
    TactileGraspDriverWrapper,
    draw_tactile_overlay,
)


class _MockRebotGraspDriver:
    """Faithful offline replica of `rebot_grasp.drivers.robot.grasp_driver.GraspDriver` (RS mode)."""

    MAX_DISTANCE_M = 0.09

    def __init__(self, left_s: MockSEN0705Sensor, right_s: MockSEN0705Sensor, obj_width_mm: float = 44.0) -> None:
        self._angle_open = 5.0
        self._open_sign = 1.0
        self._hard_stop_angle = -0.65
        self._pos_rad = 4.5  # ~81 mm open
        self._torq_nm = 0.0
        self._obj_width_mm = obj_width_mm
        self._left = left_s
        self._right = right_s
        self._running = False
        self._state = "idle"
        self._lock = threading.Lock()

    def start(self) -> None:
        self._running = True

    def stop(self, *, safe_home: bool = True, release: bool = False) -> None:
        self._running = False

    def _update_physics(self) -> None:
        width_mm = max(0.0, (self._pos_rad / self._angle_open) * (self.MAX_DISTANCE_M * 1000.0))
        comp = max(0.0, (self._obj_width_mm - width_mm) / 2.0)
        # Real B601-RS reports negative torque when closing!
        self._torq_nm = -(comp * 2.0) * 0.40
        self._left.set_contact(comp * 600.0, cop_width=1.5, cop_length=3.5)
        self._right.set_contact(comp * 600.0, cop_width=1.5, cop_length=3.5)

    def get_gripper_state(self):
        with self._lock:
            return (self._pos_rad, 0.0, self._torq_nm)

    def set_gripper_distance_async(self, distance_m: float = 0.0) -> None:
        with self._lock:
            d = float(np.clip(distance_m, 0.0, self.MAX_DISTANCE_M))
            self._pos_rad = (d / self.MAX_DISTANCE_M) * self._angle_open
            self._state = "position"
            self._update_contact_locked() if hasattr(self, "_update_contact_locked") else self._update_physics()

    def open_gripper(self, distance_m: float = 0.09, timeout: float = 3.0) -> None:
        del timeout
        self.set_gripper_distance_async(distance_m)

    def release_gripper(self, timeout: float = 4.0) -> None:
        del timeout
        self.open_gripper(0.09)

    def is_holding(self, margin_rad: float = 0.05) -> bool:
        if self._state != "holding":
            return False
        return (self._open_sign * self._pos_rad) > (self._open_sign * self._hard_stop_angle + margin_rad)

    def grasp(self, force=None, timeout: float = 5.0) -> bool:
        del force, timeout
        return True

    def get_tcp_pose(self) -> np.ndarray:
        return np.eye(4, dtype=np.float64)


def main() -> None:
    left_s = MockSEN0705Sensor("left", noise_std=1.0)
    right_s = MockSEN0705Sensor("right", noise_std=1.0)
    base_driver = _MockRebotGraspDriver(left_s, right_s, obj_width_mm=44.0)
    reader = DualTactileReader(left=left_s, right=right_s, sample_rate_hz=50.0)

    # In real `rebot_grasp/core/robot_session.py`, you simply replace `self.grasp_driver` with:
    #   tcfg = TactileSystemConfig.from_dict(self._cfg)
    #   self.grasp_driver = TactileGraspDriverWrapper.from_config(base_driver, tcfg)
    driver = TactileGraspDriverWrapper(
        base_driver,
        reader=reader,
        grasp_config=GraspConfig.from_preset(GraspPreset.FRAGILE),
        enable_slip_guard=True,
        on_slip=lambda ev, rd: print(f"  [SlipGuard] {ev.reason} -> auto-tightening!"),
    )

    driver.start()
    try:
        print("1) Opening gripper (identical API to rebot_grasp GraspDriver)...")
        driver.open_gripper()

        print("2) Executing tactile closed-loop grasp (FRAGILE preset)...")
        ok = driver.grasp(timeout=5.0)
        res = driver.last_grasp_result
        print(
            f"   grasp() -> {ok} | pos={res.final_position_mm:.1f}mm | "
            f"F_total={res.final_force:.0f} | peak={res.peak_taxel:.0f} | reason={res.reason}"
        )

        print("3) Simulating retreat & transfer while background 50 Hz slip guard is active...")
        time.sleep(0.15)
        print(f"   is_holding() (tactile + motor fused) -> {driver.is_holding()}")

        # Render live heatmap HUD onto a simulated 720p OpenCV BGR camera preview frame
        fake_cam_bgr = np.zeros((720, 1280, 3), dtype=np.uint8)
        draw_tactile_overlay(fake_cam_bgr, driver.latest_tactile_reading, corner="top_right")
        print(f"   draw_tactile_overlay() painted HUD into preview frame {fake_cam_bgr.shape}")

        print("4) Releasing object...")
        driver.release_gripper()
        print(f"   is_holding() after release -> {driver.is_holding()}")
    finally:
        driver.stop(safe_home=True, release=False)
    print("Done! Ready for drop-in use inside rebot_grasp.")


if __name__ == "__main__":
    main()
