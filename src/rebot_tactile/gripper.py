"""Gripper hardware abstraction layer and offline B601-RS simulator."""

from __future__ import annotations

import threading
import time
from abc import ABC, abstractmethod
from typing import Callable, Optional

from .sensor import MockSEN0705Sensor
from .types import GripperState


class GripperInterface(ABC):
    """Minimal hardware interface for plugging any B601-RS or parallel gripper driver into the SDK.

    Coordinate convention:
        - `position_mm` is the total jaw opening width in millimeters:
          0.0 mm = fully closed (`joint = 0`), ~100.0 mm = fully open (`joint = 50 mm/finger`).
        - `max_torque_nm` is an optional motor torque ceiling passed to B601-RS's RS-00 actuator
          (rated up to 14 N*m) for hardware-level overload protection.
    """

    @abstractmethod
    def get_state(self) -> GripperState:
        """Read current jaw opening (mm) and optional RS-00 motor torque (N*m)."""

    @abstractmethod
    def command_position(self, position_mm: float, max_torque_nm: Optional[float] = None) -> None:
        """Command target jaw opening width (mm), optionally clamping motor torque (N*m)."""

    def open(self, open_position_mm: float = 80.0, max_torque_nm: Optional[float] = None) -> None:
        """Open gripper to a ready/release width."""
        self.command_position(open_position_mm, max_torque_nm=max_torque_nm)

    def set_kp_scale(self, kp_scale: float) -> None:
        """Optional hook to scale MIT position stiffness (e.g. softer kp for fragile presets)."""
        del kp_scale


class CallbackGripperAdapter(GripperInterface):
    """Zero-boilerplate adapter wrapping existing B601-RS SDK / ROS 2 / LeRobot callables.

    Example:
        gripper = CallbackGripperAdapter(
            get_state=lambda: GripperState(
                position_mm=arm.get_gripper_width_mm(),
                torque_nm=arm.get_gripper_torque_nm(),
            ),
            set_position=lambda pos_mm, max_tq: arm.set_gripper(pos_mm, torque_limit=max_tq),
        )
    """

    def __init__(
        self,
        get_state: Callable[[], GripperState],
        set_position: Callable[[float, Optional[float]], None],
    ) -> None:
        self._get_state = get_state
        self._set_position = set_position

    def get_state(self) -> GripperState:
        return self._get_state()

    def command_position(self, position_mm: float, max_torque_nm: Optional[float] = None) -> None:
        self._set_position(float(position_mm), max_torque_nm)


class SimulatedB601Gripper(GripperInterface):
    """Physics-coupled B601-RS parallel gripper simulator for offline development & tests.

    Couples jaw opening (`0..100 mm`) to 1 or 2 `MockSEN0705Sensor` pads via a compliant
    spring contact model, supporting object stiffness, lateral eccentricity, RS-00 torque
    clamping, and injectable slip perturbations during lifting.
    """

    def __init__(
        self,
        left_sensor: Optional[MockSEN0705Sensor] = None,
        right_sensor: Optional[MockSEN0705Sensor] = None,
        initial_position_mm: float = 80.0,
        object_width_mm: Optional[float] = 40.0,
        object_stiffness_adc_per_mm: float = 650.0,
        object_torque_nm_per_mm: float = 0.45,
        eccentric_offset_mm: float = 0.0,
        min_position_mm: float = 0.0,
        max_position_mm: float = 100.0,
    ) -> None:
        """
        Args:
            left_sensor: Optional mock sensor attached to left finger.
            right_sensor: Optional mock sensor attached to right finger.
            initial_position_mm: Starting opening width (mm).
            object_width_mm: Simulated object diameter/width (mm), or None for empty air.
            object_stiffness_adc_per_mm: Total tactile ADC sum increase per mm compression per finger.
            object_torque_nm_per_mm: RS-00 torque increase per mm of jaw compression.
            eccentric_offset_mm: >0 means object is closer to left finger; <0 closer to right.
        """
        self.left_sensor = left_sensor
        self.right_sensor = right_sensor
        self.min_position_mm = float(min_position_mm)
        self.max_position_mm = float(max_position_mm)
        self.object_width_mm = object_width_mm
        self.object_stiffness_adc_per_mm = float(object_stiffness_adc_per_mm)
        self.object_torque_nm_per_mm = float(object_torque_nm_per_mm)
        self.eccentric_offset_mm = float(eccentric_offset_mm)

        self._lock = threading.Lock()
        self._pos_mm = float(initial_position_mm)
        self._torque_nm = 0.0
        self._cop_length_shift = 0.0
        self._slip_force_scale = 1.0
        self._update_contact_locked()

    def inject_slip(self, cop_length_shift: float = 0.8, force_scale: float = 0.72) -> None:
        """Simulate object slipping toward the fingertip with partial load drop."""
        with self._lock:
            self._cop_length_shift = float(cop_length_shift)
            self._slip_force_scale = max(0.0, float(force_scale))
            self._update_contact_locked()

    def clear_slip(self) -> None:
        """Reset injected slip disturbance."""
        with self._lock:
            self._cop_length_shift = 0.0
            self._slip_force_scale = 1.0
            self._update_contact_locked()

    def get_state(self) -> GripperState:
        with self._lock:
            return GripperState(
                position_mm=self._pos_mm,
                torque_nm=self._torque_nm,
                timestamp=time.monotonic(),
            )

    def command_position(self, position_mm: float, max_torque_nm: Optional[float] = None) -> None:
        target = max(self.min_position_mm, min(self.max_position_mm, float(position_mm)))
        with self._lock:
            if self.object_width_mm is not None and max_torque_nm is not None and self.object_torque_nm_per_mm > 0:
                max_compression = max_torque_nm / self.object_torque_nm_per_mm
                min_allowed_pos = self.object_width_mm - max_compression
                if target < min_allowed_pos:
                    target = max(self.min_position_mm, min_allowed_pos)

            # Re-tightening during slip gradually restores grip friction
            if target < self._pos_mm - 0.1 and self._slip_force_scale < 1.0:
                self._slip_force_scale = min(1.0, self._slip_force_scale + 0.18)
                self._cop_length_shift *= 0.45

            self._pos_mm = target
            self._update_contact_locked()

    def _update_contact_locked(self) -> None:
        if self.object_width_mm is None:
            self._torque_nm = 0.0
            if self.left_sensor is not None:
                self.left_sensor.set_contact(0.0)
            if self.right_sensor is not None:
                self.right_sensor.set_contact(0.0)
            return

        # Compute independent left/right compression based on eccentric offset
        half_pos = self._pos_mm / 2.0
        half_obj = self.object_width_mm / 2.0
        comp_left = max(0.0, (half_obj + self.eccentric_offset_mm) - half_pos)
        comp_right = max(0.0, (half_obj - self.eccentric_offset_mm) - half_pos)
        total_comp = comp_left + comp_right

        self._torque_nm = total_comp * self.object_torque_nm_per_mm
        cop_l = max(0.2, min(6.8, 3.5 - self._cop_length_shift))

        if self.left_sensor is not None:
            f_left = comp_left * self.object_stiffness_adc_per_mm * self._slip_force_scale
            self.left_sensor.set_contact(f_left, cop_width=1.5, cop_length=cop_l)
        if self.right_sensor is not None:
            f_right = comp_right * self.object_stiffness_adc_per_mm * self._slip_force_scale
            self.right_sensor.set_contact(f_right, cop_width=1.5, cop_length=cop_l)
