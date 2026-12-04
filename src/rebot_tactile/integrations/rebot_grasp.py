"""Drop-in integration adapters for `rebot_grasp` (B601-RS visual grasping pipeline).

Provides:
    1. `RebotGraspGripperAdapter`: wraps `rebot_grasp.drivers.robot.grasp_driver.GraspDriver`
       into `rebot_tactile.GripperInterface` using exact `MAX_DISTANCE_M` & `angle_open` mapping.
    2. `TactileGraspDriverWrapper`: a drop-in proxy around `rebot_grasp`'s `GraspDriver` so
       `execute_grasp_sequence()` and `execute_pick_and_place_sequence()` automatically get:
         - Route 1 4-stage closed-loop tactile grasping (auto-tare, soft touch slowdown,
           eccentricity check, anti-crush peak ceiling, RS-00 torque guard)
         - Optional 50 Hz background slip suppression during retreat & transfer
         - Real tactile contact confirmation inside `is_holding()`
         - Automatic fallback to the original torque-based `GraspDriver.grasp()` if sensors
           are disabled or offline
    3. `draw_tactile_overlay()`: pure-NumPy live 4x8 heatmap HUD overlay for BGR preview frames.
"""

from __future__ import annotations

import inspect
import logging
import threading
import time
from typing import Any, Callable, Optional, Tuple

import numpy as np

from ..config import TactileSystemConfig
from ..controller import GraspConfig, GraspPreset, TactileGraspController, TestLiftConfig
from ..gripper import GripperInterface
from ..reader import DualTactileReader
from ..types import DualTactileReading, GraspResult, GripperState, SlipEvent, TestLiftResult

logger = logging.getLogger(__name__)


class RebotGraspGripperAdapter(GripperInterface):
    """Wraps a `rebot_grasp` `GraspDriver` into `rebot_tactile.GripperInterface`.

    Handles both RobStride (RS: `_angle_open = +5.0`, `_open_sign = +1.0`) and
    Damiao (DM: `_angle_open = -5.0`, `_open_sign = -1.0`) motor coordinate conventions
    automatically by reading `GraspDriver`'s configured parameters.
    """

    def __init__(
        self,
        grasp_driver: Any,
        *,
        max_distance_mm: Optional[float] = None,
        angle_open_rad: Optional[float] = None,
    ) -> None:
        self._driver = grasp_driver
        default_max_m = float(getattr(grasp_driver, "MAX_DISTANCE_M", 0.09))
        self._max_distance_mm = (
            float(max_distance_mm) if max_distance_mm is not None else default_max_m * 1000.0
        )
        raw_angle_open = (
            float(angle_open_rad)
            if angle_open_rad is not None
            else float(getattr(grasp_driver, "_angle_open", 5.0))
        )
        if abs(raw_angle_open) <= 1e-6:
            raise ValueError("angle_open_rad must be non-zero")
        self._angle_open_rad = raw_angle_open
        self._open_sign = 1.0 if raw_angle_open >= 0.0 else -1.0
        self._kp_scale: float = 1.0
        self._supports_kp_scale = False
        try:
            sig = inspect.signature(grasp_driver.set_gripper_distance_async)
            self._supports_kp_scale = "kp_scale" in sig.parameters
        except (TypeError, ValueError, AttributeError):
            self._supports_kp_scale = False

    def set_kp_scale(self, kp_scale: float) -> None:
        self._kp_scale = float(np.clip(kp_scale, 0.35, 1.25))

    @property
    def max_distance_mm(self) -> float:
        return self._max_distance_mm

    def rad_to_mm(self, pos_rad: float) -> float:
        """Convert GraspDriver motor angle (rad) to total jaw opening width (mm)."""
        frac = float(pos_rad) / self._angle_open_rad
        return float(np.clip(frac * self._max_distance_mm, 0.0, self._max_distance_mm))

    def mm_to_m(self, position_mm: float) -> float:
        """Convert total jaw opening width (mm) to GraspDriver distance (m)."""
        mm = float(np.clip(position_mm, 0.0, self._max_distance_mm))
        return mm / 1000.0

    def get_state(self) -> GripperState:
        pos_rad, vel_rad_s, torq_nm = self._driver.get_gripper_state()
        pos_mm = self.rad_to_mm(pos_rad)
        vel_mm_s = (float(vel_rad_s) / self._angle_open_rad) * self._max_distance_mm
        return GripperState(
            position_mm=pos_mm,
            torque_nm=abs(float(torq_nm)),
            velocity_mm_s=vel_mm_s,
            timestamp=time.monotonic(),
        )

    def command_position(self, position_mm: float, max_torque_nm: Optional[float] = None) -> None:
        del max_torque_nm  # GraspDriver enforces MIT tau_max in its 200+ Hz control loop
        dist_m = self.mm_to_m(position_mm)
        if self._supports_kp_scale:
            self._driver.set_gripper_distance_async(dist_m, kp_scale=self._kp_scale)
        else:
            self._driver.set_gripper_distance_async(dist_m)

    def open(self, open_position_mm: float = 90.0, max_torque_nm: Optional[float] = None) -> None:
        del max_torque_nm
        self._driver.open_gripper(distance_m=self.mm_to_m(open_position_mm))


class TactileGraspDriverWrapper:
    """Drop-in tactile-enhanced proxy around `rebot_grasp.drivers.robot.grasp_driver.GraspDriver`.

    Designed to replace `self.grasp_driver` in `rebot_grasp/core/robot_session.py` with
    zero changes required in `execute_grasp_sequence()` or `execute_pick_and_place_sequence()`.

    Example inside `rebot_grasp/core/robot_session.py`:
        >>> from rebot_tactile.config import TactileSystemConfig
        >>> from rebot_tactile.integrations.rebot_grasp import TactileGraspDriverWrapper
        >>> base_driver = GraspDriver(self.arm, self.controller, ...)
        >>> tcfg = TactileSystemConfig.from_dict(self._cfg)
        >>> self.grasp_driver = TactileGraspDriverWrapper.from_config(base_driver, tcfg)
        >>> self.grasp_driver.start()
    """

    def __init__(
        self,
        grasp_driver: Any,
        reader: Optional[DualTactileReader] = None,
        grasp_config: Optional[GraspConfig] = None,
        *,
        enabled: bool = True,
        enable_slip_guard: bool = True,
        fallback_on_error: bool = True,
        test_lift_config: Optional[TestLiftConfig] = None,
        on_eccentric: Optional[Callable[[float, DualTactileReading], None]] = None,
        on_slip: Optional[Callable[[SlipEvent, DualTactileReading], None]] = None,
    ) -> None:
        self._driver = grasp_driver
        self.reader = reader
        self.grasp_config = grasp_config or GraspConfig()
        self.test_lift_config = test_lift_config or TestLiftConfig(enabled=False)
        self.enabled = bool(enabled) and (reader is not None)
        self.enable_slip_guard = bool(enable_slip_guard)
        self.fallback_on_error = bool(fallback_on_error)
        self.on_eccentric = on_eccentric
        self.on_slip = on_slip

        self._adapter = RebotGraspGripperAdapter(grasp_driver)
        self._controller: Optional[TactileGraspController] = (
            TactileGraspController(
                reader=reader,
                gripper=self._adapter,
                config=self.grasp_config,
                on_eccentric=self.on_eccentric,
            )
            if reader is not None
            else None
        )

        self._tactile_active = False
        self._holding_via_tactile = False
        self._last_grasp_result: Optional[GraspResult] = None
        self._last_test_lift_result: Optional[TestLiftResult] = None
        self._slip_stop = threading.Event()
        self._slip_thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()

    @classmethod
    def from_config(
        cls,
        grasp_driver: Any,
        config: TactileSystemConfig,
        *,
        on_eccentric: Optional[Callable[[float, DualTactileReading], None]] = None,
        on_slip: Optional[Callable[[SlipEvent, DualTactileReading], None]] = None,
    ) -> "TactileGraspDriverWrapper":
        """Build a wrapper directly from a `TactileSystemConfig` (e.g. from `default.yaml`)."""
        if not config.enabled:
            return cls(grasp_driver, reader=None, enabled=False)
        reader = config.create_reader()
        gcfg = config.build_grasp_config()
        tl_cfg = config.build_test_lift_config()
        return cls(
            grasp_driver=grasp_driver,
            reader=reader,
            grasp_config=gcfg,
            enabled=True,
            enable_slip_guard=config.enable_slip_guard,
            fallback_on_error=config.fallback_on_error,
            test_lift_config=tl_cfg,
            on_eccentric=on_eccentric,
            on_slip=on_slip,
        )

    @property
    def base_driver(self) -> Any:
        return self._driver

    @property
    def tactile_active(self) -> bool:
        return self._tactile_active

    @property
    def last_grasp_result(self) -> Optional[GraspResult]:
        return self._last_grasp_result

    @property
    def last_test_lift_result(self) -> Optional[TestLiftResult]:
        return self._last_test_lift_result

    @property
    def latest_tactile_reading(self) -> Optional[DualTactileReading]:
        if not self._tactile_active or self.reader is None or not self.reader.is_running:
            return None
        return self.reader.read_latest()

    def set_preset(self, preset: GraspPreset) -> None:
        """Switch tactile grasp preset on the fly across all 6 force levels."""
        prev_slip_cfg = self.grasp_config.slip_config
        self.grasp_config = GraspConfig.from_preset(preset)
        if prev_slip_cfg is not None:
            self.grasp_config.slip_config = prev_slip_cfg
        self._adapter.set_kp_scale(self.grasp_config.kp_scale)
        if self._controller is not None:
            self._controller.config = self.grasp_config

    def run_test_lift(
        self,
        lift_fn: Callable[[], bool],
        *,
        lower_fn: Optional[Callable[[], bool]] = None,
        config: Optional[TestLiftConfig] = None,
        on_escalate: Optional[Callable[[int, str, DualTactileReading], None]] = None,
    ) -> Optional[TestLiftResult]:
        """Run cautious micro test-lift + slip-triggered force escalation under tactile monitoring."""
        if not (
            self._tactile_active
            and self.reader is not None
            and self._controller is not None
            and self.reader.is_healthy()
        ):
            return None

        self._stop_slip_guard()
        tl_cfg = config or self.test_lift_config
        res = self._controller.test_lift_and_adapt(
            lift_fn,
            lower_fn=lower_fn,
            config=tl_cfg,
            on_escalate=on_escalate,
        )
        self._last_test_lift_result = res
        self.grasp_config = self._controller.config
        if res.success:
            self._holding_via_tactile = True
            self._start_slip_guard()
        else:
            self._holding_via_tactile = False
        return res

    # ------------------------------------------------------------------
    # Lifecycle (preserves GraspDriver's safe_home=True brakeless guard!)
    # ------------------------------------------------------------------
    def start(self) -> None:
        self._driver.start()
        if self.enabled and self.reader is not None:
            try:
                self.reader.start()
                self._tactile_active = True
                logger.info("[TactileGraspDriver] SEN0705 tactile reader started.")
            except Exception as exc:
                self._tactile_active = False
                if not self.fallback_on_error:
                    raise
                logger.warning(
                    "[TactileGraspDriver] Failed to start tactile reader (%s); "
                    "falling back to motor-torque GraspDriver.",
                    exc,
                )

    def stop(self, *, safe_home: bool = True, release: bool = False) -> None:
        self._stop_slip_guard()
        self._holding_via_tactile = False
        try:
            self._driver.stop(safe_home=safe_home, release=release)
        finally:
            if self.reader is not None and self.reader.is_running:
                try:
                    self.reader.stop()
                except Exception as exc:
                    logger.warning("[TactileGraspDriver] reader.stop() failed: %s", exc)
            self._tactile_active = False

    # ------------------------------------------------------------------
    # Background 50 Hz active slip guard while arm retreats / transports
    # ------------------------------------------------------------------
    def _start_slip_guard(self) -> None:
        if not (self.enable_slip_guard and self._tactile_active and self._controller is not None):
            return
        self._stop_slip_guard()
        self._slip_stop.clear()
        self._slip_thread = threading.Thread(
            target=self._slip_guard_loop,
            name="rebot-tactile-slip-guard",
            daemon=True,
        )
        self._slip_thread.start()

    def _stop_slip_guard(self) -> None:
        self._slip_stop.set()
        if self._slip_thread is not None:
            self._slip_thread.join(timeout=1.0)
            self._slip_thread = None

    def _slip_guard_loop(self) -> None:
        assert self._controller is not None and self.reader is not None
        period = 1.0 / max(1.0, self._controller.config.control_hz)
        while not self._slip_stop.is_set():
            t0 = time.monotonic()
            try:
                if not self.reader.is_healthy():
                    logger.warning("[TactileGraspDriver] Tactile stream stale; pausing slip guard.")
                    self._slip_stop.wait(0.1)
                    continue
                ev = self._controller.step_hold()
                if self._controller.last_slip_escalated:
                    self.grasp_config = self._controller.config
                    logger.info(
                        "[TactileGraspDriver] Mid-air slip auto-escalated -> preset=%s (target=%.0f, peak<=%.0f)",
                        self.grasp_config.preset_name,
                        self.grasp_config.target_force,
                        self.grasp_config.max_peak_taxel,
                    )
                if ev.slipping and self._controller.last_slip_recovered and self.on_slip is not None:
                    self.on_slip(ev, self.reader.read_latest())
            except Exception as exc:
                logger.warning("[TactileGraspDriver] Slip guard tick error: %s", exc)
            dt = time.monotonic() - t0
            if dt < period:
                self._slip_stop.wait(period - dt)

    # ------------------------------------------------------------------
    # GraspDriver drop-in interface
    # ------------------------------------------------------------------
    def open_gripper(self, distance_m: Optional[float] = None, timeout: float = 3.0) -> None:
        self._stop_slip_guard()
        self._holding_via_tactile = False
        if self._controller is not None:
            self._controller.slip_detector.reset()
        if distance_m is None:
            self._driver.open_gripper(timeout=timeout)
        else:
            self._driver.open_gripper(distance_m=distance_m, timeout=timeout)

    def release_gripper(self, timeout: float = 4.0) -> None:
        self._stop_slip_guard()
        self._holding_via_tactile = False
        if self._controller is not None:
            self._controller.slip_detector.reset()
        self._driver.release_gripper(timeout=timeout)

    def set_gripper_distance_async(self, distance_m: float = 0.0) -> None:
        self._stop_slip_guard()
        self._holding_via_tactile = False
        self._driver.set_gripper_distance_async(distance_m=distance_m)

    def close_gripper_async(self, delay_s: float = 0.0) -> threading.Thread:
        self._stop_slip_guard()
        self._holding_via_tactile = False
        return self._driver.close_gripper_async(delay_s=delay_s)

    def grasp(
        self,
        force: Optional[float] = None,
        timeout: float = 5.0,
        *,
        preset: Optional[GraspPreset] = None,
    ) -> bool:
        """Execute Route 1 tactile closed-loop grasp (or safely fall back to `GraspDriver.grasp`)."""
        self._stop_slip_guard()
        self._holding_via_tactile = False

        use_tactile = (
            self._tactile_active
            and self.reader is not None
            and self._controller is not None
            and self.reader.is_healthy()
        )
        if not use_tactile:
            if self.enabled and not self.fallback_on_error:
                raise RuntimeError("Tactile reader is not healthy and fallback_on_error=False.")
            logger.info("[TactileGraspDriver] Using base GraspDriver.grasp() fallback.")
            return bool(self._driver.grasp(force=force, timeout=timeout))

        assert self._controller is not None
        if preset is not None:
            self.set_preset(preset)

        prev_timeout = self._controller.config.timeout_s
        prev_torque = self._controller.config.max_torque_nm
        try:
            self._controller.config.timeout_s = float(timeout)
            if force is not None:
                self._controller.config.max_torque_nm = max(0.2, abs(float(force)))
            res = self._controller.grasp()
            self._last_grasp_result = res
        finally:
            self._controller.config.timeout_s = prev_timeout
            self._controller.config.max_torque_nm = prev_torque

        if res.success:
            self._holding_via_tactile = True
            self._start_slip_guard()
        return bool(res.success)

    def is_holding(self, margin_rad: float = 0.05) -> bool:
        """Confirm object is still held using tactile contact (when active) + motor hard-stop check."""
        if not self._holding_via_tactile:
            return bool(self._driver.is_holding(margin_rad=margin_rad))

        if self.reader is None or not self.reader.is_healthy():
            return bool(self._driver.is_holding(margin_rad=margin_rad))

        reading = self.reader.read_latest()
        # Require active tactile contact above half the initial touch threshold
        min_hold_force = max(30.0, 0.5 * self.grasp_config.touch_force_threshold)
        tactile_ok = reading.any_contact or (reading.total_force >= min_hold_force)

        # Also guard against jaw collapsing to hard stop
        pos_rad, _, _ = self._driver.get_gripper_state()
        open_sign = float(getattr(self._driver, "_open_sign", 1.0))
        hard_stop = float(getattr(self._driver, "_hard_stop_angle", -0.65))
        not_collapsed = (open_sign * float(pos_rad)) > (open_sign * hard_stop + max(0.0, float(margin_rad)))
        return bool(tactile_ok and not_collapsed)

    def get_gripper_state(self) -> Tuple[float, float, float]:
        return self._driver.get_gripper_state()

    def get_tcp_pose(self) -> np.ndarray:
        return self._driver.get_tcp_pose()

    def __getattr__(self, name: str) -> Any:
        return getattr(self._driver, name)


def draw_tactile_overlay(
    bgr_image: np.ndarray,
    reading: Optional[DualTactileReading],
    *,
    width: int = 132,
    height: int = 72,
    margin: int = 12,
    corner: str = "top_right",
    scale: float = 2000.0,
) -> np.ndarray:
    """Composite a live dual-4x8 tactile heatmap HUD onto a BGR camera frame (in-place & returned).

    Pure NumPy implementation (zero OpenCV dependency inside `rebot_tactile`), ready for
    `rebot_grasp`'s `preview_app.py` / `scripts/grasp.py` live camera windows.
    """
    if reading is None or bgr_image.ndim != 3 or bgr_image.shape[2] < 3:
        return bgr_image

    img_h, img_w = bgr_image.shape[:2]
    pad = 3
    box_w = min(int(width) + 2 * pad, img_w - 2 * margin)
    box_h = min(int(height) + 2 * pad, img_h - 2 * margin)
    if box_w <= 16 or box_h <= 16:
        return bgr_image

    hm_rgb = reading.to_heatmap_rgb(height=box_h - 2 * pad, width=box_w - 2 * pad, scale=scale)
    hm_bgr = hm_rgb[:, :, ::-1]  # RGB -> BGR for OpenCV preview window

    # Border color indicates contact state: green=both contact, amber=single/eccentric, gray=idle
    if reading.both_contact:
        border_bgr = np.array([80, 220, 80], dtype=np.uint8)
    elif reading.any_contact:
        border_bgr = np.array([40, 190, 250], dtype=np.uint8)
    else:
        border_bgr = np.array([140, 140, 140], dtype=np.uint8)

    if corner == "top_left":
        y0, x0 = margin, margin
    elif corner == "bottom_left":
        y0, x0 = img_h - margin - box_h, margin
    elif corner == "bottom_right":
        y0, x0 = img_h - margin - box_h, img_w - margin - box_w
    else:  # top_right
        y0, x0 = margin, img_w - margin - box_w

    bgr_image[y0 : y0 + box_h, x0 : x0 + box_w, :3] = border_bgr
    bgr_image[y0 + pad : y0 + box_h - pad, x0 + pad : x0 + box_w - pad, :3] = hm_bgr
    return bgr_image
