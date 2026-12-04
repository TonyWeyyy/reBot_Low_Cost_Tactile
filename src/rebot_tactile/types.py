"""Core data structures for the rebot_tactile SDK."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Optional, Tuple

import numpy as np


@dataclass(frozen=True)
class DeviceInfo:
    """Hardware identification metadata read from a DFRobot SEN0705 module."""

    vid: int
    pid: int
    version: int
    model: int  # 0 = 4x8 (SEN0705), 1 = 6x6 (SEN0704)

    @property
    def array_shape(self) -> Tuple[int, int]:
        return (4, 8) if self.model == 0 else (6, 6)


@dataclass(frozen=True)
class TactileFrame:
    """Single timestamped tactile matrix frame from one finger.

    Orientation on B601-RS soft finger (`Soft_Gripper_Finger_DFRobot_4x8_*`):
        - axis 0 (rows, size 4): across finger width (left -> right, 10 mm)
        - axis 1 (cols, size 8): along finger length (fingertip -> base, 20 mm)
    """

    raw: np.ndarray        # shape (4, 8), float32, raw 12-bit ADC [0..4095]
    corrected: np.ndarray  # shape (4, 8), float32, baseline-subtracted >= 0
    timestamp: float       # time.monotonic() seconds
    seq: int = 0

    @property
    def shape(self) -> Tuple[int, int]:
        return (int(self.corrected.shape[0]), int(self.corrected.shape[1]))


@dataclass(frozen=True)
class FingerFeatures:
    """Extracted physical contact features from a single 4x8 tactile frame."""

    total_force: float       # Sum of all corrected taxels (F_sum)
    peak_force: float        # Max single taxel value (F_max)
    active_taxels: int       # Number of taxels above contact threshold
    cop_width: float         # Center of pressure along 4-row width axis [0.0 .. 3.0]
    cop_length: float        # Center of pressure along 8-col length axis [0.0 .. 7.0] (0=tip, 7=base)
    in_contact: bool         # True when total_force exceeds touch threshold
    timestamp: float


@dataclass(frozen=True)
class DualTactileReading:
    """Synchronized snapshot of left and/or right finger tactile data & features."""

    left: Optional[TactileFrame]
    right: Optional[TactileFrame]
    left_features: Optional[FingerFeatures]
    right_features: Optional[FingerFeatures]
    timestamp: float
    total_force_n: Optional[float] = None  # Estimated physical normal force (N) when calibrated

    @property
    def total_force(self) -> float:
        s = 0.0
        if self.left_features is not None:
            s += self.left_features.total_force
        if self.right_features is not None:
            s += self.right_features.total_force
        return s

    @property
    def max_finger_force(self) -> float:
        vals = [
            f.total_force
            for f in (self.left_features, self.right_features)
            if f is not None
        ]
        return max(vals) if vals else 0.0

    @property
    def peak_taxel(self) -> float:
        vals = [
            f.peak_force
            for f in (self.left_features, self.right_features)
            if f is not None
        ]
        return max(vals) if vals else 0.0

    @property
    def any_contact(self) -> bool:
        return bool(
            (self.left_features and self.left_features.in_contact)
            or (self.right_features and self.right_features.in_contact)
        )

    @property
    def both_contact(self) -> bool:
        """True when all active fingers are in contact (single-finger -> same as any_contact)."""
        present = [f for f in (self.left_features, self.right_features) if f is not None]
        return bool(present) and all(f.in_contact for f in present)

    @property
    def contact_balance(self) -> float:
        """Left-vs-right normalized force balance in [-1.0, +1.0].

        +1.0 = only left finger pressed, -1.0 = only right finger pressed, 0.0 = symmetric.
        Returns 0.0 when only one finger is configured or neither is in contact.
        """
        if self.left_features is None or self.right_features is None:
            return 0.0
        fl = self.left_features.total_force
        fr = self.right_features.total_force
        denom = fl + fr
        if denom <= 1e-6:
            return 0.0
        return float((fl - fr) / denom)

    def to_vector(self, normalize: bool = True, scale: float = 4095.0) -> np.ndarray:
        """Flatten dual (or single) sensor readings to a 1D float32 array for RL/IL/ROS.

        Returns shape (64,) when both fingers are configured (or zero-padded for a missing side).
        """
        left_arr = (
            self.left.corrected
            if self.left is not None
            else np.zeros((4, 8), dtype=np.float32)
        )
        right_arr = (
            self.right.corrected
            if self.right is not None
            else np.zeros((4, 8), dtype=np.float32)
        )
        vec = np.concatenate([left_arr.ravel(), right_arr.ravel()]).astype(np.float32)
        if normalize and scale > 0:
            vec = np.clip(vec / float(scale), 0.0, 1.0)
        return vec

    def to_summary_dict(
        self,
        *,
        normalize: bool = True,
        force_scale: float = 4095.0,
        sum_force_scale: float = 8000.0,
    ) -> dict[str, float]:
        """Return a flat 11-float tactile summary dictionary for LeRobot state or telemetry.

        Keys are deterministic regardless of whether left/right fingers are absent (zeros filled),
        matching LeRobot's fixed-schema ``observation.state`` requirements.
        """
        lf = self.left_features
        rf = self.right_features

        def _norm_sum(val: float) -> float:
            if not normalize or sum_force_scale <= 0:
                return float(val)
            return float(np.clip(val / sum_force_scale, 0.0, 1.0))

        def _norm_peak(val: float) -> float:
            if not normalize or force_scale <= 0:
                return float(val)
            return float(np.clip(val / force_scale, 0.0, 1.0))

        def _norm_cop(val: float, max_idx: float) -> float:
            if not normalize or max_idx <= 0:
                return float(val)
            return float(np.clip(val / max_idx, 0.0, 1.0))

        return {
            "tactile_left.force_sum": _norm_sum(lf.total_force) if lf is not None else 0.0,
            "tactile_left.force_max": _norm_peak(lf.peak_force) if lf is not None else 0.0,
            "tactile_left.cop_w": _norm_cop(lf.cop_width, 3.0) if lf is not None else 0.5,
            "tactile_left.cop_l": _norm_cop(lf.cop_length, 7.0) if lf is not None else 0.5,
            "tactile_left.active_ratio": (
                float(lf.active_taxels) / 32.0 if lf is not None else 0.0
            ),
            "tactile_right.force_sum": _norm_sum(rf.total_force) if rf is not None else 0.0,
            "tactile_right.force_max": _norm_peak(rf.peak_force) if rf is not None else 0.0,
            "tactile_right.cop_w": _norm_cop(rf.cop_width, 3.0) if rf is not None else 0.5,
            "tactile_right.cop_l": _norm_cop(rf.cop_length, 7.0) if rf is not None else 0.5,
            "tactile_right.active_ratio": (
                float(rf.active_taxels) / 32.0 if rf is not None else 0.0
            ),
            "tactile.balance": float(self.contact_balance),
        }

    def to_heatmap_rgb(
        self,
        height: int = 48,
        width: int = 96,
        scale: float = 2000.0,
        divider_px: int = 2,
    ) -> np.ndarray:
        """Render left + right 4x8 tactile grids side-by-side as a uint8 RGB image ``(H, W, 3)``.

        Pure NumPy implementation (zero OpenCV/matplotlib dependency) suitable for LeRobot
        ``observation.images.<key>`` vision-tactile datasets or live preview overlays.
        Left finger occupies the left half; right finger occupies the right half.
        """
        height = max(8, int(height))
        width = max(16, int(width))
        left_mat = (
            self.left.corrected
            if self.left is not None
            else np.zeros((4, 8), dtype=np.float32)
        )
        right_mat = (
            self.right.corrected
            if self.right is not None
            else np.zeros((4, 8), dtype=np.float32)
        )

        # Transpose (4, 8) -> (8, 4) so vertical axis = length (top=tip, bottom=base)
        # and horizontal axis = finger width (4 cols per finger).
        l_norm = np.clip(left_mat.T / max(float(scale), 1e-6), 0.0, 1.0)
        r_norm = np.clip(right_mat.T / max(float(scale), 1e-6), 0.0, 1.0)

        def _colormap_rgb(vals: np.ndarray) -> np.ndarray:
            # Smooth dark-navy -> cyan -> yellow -> bright-red tactile colormap
            v = vals.astype(np.float32)
            r = np.clip(1.8 * v - 0.55, 0.0, 1.0) * 245.0 + 10.0
            g = np.clip(1.5 - np.abs(2.4 * v - 1.25), 0.0, 1.0) * 235.0 + 12.0
            b = np.clip(1.0 - 2.0 * v, 0.0, 1.0) * 210.0 + 20.0
            # Keep zero-force pixels a calm dark slate for high contrast
            quiet = v < 0.02
            r = np.where(quiet, 18.0, r)
            g = np.where(quiet, 24.0, g)
            b = np.where(quiet, 36.0, b)
            return np.stack([r, g, b], axis=-1).astype(np.uint8)

        l_rgb = _colormap_rgb(l_norm)
        r_rgb = _colormap_rgb(r_norm)

        div = max(0, min(int(divider_px), width // 8))
        half_w_l = (width - div) // 2
        half_w_r = width - div - half_w_l

        def _resize_nn(img_small: np.ndarray, out_h: int, out_w: int) -> np.ndarray:
            sh, sw = img_small.shape[:2]
            yi = (np.arange(out_h) * sh) // out_h
            xi = (np.arange(out_w) * sw) // out_w
            return img_small[yi[:, None], xi[None, :]]

        canvas = np.full((height, width, 3), 72, dtype=np.uint8)
        canvas[:, :half_w_l] = _resize_nn(l_rgb, height, half_w_l)
        canvas[:, half_w_l + div :] = _resize_nn(r_rgb, height, half_w_r)
        return canvas


@dataclass(frozen=True)
class SlipEvent:
    """Result of real-time slip detection during lifting or holding."""

    slipping: bool
    cop_shift: float          # Drift in length-axis CoP (taxel units) since hold lock
    force_drop_ratio: float   # Relative drop in total_force since hold lock [0..1]
    reason: str = ""
    cop_width_shift: float = 0.0  # Drift in width-axis CoP (taxel units, catches rotational slip)


@dataclass(frozen=True)
class GripperState:
    """Instantaneous mechanical state of the B601-RS parallel gripper."""

    position_mm: float                 # Current jaw opening width (mm), e.g. 0..100 mm
    torque_nm: Optional[float] = None  # RS-00 motor torque feedback (N*m), if available
    velocity_mm_s: Optional[float] = None
    timestamp: float = 0.0


class GraspState(str, Enum):
    """Route 1 closed-loop tactile grasp state machine states."""

    IDLE = "idle"
    APPROACH = "approach"
    TOUCH_ALIGN = "touch_align"
    FORCE_REGULATE = "force_regulate"
    HOLDING = "holding"
    TEST_LIFT = "test_lift"
    SLIP_RECOVERY = "slip_recovery"
    RELEASED = "released"
    FAILED = "failed"


@dataclass
class GraspResult:
    """Outcome summary returned by `TactileGraspController.grasp()`."""

    success: bool
    final_state: GraspState
    reason: str
    final_position_mm: float
    final_force: float
    peak_taxel: float
    contact_balance: float
    eccentric_warning: bool
    elapsed_s: float
    torque_limited: bool = False
    slip_recoveries: int = 0
    overshoot_releases: int = 0
    estimated_stiffness_adc_per_mm: Optional[float] = None
    stiffness_class: str = "unknown"
    final_force_n: Optional[float] = None
    preset_name: Optional[str] = None
    history: list = field(default_factory=list)


@dataclass
class TestLiftResult:
    """Outcome summary returned by `TactileGraspController.test_lift_and_adapt()`."""

    __test__ = False

    success: bool
    slipped: bool
    escalations: int
    final_force: float
    peak_taxel: float
    final_position_mm: float
    reason: str
    final_preset: Optional[str] = None
    final_force_n: Optional[float] = None
    elapsed_s: float = 0.0
