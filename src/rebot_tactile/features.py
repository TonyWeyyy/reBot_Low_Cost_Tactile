"""Real-time tactile feature extraction and slip detection for 4x8 arrays."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np

from .types import DualTactileReading, FingerFeatures, SlipEvent, TactileFrame


@dataclass
class FeatureConfig:
    """Thresholds for extracting physical contact features from a 4x8 frame."""

    taxel_active_threshold: float = 30.0  # Taxel counts as active above this corrected ADC value
    contact_force_threshold: float = 80.0  # Finger counts as in-contact when F_sum >= threshold (calibrated)


class FeatureExtractor:
    """Computes total force, peak taxel, active area, and 2D Center of Pressure (CoP)."""

    def __init__(self, config: Optional[FeatureConfig] = None) -> None:
        self.config = config or FeatureConfig()
        self._w_idx = np.arange(4, dtype=np.float32)[:, None]
        self._l_idx = np.arange(8, dtype=np.float32)[None, :]

    def extract(self, frame: TactileFrame) -> FingerFeatures:
        mat = frame.corrected
        total = float(mat.sum())
        peak = float(mat.max())
        active = int(np.count_nonzero(mat > self.config.taxel_active_threshold))

        if total > 1e-3:
            cop_w = float((mat * self._w_idx).sum() / total)
            cop_l = float((mat * self._l_idx).sum() / total)
        else:
            cop_w = (mat.shape[0] - 1) / 2.0
            cop_l = (mat.shape[1] - 1) / 2.0

        return FingerFeatures(
            total_force=total,
            peak_force=peak,
            active_taxels=active,
            cop_width=cop_w,
            cop_length=cop_l,
            in_contact=total >= self.config.contact_force_threshold,
            timestamp=frame.timestamp,
        )


@dataclass
class SlipDetectorConfig:
    """Sensitivity and debouncing parameters for lift/hold slip detection (calibrated with 0.5 mm PU tape)."""

    cop_shift_threshold: float = 0.38       # Length-axis CoP drift (in taxel pitch units, 2.5 mm/unit; 3-5mm pull ≈ 0.55)
    cop_width_shift_threshold: float = 0.45  # Width-axis CoP drift (catches rotational/tilt slip across 4-row finger width)
    force_drop_ratio_threshold: float = 0.20  # Relative drop in total_force (20% drop -> slip; pull measured 32%)
    min_reference_force: float = 150.0      # Ignore slip triggers below this baseline holding load
    confirm_frames: int = 2                 # Consecutive frames required to confirm slip


class SlipDetector:
    """Detects incipient object slip during lifting/holding via 2D CoP drift and force drop."""

    def __init__(self, config: Optional[SlipDetectorConfig] = None) -> None:
        self.config = config or SlipDetectorConfig()
        self._ref_force: Optional[float] = None
        self._ref_cop_l_left: Optional[float] = None
        self._ref_cop_l_right: Optional[float] = None
        self._ref_cop_w_left: Optional[float] = None
        self._ref_cop_w_right: Optional[float] = None
        self._streak: int = 0

    def lock_reference(self, reading: DualTactileReading) -> None:
        """Capture stable holding reference immediately after grasp force settles."""
        self._ref_force = reading.total_force
        self._ref_cop_l_left = (
            reading.left_features.cop_length if reading.left_features is not None else None
        )
        self._ref_cop_l_right = (
            reading.right_features.cop_length if reading.right_features is not None else None
        )
        self._ref_cop_w_left = (
            reading.left_features.cop_width if reading.left_features is not None else None
        )
        self._ref_cop_w_right = (
            reading.right_features.cop_width if reading.right_features is not None else None
        )
        self._streak = 0

    def reset(self) -> None:
        self._ref_force = None
        self._ref_cop_l_left = None
        self._ref_cop_l_right = None
        self._ref_cop_w_left = None
        self._ref_cop_w_right = None
        self._streak = 0

    def update(self, reading: DualTactileReading) -> SlipEvent:
        """Evaluate the latest dual-finger snapshot against the locked hold reference."""
        if self._ref_force is None or self._ref_force < self.config.min_reference_force:
            return SlipEvent(slipping=False, cop_shift=0.0, force_drop_ratio=0.0, cop_width_shift=0.0)

        cop_shifts = []
        cop_w_shifts = []
        if reading.left_features is not None and reading.left_features.in_contact:
            if self._ref_cop_l_left is not None:
                cop_shifts.append(abs(reading.left_features.cop_length - self._ref_cop_l_left))
            if self._ref_cop_w_left is not None:
                cop_w_shifts.append(abs(reading.left_features.cop_width - self._ref_cop_w_left))
        if reading.right_features is not None and reading.right_features.in_contact:
            if self._ref_cop_l_right is not None:
                cop_shifts.append(abs(reading.right_features.cop_length - self._ref_cop_l_right))
            if self._ref_cop_w_right is not None:
                cop_w_shifts.append(abs(reading.right_features.cop_width - self._ref_cop_w_right))
        max_cop_shift = max(cop_shifts) if cop_shifts else 0.0
        max_cop_w_shift = max(cop_w_shifts) if cop_w_shifts else 0.0

        drop_ratio = max(0.0, (self._ref_force - reading.total_force) / self._ref_force)

        reasons = []
        if max_cop_shift >= self.config.cop_shift_threshold:
            reasons.append(f"cop_shift={max_cop_shift:.2f}")
        if self.config.cop_width_shift_threshold > 0.0 and max_cop_w_shift >= self.config.cop_width_shift_threshold:
            reasons.append(f"cop_w_shift={max_cop_w_shift:.2f}")
        if drop_ratio >= self.config.force_drop_ratio_threshold:
            reasons.append(f"force_drop={drop_ratio:.0%}")

        if reasons:
            self._streak += 1
        else:
            self._streak = 0

        slipping = self._streak >= self.config.confirm_frames
        return SlipEvent(
            slipping=slipping,
            cop_shift=max_cop_shift,
            force_drop_ratio=drop_ratio,
            reason=", ".join(reasons) if slipping else "",
            cop_width_shift=max_cop_w_shift,
        )
