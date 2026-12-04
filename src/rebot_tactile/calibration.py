"""Per-finger gain balancing and physical force (N / g) calibration utilities for SEN0705."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

import numpy as np

GRAVITY_MPS2 = 9.80665


def compute_balance_gains(
    left_adc: float,
    right_adc: float,
    *,
    min_gain: float = 0.4,
    max_gain: float = 2.5,
) -> Tuple[float, float]:
    """Compute symmetric left/right gain multipliers from an equal-force pinch measurement.

    Uses the geometric mean ``sqrt(L * R)`` as the common target so the combined total-force
    scale stays close to uncalibrated thresholds while equalizing left/right sensitivity.
    """
    fl = float(left_adc)
    fr = float(right_adc)
    if fl <= 1e-3 or fr <= 1e-3:
        raise ValueError(f"Both left ({fl}) and right ({fr}) readings must be positive to balance gains.")
    target = math.sqrt(fl * fr)
    g_left = float(np.clip(target / fl, min_gain, max_gain))
    g_right = float(np.clip(target / fr, min_gain, max_gain))
    return g_left, g_right


@dataclass(frozen=True)
class ForceCalibrationPoint:
    """Single paired calibration sample mapping corrected finger ADC sum to physical force (N)."""

    adc_sum: float
    force_n: float

    @classmethod
    def from_grams(cls, adc_sum: float, grams: float) -> "ForceCalibrationPoint":
        return cls(adc_sum=float(adc_sum), force_n=(float(grams) / 1000.0) * GRAVITY_MPS2)


@dataclass
class ForceCalibrationCurve:
    """Monotonic piecewise-linear calibration mapping finger ADC sum <-> physical force (N).

    Always anchors ``(0.0, 0.0)`` and extrapolates linearly above the highest calibration point
    using the top segment slope (or overall slope when only 1 non-zero point is given).
    """

    points: List[Tuple[float, float]] = field(default_factory=list)

    def __post_init__(self) -> None:
        cleaned: List[Tuple[float, float]] = []
        for pt in self.points:
            if isinstance(pt, ForceCalibrationPoint):
                adc, fn = float(pt.adc_sum), float(pt.force_n)
            else:
                adc, fn = float(pt[0]), float(pt[1])
            if adc < 0.0 or fn < 0.0:
                raise ValueError(f"Calibration points must be non-negative, got ({adc}, {fn})")
            if adc > 0.0 or fn > 0.0:
                cleaned.append((adc, fn))
        cleaned.sort(key=lambda item: item[0])

        # Enforce strict monotonicity in ADC by averaging duplicate/close ADC samples
        merged: List[Tuple[float, float]] = []
        for adc, fn in cleaned:
            if merged and abs(adc - merged[-1][0]) < 1e-6:
                prev_adc, prev_fn = merged[-1]
                merged[-1] = (prev_adc, 0.5 * (prev_fn + fn))
            else:
                # Ensure force is non-decreasing with ADC
                if merged and fn < merged[-1][1]:
                    fn = merged[-1][1]
                merged.append((adc, fn))
        self.points = merged

    @property
    def is_valid(self) -> bool:
        return bool(self.points) and any(adc > 0.0 and fn > 0.0 for adc, fn in self.points)

    @classmethod
    def from_grams_points(cls, pairs: Sequence[Tuple[float, float]]) -> "ForceCalibrationCurve":
        """Build a curve from ``[(adc_sum, mass_grams), ...]`` measurements."""
        pts = [(float(adc), (float(g) / 1000.0) * GRAVITY_MPS2) for adc, g in pairs]
        return cls(points=pts)

    def _anchored_arrays(self) -> Tuple[np.ndarray, np.ndarray]:
        adcs = [0.0] + [p[0] for p in self.points]
        forces = [0.0] + [p[1] for p in self.points]
        return np.asarray(adcs, dtype=np.float64), np.asarray(forces, dtype=np.float64)

    def adc_to_newtons(self, adc_sum: float) -> Optional[float]:
        """Convert a corrected single-finger ADC sum into estimated Newtons."""
        if not self.is_valid:
            return None
        val = max(0.0, float(adc_sum))
        if val <= 0.0:
            return 0.0
        xs, ys = self._anchored_arrays()
        if val <= xs[-1]:
            return float(np.interp(val, xs, ys))
        # Linear extrapolation using the top segment slope
        dx = xs[-1] - xs[-2]
        dy = ys[-1] - ys[-2]
        slope = (dy / dx) if dx > 1e-6 else (ys[-1] / max(xs[-1], 1e-6))
        return float(ys[-1] + max(0.0, slope) * (val - xs[-1]))

    def adc_to_grams(self, adc_sum: float) -> Optional[float]:
        fn = self.adc_to_newtons(adc_sum)
        return None if fn is None else (fn / GRAVITY_MPS2) * 1000.0

    def newtons_to_adc(self, force_n: float) -> Optional[float]:
        """Invert the curve: convert a desired physical force (N) into ADC sum."""
        if not self.is_valid:
            return None
        target = max(0.0, float(force_n))
        if target <= 0.0:
            return 0.0
        xs, ys = self._anchored_arrays()
        if target <= ys[-1]:
            return float(np.interp(target, ys, xs))
        dx = xs[-1] - xs[-2]
        dy = ys[-1] - ys[-2]
        inv_slope = (dx / dy) if dy > 1e-6 else (xs[-1] / max(ys[-1], 1e-6))
        return float(xs[-1] + max(0.0, inv_slope) * (target - ys[-1]))

    def to_dict(self) -> Dict[str, Any]:
        return {"points": [[round(a, 2), round(f, 4)] for a, f in self.points]}

    @classmethod
    def from_dict(cls, data: Optional[Mapping[str, Any]]) -> Optional["ForceCalibrationCurve"]:
        if not data:
            return None
        raw_pts = data.get("points")
        if not raw_pts:
            return None
        pts = [(float(item[0]), float(item[1])) for item in raw_pts if len(item) >= 2]
        curve = cls(points=pts)
        return curve if curve.is_valid else None


@dataclass
class TactileCalibration:
    """Bundled per-finger sensitivity gains and optional physical force (N) curves."""

    left_gain: float = 1.0
    right_gain: float = 1.0
    left_curve: Optional[ForceCalibrationCurve] = None
    right_curve: Optional[ForceCalibrationCurve] = None
    calibrated_at: Optional[str] = None
    notes: str = ""

    def __post_init__(self) -> None:
        self.left_gain = float(self.left_gain)
        self.right_gain = float(self.right_gain)
        if self.left_gain <= 0.0 or self.right_gain <= 0.0:
            raise ValueError("Calibration gains must be strictly positive.")

    @property
    def has_force_curves(self) -> bool:
        return bool(
            (self.left_curve is not None and self.left_curve.is_valid)
            or (self.right_curve is not None and self.right_curve.is_valid)
        )

    def estimate_left_newtons(self, left_adc_sum: float) -> Optional[float]:
        curve = self.left_curve if (self.left_curve and self.left_curve.is_valid) else self.right_curve
        return curve.adc_to_newtons(left_adc_sum) if (curve and curve.is_valid) else None

    def estimate_right_newtons(self, right_adc_sum: float) -> Optional[float]:
        curve = self.right_curve if (self.right_curve and self.right_curve.is_valid) else self.left_curve
        return curve.adc_to_newtons(right_adc_sum) if (curve and curve.is_valid) else None

    def estimate_total_newtons(
        self,
        left_adc_sum: Optional[float] = None,
        right_adc_sum: Optional[float] = None,
    ) -> Optional[float]:
        """Estimate combined normal force (N) across active fingers if calibrated."""
        if not self.has_force_curves:
            return None
        total = 0.0
        any_val = False
        if left_adc_sum is not None:
            fn = self.estimate_left_newtons(left_adc_sum)
            if fn is not None:
                total += fn
                any_val = True
        if right_adc_sum is not None:
            fn = self.estimate_right_newtons(right_adc_sum)
            if fn is not None:
                total += fn
                any_val = True
        return total if any_val else None

    def to_dict(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {
            "left_gain": round(self.left_gain, 4),
            "right_gain": round(self.right_gain, 4),
        }
        if self.left_curve is not None and self.left_curve.is_valid:
            out["left_curve"] = self.left_curve.to_dict()
        if self.right_curve is not None and self.right_curve.is_valid:
            out["right_curve"] = self.right_curve.to_dict()
        if self.calibrated_at:
            out["calibrated_at"] = self.calibrated_at
        if self.notes:
            out["notes"] = self.notes
        return out

    @classmethod
    def from_dict(cls, data: Optional[Mapping[str, Any]]) -> "TactileCalibration":
        if not data:
            return cls()
        # Accept either {"left_curve": {"points": ...}} or shorthand {"shared_curve": ...}
        shared = ForceCalibrationCurve.from_dict(data.get("shared_curve"))
        left_c = ForceCalibrationCurve.from_dict(data.get("left_curve")) or shared
        right_c = ForceCalibrationCurve.from_dict(data.get("right_curve")) or shared
        return cls(
            left_gain=float(data.get("left_gain", 1.0)),
            right_gain=float(data.get("right_gain", 1.0)),
            left_curve=left_c,
            right_curve=right_c,
            calibrated_at=data.get("calibrated_at"),
            notes=str(data.get("notes", "")),
        )


def interpolate_six_level_targets(
    fragile_force: float,
    standard_force: float,
    firm_force: float,
    *,
    fragile_peak: float = 140.0,
    standard_peak: float = 750.0,
    firm_peak: float = 1200.0,
) -> Dict[str, Dict[str, float]]:
    """Interpolate a complete 6-level preset table from 3 anchor measurements (fragile/standard/firm).

    Uses log-space interpolation between anchors so force steps feel physically uniform across
    two orders of magnitude (from ultra-fragile ~150 ADC to firm ~8000+ ADC).
    """
    f_frag = max(80.0, float(fragile_force))
    f_std = max(f_frag * 1.6, float(standard_force))
    f_firm = max(f_std * 1.6, float(firm_force))

    p_frag = max(60.0, float(fragile_peak))
    p_std = max(p_frag * 1.4, float(standard_peak))
    p_firm = max(p_std * 1.2, float(firm_peak))

    def _geom(a: float, b: float) -> float:
        return math.sqrt(a * b)

    def _r10(v: float) -> float:
        return float(max(20.0, round(v / 10.0) * 10.0))

    ultra_f = _r10(f_frag * 0.62)
    soft_f = _r10(_geom(f_frag, f_std))
    heavy_f = _r10(_geom(f_std, f_firm))

    ultra_p = _r10(p_frag * 0.68)
    soft_p = _r10(_geom(p_frag, p_std))
    heavy_p = _r10(_geom(p_std, p_firm))

    return {
        "ultra_fragile": {
            "target_force": ultra_f,
            "max_peak_taxel": ultra_p,
            "max_hold_force": _r10(ultra_f * 1.9),
        },
        "fragile": {
            "target_force": _r10(f_frag),
            "max_peak_taxel": _r10(p_frag),
            "max_hold_force": _r10(f_frag * 1.9),
        },
        "soft": {
            "target_force": soft_f,
            "max_peak_taxel": soft_p,
            "max_hold_force": _r10(soft_f * 2.1),
        },
        "standard": {
            "target_force": _r10(f_std),
            "max_peak_taxel": _r10(p_std),
            "max_hold_force": _r10(f_std * 2.5),
        },
        "heavy": {
            "target_force": heavy_f,
            "max_peak_taxel": heavy_p,
            "max_hold_force": _r10(heavy_f * 2.1),
        },
        "firm": {
            "target_force": _r10(f_firm),
            "max_peak_taxel": _r10(p_firm),
            "max_hold_force": _r10(f_firm * 1.9),
        },
    }
