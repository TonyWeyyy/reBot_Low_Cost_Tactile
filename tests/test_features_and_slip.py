"""Unit tests for tactile feature extraction and slip detection."""

import numpy as np
import pytest

from rebot_tactile.features import FeatureConfig, FeatureExtractor, SlipDetector, SlipDetectorConfig
from rebot_tactile.types import DualTactileReading, TactileFrame


def _make_frame(mat: np.ndarray, ts: float = 0.0) -> TactileFrame:
    arr = np.asarray(mat, dtype=np.float32)
    return TactileFrame(raw=arr, corrected=arr, timestamp=ts, seq=1)


def test_feature_extractor_center_of_pressure():
    ext = FeatureExtractor(FeatureConfig(taxel_active_threshold=20.0, contact_force_threshold=100.0))

    mat = np.zeros((4, 8), dtype=np.float32)
    mat[1, 2] = 400.0
    mat[1, 3] = 400.0
    feat = ext.extract(_make_frame(mat))

    assert feat.total_force == pytest.approx(800.0)
    assert feat.peak_force == pytest.approx(400.0)
    assert feat.active_taxels == 2
    assert feat.cop_width == pytest.approx(1.0)
    assert feat.cop_length == pytest.approx(2.5)
    assert feat.in_contact is True


def test_dual_reading_balance_and_vector():
    ext = FeatureExtractor()
    left_mat = np.zeros((4, 8), dtype=np.float32)
    right_mat = np.zeros((4, 8), dtype=np.float32)
    left_mat[2, 4] = 1000.0
    right_mat[2, 4] = 200.0

    lf, rf = _make_frame(left_mat), _make_frame(right_mat)
    reading = DualTactileReading(
        left=lf,
        right=rf,
        left_features=ext.extract(lf),
        right_features=ext.extract(rf),
        timestamp=1.0,
    )
    assert reading.total_force == pytest.approx(1200.0)
    assert reading.contact_balance == pytest.approx((1000.0 - 200.0) / 1200.0)
    vec = reading.to_vector(normalize=True)
    assert vec.shape == (64,)
    assert vec.dtype == np.float32
    assert vec.max() == pytest.approx(1000.0 / 4095.0, rel=1e-4)


def test_slip_detector_cop_drift_and_force_drop():
    ext = FeatureExtractor()
    det = SlipDetector(
        SlipDetectorConfig(
            cop_shift_threshold=0.5,
            force_drop_ratio_threshold=0.25,
            min_reference_force=200.0,
            confirm_frames=2,
        )
    )

    # Lock steady reference at col=4, force=1000
    m0 = np.zeros((4, 8), dtype=np.float32)
    m0[1:3, 4] = 500.0
    f0 = _make_frame(m0)
    r0 = DualTactileReading(left=f0, right=None, left_features=ext.extract(f0), right_features=None, timestamp=0.0)
    det.lock_reference(r0)

    # Minor jitter -> no slip
    ev_ok = det.update(r0)
    assert ev_ok.slipping is False

    # Shift CoP by 1.0 taxel toward tip (col 4 -> col 3)
    m_slip = np.zeros((4, 8), dtype=np.float32)
    m_slip[1:3, 3] = 500.0
    f_slip = _make_frame(m_slip)
    r_slip = DualTactileReading(left=f_slip, right=None, left_features=ext.extract(f_slip), right_features=None, timestamp=0.02)

    # Frame 1 of slip -> debounced (confirm_frames=2)
    assert det.update(r_slip).slipping is False
    # Frame 2 of slip -> confirmed!
    ev2 = det.update(r_slip)
    assert ev2.slipping is True
    assert ev2.cop_shift == pytest.approx(1.0)
    assert "cop_shift" in ev2.reason
