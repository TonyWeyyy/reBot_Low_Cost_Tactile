"""Headless rendering tests for `rebot_tactile.viewer.TactileDashboardRenderer`."""

import pytest

from rebot_tactile import DualTactileReader, GraspPreset, MockSEN0705Sensor, SlipDetector
from rebot_tactile.viewer import TactileDashboardRenderer


def test_dashboard_renderer_outputs_bgr_frame():
    pytest.importorskip("cv2")
    left = MockSEN0705Sensor("left")
    right = MockSEN0705Sensor("right")
    left.connect()
    right.connect()
    left.set_contact(900.0, cop_width=1.4, cop_length=2.8)
    right.set_contact(850.0, cop_width=1.6, cop_length=3.1)

    renderer = TactileDashboardRenderer(history_len=60)
    slip_det = SlipDetector()

    with DualTactileReader(left=left, right=right, sample_rate_hz=50.0) as reader:
        r1 = reader.wait_next(timeout=1.0)
        slip_det.lock_reference(r1)
        ev1 = slip_det.update(r1)
        renderer.push_sample(r1, ev1, now=1.0)

        # Simulate slip by shifting CoP strongly along length axis
        left.set_contact(650.0, cop_width=1.4, cop_length=4.2)
        right.set_contact(600.0, cop_width=1.6, cop_length=4.3)
        r2 = reader.wait_next(timeout=1.0)
        slip_det.update(r2)
        r3 = reader.wait_next(timeout=1.0)
        ev3 = slip_det.update(r3)
        renderer.push_sample(r3, ev3, now=1.04)

        frame = renderer.render(
            r3,
            ev3,
            fps=50.0,
            healthy=True,
            locked=True,
            ref_force=slip_det._ref_force,
            ref_cop_l_left=slip_det._ref_cop_l_left,
            ref_cop_l_right=slip_det._ref_cop_l_right,
            preset=GraspPreset.FRAGILE,
            smooth=True,
            color_scale=2000.0,
            now=1.04,
        )

    assert frame.shape == (TactileDashboardRenderer.HEIGHT, TactileDashboardRenderer.WIDTH, 3)
    assert frame.dtype.name == "uint8"
    assert ev3.slipping is True
