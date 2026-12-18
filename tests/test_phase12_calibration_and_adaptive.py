"""Tests for Phase 1+2: gain balancing, physical force curves, 6-level bidirectional control & test-lift."""

from __future__ import annotations

import subprocess
import sys
import time
from pathlib import Path

import pytest

from rebot_tactile import (
    DualTactileReader,
    ForceCalibrationCurve,
    GraspConfig,
    GraspPreset,
    GraspState,
    MockSEN0705Sensor,
    SimulatedB601Gripper,
    SlipDetector,
    SlipDetectorConfig,
    TactileCalibration,
    TactileGraspController,
    TactileSystemConfig,
    TestLiftConfig,
    classify_stiffness,
    compute_balance_gains,
    interpolate_six_level_targets,
)


def test_balance_gains_equalize_asymmetric_fingers_in_reader():
    g_l, g_r = compute_balance_gains(1000.0, 1600.0)
    assert g_l > 1.0
    assert g_r < 1.0
    assert abs(1000.0 * g_l - 1600.0 * g_r) < 1e-4

    left = MockSEN0705Sensor("left", baseline_offset=0.0, noise_std=0.0)
    right = MockSEN0705Sensor("right", baseline_offset=0.0, noise_std=0.0)
    left.set_contact(1000.0)
    right.set_contact(1600.0)

    with DualTactileReader(left=left, right=right, sample_rate_hz=100.0) as reader:
        r_raw = reader.wait_next(timeout=0.5)
        assert abs(r_raw.contact_balance) > 0.20

        reader.set_gains(g_l, g_r)
        r_bal = reader.wait_next(timeout=0.5)
        assert abs(r_bal.contact_balance) < 0.02


def test_force_calibration_curve_roundtrip_and_reader_newtons():
    curve = ForceCalibrationCurve.from_grams_points([(300.0, 100.0), (1200.0, 500.0), (3000.0, 1500.0)])
    assert curve.is_valid
    f_mid = curve.adc_to_newtons(750.0)
    assert f_mid is not None and f_mid > 0.0
    adc_back = curve.newtons_to_adc(f_mid)
    assert adc_back is not None and abs(adc_back - 750.0) < 1.0

    cal = TactileCalibration(left_gain=1.0, right_gain=1.0, left_curve=curve, right_curve=curve)
    restored = TactileCalibration.from_dict(cal.to_dict())
    assert restored.has_force_curves
    assert abs(restored.estimate_total_newtons(300.0, 300.0) - cal.estimate_total_newtons(300.0, 300.0)) < 1e-3

    left = MockSEN0705Sensor("left", baseline_offset=0.0, noise_std=0.0)
    right = MockSEN0705Sensor("right", baseline_offset=0.0, noise_std=0.0)
    left.set_contact(300.0)
    right.set_contact(300.0)
    with DualTactileReader(left=left, right=right, sample_rate_hz=100.0, calibration=cal) as reader:
        rd = reader.wait_next(timeout=0.5)
        assert rd.total_force_n is not None
        assert abs(rd.total_force_n - 2.0 * (0.1 * 9.80665)) < 0.05


def test_six_level_preset_ladder_and_interpolation():
    ladder = GraspPreset.ordered()
    assert len(ladder) == 6
    targets = [GraspConfig.from_preset(p).target_force for p in ladder]
    assert targets == sorted(targets)
    assert GraspPreset.ULTRA_FRAGILE.level == 1
    assert GraspPreset.FIRM.level == 6
    assert GraspPreset.FRAGILE.next_level() == GraspPreset.SOFT
    assert GraspPreset.SOFT.prev_level() == GraspPreset.FRAGILE
    assert GraspPreset.from_level(4) == GraspPreset.STANDARD

    interp = interpolate_six_level_targets(260.0, 2100.0, 7500.0)
    assert list(interp.keys()) == [p.value for p in ladder]
    interp_targets = [interp[p.value]["target_force"] for p in ladder]
    assert interp_targets == sorted(interp_targets)


def test_bidirectional_overshoot_release_and_stiffness_estimation():
    # Very stiff object where initial approach step overshoots fragile target -> should micro-release
    left = MockSEN0705Sensor("left", baseline_offset=0.0, noise_std=0.0)
    right = MockSEN0705Sensor("right", baseline_offset=0.0, noise_std=0.0)
    gripper = SimulatedB601Gripper(
        left_sensor=left,
        right_sensor=right,
        initial_position_mm=60.0,
        object_width_mm=43.0,
        object_stiffness_adc_per_mm=1800.0,  # rigid object -> sharp force spike on touch
        object_torque_nm_per_mm=0.25,
    )
    cfg = GraspConfig.from_preset(GraspPreset.FRAGILE)
    cfg.approach_step_mm = 2.0  # deliberately coarse approach to trigger overshoot
    cfg.overshoot_ratio = 0.20
    cfg.enable_bidirectional = True
    cfg.auto_tare = False

    with DualTactileReader(left=left, right=right, sample_rate_hz=100.0) as reader:
        ctrl = TactileGraspController(reader, gripper, cfg)
        res = ctrl.grasp()

    assert res.success
    assert res.overshoot_releases >= 1
    assert res.final_state == GraspState.HOLDING

    # Soft vs rigid stiffness classification check
    assert classify_stiffness(120.0) == "very_soft"
    assert classify_stiffness(350.0) == "soft"
    assert classify_stiffness(900.0) == "medium"
    assert classify_stiffness(2200.0) == "rigid"

    # Measure online stiffness on a soft sponge vs medium block
    for stiff_val, expected_cls in [(140.0, "very_soft"), (900.0, "medium")]:
        ls = MockSEN0705Sensor("left", baseline_offset=0.0, noise_std=0.0)
        rs = MockSEN0705Sensor("right", baseline_offset=0.0, noise_std=0.0)
        g = SimulatedB601Gripper(
            left_sensor=ls,
            right_sensor=rs,
            initial_position_mm=55.0,
            object_width_mm=40.0,
            object_stiffness_adc_per_mm=stiff_val,
            object_torque_nm_per_mm=0.1,
        )
        scfg = GraspConfig.from_preset(GraspPreset.SOFT)
        scfg.auto_tare = False
        scfg.approach_step_mm = 0.8
        with DualTactileReader(left=ls, right=rs, sample_rate_hz=100.0) as rd:
            r = TactileGraspController(rd, g, scfg).grasp()
        assert r.success
        assert r.estimated_stiffness_adc_per_mm is not None
        assert r.stiffness_class == expected_cls


def test_slip_detector_catches_rotational_width_cop_shift():
    left = MockSEN0705Sensor("left", baseline_offset=0.0, noise_std=0.0)
    right = MockSEN0705Sensor("right", baseline_offset=0.0, noise_std=0.0)
    left.set_contact(900.0, cop_width=1.5, cop_length=3.0)
    right.set_contact(900.0, cop_width=1.5, cop_length=3.0)

    det = SlipDetector(SlipDetectorConfig(cop_width_shift_threshold=0.45, confirm_frames=2))
    with DualTactileReader(left=left, right=right, sample_rate_hz=100.0) as reader:
        det.lock_reference(reader.wait_next(timeout=0.5))
        # Shift ONLY width-axis CoP (rotational twist) while keeping force & length CoP fixed
        left.set_contact(900.0, cop_width=2.25, cop_length=3.0)
        right.set_contact(900.0, cop_width=2.25, cop_length=3.0)
        ev1 = det.update(reader.wait_next(timeout=0.5))
        ev2 = det.update(reader.wait_next(timeout=0.5))
        assert not ev1.slipping
        assert ev2.slipping
        assert ev2.cop_width_shift >= 0.45
        assert "cop_w_shift" in ev2.reason


def test_test_lift_detects_slip_and_escalates_preset_automatically():
    left = MockSEN0705Sensor("left", baseline_offset=0.0, noise_std=0.0)
    right = MockSEN0705Sensor("right", baseline_offset=0.0, noise_std=0.0)
    gripper = SimulatedB601Gripper(
        left_sensor=left,
        right_sensor=right,
        initial_position_mm=60.0,
        object_width_mm=42.0,
        object_stiffness_adc_per_mm=600.0,
        object_torque_nm_per_mm=0.2,
    )
    cfg = GraspConfig.from_preset(GraspPreset.FRAGILE)
    cfg.auto_tare = False

    with DualTactileReader(left=left, right=right, sample_rate_hz=100.0) as reader:
        ctrl = TactileGraspController(reader, gripper, cfg)
        grasp_res = ctrl.grasp()
        assert grasp_res.success
        assert ctrl.config.preset_name == "fragile"

        escalations_seen = []

        def _lift_with_slip() -> bool:
            time.sleep(0.03)
            # Simulate heavy bottle beginning to slip as soon as it lifts off table
            gripper.inject_slip(cop_length_shift=0.95, force_scale=0.62)
            time.sleep(0.08)
            return True

        tl_res = ctrl.test_lift_and_adapt(
            _lift_with_slip,
            config=TestLiftConfig(
                enabled=True,
                hold_observe_s=0.12,
                max_escalations=3,
                escalate_by_preset=True,
            ),
            on_escalate=lambda idx, detail, _rd: escalations_seen.append((idx, detail)),
        )

    assert tl_res.success
    assert tl_res.slipped
    assert tl_res.escalations >= 1
    assert len(escalations_seen) == tl_res.escalations
    assert tl_res.final_preset in ("soft", "standard", "heavy", "firm")
    assert tl_res.final_force > grasp_res.final_force


def test_system_config_loads_gains_calibration_and_test_lift():
    cfg = TactileSystemConfig.from_dict(
        {
            "tactile": {
                "enabled": True,
                "mock": True,
                "preset": "soft",
                "left_gain": 1.15,
                "right_gain": 0.87,
                "force_calibration": {"shared_curve": {"points": [[300.0, 1.0], [1500.0, 5.0]]}},
                "test_lift": {"enabled": True, "lift_distance_m": 0.025, "max_escalations": 2},
            }
        }
    )
    gcfg = cfg.build_grasp_config()
    assert gcfg.preset_name == "soft"
    assert gcfg.target_force == 1550.0
    cal = cfg.build_calibration()
    assert cal.left_gain == pytest.approx(1.15)
    assert cal.right_gain == pytest.approx(0.87)
    assert cal.has_force_curves
    tl = cfg.build_test_lift_config()
    assert tl.enabled is True
    assert tl.lift_distance_m == pytest.approx(0.025)
    assert tl.max_escalations == 2


def test_calibration_wizard_mock_end_to_end(tmp_path: Path):
    script = Path(__file__).resolve().parents[1] / "examples" / "07_calibrate_thresholds.py"
    out_json = tmp_path / "cal_report.json"
    proc = subprocess.run(
        [sys.executable, str(script), "--mock", "--out", str(out_json)],
        capture_output=True,
        text=True,
        check=True,
        timeout=30,
    )
    assert "6 步标定全部完成" in proc.stdout
    assert out_json.is_file()
    import json

    data = json.loads(out_json.read_text(encoding="utf-8"))
    assert "gain_balance" in data
    assert abs(data["gain_balance"]["balance_after"]) < 0.05
    assert "force_calibration" in data
    assert "recommended_six_levels" in data
    assert len(data["recommended_six_levels"]) == 6
    assert "slip_test" in data
    assert data["slip_test"]["default_triggered"] is True


def test_step_hold_mid_air_slip_auto_escalates_preset():
    """Mid-air slip during Retreat/Return ready auto-escalates fragile -> soft to prevent drops."""
    left = MockSEN0705Sensor("left", baseline_offset=0.0, noise_std=0.0)
    right = MockSEN0705Sensor("right", baseline_offset=0.0, noise_std=0.0)
    gripper = SimulatedB601Gripper(
        left_sensor=left,
        right_sensor=right,
        initial_position_mm=60.0,
        object_width_mm=42.0,
        object_stiffness_adc_per_mm=600.0,
        object_torque_nm_per_mm=0.2,
    )
    cfg = GraspConfig.from_preset(GraspPreset.FRAGILE)
    cfg.auto_tare = False
    cfg.allow_slip_escalation = True
    cfg.max_slip_escalations = 2

    with DualTactileReader(left=left, right=right, sample_rate_hz=100.0) as reader:
        ctrl = TactileGraspController(reader, gripper, cfg)
        res = ctrl.grasp()
        assert res.success
        assert ctrl.config.preset_name == "fragile"
        pos_before = gripper.get_state().position_mm

        # Simulate repeated mid-air slip events (e.g. heavy cup tilting during Return ready)
        # SlipDetector requires confirm_frames=2 consecutive frames per slip confirmation.
        escalated_any = False
        for i in range(4):
            gripper.inject_slip(cop_length_shift=0.9 + 0.1 * i, force_scale=0.62)
            time.sleep(0.025)
            for _ in range(2):
                ctrl.step_hold()
                if ctrl.last_slip_escalated:
                    escalated_any = True

        assert escalated_any is True
        assert ctrl.slip_escalations >= 1
        assert ctrl.config.preset_name in ("soft", "standard")
        assert ctrl.slip_recoveries >= 3
        assert gripper.get_state().position_mm < pos_before - 0.3
