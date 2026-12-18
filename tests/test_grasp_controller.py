"""Integration tests for Route 1 closed-loop tactile grasping controller."""

import time
import pytest

from rebot_tactile import (
    CallbackGripperAdapter,
    DualTactileReader,
    GraspConfig,
    GraspPreset,
    GraspState,
    GripperState,
    MockSEN0705Sensor,
    SimulatedB601Gripper,
    TactileGraspController,
)


def _fast_config(preset: GraspPreset = GraspPreset.STANDARD, **overrides) -> GraspConfig:
    cfg = GraspConfig.from_preset(preset)
    cfg.control_hz = 200.0
    cfg.settle_frames = 2
    for k, v in overrides.items():
        setattr(cfg, k, v)
    return cfg


def test_fragile_grasp_stops_softly_and_prevents_slip():
    left = MockSEN0705Sensor("left", noise_std=0.5, seed=10)
    right = MockSEN0705Sensor("right", noise_std=0.5, seed=11)
    gripper = SimulatedB601Gripper(
        left_sensor=left,
        right_sensor=right,
        initial_position_mm=80.0,
        object_width_mm=44.0,
        object_stiffness_adc_per_mm=600.0,
    )

    states_seen = []
    with DualTactileReader(left=left, right=right, sample_rate_hz=200.0) as reader:
        ctrl = TactileGraspController(
            reader=reader,
            gripper=gripper,
            config=_fast_config(GraspPreset.FRAGILE),
            on_state_change=lambda st, _: states_seen.append(st),
        )
        res = ctrl.grasp(record_history=True)
        assert res.success is True
        assert res.final_state == GraspState.HOLDING
        assert GraspState.APPROACH in states_seen
        assert GraspState.TOUCH_ALIGN in states_seen
        assert GraspState.FORCE_REGULATE in states_seen
        # Fragile calibrated target_force=510 -> should stop gently well below firm force!
        assert 220.0 <= res.final_force <= 800.0
        assert res.final_position_mm > 40.0  # Didn't crush the 44mm cup!
        assert len(res.history) > 5

        # Inject slip during lift and verify automatic re-tightening recovery
        pos_before_slip = gripper.get_state().position_mm
        gripper.inject_slip(cop_length_shift=0.95, force_scale=0.65)
        time.sleep(0.02)
        recoveries = ctrl.hold_and_prevent_slip(duration_s=0.15)
        assert recoveries >= 1
        assert gripper.get_state().position_mm < pos_before_slip

        ctrl.release(open_position_mm=80.0)
        assert ctrl.state == GraspState.RELEASED
        assert gripper.get_state().position_mm == pytest.approx(80.0)


def test_missed_empty_grasp_fails_cleanly():
    left = MockSEN0705Sensor("left", noise_std=0.5)
    right = MockSEN0705Sensor("right", noise_std=0.5)
    gripper = SimulatedB601Gripper(
        left_sensor=left,
        right_sensor=right,
        initial_position_mm=50.0,
        object_width_mm=None,  # Empty air!
    )
    with DualTactileReader(left=left, right=right, sample_rate_hz=200.0) as reader:
        ctrl = TactileGraspController(reader, gripper, _fast_config(min_position_mm=6.0))
        res = ctrl.grasp()
        assert res.success is False
        assert res.final_state == GraspState.FAILED
        assert res.final_position_mm == pytest.approx(6.0)


def test_eccentric_grasp_triggers_warning_and_hook():
    left = MockSEN0705Sensor("left", noise_std=0.0)
    right = MockSEN0705Sensor("right", noise_std=0.0)
    gripper = SimulatedB601Gripper(
        left_sensor=left,
        right_sensor=right,
        initial_position_mm=60.0,
        object_width_mm=40.0,
        eccentric_offset_mm=3.0,  # Object shifted 3mm toward left finger
    )
    eccentric_calls = []
    with DualTactileReader(left=left, right=right, sample_rate_hz=200.0) as reader:
        ctrl = TactileGraspController(
            reader,
            gripper,
            _fast_config(GraspPreset.STANDARD),
            on_eccentric=lambda bal, rd: eccentric_calls.append(bal),
        )
        res = ctrl.grasp()
        assert res.success is True
        assert res.eccentric_warning is True
        assert len(eccentric_calls) >= 1
        assert eccentric_calls[0] > 0.45  # Positive -> left finger hit first


def test_rs00_torque_limit_guard_halts_closing():
    left = MockSEN0705Sensor("left", noise_std=0.0)
    right = MockSEN0705Sensor("right", noise_std=0.0)
    gripper = SimulatedB601Gripper(
        left_sensor=left,
        right_sensor=right,
        initial_position_mm=55.0,
        object_width_mm=42.0,
        object_stiffness_adc_per_mm=200.0,   # Low tactile sensitivity
        object_torque_nm_per_mm=1.2,         # Very stiff rigid metal block -> high RS-00 torque
    )
    with DualTactileReader(left=left, right=right, sample_rate_hz=200.0) as reader:
        cfg = _fast_config(GraspPreset.FIRM, max_torque_nm=1.5, target_force=5000.0)
        ctrl = TactileGraspController(reader, gripper, cfg)
        res = ctrl.grasp()
        assert res.success is True
        assert res.torque_limited is True
        assert gripper.get_state().torque_nm <= 1.55


def test_callback_gripper_adapter_and_single_finger_mode():
    left = MockSEN0705Sensor("left", noise_std=0.0)
    sim = SimulatedB601Gripper(left_sensor=left, right_sensor=None, initial_position_mm=60.0, object_width_mm=38.0)
    adapter = CallbackGripperAdapter(
        get_state=lambda: GripperState(position_mm=sim.get_state().position_mm, torque_nm=sim.get_state().torque_nm),
        set_position=lambda pos, tq: sim.command_position(pos, max_torque_nm=tq),
    )
    with DualTactileReader(left=left, right=None, sample_rate_hz=200.0) as reader:
        cfg = _fast_config(GraspPreset.FRAGILE, target_force=500.0)
        ctrl = TactileGraspController(reader, adapter, cfg)
        res = ctrl.grasp()
        assert res.success is True
        assert res.final_state == GraspState.HOLDING
