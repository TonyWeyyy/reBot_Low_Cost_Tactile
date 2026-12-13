#!/usr/bin/env python3
"""Example 03: Template for calling `rebot_tactile` from your external B601-RS robot project.

Install this SDK into your robot environment first:
    pip install -e .   # or: pip install git+https://github.com/TonyWeyyy/reBot_Tactile.git

Then replace `_DummyB601Arm` below with your real B601-RS Python SDK / ROS 2 gripper calls.
"""

from typing import Optional

from rebot_tactile import (
    CallbackGripperAdapter,
    DualTactileReader,
    GraspConfig,
    GraspPreset,
    GripperState,
    SEN0705Sensor,
    TactileGraspController,
)


class _DummyB601Arm:
    """Replace this stub with your real reBot B601-RS arm/gripper controller instance."""

    def __init__(self) -> None:
        self._width_mm = 80.0
        self._torque_nm = 0.0

    def get_gripper_width_mm(self) -> float:
        return self._width_mm

    def get_gripper_torque_nm(self) -> float:
        return self._torque_nm

    def set_gripper_width_mm(self, width_mm: float, max_torque_nm: Optional[float] = None) -> None:
        self._width_mm = width_mm

    def nudge_lateral_mm(self, delta_y_mm: float) -> None:
        print(f"[ARM] Lateral align nudge: {delta_y_mm:+.1f} mm")

    def move_lift_step(self) -> bool:
        """Return True when arm finishes lifting."""
        return True


def run_b601_tactile_pick(
    left_port: str = "/dev/tactile_left",
    right_port: Optional[str] = "/dev/tactile_right",
    preset: GraspPreset = GraspPreset.FRAGILE,
) -> None:
    arm = _DummyB601Arm()

    # 1. Connect 1 or 2 DFRobot SEN0705 sensors (50 Hz background threads)
    left_sensor = SEN0705Sensor(port=left_port, sample_rate_hz=50, threshold=20)
    right_sensor = (
        SEN0705Sensor(port=right_port, sample_rate_hz=50, threshold=20)
        if right_port
        else None
    )

    # 2. Wrap your existing B601-RS gripper SDK into GripperInterface
    gripper = CallbackGripperAdapter(
        get_state=lambda: GripperState(
            position_mm=arm.get_gripper_width_mm(),
            torque_nm=arm.get_gripper_torque_nm(),
        ),
        set_position=lambda pos_mm, max_tq: arm.set_gripper_width_mm(pos_mm, max_torque_nm=max_tq),
    )

    # 3. Run Route 1 closed-loop tactile grasp + lift slip suppression
    with DualTactileReader(left=left_sensor, right=right_sensor, sample_rate_hz=50.0) as reader:
        controller = TactileGraspController(
            reader=reader,
            gripper=gripper,
            config=GraspConfig.from_preset(preset),
            on_eccentric=lambda bal, _: arm.nudge_lateral_mm(1.0 if bal > 0 else -1.0),
        )

        res = controller.grasp()
        if not res.success:
            print(f"Grasp failed: {res.reason}")
            controller.release()
            return

        # During arm lift, call hold_and_prevent_slip() or tick controller.step_hold() at 50 Hz
        controller.hold_and_prevent_slip(stop_condition=arm.move_lift_step)


if __name__ == "__main__":
    print("This is an integration template. Edit `_DummyB601Arm` with your B601-RS SDK and run!")
