#!/usr/bin/env python3
"""Example 02: Offline Route 1 closed-loop tactile grasp & slip-suppression simulation."""

from rebot_tactile import (
    DualTactileReader,
    GraspConfig,
    GraspPreset,
    MockSEN0705Sensor,
    SimulatedB601Gripper,
    TactileGraspController,
)


def main() -> None:
    left = MockSEN0705Sensor("left", noise_std=1.5)
    right = MockSEN0705Sensor("right", noise_std=1.5)
    gripper = SimulatedB601Gripper(
        left_sensor=left,
        right_sensor=right,
        initial_position_mm=80.0,
        object_width_mm=44.0,  # e.g., soft paper cup
        object_stiffness_adc_per_mm=600.0,
    )

    with DualTactileReader(left=left, right=right, sample_rate_hz=50.0) as reader:
        controller = TactileGraspController(
            reader=reader,
            gripper=gripper,
            config=GraspConfig.from_preset(GraspPreset.FRAGILE),
            on_state_change=lambda st, r: print(
                f"State -> {st.value:14s} | pos={gripper.get_state().position_mm:5.2f}mm | "
                f"F_total={r.total_force:6.1f} | peak={r.peak_taxel:5.1f}"
            ),
        )

        # Stage 1 -> 3: Approach -> Touch/Align -> Force Regulate -> Holding
        result = controller.grasp()
        print(f"\nGrasp finished: success={result.success}, reason='{result.reason}'")

        if result.success:
            # Stage 4: Inject slip during lifting and let controller recover automatically
            print("\nInjecting slip during lift...")
            gripper.inject_slip(cop_length_shift=0.9, force_scale=0.68)
            recoveries = controller.hold_and_prevent_slip(
                duration_s=0.4,
                on_slip=lambda ev, _: print(
                    f"  Slip caught ({ev.reason}) -> micro-tightened to {gripper.get_state().position_mm:.2f}mm"
                ),
            )
            print(f"Total slip recoveries: {recoveries}")
            controller.release(open_position_mm=80.0)


if __name__ == "__main__":
    main()
