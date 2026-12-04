#!/usr/bin/env python3
"""Example 08: v0.3.0 adaptive force-control demo (gain balance + 6-level bidirectional + test-lift).

Demonstrates the full plug-and-play v0.3.0 closed-loop stack completely offline:
  1. Left/right gain balancing (`TactileCalibration`) + physical Newton readout (`ForceCalibrationCurve`)
  2. Bidirectional closed-loop grasping with online contact stiffness estimation (`dF/dx`)
  3. Cautious micro test-lift (`test_lift_and_adapt`) detecting slip on an unexpectedly heavy object
     and automatically escalating force along the 6-level preset ladder (`fragile -> soft -> ...`)

Run directly offline (no hardware needed):
    python3 examples/08_adaptive_test_lift_demo.py
"""

from __future__ import annotations

import time

from rebot_tactile import (
    DualTactileReader,
    ForceCalibrationCurve,
    GraspConfig,
    GraspPreset,
    MockSEN0705Sensor,
    SimulatedB601Gripper,
    TactileCalibration,
    TactileGraspController,
    TestLiftConfig,
    compute_balance_gains,
)


def main() -> None:
    print("=== rebot-tactile v0.3.0: 6-Level Adaptive Force Control & Test-Lift Demo ===")

    # 1. Calibrate per-finger gain balance & optional ADC -> Newton curve
    g_left, g_right = compute_balance_gains(left_adc=820.0, right_adc=1090.0)
    force_curve = ForceCalibrationCurve.from_grams_points(
        [(250.0, 100.0), (850.0, 350.0), (1800.0, 800.0), (4000.0, 2000.0)]
    )
    calibration = TactileCalibration(
        left_gain=g_left,
        right_gain=g_right,
        left_curve=force_curve,
        right_curve=force_curve,
    )
    print(f"1) Calibration loaded: left_gain={g_left:.4f}, right_gain={g_right:.4f}")

    left = MockSEN0705Sensor("left", baseline_offset=10.0, noise_std=1.0)
    right = MockSEN0705Sensor("right", baseline_offset=12.0, noise_std=1.0)
    gripper = SimulatedB601Gripper(
        left_sensor=left,
        right_sensor=right,
        initial_position_mm=75.0,
        object_width_mm=44.0,
        object_stiffness_adc_per_mm=750.0,
        object_torque_nm_per_mm=0.25,
    )

    with DualTactileReader(
        left=left,
        right=right,
        sample_rate_hz=50.0,
        calibration=calibration,
    ) as reader:
        # 2. Start conservatively with L2 FRAGILE (e.g. opaque bottle whose weight is unknown)
        ctrl = TactileGraspController(
            reader=reader,
            gripper=gripper,
            config=GraspConfig.from_preset(GraspPreset.FRAGILE),
            on_state_change=lambda st, rd: print(
                f"   [STATE -> {st.value:14s}] F={rd.total_force:6.0f} ({rd.total_force_n or 0.0:.2f} N) "
                f"peak={rd.peak_taxel:5.0f} bal={rd.contact_balance:+.2f}"
            ),
        )

        print("\n2) Initial conservative grasp (preset=fragile)...")
        res = ctrl.grasp()
        print(
            f"   Grasp ok={res.success} | pos={res.final_position_mm:.2f}mm | "
            f"F={res.final_force:.0f} ({res.final_force_n or 0.0:.2f} N) | "
            f"stiffness={res.stiffness_class}({res.estimated_stiffness_adc_per_mm or 0.0:.0f} ADC/mm) | "
            f"releases={res.overshoot_releases}"
        )

        # 3. Cautious +2 cm test-lift: object turns out heavier than expected and slips!
        print("\n3) Running cautious +2 cm test-lift (simulating unexpected heavy bottle slip)...")

        def _micro_lift() -> bool:
            time.sleep(0.04)
            gripper.inject_slip(cop_length_shift=0.9, force_scale=0.65)
            time.sleep(0.08)
            return True

        tl_res = ctrl.test_lift_and_adapt(
            _micro_lift,
            config=TestLiftConfig(
                enabled=True,
                lift_distance_m=0.02,
                hold_observe_s=0.15,
                max_escalations=3,
                escalate_by_preset=True,
            ),
            on_escalate=lambda idx, detail, rd: print(
                f"   [ADAPT #{idx}] Slip detected -> escalating {detail} (F={rd.total_force:.0f})"
            ),
        )
        print(
            f"   Test-lift ok={tl_res.success} | slipped={tl_res.slipped} | "
            f"escalations={tl_res.escalations} | final_preset={tl_res.final_preset} | "
            f"final_F={tl_res.final_force:.0f} ({tl_res.final_force_n or 0.0:.2f} N) | "
            f"reason={tl_res.reason}"
        )

        ctrl.release()
    print("\nDone!")


if __name__ == "__main__":
    main()
