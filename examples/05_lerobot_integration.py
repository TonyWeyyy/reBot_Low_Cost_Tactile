#!/usr/bin/env python3
"""Example 05: Integration with HuggingFace LeRobot (`rebot_lerobot` / `RebotB601RSFollower`).

Demonstrates:
  1. Wrapping a `RebotB601RSFollower`-compatible robot with `TactileRobotWrapper`
  2. Verifying exact `observation_features` & `get_observation()` schema compatibility
     with LeRobot's `hw_to_dataset_features()` (`observation.state` + optional `observation.images.tactile`)
  3. Real-time anti-crush safety clamp inside `send_action()` respecting `RebotB601RSFollower`'s
     `gripper.pos in [-270°, 0°]` sign convention (0° = closed, -270° = open)

Run directly offline (no hardware or lerobot install required):
    python3 examples/05_lerobot_integration.py
"""

from __future__ import annotations

import numpy as np

from rebot_tactile import (
    DualTactileReader,
    LeRobotTactileAdapter,
    LeRobotTactileConfig,
    MockSEN0705Sensor,
    TactileRobotWrapper,
)


class _MockRebotB601RSFollower:
    """Minimal mock reproducing `RebotB601RSFollower` public interface from `lerobot_latest`."""

    name = "rebot_b601_rs_follower"
    _joints = (
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_yaw",
        "wrist_roll",
        "gripper",
    )

    def __init__(self) -> None:
        self._connected = False
        self._pos = {j: 0.0 for j in self._joints}
        self._pos["gripper"] = -120.0  # -270° = open, 0° = closed

    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def is_calibrated(self) -> bool:
        return True

    @property
    def observation_features(self) -> dict:
        feats = {f"{j}.pos": float for j in self._joints}
        feats["wrist_cam"] = (480, 640, 3)
        return feats

    @property
    def action_features(self) -> dict:
        return {f"{j}.pos": float for j in self._joints}

    def connect(self, calibrate: bool = True) -> None:
        del calibrate
        self._connected = True

    def disconnect(self) -> None:
        self._connected = False

    def get_observation(self) -> dict:
        obs = {f"{j}.pos": self._pos[j] for j in self._joints}
        obs["wrist_cam"] = np.zeros((480, 640, 3), dtype=np.uint8)
        return obs

    def send_action(self, action: dict) -> dict:
        sent = {}
        for k, v in action.items():
            j = k.removesuffix(".pos")
            if j in self._pos:
                self._pos[j] = float(v)
                sent[k] = float(v)
        return sent


def main() -> None:
    # 1. Configure tactile adapter (summary=11 floats in observation.state + optional RGB heatmap)
    tcfg = LeRobotTactileConfig(
        left_port="/dev/tactile_left",
        right_port="/dev/tactile_right",
        feature_mode="summary",           # "summary" (11d) | "raw64" (64d) | "both" (75d)
        include_image=True,               # Also emits `tactile` (48, 96, 3) uint8 RGB
        safety_max_peak_taxel=1200.0,     # Anti-crush clamp during policy rollout / teleop
        gripper_close_increases_pos=True, # B601-RS: -270° open -> 0° closed
        mock=True,
    )

    left_s = MockSEN0705Sensor("left", noise_std=0.5)
    right_s = MockSEN0705Sensor("right", noise_std=0.5)
    reader = DualTactileReader(left=left_s, right=right_s, sample_rate_hz=50.0)
    adapter = LeRobotTactileAdapter(tcfg, reader=reader)

    # 2. Wrap `RebotB601RSFollower` transparently with zero edits to core LeRobot files
    base_robot = _MockRebotB601RSFollower()
    robot = TactileRobotWrapper(base_robot, adapter)

    print("Observation features (works even before connect(), per LeRobot Robot spec):")
    scalar_keys = [k for k, v in robot.observation_features.items() if v is float]
    img_keys = {k: v for k, v in robot.observation_features.items() if isinstance(v, tuple)}
    print(f"  observation.state dims ({len(scalar_keys)}): {scalar_keys[:9]} ... (+{max(0, len(scalar_keys)-9)} more)")
    print(f"  observation.images: {img_keys}")

    with robot:
        # Simulate grasping a fragile cup
        left_s.set_contact(1400.0, cop_width=1.5, cop_length=3.0)
        right_s.set_contact(1350.0, cop_width=1.5, cop_length=3.2)
        reader.wait_next(timeout=0.3)

        obs = robot.get_observation()
        print(
            f"\nLive observation: gripper.pos={obs['gripper.pos']:.1f}° | "
            f"left_sum={obs['tactile_left.force_sum']:.3f} | "
            f"right_sum={obs['tactile_right.force_sum']:.3f} | "
            f"tactile_img={obs['tactile'].shape} {obs['tactile'].dtype}"
        )

        # Simulate an aggressive policy trying to over-squeeze a fragile object
        left_s.set_contact(5000.0, cop_width=1.5, cop_length=3.0, sigma_w=0.5, sigma_l=0.6)
        reader.wait_next(timeout=0.3)
        obs = robot.get_observation()
        sent_close = robot.send_action({"gripper.pos": -20.0})  # Wants to close further (-120 -> -20)
        sent_open = robot.send_action({"gripper.pos": -200.0})  # Opening (-120 -> -200) is always allowed!
        print(
            f"Anti-crush safety guard: peak={reader.read_latest().peak_taxel:.0f} >= 1200 -> "
            f"close cmd -20° clamped to {sent_close['gripper.pos']:.1f}°, "
            f"open cmd -200° allowed -> {sent_open['gripper.pos']:.1f}°"
        )

    print("\nDone! Ready for integration with `lerobot_latest` (`RebotB601RSFollower`).")


if __name__ == "__main__":
    main()
