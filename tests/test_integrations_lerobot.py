"""Tests for `rebot_tactile.integrations.lerobot` (strictly aligned with `lerobot_latest`)."""

from __future__ import annotations

import numpy as np
import pytest

from rebot_tactile import (
    DualTactileReader,
    LeRobotTactileAdapter,
    LeRobotTactileConfig,
    MockSEN0705Sensor,
    TactileRobotWrapper,
)


def _simulate_lerobot_hw_to_dataset_features(hw_features: dict, prefix: str = "observation") -> dict:
    """Exact mirror of `lerobot_latest/src/lerobot/utils/feature_utils.py::hw_to_dataset_features`."""
    features = {}
    joint_fts = {k: v for k, v in hw_features.items() if v is float}
    cam_fts = {k: v for k, v in hw_features.items() if isinstance(v, tuple)}
    if joint_fts:
        features[f"{prefix}.state"] = {
            "dtype": "float32",
            "shape": (len(joint_fts),),
            "names": list(joint_fts),
        }
    for key, shape in cam_fts.items():
        if not (len(shape) == 3 and shape[2] in (1, 3)):
            raise ValueError(f"Invalid image shape for {key}: {shape}")
        features[f"{prefix}.images.{key}"] = {
            "dtype": "video",
            "shape": shape,
            "names": ["height", "width", "channels"],
        }
    return features


def _simulate_lerobot_build_frame(ds_features: dict, values: dict, prefix: str = "observation") -> dict:
    """Exact mirror of `lerobot_latest/src/lerobot/utils/feature_utils.py::build_dataset_frame`."""
    frame = {}
    for key, ft in ds_features.items():
        if ft["dtype"] == "float32" and len(ft["shape"]) == 1:
            frame[key] = np.array([values[name] for name in ft["names"]], dtype=np.float32)
        elif ft["dtype"] in ("image", "video"):
            frame[key] = values[key.removeprefix(f"{prefix}.images.")]
    return frame


class _StubRebotB601RSFollower:
    """Reproduces the exact `RebotB601RSFollower` interface from `lerobot_latest`."""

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
        self._pos["gripper"] = -100.0  # -270° = open, 0° = closed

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


@pytest.mark.parametrize(
    "mode,include_image,expected_state_dims",
    [
        ("summary", False, 11),
        ("raw64", False, 64),
        ("both", False, 75),
        ("summary", True, 11),
        ("none", True, 0),
    ],
)
def test_lerobot_adapter_all_feature_modes_match_dataset_schema(mode, include_image, expected_state_dims):
    cfg = LeRobotTactileConfig(
        feature_mode=mode,
        include_image=include_image,
        image_height=32,
        image_width=64,
        mock=True,
        auto_tare_on_connect=False,
    )
    adapter = LeRobotTactileAdapter(cfg)

    # observation_features must work BEFORE connect() (LeRobot Robot contract!)
    feats = adapter.observation_features
    ds_feats = _simulate_lerobot_hw_to_dataset_features(feats)
    if expected_state_dims > 0:
        assert ds_feats["observation.state"]["shape"] == (expected_state_dims,)
    else:
        assert "observation.state" not in ds_feats
    if include_image:
        assert ds_feats["observation.images.tactile"]["shape"] == (32, 64, 3)

    adapter.connect()
    try:
        obs = adapter.get_observation()
        assert set(obs.keys()) == set(feats.keys())
        frame = _simulate_lerobot_build_frame(ds_feats, obs)
        if expected_state_dims > 0:
            assert frame["observation.state"].shape == (expected_state_dims,)
            assert frame["observation.state"].dtype == np.float32
        if include_image:
            assert frame["observation.images.tactile"].shape == (32, 64, 3)
            assert frame["observation.images.tactile"].dtype == np.uint8
    finally:
        adapter.disconnect()


def test_lerobot_config_validation():
    with pytest.raises(ValueError):
        LeRobotTactileConfig(feature_mode="invalid")
    with pytest.raises(ValueError):
        LeRobotTactileConfig(feature_mode="none", include_image=False)
    with pytest.raises(ValueError):
        LeRobotTactileConfig(include_image=True, image_key="bad/name")


def test_tactile_robot_wrapper_merges_observations_and_clamps_overforce():
    l_s = MockSEN0705Sensor("left", noise_std=0.0, baseline_offset=0.0)
    r_s = MockSEN0705Sensor("right", noise_std=0.0, baseline_offset=0.0)
    reader = DualTactileReader(left=l_s, right=r_s, sample_rate_hz=80.0)
    tcfg = LeRobotTactileConfig(
        feature_mode="summary",
        include_image=True,
        auto_tare_on_connect=False,
        safety_max_peak_taxel=800.0,
        gripper_close_increases_pos=True,  # RebotB601RSFollower: -270° open -> 0° closed
    )
    adapter = LeRobotTactileAdapter(tcfg, reader=reader)
    base_robot = _StubRebotB601RSFollower()
    robot = TactileRobotWrapper(base_robot, adapter)

    # Full combined LeRobot dataset schema check: 7 joints + 11 tactile = 18 state dims + 2 image streams
    ds_feats = _simulate_lerobot_hw_to_dataset_features(robot.observation_features)
    assert ds_feats["observation.state"]["shape"] == (18,)
    assert "observation.images.wrist_cam" in ds_feats
    assert "observation.images.tactile" in ds_feats
    assert len(robot.action_features) == 7  # Actions stay untouched!

    with robot:
        assert robot.is_connected is True
        obs = robot.get_observation()
        frame = _simulate_lerobot_build_frame(ds_feats, obs)
        assert frame["observation.state"].shape == (18,)

        # Under peak limit: closing from -100° -> -60° is allowed
        sent = robot.send_action({"gripper.pos": -60.0})
        assert sent["gripper.pos"] == -60.0
        robot.get_observation()

        # Push sharp contact above safety_max_peak_taxel=800
        l_s.set_contact(3500.0, cop_width=1.5, cop_length=3.0, sigma_w=0.4, sigma_l=0.4)
        reader.wait_next(timeout=0.3)
        assert reader.read_latest().peak_taxel >= 800.0

        # Closing further (-60° -> -10°) MUST be clamped at -60°
        sent_close = robot.send_action({"gripper.pos": -10.0})
        assert sent_close["gripper.pos"] == -60.0

        # Opening (-60° -> -180°) MUST ALWAYS be allowed!
        sent_open = robot.send_action({"gripper.pos": -180.0})
        assert sent_open["gripper.pos"] == -180.0

    assert robot.is_connected is False
    assert base_robot.is_connected is False
