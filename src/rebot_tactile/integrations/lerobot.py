"""Integration adapters for HuggingFace LeRobot (`rebot_lerobot` / `RebotB601RSFollower`).

Strictly conforms to `lerobot.utils.feature_utils.hw_to_dataset_features()` and
`build_dataset_frame()` in `lerobot_latest`:
    - Every scalar tactile feature in `observation_features` has value type `float`,
      so LeRobot automatically packs them cleanly into `observation.state` (1D `float32`).
    - Optional visual heatmap feature has shape `(H, W, 3)` (`uint8` RGB), so LeRobot
      automatically records it as `observation.images.<image_key>` for vision-tactile
      policies (ACT, Diffusion Policy, SmolVLA, Pi0, etc.).
    - Zero blocking overhead inside `get_observation()` (O(1) snapshot from 50 Hz threads).
    - Optional real-time tactile overload guard in `TactileRobotWrapper.send_action()`
      calibrated to `RebotB601RSFollower`'s `gripper.pos in [-270°, 0°]` sign convention.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple, Union

import numpy as np

from ..reader import DualTactileReader
from ..types import DualTactileReading

logger = logging.getLogger(__name__)

_SUMMARY_KEYS: Tuple[str, ...] = (
    "tactile_left.force_sum",
    "tactile_left.force_max",
    "tactile_left.cop_w",
    "tactile_left.cop_l",
    "tactile_left.active_ratio",
    "tactile_right.force_sum",
    "tactile_right.force_max",
    "tactile_right.cop_w",
    "tactile_right.cop_l",
    "tactile_right.active_ratio",
    "tactile.balance",
)

_RAW64_KEYS: Tuple[str, ...] = tuple(
    f"tactile_{side}.r{r}_c{c}"
    for side in ("left", "right")
    for r in range(4)
    for c in range(8)
)

_VALID_FEATURE_MODES = ("summary", "raw64", "both", "none")


@dataclass
class LeRobotTactileConfig:
    """Configuration for attaching DFRobot SEN0705 tactile sensors to a LeRobot Robot."""

    left_port: Optional[str] = "/dev/tactile_left"
    right_port: Optional[str] = "/dev/tactile_right"
    left_addr: int = 1
    right_addr: int = 1
    baudrate: int = 115200
    sample_rate_hz: int = 50
    threshold: Optional[int] = 20
    left_flip_length: bool = False
    left_flip_width: bool = False
    right_flip_length: bool = False
    right_flip_width: bool = False
    left_gain: float = 1.0
    right_gain: float = 1.0
    mock: bool = False

    auto_tare_on_connect: bool = True
    tare_samples: int = 8

    # Observation schema exported into LeRobot `observation_features` / `get_observation()`:
    #   "summary" -> 11 normalized float features appended to `observation.state` (recommended default)
    #   "raw64"   -> 64 normalized float taxels appended to `observation.state`
    #   "both"    -> 75 normalized float features (`summary` + `raw64`)
    #   "none"    -> no scalar state features (use together with `include_image=True`)
    feature_mode: str = "summary"
    force_scale: float = 4095.0
    sum_force_scale: float = 8000.0

    # Optional visual tactile heatmap channel -> `observation.images.<image_key>`
    include_image: bool = False
    image_key: str = "tactile"
    image_height: int = 48
    image_width: int = 96
    image_scale: float = 2000.0

    # Optional real-time anti-crush clamp inside `TactileRobotWrapper.send_action()`
    # Note: In `RebotB601RSFollower` / `RebotB601Follower`, `gripper.pos` is in [-270°, 0°],
    # where 0° = CLOSED and -270° = OPEN (so closing INCREASES `gripper.pos`).
    safety_max_peak_taxel: Optional[float] = None
    safety_max_total_force: Optional[float] = None
    gripper_action_key: str = "gripper.pos"
    gripper_close_increases_pos: bool = True

    def __post_init__(self) -> None:
        if self.feature_mode not in _VALID_FEATURE_MODES:
            raise ValueError(
                f"Invalid feature_mode={self.feature_mode!r}; choose from {_VALID_FEATURE_MODES}"
            )
        if self.feature_mode == "none" and not self.include_image:
            raise ValueError("feature_mode='none' requires include_image=True.")
        if "/" in self.image_key:
            raise ValueError("LeRobot feature names must not contain '/'.")


class LeRobotTactileAdapter:
    """Standalone tactile observation provider compatible with LeRobot's `Robot` contract.

    Can be composed directly inside a custom `RebotB601RSFollower` subclass or wrapped via
    `TactileRobotWrapper`. Calling `observation_features` works even before `connect()`,
    as required by `lerobot.robots.Robot`.
    """

    def __init__(
        self,
        config: Optional[LeRobotTactileConfig] = None,
        reader: Optional[DualTactileReader] = None,
    ) -> None:
        self.config = config or LeRobotTactileConfig()
        self._owns_reader = reader is None
        self.reader: DualTactileReader = reader or DualTactileReader.from_ports(
            left_port=self.config.left_port,
            right_port=self.config.right_port,
            left_addr=self.config.left_addr,
            right_addr=self.config.right_addr,
            baudrate=self.config.baudrate,
            sample_rate_hz=self.config.sample_rate_hz,
            threshold=self.config.threshold,
            left_flip_length=self.config.left_flip_length,
            left_flip_width=self.config.left_flip_width,
            right_flip_length=self.config.right_flip_length,
            right_flip_width=self.config.right_flip_width,
            left_gain=self.config.left_gain,
            right_gain=self.config.right_gain,
            mock=self.config.mock,
        )

    @property
    def is_connected(self) -> bool:
        return self.reader.is_running

    @property
    def observation_features(self) -> Dict[str, Union[type, Tuple[int, int, int]]]:
        """Return LeRobot-compliant `observation_features` mapping (`float` scalars + optional `(H, W, 3)`)."""
        feats: Dict[str, Union[type, Tuple[int, int, int]]] = {}
        mode = self.config.feature_mode
        if mode in ("summary", "both"):
            for k in _SUMMARY_KEYS:
                feats[k] = float
        if mode in ("raw64", "both"):
            for k in _RAW64_KEYS:
                feats[k] = float
        if self.config.include_image:
            feats[self.config.image_key] = (
                int(self.config.image_height),
                int(self.config.image_width),
                3,
            )
        return feats

    def connect(self) -> None:
        if not self.reader.is_running:
            self.reader.start()
        if self.config.auto_tare_on_connect:
            self.reader.tare(samples=self.config.tare_samples)

    def disconnect(self) -> None:
        if self._owns_reader and self.reader.is_running:
            self.reader.stop()

    def tare(self, samples: Optional[int] = None) -> None:
        """Re-zero sensor baselines while gripper is open & unloaded (e.g. between episodes)."""
        self.reader.tare(samples=samples or self.config.tare_samples)

    def read_latest(self) -> DualTactileReading:
        return self.reader.read_latest()

    def get_observation(self) -> Dict[str, Any]:
        """Return flat dict matching `self.observation_features` with zero blocking I/O."""
        reading = self.reader.read_latest()
        obs: Dict[str, Any] = {}
        mode = self.config.feature_mode

        if mode in ("summary", "both"):
            obs.update(
                reading.to_summary_dict(
                    normalize=True,
                    force_scale=self.config.force_scale,
                    sum_force_scale=self.config.sum_force_scale,
                )
            )
        if mode in ("raw64", "both"):
            vec = reading.to_vector(normalize=True, scale=self.config.force_scale)
            for key, val in zip(_RAW64_KEYS, vec):
                obs[key] = float(val)
        if self.config.include_image:
            obs[self.config.image_key] = reading.to_heatmap_rgb(
                height=self.config.image_height,
                width=self.config.image_width,
                scale=self.config.image_scale,
            )
        return obs


class TactileRobotWrapper:
    """Zero-modification decorator wrapping any LeRobot `Robot` (e.g. `RebotB601RSFollower`).

    Transparently appends tactile features to `observation_features` and `get_observation()`,
    keeps `action_features` unchanged, manages connect/disconnect lifecycles safely (always
    calling `robot.disconnect()` including `safe_zero` first), and optionally clamps
    over-force gripper closing commands inside `send_action()`.
    """

    def __init__(
        self,
        robot: Any,
        tactile: Union[LeRobotTactileAdapter, LeRobotTactileConfig],
    ) -> None:
        self._robot = robot
        self.tactile: LeRobotTactileAdapter = (
            tactile if isinstance(tactile, LeRobotTactileAdapter) else LeRobotTactileAdapter(tactile)
        )
        self._last_gripper_pos: Optional[float] = None

    @property
    def base_robot(self) -> Any:
        return self._robot

    @property
    def observation_features(self) -> Dict[str, Any]:
        return {**self._robot.observation_features, **self.tactile.observation_features}

    @property
    def action_features(self) -> Dict[str, Any]:
        return dict(self._robot.action_features)

    @property
    def is_connected(self) -> bool:
        return bool(self._robot.is_connected and self.tactile.is_connected)

    @property
    def is_calibrated(self) -> bool:
        return bool(self._robot.is_calibrated)

    def connect(self, calibrate: bool = True) -> None:
        self._robot.connect(calibrate=calibrate)
        try:
            self.tactile.connect()
        except Exception:
            # Never leave a connected brakeless robot dangling if tactile connect fails
            if self._robot.is_connected:
                self._robot.disconnect()
            raise

    def disconnect(self) -> None:
        try:
            if self._robot.is_connected:
                self._robot.disconnect()
        finally:
            self.tactile.disconnect()

    def tare_tactile(self, samples: Optional[int] = None) -> None:
        """Zero tactile sensor baselines (ideal hook between LeRobot recording episodes)."""
        self.tactile.tare(samples=samples)

    def get_observation(self) -> Dict[str, Any]:
        obs = dict(self._robot.get_observation())
        gkey = self.tactile.config.gripper_action_key
        if gkey in obs:
            self._last_gripper_pos = float(obs[gkey])
        obs.update(self.tactile.get_observation())
        return obs

    def send_action(self, action: Dict[str, Any]) -> Dict[str, Any]:
        cfg = self.tactile.config
        gkey = cfg.gripper_action_key
        safe_action = dict(action)

        # Optional real-time anti-crush safety guard during policy rollout or teleop
        if (
            gkey in safe_action
            and self._last_gripper_pos is not None
            and self.tactile.is_connected
            and (cfg.safety_max_peak_taxel is not None or cfg.safety_max_total_force is not None)
        ):
            reading = self.tactile.read_latest()
            over_peak = (
                cfg.safety_max_peak_taxel is not None
                and reading.peak_taxel >= cfg.safety_max_peak_taxel
            )
            over_total = (
                cfg.safety_max_total_force is not None
                and reading.total_force >= cfg.safety_max_total_force
            )
            if over_peak or over_total:
                cmd = float(safe_action[gkey])
                cur = self._last_gripper_pos
                # Prevent further closing while ALWAYS allowing opening!
                if cfg.gripper_close_increases_pos and cmd > cur:
                    logger.warning(
                        "[TactileSafety] Clamping %s close %.2f -> %.2f (peak=%.0f, total=%.0f)",
                        gkey,
                        cmd,
                        cur,
                        reading.peak_taxel,
                        reading.total_force,
                    )
                    safe_action[gkey] = cur
                elif (not cfg.gripper_close_increases_pos) and cmd < cur:
                    logger.warning(
                        "[TactileSafety] Clamping %s close %.2f -> %.2f (peak=%.0f, total=%.0f)",
                        gkey,
                        cmd,
                        cur,
                        reading.peak_taxel,
                        reading.total_force,
                    )
                    safe_action[gkey] = cur

        return self._robot.send_action(safe_action)

    def __getattr__(self, name: str) -> Any:
        return getattr(self._robot, name)

    def __enter__(self) -> "TactileRobotWrapper":
        self.connect()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.disconnect()
