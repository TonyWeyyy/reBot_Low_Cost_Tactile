"""Unified configuration dataclasses & YAML/dict helpers for `rebot_tactile`.

Designed to load cleanly from either a standalone YAML file or a nested `tactile:` section
inside `rebot_grasp/config/default.yaml` or LeRobot robot configs.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Union

from .calibration import TactileCalibration
from .controller import GraspConfig, GraspPreset, TestLiftConfig
from .features import FeatureConfig, SlipDetectorConfig
from .reader import DualTactileReader


@dataclass
class TactileSystemConfig:
    """Top-level hardware & closed-loop configuration for DFRobot SEN0705 tactile fingers."""

    enabled: bool = True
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
    force_calibration: Optional[Dict[str, Any]] = None
    mock: bool = False

    # Route 1 closed-loop grasp settings (6 levels: ultra_fragile|fragile|soft|standard|heavy|firm)
    preset: str = "standard"
    grasp_overrides: Dict[str, Any] = field(default_factory=dict)
    feature_overrides: Dict[str, Any] = field(default_factory=dict)
    slip_overrides: Dict[str, Any] = field(default_factory=dict)
    test_lift: Dict[str, Any] = field(default_factory=dict)

    # Background active slip suppression during arm retreat/transport (used by rebot_grasp)
    enable_slip_guard: bool = True
    fallback_on_error: bool = True

    def build_calibration(self) -> TactileCalibration:
        """Build a `TactileCalibration` combining per-finger gains and optional N curves."""
        cal_dict = dict(self.force_calibration) if isinstance(self.force_calibration, Mapping) else {}
        if self.left_gain != 1.0 or "left_gain" not in cal_dict:
            cal_dict["left_gain"] = float(self.left_gain)
        if self.right_gain != 1.0 or "right_gain" not in cal_dict:
            cal_dict["right_gain"] = float(self.right_gain)
        return TactileCalibration.from_dict(cal_dict)

    def build_test_lift_config(self) -> TestLiftConfig:
        """Build a `TestLiftConfig` from the optional `test_lift:` YAML section."""
        cfg = TestLiftConfig(enabled=bool(self.test_lift.get("enabled", False))) if self.test_lift else TestLiftConfig(enabled=False)
        for key, val in (self.test_lift or {}).items():
            if not hasattr(cfg, key):
                raise ValueError(f"Unknown TestLiftConfig field in test_lift: {key!r}")
            setattr(cfg, key, val)
        return cfg

    def build_grasp_config(self) -> GraspConfig:
        """Build a `GraspConfig` starting from `self.preset` and applying any overrides."""
        base = GraspConfig.from_preset(GraspPreset(self.preset.lower()))
        for key, val in self.grasp_overrides.items():
            if not hasattr(base, key):
                raise ValueError(f"Unknown GraspConfig field in grasp_overrides: {key!r}")
            setattr(base, key, val)
        if self.slip_overrides:
            slip_cfg = SlipDetectorConfig()
            for key, val in self.slip_overrides.items():
                if not hasattr(slip_cfg, key):
                    raise ValueError(f"Unknown SlipDetectorConfig field in slip_overrides: {key!r}")
                setattr(slip_cfg, key, val)
            base.slip_config = slip_cfg
        return base

    def build_feature_config(self) -> FeatureConfig:
        """Build a `FeatureConfig` with any `feature_overrides` applied."""
        cfg = FeatureConfig()
        for key, val in self.feature_overrides.items():
            if not hasattr(cfg, key):
                raise ValueError(f"Unknown FeatureConfig field in feature_overrides: {key!r}")
            setattr(cfg, key, val)
        return cfg

    def create_reader(self) -> DualTactileReader:
        """Instantiate a `DualTactileReader` matching this configuration."""
        cal = self.build_calibration()
        return DualTactileReader.from_ports(
            left_port=self.left_port,
            right_port=self.right_port,
            left_addr=self.left_addr,
            right_addr=self.right_addr,
            baudrate=self.baudrate,
            sample_rate_hz=self.sample_rate_hz,
            threshold=self.threshold,
            left_flip_length=self.left_flip_length,
            left_flip_width=self.left_flip_width,
            right_flip_length=self.right_flip_length,
            right_flip_width=self.right_flip_width,
            left_gain=cal.left_gain,
            right_gain=cal.right_gain,
            calibration=cal,
            mock=self.mock,
            feature_config=self.build_feature_config(),
        )

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "TactileSystemConfig":
        """Create from a plain dict or from a parent config containing a `tactile:` sub-dict."""
        raw = dict(data["tactile"]) if "tactile" in data and isinstance(data["tactile"], Mapping) else dict(data)
        known = {f.name for f in cls.__dataclass_fields__.values()}
        filtered = {k: v for k, v in raw.items() if k in known}
        return cls(**filtered)

    @classmethod
    def from_yaml(cls, path: Union[str, Path]) -> "TactileSystemConfig":
        """Load configuration from a YAML file (requires `pyyaml`)."""
        try:
            import yaml  # type: ignore
        except ImportError as exc:
            raise ImportError(
                "PyYAML is required for TactileSystemConfig.from_yaml(). Install with: pip install pyyaml"
            ) from exc
        with Path(path).open("r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh) or {}
        if not isinstance(data, Mapping):
            raise ValueError(f"YAML config must be a mapping, got {type(data).__name__}")
        return cls.from_dict(data)
