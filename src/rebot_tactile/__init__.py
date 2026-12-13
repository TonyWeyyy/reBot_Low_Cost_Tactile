"""rebot_tactile: Tactile sensing & closed-loop grasping SDK for reBot Arm B601-RS + DFRobot SEN0705."""

from .calibration import (
    ForceCalibrationCurve,
    ForceCalibrationPoint,
    TactileCalibration,
    compute_balance_gains,
    interpolate_six_level_targets,
)
from .config import TactileSystemConfig
from .controller import (
    GraspConfig,
    GraspPreset,
    TactileGraspController,
    TestLiftConfig,
    classify_stiffness,
)
from .features import FeatureConfig, FeatureExtractor, SlipDetector, SlipDetectorConfig
from .gripper import CallbackGripperAdapter, GripperInterface, SimulatedB601Gripper
from .integrations import (
    LeRobotTactileAdapter,
    LeRobotTactileConfig,
    RebotGraspGripperAdapter,
    TactileGraspDriverWrapper,
    TactileRobotWrapper,
    draw_tactile_overlay,
)
from .modbus import BaudCode, ModbusError, SampleRateCode
from .ports import KNOWN_USB_TTL_ADAPTERS, SerialPortInfo, discover_tactile_ports, generate_udev_rules, identify_adapter
from .reader import DualTactileReader
from .sensor import MockSEN0705Sensor, SEN0705Sensor, TactileSensor
from .types import (
    DeviceInfo,
    DualTactileReading,
    FingerFeatures,
    GraspResult,
    GraspState,
    GripperState,
    SlipEvent,
    TactileFrame,
    TestLiftResult,
)

__version__ = "2.0.0"

__all__ = [
    "__version__",
    # Types
    "DeviceInfo",
    "TactileFrame",
    "FingerFeatures",
    "DualTactileReading",
    "SlipEvent",
    "GripperState",
    "GraspState",
    "GraspResult",
    "TestLiftResult",
    # Calibration
    "ForceCalibrationPoint",
    "ForceCalibrationCurve",
    "TactileCalibration",
    "compute_balance_gains",
    "interpolate_six_level_targets",
    # Protocol
    "ModbusError",
    "BaudCode",
    "SampleRateCode",
    # Config & USB Port Discovery
    "TactileSystemConfig",
    "KNOWN_USB_TTL_ADAPTERS",
    "SerialPortInfo",
    "identify_adapter",
    "discover_tactile_ports",
    "generate_udev_rules",
    # Sensors & Reader
    "TactileSensor",
    "SEN0705Sensor",
    "MockSEN0705Sensor",
    "DualTactileReader",
    # Feature Extraction & Slip Detection
    "FeatureConfig",
    "FeatureExtractor",
    "SlipDetectorConfig",
    "SlipDetector",
    # Gripper & Closed-Loop Controller (Route 1)
    "GripperInterface",
    "CallbackGripperAdapter",
    "SimulatedB601Gripper",
    "GraspPreset",
    "GraspConfig",
    "TestLiftConfig",
    "classify_stiffness",
    "TactileGraspController",
    # Downstream Integrations (rebot_grasp & lerobot)
    "RebotGraspGripperAdapter",
    "TactileGraspDriverWrapper",
    "draw_tactile_overlay",
    "LeRobotTactileConfig",
    "LeRobotTactileAdapter",
    "TactileRobotWrapper",
]
