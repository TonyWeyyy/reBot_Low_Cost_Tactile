"""Ready-to-use integration adapters for `rebot_grasp` and `lerobot` (`rebot_lerobot`).

All integration modules avoid hard runtime dependencies on `rebot_grasp` or `lerobot` so
`rebot-tactile` stays lightweight and installable into any Python virtual environment.
"""

from .lerobot import (
    LeRobotTactileAdapter,
    LeRobotTactileConfig,
    TactileRobotWrapper,
)
from .rebot_grasp import (
    RebotGraspGripperAdapter,
    TactileGraspDriverWrapper,
    draw_tactile_overlay,
)

__all__ = [
    # rebot_grasp integration
    "RebotGraspGripperAdapter",
    "TactileGraspDriverWrapper",
    "draw_tactile_overlay",
    # lerobot integration
    "LeRobotTactileConfig",
    "LeRobotTactileAdapter",
    "TactileRobotWrapper",
]
