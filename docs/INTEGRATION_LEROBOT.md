# 将 `rebot-tactile` 接入 `LeRobot` (`lerobot_latest`) 完整指南

本指南严格对齐 LeRobot 中的：
* `lerobot.robots.rebot_b601_follower.RebotB601RSFollower`（7 自由度：`shoulder_pan..wrist_roll, gripper`，其中 `gripper.pos ∈ [-270°, 0°]`，`0°` 为闭合、`-270°` 为张开）；
* `lerobot.utils.feature_utils.hw_to_dataset_features()` 与 `build_dataset_frame()` 数据集特征契约。

---

## 为什么必须用 `LeRobotTactileAdapter`？（避免踩 LeRobot 特征 Schema 大坑）

在 `lerobot_latest/src/lerobot/utils/feature_utils.py` 中：
* `observation_features` 里值类型为 **`float`** 的键，会自动按顺序拼进 **`observation.state`**（1D `float32` 向量），**开箱兼容 ACT / Diffusion Policy / SmolVLA / Pi0 / VQ-BeT**；
* 值类型为 **`(H, W, 3)` 元组** 的键，会自动注册为 **`observation.images.<key>`**（图像/视频流）；
* ⚠️ **切勿直接把 `(64,)` 一维元组塞进 `observation_features`**，否则 `hw_to_dataset_features()` 会直接抛出 `ValueError: Expected a 3-tuple (H, W, C)`！

`LeRobotTactileAdapter` 已经严格按上述契约实现了 **4 种可选表征模式**，你按策略架构自由组合即可：

| `feature_mode` | `include_image` | 增加到 `observation.state` 的维度 | 增加的图像键 | 适用策略与场景 |
| :--- | :---: | :---: | :---: | :--- |
| **`"summary"`** *(默认推荐)* | `False` | **+11 维**（左右总力、峰值、CoP 宽/长、接触占比 + 左右平衡度，全部归一化） | 无 | **ACT / Diffusion / Pi0** 少样本（50–100 条演示）高效训练，最易收敛！ |
| **`"raw64"`** | `False` | **+64 维**（左 32 点 + 右 32 点归一化 `float`） | 无 | 需要精细局部接触位置、数据量较充足的 MLP/Transformer 策略 |
| **`"both"`** | `False` | **+75 维**（11 维摘要 + 64 维全阵列） | 无 | 离线采集全量数据集，训练时可按需切片筛选特征 |
| **`"summary"` / `"none"`** | **`True`** | +11 维 / 0 维 | `observation.images.tactile` `(48, 96, 3)` | 视觉-触觉多模态策略（如带多路视觉编码器的 ACT / VLA） |

---

## 第一步：在 `lerobot_latest` 环境中安装 SDK 并固定双指串口

```bash
# 1. 激活你的 LeRobot 环境
pip install "rebot-tactile[all] @ git+https://github.com/TonyWeyyy/reBot_Tactile.git"
# 或本地可编辑安装：pip install -e /path/to/reBot_Tactile

# 2. 扫描传感器并永久绑定 /dev/tactile_left 与 /dev/tactile_right（CH343P 为 /dev/ttyACM*，老款 CP2102 为 /dev/ttyUSB*）
rebot-tactile scan --probe
rebot-tactile udev-rules --left-port /dev/ttyACM2 --right-port /dev/ttyACM3 \
  | sudo tee /etc/udev/rules.d/99-rebot-tactile.rules
sudo udevadm control --reload-rules && sudo udevadm trigger && sudo udevadm settle
```

---

## 第二步：两种接入方式（按你的使用习惯二选一）

### 方式 A：零修改侵入（Python 脚本 / 自定义采集与推理循环）

直接用 `TactileRobotWrapper` 包装现有的 `RebotB601RSFollower` 实例，**不改 `lerobot_latest` 的任何源码**：

```python
from lerobot.robots.rebot_b601_follower import RebotB601RSFollower, RebotB601RSFollowerConfig
from rebot_tactile import LeRobotTactileConfig, TactileRobotWrapper

base_robot = RebotB601RSFollower(
    RebotB601RSFollowerConfig(
        port="can0",
        cameras={...},  # 保持你现有的腕部/第三视角相机配置不变
    )
)

tactile_cfg = LeRobotTactileConfig(
    left_port="/dev/tactile_left",
    right_port="/dev/tactile_right",
    feature_mode="summary",            # 11 维触觉状态自动拼入 observation.state
    include_image=False,               # 如需热图视频流则改为 True
    auto_tare_on_connect=True,
    # 可选：策略部署防压碎软保护（B601-RS: gripper.pos 增大趋向 0° 为闭合）
    safety_max_peak_taxel=1500.0,
    gripper_close_increases_pos=True,
)

robot = TactileRobotWrapper(base_robot, tactile_cfg)

with robot:
    obs = robot.get_observation()
    # obs 同时包含原本的 7 个关节 + 相机图像 + 11 个触觉 float 特征！
    # 且读取耗时 < 0.05 ms（后台 50 Hz 异步线程，绝不阻塞控制循环）
    robot.send_action(action)
```

---

### 方式 B：注册为标准 LeRobot Robot 插件（直接用 `lerobot-record` / `lerobot-teleoperate` 命令行！）

当你准备直接用 `lerobot-record --robot.type=rebot_b601_rs_tactile_follower ...` 录数据集时，只需在 `lerobot_latest/src/lerobot/robots/rebot_b601_follower/` 中新建一个极简子类（约 45 行代码，所有采集/特征逻辑均由 `rebot_tactile` 托管）：

```python
from dataclasses import dataclass
from functools import cached_property

from lerobot.robots.config import RobotConfig
from lerobot.robots.rebot_b601_follower import (
    RebotB601RSFollower,
    RebotB601RSFollowerConfig,
)
from rebot_tactile import LeRobotTactileAdapter, LeRobotTactileConfig


@RobotConfig.register_subclass("rebot_b601_rs_tactile_follower")
@dataclass(kw_only=True)
class RebotB601RSTactileFollowerConfig(RebotB601RSFollowerConfig):
    tactile_left_port: str | None = "/dev/tactile_left"
    tactile_right_port: str | None = "/dev/tactile_right"
    tactile_feature_mode: str = "summary"     # "summary" | "raw64" | "both" | "none"
    tactile_include_image: bool = False
    tactile_safety_max_peak: float | None = None


class RebotB601RSTactileFollower(RebotB601RSFollower):
    config_class = RebotB601RSTactileFollowerConfig
    name = "rebot_b601_rs_tactile_follower"

    def __init__(self, config: RebotB601RSTactileFollowerConfig):
        super().__init__(config)
        self.tactile = LeRobotTactileAdapter(
            LeRobotTactileConfig(
                left_port=config.tactile_left_port,
                right_port=config.tactile_right_port,
                feature_mode=config.tactile_feature_mode,
                include_image=config.tactile_include_image,
                safety_max_peak_taxel=config.tactile_safety_max_peak,
                gripper_close_increases_pos=True,
            )
        )

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        return {**super().observation_features, **self.tactile.observation_features}

    @property
    def is_connected(self) -> bool:
        return super().is_connected and self.tactile.is_connected

    def connect(self, calibrate: bool = True) -> None:
        super().connect(calibrate=calibrate)
        try:
            self.tactile.connect()
        except Exception:
            super().disconnect()
            raise

    def get_observation(self) -> dict:
        obs = super().get_observation()
        obs.update(self.tactile.get_observation())
        return obs

    def disconnect(self) -> None:
        try:
            super().disconnect()
        finally:
            self.tactile.disconnect()
```

注册好后，在 `lerobot-record` 录数据时：
* **`observation.state`** 会自动从 `7` 维（6 关节 + 1 夹爪）平滑扩展为 **`18` 维**（`summary` 模式）或 **`71` 维**（`raw64` 模式）；
* 若开启 `tactile_include_image=True`，还会自动多出一路 **`observation.images.tactile`** 视频流；
* **`action`** 保持原 `7` 维不变，遥操作（Leader-Follower）与策略训练流程**零改动直接开训**！

---

## 采集高质量触觉数据集的 4 条实战建议

1. **每录完几条 Episode，在夹爪张开悬空时做一次 `tare_tactile()`**：柔性压阻薄膜长时间受压会有轻微基线缓漂，空载回零能确保训练数据与推理分布完全一致。
2. **数据采集期建议先用 `feature_mode="both"`**：只多占极少量 parquet 空间，以后训练 ACT / Diffusion 时既可以切片只取前 11 维摘要，也可以直接用完整 64 维阵列做对比实验，不用重录数据！
3. **推理部署期开启防压碎软保护**：在 `LeRobotTactileConfig` 中设置 `safety_max_peak_taxel=1500.0`（易碎品可用 `650.0`），万一策略在 OOD 场景下误发过度闭合指令，`TactileRobotWrapper.send_action()` 会在保持允许张开的前提下自动钳制继续闭合的 `gripper.pos`。
4. **控制频率匹配**：SEN0705 后台双线程独立以 **50 Hz** 轮询，而 LeRobot 典型录制/控制频率为 **20–30 Hz**，因此 `get_observation()` 永远拿到最新鲜的 `< 20 ms` 触觉帧且 **0 阻塞**。

---

## 离线验证命令（无硬件即可运行）

```bash
python3 examples/05_lerobot_integration.py
```
