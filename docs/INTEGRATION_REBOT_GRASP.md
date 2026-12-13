# 将 `rebot-tactile` 接入 `rebot_grasp` 完整指南

本指南面向 `rebot_grasp` 视觉抓取项目（基于 `reBotArm_control_py` + `GraspDriver` + `RobotSession` + YOLOE + AnyGrasp/GraspNet 抓取流程）。

`rebot_tactile.integrations.rebot_grasp` 提供了与 `rebot_grasp` 的 `GraspDriver` **100% 同接口的无缝代理封装 `TactileGraspDriverWrapper`**——你**不需要修改 `execute_grasp_sequence()` 和 `execute_pick_and_place_sequence()` 的核心逻辑**，就能自动获得：
1. **6 级双向闭环力控夹取**（自动 Tare 去零漂 → 左右增益配平 → 轻触刹停与偏心检测 → 在线刚度估测 `dF/dx` + 双向超调微松 + MIT `kp_scale` 变刚度 + 单点防压碎 + RS-00 力矩上限双重保护）；
2. **可选 2 cm 试探性微抬（Test-Lift）自动升档**（抓稳后先谨慎微抬 2 cm，检测到未知重物滑移时沿 6 级阶梯自动加力补夹）；
3. **抬臂 / 搬运期间后台 50 Hz 2D 主动防滑**（监测 `cop_length`、`cop_width` 漂移与掉力并微闭补夹）；
4. **真实触觉落物检测与安全降级**（`is_holding()` 自动融合“触觉压力确认 + 电机硬限位”；串口故障自动回退原版 `GraspDriver`；100% 保留无抱闸机械臂 `safe_home=True` 保护）。

---

## 第一步：在 `rebot_grasp` 环境中安装 SDK 并锁定双指串口

```bash
# 1. 激活你的 rebot_grasp 环境（如 conda activate rebot_grasp）
pip install "rebot-tactile[all] @ git+https://github.com/TonyWeyyy/reBot_Tactile.git"
# 或本地可编辑安装：pip install -e /path/to/reBot_Tactile

# 2. 插上两块 CH343P（正面红线插第 5 针 5V、跳过第 4 针 3V3，背面跳线推荐 VIO–3V3；若用旧 CP2102 则拨到 VCCIO-5V），扫描探测 SEN0705
rebot-tactile scan --probe

# 3. 永久绑定左右指设备名 /dev/tactile_left 和 /dev/tactile_right（自动屏蔽 ModemManager 并按唯一序列号锁定！）
rebot-tactile udev-rules --left-port /dev/ttyACM2 --right-port /dev/ttyACM3 \
  | sudo tee /etc/udev/rules.d/99-rebot-tactile.rules
sudo udevadm control --reload-rules && sudo udevadm trigger && sudo udevadm settle

# 4. 验证双指 50 Hz 实时数据
rebot-tactile monitor --left-port /dev/tactile_left --right-port /dev/tactile_right
```

> **如何区分哪根是左指、哪根是右指？**
> 先运行 `rebot-tactile monitor --left-port /dev/ttyACM2 --right-port /dev/ttyACM3`（CP2102 为 `ttyUSB0/1`），用手轻捏**左指**传感器，看终端 `[LEFT]` 还是 `[RIGHT]` 跳数；若反了，在执行 `udev-rules` 时把 `--left-port` 和 `--right-port` 对调即可。

---

## 第二步：在 `rebot_grasp/config/default.yaml` 新增 `tactile:` 配置段

直接把 [configs/tactile_default.yaml](../configs/tactile_default.yaml) 中的内容粘贴到 `rebot_grasp/config/default.yaml` 末尾：

```yaml
tactile:
  enabled: true
  left_port: "/dev/tactile_left"
  right_port: "/dev/tactile_right"   # 单指测试时填 null
  baudrate: 115200
  sample_rate_hz: 50
  threshold: 20
  left_gain: 1.1529                  # 由 examples/07_calibrate_thresholds.py 配平得出
  right_gain: 0.8673
  preset: "standard"                 # 6 级可选: ultra_fragile / fragile / soft / standard / heavy / firm
  enable_slip_guard: true            # 抬臂/搬运期间后台 50 Hz 主动防滑
  test_lift:
    enabled: true                    # 抓稳后先微抬 2 cm 检测滑移并自动升档
    lift_distance_m: 0.02
    max_escalations: 3
    escalate_by_preset: true
  fallback_on_error: true            # 串口异常时自动回退原版 GraspDriver
  grasp_overrides: {}
```

---

## 第三步：在 `rebot_grasp/core/robot_session.py` 中 5 行无缝替换 `grasp_driver`

打开 `rebot_grasp/core/robot_session.py` 的 `RobotSession.start()`（约第 345 行），将原来的 `GraspDriver` 用 `TactileGraspDriverWrapper` 包一层即可：

```python
        base_grasp_driver = GraspDriver(
            self.arm,
            self.controller,
            gripper_config=self._robot_cfg.get("gripper"),
            repo_root=self._robot_cfg.get("repo_root"),
        )
        tactile_cfg_raw = self._cfg.get("tactile")
        if tactile_cfg_raw and tactile_cfg_raw.get("enabled", False):
            from rebot_tactile import TactileGraspDriverWrapper, TactileSystemConfig

            tcfg = TactileSystemConfig.from_dict(tactile_cfg_raw)
            self.grasp_driver = TactileGraspDriverWrapper.from_config(
                base_grasp_driver,
                tcfg,
                on_slip=lambda ev, _: print(f"[Tactile] Slip detected ({ev.reason}) -> tightening"),
            )
        else:
            self.grasp_driver = base_grasp_driver

        self.grasp_driver.start()
```

### 改动完成后发生了什么？
* `scripts/grasp.py` 中的 `execute_grasp_sequence()` 无需任何改动；
* `scripts/anygrasp_place.py` 中的 `execute_pick_and_place_sequence()` 无需任何改动；
* 调用 `grasp_driver.grasp()` 时自动走路线 1 四阶段闭环夹取；
* 夹稳后自动拉起后台 50 Hz 防滑守护线程，直到 `open_gripper()` / `release_gripper()` / `stop()` 时自动安全停止；
* `execute_pick_and_place_sequence()` 在抬起、回到 `ready` 位置时调用的 `_gripper_still_holding(grasp_driver)` 会自动读取真实触觉压力，物体滑脱立即中止放置流程。

---

## 第四步（可选）：在 `rebot_grasp` 相机预览窗口叠加实时 4×8 触觉热图

在 `rebot_grasp/scripts/grasp.py` 或 `anygrasp_place.py` 的画面显示循环中，加 2 行代码即可把左右 4×8 实时触觉热图画在 OpenCV BGR 预览窗右上角（绿框=双指接触，黄框=单指偏心，灰框=未接触）：

```python
from rebot_tactile import draw_tactile_overlay

# 在显示 display_bgr 之前调用：
draw_tactile_overlay(
    display_bgr,
    getattr(robot.grasp_driver, "latest_tactile_reading", None),
    corner="top_right",
)
```

---

## 第五步（进阶）：按 YOLO 目标类别动态切换抓握力度预设

因为 `rebot_grasp` 已经用 YOLOE 识别了目标类别名称（例如 `light blue coffee cup`、`water bottle`、`red block`），你可以在触发抓取前一行切换触觉预设：

```python
from rebot_tactile import GraspPreset

FRAGILE_CLASSES = {"cup", "light blue coffee cup", "paper cup", "egg", "strawberry", "banana"}
FIRM_CLASSES = {"tool", "metal container", "water bottle"}

if hasattr(robot.grasp_driver, "set_preset"):
    if target_label in FRAGILE_CLASSES:
        robot.grasp_driver.set_preset(GraspPreset.FRAGILE)
    elif target_label in FIRM_CLASSES:
        robot.grasp_driver.set_preset(GraspPreset.FIRM)
    else:
        robot.grasp_driver.set_preset(GraspPreset.STANDARD)
```

---

## 离线验证命令（无硬件即可先跑通全链路）

```bash
python3 examples/04_rebot_grasp_integration.py
python3 examples/08_adaptive_test_lift_demo.py
```

---

## 实机参数核对要点（B601-RS 专属）
* **行程对齐**：`RebotGraspGripperAdapter` 自动读取 `GraspDriver.MAX_DISTANCE_M`（`0.09 m = 90 mm`）和 `_angle_open`（RS 为 `+5.0 rad`，DM 为 `-5.0 rad`），无需手动换算弧度与毫米。
* **力矩符号安全**：B601-RS 闭合时电机反馈扭矩为负值（`close_sign = -1.0`），SDK 内部已统一取 `abs(torque_nm)` 与 `max_torque_nm` 比较，防止力矩保护失效。
* **方向校准**：装上软指后，用手指按压**最靠近指尖**的一行，确认 `rebot-tactile monitor` 显示的 `CoP` 长度坐标靠近 `0.0`（指尖）；若靠近 `7.0`，在 `default.yaml` 中将对应手指的 `left_flip_length` 或 `right_flip_length` 设为 `true` 即可。
