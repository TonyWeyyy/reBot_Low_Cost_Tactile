# reBot Tactile (`rebot-tactile`)

[![Version](https://img.shields.io/badge/version-2.0.0-blue.svg)](CHANGELOG.md)
[![Python](https://img.shields.io/badge/python-3.9%2B-brightgreen.svg)](pyproject.toml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Hardware](https://img.shields.io/badge/Hardware-B601--RS%20%2B%20SEN0705%20%2B%20CH343P-orange.svg)](cad/v13_stealth_ch343p_finger/README_V13.md)

面向 **Seeed Studio reBot Arm B601-RS**（及任意平行夹爪机械臂）与 **DFRobot SEN0705（4×8 柔性阵列压力传感器）** 的**即插即用（Plug-and-Play）软硬件一体化触觉力控与具身数据采集 SDK**（**v2.0 全面适配 CH343P 高速 USB-TTL 模块与 V13.1 隐形瘦身防外翻夹爪**）。

已针对 **`rebot_grasp`** 视觉抓取流水线与 **`LeRobot`** 模仿学习生态完成零侵入适配，并在真机上完成空纸杯零变形抓取、左右指灵敏度配平、6 级力控分档与 2D 滑移自救验证。

![V13.1 Stealth-Slim CH343P 触觉夹爪双配色总览](cad/v13_stealth_ch343p_finger/v13_stealth_ch343p_design.png)

---

## 核心特性

* **零外部协议依赖的高速双指驱动（原生适配 CH343P / CP2102）**：纯 Python Modbus RTU（CRC-16 / FC `0x04` / FC `0x10`，无需 `modbus_tk`），每指独立线程 50 Hz（裸读可达 110+ Hz）异步采集、自动断线重连、健康诊断、空载自动去零漂（Tare）；内置 `CH343P`（`/dev/ttyACM*`，唯一硬件序列号）与 `CP2102`（`/dev/ttyUSB*`）自动识别、屏蔽 Ubuntu `ModemManager` 抢占及永久 udev 串口绑定。
* **左右指等力配平 & 物理力（N）标定**：内置 `TactileCalibration` 与 `ForceCalibrationCurve`，支持左右指灵敏度增益归一化（`left_gain` / `right_gain`）及可选多点砝码/推拉力计 `ADC ↔ N` 曲线拟合。
* **6 级标准化双向自适应力控**：
  * 从超脆弱（草莓/豆腐）到强力夹持（满水瓶/金属件）的 **6 级有序力控阶梯**（`ultra_fragile` → `fragile` → `soft` → `standard` → `heavy` → `firm`）；
  * 接触阶段实时估测表观刚度 $K = \Delta F / \Delta x$，按刚度自适应缩放步长；
  * **双向防压碎控制**：总力或单点峰值超调时受限微松泄力（绝不松过初始接触位），配合 MIT 刚度系数（`kp_scale`）与 RS-00 绝对值力矩护栏实现多层保护。
* **2D 滑移监测 + 试探性微抬（Test-Lift）自动升档**：
  * 同时监测纵向 `cop_length`、横向旋转 `cop_width` 与总力跌落 `force_drop_ratio`；
  * 支持抓稳后谨慎微抬 2 cm，检测到未知重物/光滑物体滑移时沿 6 级阶梯**自动升档补夹**。
* **开箱即用的生态适配器**：
  * **`rebot_grasp` 零侵入代理**：`TactileGraspDriverWrapper` 5 行代码无感替换 `GraspDriver`，自动启用 6 级力控、MIT `kp_scale` 透传、试抬升档、50 Hz 后台防滑与 OpenCV 热图 HUD；
  * **`LeRobot` 严格契约适配器**：`LeRobotTactileAdapter` / `TactileRobotWrapper` 原生兼容 `hw_to_dataset_features()`，支持 `summary`（+11 维）/ `raw64`（+64 维）/ `both`（+75 维）及 `(48, 96, 3)` 触觉热图视频流 + 推理期防压碎保护；
  * **通用平行夹爪接入**：只需传入 2 个回调（`get_state` / `set_position`）即可接入任意自研 SDK 或 ROS 2 节点。
* **完整硬件 CAD 与装机手册（v2.0 全新重构）**：
  * **🏆 V13.1 Stealth-Slim 隐形瘦身防外翻 CH343P 触觉夹爪（v2.0 旗舰推荐 · 免电烙铁 · 0 支撑）**：专为紫色 **CH343P Type-C 模块（`28.4 × 12.75 × 6.5 mm`）** 与 **DFRobot SEN0705** 从零重构，单指体积仅 `33.06 cm³`（较 V11.2 **瘦身 `-33.6%`**，厚度 `29.80 mm` 内收于 `31.33 mm` 原装银滑块内），采用**倒扣阶梯托轨 + 前后双向硬止口**（合盖可直接外部盲插拔 `9.55 × 11.0 mm` 侧弯 Type-C）、**`2×2` 双排 `M3×25` 纯圆沉孔 + `2.40 mm` 加厚防外翻 Fin-Ray 软指**、**`2.70 mm` 零夹捏 FPC 入口咽喉与 S 弯冗余舱**、以及**三点隐藏齐平锁盖 + 原厂黑绿/钛银免 AMS 撞色造型**，详见 [cad/v13_stealth_ch343p_finger/README_V13.md](cad/v13_stealth_ch343p_finger/README_V13.md)；
  * **历史兼容方案（完整保留）**：
    * **V11.2 工程加固版（老款微雪 CP2102 专属）**：超齐平倒扣式 CP2102 免焊 0 支撑方案，详见 [cad/v11_2_hardened_flatcable_finger/README_V11_2.md](cad/v11_2_hardened_flatcable_finger/README_V11_2.md)；
    * **V1/V2 原装底座兼容版软指**：兼容原装 `Soft_Gripper_Mount` 的单件 TPU 95A 左右镜像软指（[cad/v1_armored_decoupled/](cad/v1_armored_decoupled/)），详见 [DFROBOT_SEN0705_BUILD_GUIDE.md](DFROBOT_SEN0705_BUILD_GUIDE.md)。

---

## 系统架构

```text
┌─────────────────────────────────────────────────────────────────────────┐
│                    下游应用 / 即插即用集成层                              │
│  rebot_grasp (TactileGraspDriverWrapper) │ LeRobot (TactileRobotWrapper)│
│  ROS 2 / 自定义机械臂 (CallbackGripperAdapter) │ CLI (rebot-tactile)    │
└───────────────────────────────┬─────────────────────────────────────────┘
                                │
┌───────────────────────────────▼─────────────────────────────────────────┐
│             闭环力控与自适应防滑层 (TactileGraspController)               │
│  6 级力控阶梯 · 在线刚度估计 dF/dx · 双向超调微松 · 2 cm 试抬自动升档     │
│  单点峰值防压碎 (max_peak_taxel) · RS-00 负力矩绝对值护栏 · 2D CoP 防滑   │
└───────────────────────────────┬─────────────────────────────────────────┘
                                │
┌───────────────────────────────▼─────────────────────────────────────────┐
│         50 Hz 异步采集与标定层 (DualTactileReader & Calibration)         │
│  双指独立线程 · 自动重连 · Tare 去零漂 · 左右增益配平 · ADC <-> N 映射    │
│  FeatureExtractor (F_sum / F_max / Active / 2D CoP / Balance)           │
└───────────────────────────────┬─────────────────────────────────────────┘
                                │
┌───────────────────────────────▼─────────────────────────────────────────┐
│            纯 Python Modbus RTU 驱动 (SEN0705Sensor / Mock)              │
│   左指 /dev/tactile_left (4×8)     │     右指 /dev/tactile_right (4×8)   │
└─────────────────────────────────────────────────────────────────────────┘
```

---

## 安装

### 方式 1：直接从 GitHub 安装到任意 Python / Conda 环境

```bash
pip install "rebot-tactile[all] @ git+https://github.com/TonyWeyyy/reBot_Tactile.git"
```

### 方式 2：克隆到本地可编辑开发安装（推荐用于二次开发与标定）

```bash
git clone git@github.com:TonyWeyyy/reBot_Tactile.git
cd reBot_Tactile

# 基础安装（仅 numpy + pyserial）
pip install -e .

# 完整安装（含 PyYAML 配置加载 + OpenCV 实时热图窗口）
pip install -e ".[all]"

# 开发与测试安装（含 pytest）
pip install -e ".[dev]"
```

---

## 3 分钟快速上手（CLI）

```bash
# 1. 插上双指 CH343P（正面跳过第 4 针 3V3、红线插第 5 针 5V，背面跳线推荐 VIO–3V3），自动扫描并探测 SEN0705
rebot-tactile scan --probe

# 2. 生成永久 udev 规则，锁定 /dev/tactile_left 和 /dev/tactile_right（自动按 CH343P 唯一序列号绑定并屏蔽 ModemManager）
rebot-tactile udev-rules --left-port /dev/ttyACM2 --right-port /dev/ttyACM3 \
  | sudo tee /etc/udev/rules.d/99-rebot-tactile.rules
sudo udevadm control --reload-rules && sudo udevadm trigger && sudo udevadm settle
ls -la /dev/tactile_*

# 3. 实时终端查看双指 4x8 压力矩阵（无硬件可加 --mock --dual）
rebot-tactile monitor --left-port /dev/tactile_left --right-port /dev/tactile_right
rebot-tactile monitor --mock --dual

# 4. 启动 OpenCV 实时双指热图 + CoP + 滑移可视化仪表盘（无硬件加 --mock）
rebot-tactile view --preset standard
rebot-tactile view --mock

# 5. 运行 6 步交互式装机标定向导（零漂 / 方向 / 左右增益配平 / 可选牛顿曲线 / 6 级表 / 2D 滑移）
python3 examples/07_calibrate_thresholds.py

# 6. 离线体验 6 级闭环力控 + 试抬自适应升档仿真
rebot-tactile demo --preset soft --object-width 42
python3 examples/08_adaptive_test_lift_demo.py
```

---

## 6 级力控谱系与闭环状态机

```text
APPROACH (中速闭合 + 受限 MIT 前瞻)
   │  任意指 F_sum >= touch_force_threshold（立即刹停消除前瞻滞后）
   ▼
TOUCH_ALIGN (低速对齐 + 偏心检测 |balance| -> on_eccentric 回调)
   │  双指接触就绪
   ▼
FORCE_REGULATE (在线估计刚度 dF/dx -> 自适应步长收敛 + 超调双向微松 + 峰值/力矩双重保护)
   │  稳定 settle_frames 帧 -> 锁定 2D CoP 与压力参考
   ▼
TEST_LIFT (可选 2 cm 谨慎试抬：50 Hz 监测 2D 滑移 -> 自动沿 6 级阶梯升档补夹)
   │  试抬稳态通过
   ▼
HOLDING ◄──► SLIP_RECOVERY (搬运期 50 Hz 监测 CoP_l / CoP_w 漂移或掉力 -> 微闭补夹)
```

以下默认值已基于 **B601-RS V13.1 防外翻 TPU 95A 软指 + CH343P + 0.5 mm PU 防滑贴** 真机配平实测校准（`left_gain=0.8561`, `right_gain=1.1681`）：

| 级别 | 预设 (`GraspPreset`) | `target_force` | `max_peak_taxel` | `max_hold_force` | `kp_scale` | `max_torque_nm` | 适用物体 |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **L1** | `ULTRA_FRAGILE` | `320` | `350` | `610` | `0.60` | `0.8 N·m` | 草莓、豆腐、熟番茄、超薄软包 |
| **L2** | `FRAGILE` | `510` | `520` | `970` | `0.70` | `1.2 N·m` | 空纸杯、鸡蛋、薄纸盒 |
| **L3** | `SOFT` | `1550` | `870` | `3260` | `0.85` | `2.0 N·m` | 香蕉、海绵、面包、软质水果 |
| **L4** | `STANDARD` | `4710` | `1460` | `11780` | `1.00` | `3.5 N·m` | 积木、空瓶、日用塑料盒 |
| **L5** | `HEAVY` | `6920` | `1600` | `14530` | `1.00` | `4.5 N·m` | 陶瓷马克杯、半满水瓶 |
| **L6** | `FIRM` | `10160` | `1760` | `19310` | `1.00` | `5.5 N·m` | 满水瓶、金属工具、光滑硬圆柱 |

---

## 即插即用代码示例

### 1. 接入任意自定义机械臂 / 平行夹爪（15 行）

```python
from rebot_tactile import (
    CallbackGripperAdapter,
    DualTactileReader,
    GraspConfig,
    GraspPreset,
    GripperState,
    TactileGraspController,
    TestLiftConfig,
)

reader = DualTactileReader.from_ports(
    left_port="/dev/tactile_left",
    right_port="/dev/tactile_right",
    left_gain=0.8561,
    right_gain=1.1681,
)
gripper = CallbackGripperAdapter(
    get_state=lambda: GripperState(position_mm=arm.get_width_mm(), torque_nm=arm.get_torque_nm()),
    set_position=lambda pos_mm, max_tq: arm.set_width_mm(pos_mm, torque_limit=max_tq),
)

with reader:
    ctrl = TactileGraspController(reader, gripper, GraspConfig.from_preset(GraspPreset.FRAGILE))
    res = ctrl.grasp()
    if res.success:
        # 可选：2 cm 谨慎试抬，若物体比预期更重发生滑动则自动升档补夹
        tl = ctrl.test_lift_and_adapt(
            lift_fn=lambda: arm.move_delta_z(+0.02),
            config=TestLiftConfig(enabled=True, max_escalations=3),
        )
        if tl.success:
            ctrl.hold_and_prevent_slip(stop_condition=arm.transport_finished)
    ctrl.release()
```

### 2. 接入 `rebot_grasp`（5 行零侵入包装 `GraspDriver`）

```python
from rebot_tactile import TactileGraspDriverWrapper, TactileSystemConfig

tcfg = TactileSystemConfig.from_yaml("configs/tactile_default.yaml")
grasp_driver = TactileGraspDriverWrapper.from_config(base_grasp_driver, tcfg)
grasp_driver.start()
# 完整步骤见 docs/INTEGRATION_REBOT_GRASP.md
```

### 3. 接入 `LeRobot`（兼容 `lerobot-record` 与多模态策略）

```python
from rebot_tactile import LeRobotTactileConfig, TactileRobotWrapper

robot = TactileRobotWrapper(
    base_b601_rs_follower,
    LeRobotTactileConfig(
        left_port="/dev/tactile_left",
        right_port="/dev/tactile_right",
        left_gain=0.8561,
        right_gain=1.1681,
        feature_mode="summary",       # summary(+11维) | raw64(+64维) | both(+75维) | none
        include_image=False,          # True 时额外输出 (48, 96, 3) observation.images.tactile
        safety_max_peak_taxel=1760.0, # 推理期防压碎保护
    ),
)
# 完整步骤见 docs/INTEGRATION_LEROBOT.md
```

---

## 目录结构

```text
reBot_Tactile/
├── pyproject.toml                         # PEP 621 标准打包配置 (v2.0.0, PEP 561 py.typed)
├── LICENSE                                # MIT License
├── CHANGELOG.md                           # 版本更新日志
├── README.md                              # 项目总览与快速入门（本文档）
├── DFROBOT_SEN0705_BUILD_GUIDE.md         # 采购清单、免支撑 TPU 打印、装机与排错手册
├── configs/
│   ├── tactile_default.yaml               # 即插即用默认配置（含配平增益、6 级预设与试抬参数）
│   └── tactile_calibration_report.json    # 真机 6 步实测标定参考报告
├── docs/
│   ├── API_REFERENCE.md                   # 完整 Python SDK & CLI API 参考文档
│   ├── CALIBRATION_GUIDE.md               # 6 步装机标定、增益配平与物理力拟合指南
│   ├── INTEGRATION_REBOT_GRASP.md         # 接入 rebot_grasp 详细步骤
│   └── INTEGRATION_LEROBOT.md             # 接入 LeRobot / lerobot-record 详细步骤
├── cad/
│   ├── v13_stealth_ch343p_finger/         # 【v2.0 旗舰推荐】V13.1 隐形瘦身防外翻 CH343P 触觉夹爪（0 支撑 + 参数化源码）
│   ├── v11_2_hardened_flatcable_finger/   # V11.2 老款 CP2102 工程加固倒扣版（保留兼容）
│   └── v1_armored_decoupled/              # V1/V2 原装底座兼容单件式免支撑软指 CAD
├── urdf/                                  # reBot Arm B601-RS 原始机械结构与 URDF 参考
├── src/rebot_tactile/                     # 核心 SDK 源码（PEP 561 typed）
│   ├── py.typed                           # 静态类型检查标记
│   ├── types.py                           # 核心数据结构（Frame / Features / Reading / Result）
│   ├── modbus.py                          # 纯 Python Modbus RTU (CRC-16 / FC 0x04 / FC 0x10)
│   ├── sensor.py                          # SEN0705Sensor 硬件驱动 & MockSEN0705Sensor 仿真驱动
│   ├── calibration.py                     # 左右指增益配平、物理力(N)曲线拟合与 6 级插值
│   ├── reader.py                          # DualTactileReader 50 Hz 异步采集、重连、健康检测与 Tare
│   ├── features.py                        # FeatureExtractor (2D CoP) & 2D SlipDetector
│   ├── gripper.py                         # GripperInterface / CallbackGripperAdapter / SimulatedB601Gripper
│   ├── controller.py                      # 6 级双向闭环力控、刚度估计与 Test-Lift 自适应控制器
│   ├── config.py                          # TactileSystemConfig（YAML/dict 配置与工厂方法）
│   ├── ports.py                           # USB 串口智能探测 (CH343P/CP2102) & 防 ModemManager 永久 udev 规则生成
│   ├── viewer.py                          # OpenCV 实时双指热图、CoP 与滑移监控窗口
│   ├── cli.py                             # `rebot-tactile` 命令行工具
│   └── integrations/
│       ├── rebot_grasp.py                 # RebotGraspGripperAdapter / TactileGraspDriverWrapper / HUD
│       └── lerobot.py                     # LeRobotTactileConfig / LeRobotTactileAdapter / TactileRobotWrapper
├── examples/                              # 8 个独立可运行示例（01 裸读 -> 08 试抬自适应）
└── tests/                                 # 44 项 pytest 自动化单元测试
```

---

## 示例脚本索引

| 示例 | 说明 | 是否需要硬件 |
| :--- | :--- | :---: |
| [examples/01_read_sensor.py](examples/01_read_sensor.py) | 裸读单个/双指 SEN0705 4×8 矩阵与基础特征 | 是（可改 mock） |
| [examples/02_closed_loop_grasp_demo.py](examples/02_closed_loop_grasp_demo.py) | 离线仿真四阶段闭环夹取与滑移抑制 | 否 |
| [examples/03_b601_rs_integration.py](examples/03_b601_rs_integration.py) | 通用外部 B601-RS / 自定义夹爪接入模板 | 模板 |
| [examples/04_rebot_grasp_integration.py](examples/04_rebot_grasp_integration.py) | `rebot_grasp` 零侵入包装 + 热图 HUD 离线全链路 | 否 |
| [examples/05_lerobot_integration.py](examples/05_lerobot_integration.py) | `LeRobot` 特征契约与推理期防压碎保护离线验证 | 否 |
| [examples/06_live_heatmap_viewer.py](examples/06_live_heatmap_viewer.py) | OpenCV 实时双指 4×8 热图与 CoP 仪表盘 | 否（`--mock`） |
| [examples/07_calibrate_thresholds.py](examples/07_calibrate_thresholds.py) | 6 步交互式装机标定向导（配平 / 牛顿曲线 / 6 级表 / 滑移） | 否（`--mock`） |
| [examples/08_adaptive_test_lift_demo.py](examples/08_adaptive_test_lift_demo.py) | v0.3.0 增益配平 + 牛顿换算 + 刚度估计 + 试抬自动升档演示 | 否 |

---

## 文档导航

* 硬件采购、免支撑 3D 打印与走线装机：[DFROBOT_SEN0705_BUILD_GUIDE.md](DFROBOT_SEN0705_BUILD_GUIDE.md)
* 6 步装机标定、左右指配平与物理力拟合：[docs/CALIBRATION_GUIDE.md](docs/CALIBRATION_GUIDE.md)
* Python SDK & CLI 完整 API 参考：[docs/API_REFERENCE.md](docs/API_REFERENCE.md)
* 接入 `rebot_grasp` 指南：[docs/INTEGRATION_REBOT_GRASP.md](docs/INTEGRATION_REBOT_GRASP.md)
* 接入 `LeRobot` 指南：[docs/INTEGRATION_LEROBOT.md](docs/INTEGRATION_LEROBOT.md)
* 版本演进记录：[CHANGELOG.md](CHANGELOG.md)

---

## 运行自动化测试

```bash
python3 -m pytest -v
```
