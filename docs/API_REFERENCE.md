# `rebot-tactile` API & CLI 参考手册

本文档汇总 `rebot_tactile`（v2.0.0）全部公开 API、数据结构与命令行工具，便于在任意外部机器人项目中即插即用。

---

## 1. 驱动与异步采集层

### `SEN0705Sensor` / `MockSEN0705Sensor`
位于 `rebot_tactile.sensor`，均继承自抽象基类 `TactileSensor`。

```python
from rebot_tactile import SEN0705Sensor, MockSEN0705Sensor

sensor = SEN0705Sensor(
    port="/dev/tactile_left",
    addr=1,                # Modbus 从站地址 [1..255]
    baudrate=115200,       # 支持 9600 / 57600 / 115200 / 921600
    sample_rate_hz=50,     # 传感器内部扫描频率 (20 或 50 Hz)
    threshold=20,          # 硬件底噪门限 [0..4095]
    flip_length=False,     # 沿 8 列长度方向翻转（使 col 0 = 指尖）
    flip_width=False,      # 沿 4 行宽度方向翻转
    verify_model=True,     # 连接时校验 model == 0 (SEN0705 4x8)
)
```

常用方法：
* `connect()` / `disconnect()` / 上下文管理器 `with sensor:`
* `read_raw() -> np.ndarray`：读取单帧 `(4, 8)` `float32` 原始 12-bit ADC 矩阵（`0..4095`）
* `get_device_info() -> DeviceInfo`：读取 VID / PID / 固件版本 / 型号
* `set_sample_rate(hz)` / `set_threshold(threshold)` / `set_device_address(new_addr)` / `set_device_baudrate(new_baud)` / `restore_factory_defaults()`

### `DualTactileReader`
位于 `rebot_tactile.reader`，为每根手指启动独立 50 Hz 后台采集线程，提供零阻塞 `O(1)` 读取。

```python
from rebot_tactile import DualTactileReader

reader = DualTactileReader.from_ports(
    left_port="/dev/tactile_left",
    right_port="/dev/tactile_right",  # 单指模式可传 None
    sample_rate_hz=50,
    left_gain=0.8561,                 # 左指灵敏度配平增益
    right_gain=1.1681,                # 右指灵敏度配平增益
    calibration=None,                 # 可选 TactileCalibration（含物理力曲线）
    mock=False,                       # True 时启用离线 Mock 传感器
)
```

常用方法：
* `start()` / `stop()` / `with reader:`
* `tare(samples=10)`：在夹爪张开空载时采集均值并清零静态预压/零漂
* `set_gains(left_gain=..., right_gain=...)`：运行时动态更新左右增益系数
* `read_latest() -> DualTactileReading`：非阻塞获取最新双指快照及物理特征
* `wait_next(timeout=0.5) -> DualTactileReading`：阻塞等待下一帧新数据
* `health(max_stale_s=0.5) -> dict` / `is_healthy() -> bool`：实时检查连接、延迟与丢包计数

---

## 2. 标定与物理力换算 (`rebot_tactile.calibration`)

* **`compute_balance_gains(left_adc, right_adc, min_gain=0.4, max_gain=2.5) -> (g_left, g_right)`**：
  根据双指等力对称夹持读数计算几何均值配平增益，消除左右指灵敏度差异。
* **`ForceCalibrationCurve(points=[(adc, force_n), ...])`**：
  单调分段线性曲线（默认锚定原点 `(0, 0)`，超上限按顶段斜率外推）：
  * `ForceCalibrationCurve.from_grams_points([(adc, grams), ...])`
  * `adc_to_newtons(adc_sum) -> Optional[float]` / `adc_to_grams(adc_sum) -> Optional[float]`
  * `newtons_to_adc(force_n) -> Optional[float]`
  * `to_dict()` / `from_dict()`
* **`TactileCalibration(left_gain=1.0, right_gain=1.0, left_curve=None, right_curve=None)`**：
  打包增益系数与物理力曲线，传入 `DualTactileReader` 后自动填充 `DualTactileReading.total_force_n`。
* **`interpolate_six_level_targets(fragile_force, standard_force, firm_force, ...) -> dict`**：
  按对数空间从 3 个锚点自动插值生成完整 6 级力控表。

---

## 3. 特征提取与 2D 滑移检测 (`rebot_tactile.features`)

### `DualTactileReading`（核心快照对象）
* `total_force: float`：双指修正总力（ADC sum）
* `total_force_n: Optional[float]`：估计物理总法向力（牛顿 N，仅加载物理力曲线时非 `None`）
* `max_finger_force: float`：单指最大总力
* `peak_taxel: float`：全阵列最高单点压力（防局部压碎红线）
* `any_contact: bool` / `both_contact: bool`
* `contact_balance: float`：归一化左右平衡度 `[-1.0, +1.0]`（`0` 为对称）
* `to_vector(normalize=True, scale=4095.0) -> np.ndarray`：`(64,)` 展平向量
* `to_summary_dict() -> dict[str, float]`：11 维归一化摘要字典
* `to_heatmap_rgb(height=48, width=96, scale=2000.0) -> np.ndarray`：纯 NumPy 双指热图

### `SlipDetector` & `SlipDetectorConfig`
* `cop_shift_threshold: float = 0.38`：纵向（指尖↔指根）CoP 漂移阈值（单位：taxel 间距，约 `2.5 mm/格`）
* `cop_width_shift_threshold: float = 0.45`：横向（指宽方向）CoP 漂移阈值（捕捉旋转/倾翻滑移）
* `force_drop_ratio_threshold: float = 0.20`：相对掉力比例阈值（20%）
* `confirm_frames: int = 2`：连续确认帧数（防瞬时噪点误触发）
* 方法：`lock_reference(reading)` / `update(reading) -> SlipEvent` / `reset()`

---

## 4. 6 级双向闭环控制器与试抬自适应 (`rebot_tactile.controller`)

### `GraspPreset`（6 级有序枚举）
`ULTRA_FRAGILE` (L1) → `FRAGILE` (L2) → `SOFT` (L3) → `STANDARD` (L4) → `HEAVY` (L5) → `FIRM` (L6)

常用方法：
* `GraspPreset.ordered()`：按轻到重返回全部 6 个枚举
* `preset.level`：`1..6` 整数级别
* `GraspPreset.from_level(level)`：按 `1..6` 获取预设
* `preset.next_level()` / `preset.prev_level()`：升降一档

### `GraspConfig`
通过 `GraspConfig.from_preset(preset)` 生成，核心新增参数：
* `enable_bidirectional: bool = True`：开启双向防压碎微松泄力
* `overshoot_ratio: float = 0.25` / `peak_overshoot_ratio: float = 1.12`：触发泄力的过冲比例
* `release_step_mm: float = 0.15` / `max_release_steps: int = 8`：微松步长与上限（永不松过初触位）
* `adaptive_stiffness_step: bool = True`：按实时接触刚度 `dF/dx` 自适应缩放闭合步长
* `kp_scale: float = 1.0`：MIT 位置刚度缩放提示（`0.60..1.00`）

### `TactileGraspController`
```python
ctrl = TactileGraspController(
    reader=reader,
    gripper=gripper,
    config=GraspConfig.from_preset(GraspPreset.STANDARD),
    on_eccentric=None,     # Callable[[float, DualTactileReading], None]
    on_state_change=None,  # Callable[[GraspState, DualTactileReading], None]
)
```
核心方法：
* `grasp(record_history=False) -> GraspResult`：执行 `APPROACH -> TOUCH_ALIGN -> FORCE_REGULATE -> HOLDING`，返回包含 `estimated_stiffness_adc_per_mm`、`stiffness_class`、`overshoot_releases`、`final_force_n` 的结果对象。
* `test_lift_and_adapt(lift_fn, *, lower_fn=None, config=None, on_escalate=None) -> TestLiftResult`：执行试探性微抬并 50 Hz 并发监测滑移；检测到滑动时自动沿 6 级阶梯升档补夹。
* `step_hold() -> SlipEvent`：单步非阻塞防滑监测与微闭补夹（适合嵌入外部 50 Hz 循环）。
* `hold_and_prevent_slip(duration_s=None, stop_condition=None, on_slip=None) -> int`：阻塞式 Stage 4 防滑保持。
* `release(open_position_mm=80.0)`：张开夹爪并重置滑移检测状态。

---

## 5. 统一配置 (`TactileSystemConfig`)

```python
from rebot_tactile import TactileSystemConfig

cfg = TactileSystemConfig.from_yaml("configs/tactile_default.yaml")
reader = cfg.create_reader()          # 自动应用 left_gain / right_gain / force_calibration
grasp_cfg = cfg.build_grasp_config()  # 自动应用 preset / grasp_overrides / slip_overrides
tl_cfg = cfg.build_test_lift_config() # 解析 test_lift: 配置段
```

---

## 6. 命令行工具 (`rebot-tactile`)

| 命令 | 用途 | 常用参数 |
| :--- | :--- | :--- |
| `rebot-tactile scan` | 扫描 USB 串口（自动识别 CH343P / CP2102，跳过主板串口与相机）并探测 SEN0705 | `--probe`, `--all-ports`, `--baud 115200`, `--addr 1` |
| `rebot-tactile udev-rules` | 生成永久 udev 绑定规则（自动屏蔽 Ubuntu `ModemManager`，兼容 CH343P 唯一序列号与同序列号 CP2102） | `--left-port`, `--right-port`, `--left-name`, `--right-name` |
| `rebot-tactile monitor` | 终端实时流式显示双指 4×8 矩阵与特征 | `--left-port`, `--right-port`, `--mock --dual`, `--once` |
| `rebot-tactile view` | 打开 OpenCV 实时双指热图 + CoP + 滑移仪表盘 | `--preset`, `--scale 2000`, `--mock` |
| `rebot-tactile demo` | 运行离线 6 级闭环夹取与滑移抑制演示 | `--preset ultra_fragile..firm`, `--object-width 42`, `--eccentric 0` |
| `rebot-tactile set-addr` | 修改传感器 Modbus 从站地址（单串口级联用） | `--port`, `--old-addr`, `--new-addr` |
