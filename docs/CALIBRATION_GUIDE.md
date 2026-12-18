# 6 步装机触觉标定指南（含左右增益配平与物理力拟合）

装好定制 TPU 软指并贴上 `0.5 mm` PU 防滑贴后，建议运行一次交互式 6 步标定向导（**全程不驱动任何电机，100% 安全**），用于消除左右指装配灵敏度差异、核验指尖方向、拟合可选牛顿力曲线并校准 6 级力控与 2D 滑移参数。

---

## 快速启动

```bash
# 真机运行（默认输出报告至 configs/tactile_calibration_report.json）
python3 examples/07_calibrate_thresholds.py

# 自定义串口或报告路径
python3 examples/07_calibrate_thresholds.py \
  --left-port /dev/tactile_left \
  --right-port /dev/tactile_right \
  --out configs/tactile_calibration_report.json

# 无硬件离线演练整个流程
python3 examples/07_calibrate_thresholds.py --mock
```

操作节奏完全由用户控制：每一步均有实时遥测状态栏，按 `[回车]` 开始、按 `[回车]` 结束、松爪归零确认；任何一步不满意均可输入 `r` 重测或 `s` 跳过。

---

## 6 个步骤详解与实操要点

### 步骤 1/6：空载零漂与底噪标定（Tare）
* 确保两根软指完全张开、不接触任何物体，按 `[回车]` 执行 15 帧平均去零漂。
* **合格标准**：Tare 后空载 `F_total_max` 应接近 `0`（`< 40`）。若偏高，检查排线或手指是否碰到桌面。

### 步骤 2/6：左右指映射 & 指尖方向（`col 0`）核验
* 依次用手指按压**左指最前端**与**右指最前端**。
* **合格标准**：左右指完全隔离（按左指时右指为 0），且 `CoP_l <= 3.0`（说明 `col 0` 对应指尖）。若 `CoP_l > 4.0`，请在 YAML 中将对应手指的 `left_flip_length` 或 `right_flip_length` 设为 `true`。

### 步骤 3/6：左右指等力灵敏度增益配平（强烈推荐！）
* **原理**：用双指居中夹紧一块表面平整、刚性的方块（如积木、铝块、手机边框）。根据牛顿第三定律，左右两指受到完全相等的法向力，SDK 会按几何均值 $\sqrt{L \cdot R}$ 自动计算 `left_gain` 与 `right_gain`。
* **实操关键点**：
  * **力度要适中（单指 `L / R` 均建议在 `400 ~ 1500`）**：避免捏太轻（`< 300` 接近硬件底噪门限导致比值抖动）；
  * 物体务必落在指尖前端 `23 mm` 感应区中部（`CoP_l ≈ 2.5 ~ 4.5`）；
  * 向导会立即将算出的增益应用到 `reader`，让你实时确认配平后的 `bal` 收敛到接近 `0.00`。

### 步骤 4/6：可选物理力（克 / 牛顿）多点标定
* 如手头有标准砝码（例如 `100g / 200g / 500g / 1000g`）或简易推拉力计，可依次垂直压在左指感应区中央，自动拟合单调分段线性曲线 `ForceCalibrationCurve`（`ADC ↔ N`）。
* 没有测力工具时直接按 `s` 跳过即可，不影响 6 级相对力控与滑移闭环。

### 步骤 5/6：三锚点真实物体标定 → 自动插值 6 级力控表
* 依次夹持 3 类代表物体：
  1. **`fragile` (L2)**：空纸杯 / 鸡蛋（轻合到刚好稳住不变形）；
  2. **`standard` (L4)**：积木 / 空塑料瓶（稳固不晃动）；
  3. **`firm` (L6)**：满水瓶 / 金属件（较紧合拢到用力拽不掉）。
* **最容易踩的坑（务必注意！）**：
  * 夹持大直径物体（尤其是 `firm` 档满水瓶）时，**切勿让物体滑到指根非感应区**！如果终端显示 `CoP_l >= 6.2`（脚本会自动告警），说明物体已滑出前端 `23 mm` 感应垫、只有最后一行蹭到边缘，读数会严重偏低，务必把物体往前移到感应区中部按 `r` 重测！
* 完成后向导会自动在对数空间插值输出完整 6 级建议（`ultra_fragile` / `fragile` / `soft` / `standard` / `heavy` / `firm`）。

### 步骤 6/6：2D 滑移灵敏度标定
* 稳稳夹住水瓶或方块，按 `[回车]` 锁定参考点，随后缓慢下拉 `3~5 mm`（也可轻拧测试横向旋转滑移）。
* 向导会同时报告：
  * `max_cop_shift`（纵向位移，默认阈值 `0.38` pitch ≈ `1 mm`）
  * `max_cop_width_shift`（横向旋转位移，默认阈值 `0.45` pitch）
  * `max_force_drop_ratio`（总力跌落比例，默认阈值 `0.20`）

---

## 如何将标定结果同步到配置文件

打开生成的 [configs/tactile_calibration_report.json](../configs/tactile_calibration_report.json)，将确认无误的字段填入 [configs/tactile_default.yaml](../configs/tactile_default.yaml)（或 `rebot_grasp/config/default.yaml` 的 `tactile:` 段）：

```yaml
tactile:
  left_gain: 0.8561
  right_gain: 1.1681
  force_calibration: null   # 若做了步骤 4，粘贴 report["force_calibration"] 即可
  slip_overrides:
    cop_shift_threshold: 0.38
    cop_width_shift_threshold: 0.45
    force_drop_ratio_threshold: 0.20
```

> **经验提示**：对于空纸杯这类极易变形物体，建议在真机实际闭合测试中微调 `fragile` 的 `target_force` 与 `max_peak_taxel`（例如 V13.1 当前基线为 `target_force=510, max_peak_taxel=520, kp_scale=0.70`），以确保零压痕抓取。
