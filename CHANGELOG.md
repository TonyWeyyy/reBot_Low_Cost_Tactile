# Changelog

All notable changes to `rebot-tactile` are documented in this file.

## [2.0.0] - 2026-12-13

### Added
- **V13.1 Stealth-Slim Anti-Splay CH343P Tactile Gripper (`cad/v13_stealth_ch343p_finger/`)**:
  - Ground-up mechanical redesign for the compact purple **WCH CH343P USB-to-TTL module (`28.4 × 12.75 × 6.5 mm` + `6.0 mm` straight pins)** and **DFRobot SEN0705 (4×8)**, shrinking total single-finger volume by **-33.6% vs V11.2 (`33.06 cm³` vs `49.83 cm³`)** with `31.20 mm` height and `29.80 mm` fully flush thickness (`1.53 mm` inset inside the `31.33 mm` silver slider).
  - **Anti-splay 4-layer Fin-Ray architecture**: dual-row `2×2` (`4 × M3×25` pure round `Ø5.85 mm` counterbores + `1.05 mm` Z-rib), rigid front spine backstop on the Cap, thickened `2.40 mm` front sensing wall (`4.1×` bending stiffness) + `2.60 mm` spine, and `0.48°` gentle pre-toe-in for full-surface flush closing contact.
  - **Inverted stepped CH343P cradle & bidirectional Y-locks**: supports bare `1.05 mm` PCB edges level on `Z = 23.60 mm` rails, centers the Type-C port inside a **`9.55 × 11.00 mm` symmetric side-exit window** (fits `≤ 10.6 mm` thick right-angle plugs), and provides rigid forward (`-Y`, steel Type-C shell stop) and rearward (`+Y`, yellow collar step) locks for external closed-cap plug/unplug.
  - **Zero-pinch FPC tail redundancy**: widened entrance throat to **`≥ 2.70 mm`** leading into a shielded tunnel + S-curve strain-relief vault (`+2.7 mm` slack), plus 4 non-protruding side fiducial notches for 0.2 mm sensor alignment.
  - **Multi-tone B601-RS industrial design & zero-support 3D printing**: 4 parts total (identical Left/Right, 0 supports), 3-point flush tripod cap screws (`3 × M3×10`, `0.40 mm` recessed), damped gravity-proof nut pockets (`5.62 mm`), and factory Black+Seeed Lime Green / Titanium Silver color schemes. Includes reproducible OpenCASCADE generator `generate_v13.py` with 23 B-Rep interference & round-trip manifold checks.
- **Native WCH CH343P (`/dev/ttyACM*`, `1a86:55d3`) SDK & CLI adaptation (`rebot_tactile.ports`, `rebot_tactile.cli`)**:
  - Added `KNOWN_USB_TTL_ADAPTERS` and `identify_adapter()` recognizing CH343P, CH9102, CH340/CH341, CP2102, and FTDI chips with chip badges in `rebot-tactile scan`.
  - `discover_tactile_ports(usb_only=True)` now skips non-USB `/dev/ttyS*` ports and avoids probing USB camera CDC endpoints during `--probe` (sub-second probing; `--all-ports` preserves legacy full scan).
  - `generate_udev_rules()` automatically injects `ENV{ID_MM_DEVICE_IGNORE}="1", ENV{ID_MM_PORT_IGNORE}="1"` to block Ubuntu `ModemManager` from hijacking CH343P `/dev/ttyACM*` ports, binds by unique CH343P factory serials, and documents `sudo udevadm settle`.
- **Documentation & tests**: Updated `README.md`, `DFROBOT_SEN0705_BUILD_GUIDE.md`, `configs/tactile_default.yaml`, `docs/`, and added CH343P udev & adapter unit tests (`44 passed`).
- **V13.1 + CH343P real-hardware calibration sync (2026-12-18)**:
  - Re-calibrated on physical V13.1 dual-row anti-splay fingers (`left_gain=0.8561`, `right_gain=1.1681`, balanced `bal: +0.155 -> -0.003`, `0.0` idle baseline/drift).
  - Updated 6-level `GraspConfig.from_preset()` defaults (`320 / 510 / 1550 / 4710 / 6920 / 10160`), `configs/tactile_default.yaml`, and `configs/tactile_calibration_report.json`.

## [0.3.0] - 2026-12-04

### Added
- **Per-finger gain balancing & physical force calibration** (`rebot_tactile.calibration`):
  - `compute_balance_gains()` for equal-force left/right sensitivity normalization (`left_gain`, `right_gain`).
  - `ForceCalibrationCurve` & `TactileCalibration` for monotonic piecewise-linear `ADC <-> Newtons (N) / grams` mapping.
  - `interpolate_six_level_targets()` for log-space 6-level preset generation from 3 anchor measurements.
- **6-level standardized force-control ladder** (`GraspPreset`):
  - Expanded from 3 to 6 ordered tiers (`ultra_fragile`, `fragile`, `soft`, `standard`, `heavy`, `firm`) with `.level`, `.ordered()`, `.from_level()`, `.next_level()`, `.prev_level()`.
  - Synced real-hardware gain-balanced calibration (`left_gain=1.1529`, `right_gain=0.8673`).
- **Bidirectional closed-loop regulation & online stiffness estimation** (`TactileGraspController`):
  - Adaptive closing step scaled by live contact stiffness `dF / dx` (`very_soft` / `soft` / `medium` / `rigid`).
  - Bounded overshoot micro-release (`enable_bidirectional`, `release_step_mm`, `max_release_steps`) to protect fragile items without dropping them.
  - MIT stiffness hint (`kp_scale`) forwarded to compatible gripper drivers (`RebotGraspGripperAdapter`).
- **2D CoP slip detection & cautious micro test-lift adaptation**:
  - Added width-axis `cop_width_shift` detection in `SlipDetector` to catch rotational/tilt slip.
  - Added `TestLiftConfig`, `TestLiftResult`, `TactileGraspController.test_lift_and_adapt()`, and `TactileGraspDriverWrapper.run_test_lift()` for automatic force-level escalation when unknown heavy/slippery objects slip during a 2 cm micro-lift.
- **Upgraded 6-step calibration wizard** (`examples/07_calibrate_thresholds.py`) with equal-force gain balancing, optional Newton curve fitting, low-force warnings, and pad-edge (`CoP_l >= 6.2`) guards.
- **Documentation & packaging**: Added `docs/API_REFERENCE.md`, `docs/CALIBRATION_GUIDE.md`, `examples/08_adaptive_test_lift_demo.py`, `py.typed` (PEP 561), `LICENSE`, and `.gitignore`.

## [0.2.0] - 2026-12-03

### Added
- Drop-in `rebot_grasp` integration (`RebotGraspGripperAdapter`, `TactileGraspDriverWrapper`, `draw_tactile_overlay`).
- Drop-in LeRobot integration (`LeRobotTactileConfig`, `LeRobotTactileAdapter`, `TactileRobotWrapper`).
- Real-time OpenCV heatmap, CoP & slip-detection viewer (`rebot-tactile view` & `examples/06_live_heatmap_viewer.py`).
- Persistent udev rules generator (`rebot-tactile udev-rules`) with automatic fallback for duplicate CP2102 serials.
- Mounted TPU 95A soft-finger + 0.5 mm PU grip-tape calibration report and YAML defaults.

## [0.1.0] - 2026-11-30

### Added
- Pure-Python Modbus RTU driver for DFRobot SEN0705 (4x8) tactile arrays (`SEN0705Sensor`, `MockSEN0705Sensor`).
- 50 Hz multi-threaded asynchronous dual-finger reader (`DualTactileReader`) with auto-reconnect and baseline tare.
- Feature extractor (`FeatureExtractor`), slip detector (`SlipDetector`), and 4-stage Route 1 grasp controller.
- Custom support-free V2 TPU 95A Left/Right mirror finger CAD files (`cad/`).
