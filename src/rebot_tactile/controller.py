"""Route 1 closed-loop tactile grasping controller for reBot Arm B601-RS + DFRobot SEN0705.

Implements the multi-stage closed-loop tactile grasp & adaptive test-lift pipeline:
    1. APPROACH       : Fast closing until initial tactile contact is detected.
    2. TOUCH_ALIGN    : Immediate slowdown, left/right eccentricity check & optional nudge hook.
    3. FORCE_REGULATE : Bidirectional closed-loop force convergence (adaptive stiffness step +
                        overshoot micro-release + peak-taxel & RS-00 torque guards).
    4. TEST_LIFT      : Optional micro-lift (1.5-2.5 cm) with 50 Hz slip monitoring and automatic
                        force escalation when unknown heavy/slippery objects begin to slip.
    5. HOLDING / SLIP : Real-time 50 Hz slip detection (2D CoP drift / force drop) + micro re-grasp.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from enum import Enum
from typing import Callable, List, Optional, Tuple

from .features import SlipDetector, SlipDetectorConfig
from .gripper import GripperInterface
from .reader import DualTactileReader
from .types import (
    DualTactileReading,
    GraspResult,
    GraspState,
    SlipEvent,
    TestLiftResult,
)


class GraspPreset(str, Enum):
    """6-level tactile grasping profiles calibrated for SEN0705 (4x8) + B601-RS.

    Preserves full backward compatibility with the 3 original names (``fragile``, ``standard``,
    ``firm``) while adding intermediate and ultra-gentle tiers for fine multi-level control:
        L1: ULTRA_FRAGILE -> strawberries, tofu, ripe fruit, thin film packaging
        L2: FRAGILE       -> paper cups, eggs, soft cartons
        L3: SOFT          -> bananas, sponges, bread, soft plush/fruit
        L4: STANDARD      -> daily objects, blocks, empty/light plastic bottles
        L5: HEAVY         -> half-full bottles, ceramic mugs, dense daily objects
        L6: FIRM          -> full heavy bottles, metal tools, smooth rigid cylinders
    """

    ULTRA_FRAGILE = "ultra_fragile"
    FRAGILE = "fragile"
    SOFT = "soft"
    STANDARD = "standard"
    HEAVY = "heavy"
    FIRM = "firm"

    @classmethod
    def ordered(cls) -> Tuple["GraspPreset", ...]:
        """Return all 6 presets ordered from lightest (L1) to strongest (L6)."""
        return (
            cls.ULTRA_FRAGILE,
            cls.FRAGILE,
            cls.SOFT,
            cls.STANDARD,
            cls.HEAVY,
            cls.FIRM,
        )

    @property
    def level(self) -> int:
        """1-indexed force level (1 = ULTRA_FRAGILE .. 6 = FIRM)."""
        return self.ordered().index(self) + 1

    @classmethod
    def from_level(cls, level: int) -> "GraspPreset":
        """Map a 1..6 integer level (clamped safely) to a ``GraspPreset``."""
        ladder = cls.ordered()
        idx = max(0, min(len(ladder) - 1, int(level) - 1))
        return ladder[idx]

    def next_level(self) -> "GraspPreset":
        """Return the next higher force preset (or self if already at FIRM)."""
        ladder = self.ordered()
        idx = ladder.index(self)
        return ladder[min(len(ladder) - 1, idx + 1)]

    def prev_level(self) -> "GraspPreset":
        """Return the next lower force preset (or self if already at ULTRA_FRAGILE)."""
        ladder = self.ordered()
        idx = ladder.index(self)
        return ladder[max(0, idx - 1)]


def classify_stiffness(stiffness_adc_per_mm: Optional[float]) -> str:
    """Classify estimated apparent object stiffness ``dF / dx`` (total ADC sum per mm)."""
    if stiffness_adc_per_mm is None or stiffness_adc_per_mm <= 0.0:
        return "unknown"
    if stiffness_adc_per_mm < 180.0:
        return "very_soft"
    if stiffness_adc_per_mm < 550.0:
        return "soft"
    if stiffness_adc_per_mm < 1500.0:
        return "medium"
    return "rigid"


@dataclass
class GraspConfig:
    """Tunable parameters for `TactileGraspController`."""

    # --- Loop timing & jaw limits (B601-RS parallel gripper: ~0..100 mm opening) ---
    control_hz: float = 50.0
    min_position_mm: float = 4.0         # Safety lower jaw width (avoid slamming empty jaws)
    approach_step_mm: float = 1.5        # Step per control tick during APPROACH (e.g. 75 mm/s @ 50Hz)
    fine_step_mm: float = 0.25           # Base fine step per tick during TOUCH_ALIGN & FORCE_REGULATE
    approach_pos_lead_mm: float = 6.0    # MIT lead during empty-air APPROACH (overcomes rail friction; snapped to 0 on touch!)
    max_pos_lead_mm: float = 3.0         # Max MIT command lead during contact regulation (prevents spring overshoot!)
    timeout_s: float = 8.0               # Max seconds allowed for grasp() to reach HOLDING

    # --- Tactile force thresholds (SEN0705 12-bit corrected ADC sum across active fingers) ---
    # Calibrated on mounted B601-RS V13.1 TPU 95A anti-splay fingers + CH343P + 0.5 mm PU grip tape (2026-12-18)
    touch_force_threshold: float = 150.0      # Any single finger F_sum triggering touch slowdown
    target_force: float = 4710.0              # Desired total_force (sum across active fingers) for hold
    max_hold_force: float = 11780.0           # Hard upper force cap during slip recovery / escalation
    max_peak_taxel: float = 1460.0            # Anti-crush single-taxel ceiling (e.g. sharp corner)
    require_both_fingers: bool = True         # Wait for both fingers to touch when dual-finger mode

    # --- Bidirectional force regulation & adaptive stiffness control ---
    enable_bidirectional: bool = True         # Allow micro-opening if force/peak overshoots target
    overshoot_ratio: float = 0.25             # Release slightly if total_force > target_force * (1 + overshoot_ratio)
    peak_overshoot_ratio: float = 1.12        # Release slightly if peak_taxel > max_peak_taxel * ratio
    release_step_mm: float = 0.15             # Micro-open step when relieving overshoot
    max_release_steps: int = 8                # Safety cap on micro-open steps (prevents dropping object)
    adaptive_stiffness_step: bool = True      # Scale closing step down on stiff objects using live dF/dx
    kp_scale: float = 1.0                     # MIT stiffness scale hint for compatible gripper drivers (0.5..1.0)
    preset_name: Optional[str] = "standard"   # Active preset label (if created via from_preset)

    # --- Eccentricity & B601-RS RS-00 motor torque guard ---
    eccentric_balance_threshold: float = 0.45  # |contact_balance| above this flags eccentric contact
    max_torque_nm: float = 3.5                 # RS-00 motor torque ceiling (N*m, max rated 14 N*m)
    auto_tare: bool = True                     # Tare sensor baselines at start of grasp()
    settle_frames: int = 3                     # Stable frames within target band before locking hold

    # --- Lift / hold slip suppression ---
    slip_recovery_step_mm: float = 0.6         # Extra jaw closure per detected slip event
    max_slip_recoveries: int = 6               # Safety cap on total slip re-grasps
    allow_slip_escalation: bool = True         # Auto-escalate preset tier during transport if slip repeats or hits ceiling
    max_slip_escalations: int = 2              # Max preset escalations allowed inside background step_hold()
    slip_config: Optional[SlipDetectorConfig] = None

    @classmethod
    def from_preset(cls, preset: GraspPreset) -> "GraspConfig":
        if preset == GraspPreset.ULTRA_FRAGILE:
            return cls(
                approach_step_mm=0.7,
                fine_step_mm=0.08,
                approach_pos_lead_mm=4.5,
                max_pos_lead_mm=1.4,
                touch_force_threshold=55.0,
                target_force=320.0,
                max_hold_force=610.0,
                max_peak_taxel=350.0,
                release_step_mm=0.10,
                kp_scale=0.60,
                max_torque_nm=0.8,
                slip_recovery_step_mm=0.10,
                max_slip_recoveries=3,
                preset_name=preset.value,
            )
        if preset == GraspPreset.FRAGILE:
            return cls(
                approach_step_mm=0.9,
                fine_step_mm=0.12,
                approach_pos_lead_mm=5.0,
                max_pos_lead_mm=1.8,
                touch_force_threshold=75.0,
                target_force=510.0,
                max_hold_force=970.0,
                max_peak_taxel=520.0,
                release_step_mm=0.12,
                kp_scale=0.70,
                max_torque_nm=1.2,
                slip_recovery_step_mm=0.15,
                max_slip_recoveries=3,
                preset_name=preset.value,
            )
        if preset == GraspPreset.SOFT:
            return cls(
                approach_step_mm=1.2,
                fine_step_mm=0.18,
                approach_pos_lead_mm=5.5,
                max_pos_lead_mm=2.4,
                touch_force_threshold=100.0,
                target_force=1550.0,
                max_hold_force=3260.0,
                max_peak_taxel=870.0,
                release_step_mm=0.14,
                kp_scale=0.85,
                max_torque_nm=2.0,
                slip_recovery_step_mm=0.30,
                max_slip_recoveries=5,
                preset_name=preset.value,
            )
        if preset == GraspPreset.HEAVY:
            return cls(
                approach_step_mm=1.6,
                fine_step_mm=0.30,
                approach_pos_lead_mm=6.5,
                max_pos_lead_mm=3.5,
                touch_force_threshold=180.0,
                target_force=6920.0,
                max_hold_force=14530.0,
                max_peak_taxel=1600.0,
                release_step_mm=0.18,
                kp_scale=1.0,
                max_torque_nm=4.5,
                slip_recovery_step_mm=0.70,
                max_slip_recoveries=6,
                preset_name=preset.value,
            )
        if preset == GraspPreset.FIRM:
            return cls(
                approach_step_mm=1.8,
                fine_step_mm=0.35,
                approach_pos_lead_mm=7.0,
                max_pos_lead_mm=4.0,
                touch_force_threshold=220.0,
                target_force=10160.0,
                max_hold_force=19310.0,
                max_peak_taxel=1760.0,
                release_step_mm=0.20,
                kp_scale=1.0,
                max_torque_nm=5.5,
                slip_recovery_step_mm=0.8,
                preset_name=preset.value,
            )
        cfg = cls()
        cfg.preset_name = GraspPreset.STANDARD.value
        return cfg


@dataclass
class TestLiftConfig:
    """Configuration for micro test-lift + slip-triggered adaptive force escalation."""

    __test__ = False

    enabled: bool = True
    lift_distance_m: float = 0.02        # 2 cm cautious test lift before full retreat/transfer
    lift_duration_s: float = 0.8         # Slow lift duration to keep inertial transients gentle
    hold_observe_s: float = 0.35         # Post-lift slip observation window at lifted height
    max_escalations: int = 3             # Max adaptive force escalations during a single grasp
    force_escalation_factor: float = 1.45  # Fallback multiplier when not stepping preset ladder
    escalate_by_preset: bool = True      # Prefer stepping GraspPreset.next_level() when available
    tighten_timeout_s: float = 2.0       # Max time for each escalation re-tighten pass
    min_contact_ratio: float = 0.25      # Below this fraction of hold ref (and no contact) = dropped


class TactileGraspController:
    """Closed-loop Route 1 tactile grasp, bidirectional force regulation & test-lift controller.

    Designed for direct embedding into B601-RS Python SDK scripts, ROS 2 nodes, or
    custom manipulation pipelines.
    """

    def __init__(
        self,
        reader: DualTactileReader,
        gripper: GripperInterface,
        config: Optional[GraspConfig] = None,
        on_eccentric: Optional[Callable[[float, DualTactileReading], None]] = None,
        on_state_change: Optional[Callable[[GraspState, DualTactileReading], None]] = None,
    ) -> None:
        self.reader = reader
        self.gripper = gripper
        self.config = config or GraspConfig()
        self.on_eccentric = on_eccentric
        self.on_state_change = on_state_change
        self.slip_detector = SlipDetector(self.config.slip_config)

        self._state = GraspState.IDLE
        self._cmd_pos_mm: float = 0.0
        self._slip_recoveries: int = 0
        self._slip_escalations: int = 0
        self._last_slip_recovered: bool = False
        self._last_slip_escalated: bool = False
        self._last_stiffness_adc_per_mm: Optional[float] = None

    @property
    def state(self) -> GraspState:
        return self._state

    @property
    def last_slip_recovered(self) -> bool:
        """True if the most recent `step_hold()` call executed a tightening recovery step."""
        return self._last_slip_recovered

    @property
    def last_slip_escalated(self) -> bool:
        """True if the most recent `step_hold()` call escalated the grasp force tier."""
        return self._last_slip_escalated

    @property
    def slip_recoveries(self) -> int:
        """Total slip-recovery tightening actions executed since the last `grasp()`."""
        return self._slip_recoveries

    @property
    def slip_escalations(self) -> int:
        """Total automatic force-tier escalations executed during background `step_hold()`."""
        return self._slip_escalations

    @property
    def last_estimated_stiffness(self) -> Optional[float]:
        """Most recent apparent contact stiffness estimate (ADC sum / mm)."""
        return self._last_stiffness_adc_per_mm

    def _set_state(self, new_state: GraspState, reading: Optional[DualTactileReading] = None) -> None:
        if new_state != self._state:
            self._state = new_state
            if self.on_state_change is not None and reading is not None:
                self.on_state_change(new_state, reading)

    @staticmethod
    def _estimate_stiffness(samples: List[Tuple[float, float]]) -> Optional[float]:
        """Fit apparent linear contact stiffness ``-dF / d(pos_mm)`` from contact samples."""
        if len(samples) < 2:
            return None
        pos_0, f_0 = samples[0]
        pos_n, f_n = samples[-1]
        dx = pos_0 - pos_n  # positive as jaw closes
        df = f_n - f_0
        if dx < 0.15 or df <= 10.0:
            return None
        return float(df / dx)

    def _compute_adaptive_step(
        self,
        cfg: GraspConfig,
        current_force: float,
        stiffness_est: Optional[float],
    ) -> float:
        """Scale fine closing step down when approaching target on stiff objects."""
        step = float(cfg.fine_step_mm)
        if not cfg.adaptive_stiffness_step or stiffness_est is None or stiffness_est <= 1e-3:
            return step
        remaining = max(0.0, cfg.target_force - current_force)
        # Predict displacement needed to reach target; damp by 0.45 to prevent overshoot
        desired_dx = 0.45 * (remaining / stiffness_est)
        min_step = max(0.04, 0.25 * step)
        return float(max(min_step, min(step, desired_dx)))

    def grasp(self, record_history: bool = False) -> GraspResult:
        """Execute stages 1 -> 3 (APPROACH -> TOUCH_ALIGN -> FORCE_REGULATE -> HOLDING).

        Returns a `GraspResult` describing whether a stable, protected grasp was achieved,
        including estimated apparent stiffness and any overshoot micro-releases.
        """
        cfg = self.config
        if not self.reader.is_running:
            self.reader.start()

        if cfg.auto_tare:
            self.reader.tare(samples=6)

        # Forward per-preset MIT stiffness hint when the gripper adapter supports it
        if hasattr(self.gripper, "set_kp_scale"):
            try:
                self.gripper.set_kp_scale(float(cfg.kp_scale))
            except Exception:
                pass

        self.slip_detector.reset()
        self._slip_recoveries = 0
        self._slip_escalations = 0
        self._last_stiffness_adc_per_mm = None
        t_start = time.monotonic()
        period = 1.0 / max(1.0, cfg.control_hz)

        g_state = self.gripper.get_state()
        self._cmd_pos_mm = g_state.position_mm
        reading = self.reader.read_latest()
        self._set_state(GraspState.APPROACH, reading)

        eccentric_warned = False
        torque_limited = False
        settle_count = 0
        overshoot_releases = 0
        touch_pos_mm: Optional[float] = None
        stiffness_samples: List[Tuple[float, float]] = []
        stiffness_est: Optional[float] = None
        history = []

        while (time.monotonic() - t_start) < cfg.timeout_s:
            tick_t0 = time.monotonic()
            reading = self.reader.read_latest()
            g_state = self.gripper.get_state()

            if record_history:
                history.append(
                    {
                        "t": tick_t0 - t_start,
                        "state": self._state.value,
                        "pos_mm": g_state.position_mm,
                        "torque_nm": g_state.torque_nm,
                        "total_force": reading.total_force,
                        "total_force_n": reading.total_force_n,
                        "peak_taxel": reading.peak_taxel,
                        "balance": reading.contact_balance,
                    }
                )

            # Hard RS-00 motor torque guard (uses abs() because RS closing torque is negative!)
            if g_state.torque_nm is not None and abs(g_state.torque_nm) >= (cfg.max_torque_nm - 1e-6):
                torque_limited = True
                self._cmd_pos_mm = max(cfg.min_position_mm, g_state.position_mm)
                self.gripper.command_position(self._cmd_pos_mm, max_torque_nm=cfg.max_torque_nm)
                if reading.total_force < cfg.touch_force_threshold:
                    # Allow one tactile poll cycle to catch up with faster motor-torque telemetry
                    time.sleep(min(0.02, max(0.005, period)))
                    reading = self.reader.read_latest()
                self._last_stiffness_adc_per_mm = stiffness_est
                if reading.total_force >= cfg.touch_force_threshold:
                    self.slip_detector.lock_reference(reading)
                    self._set_state(GraspState.HOLDING, reading)
                    return GraspResult(
                        success=True,
                        final_state=GraspState.HOLDING,
                        reason="Holding at RS-00 torque safety limit",
                        final_position_mm=g_state.position_mm,
                        final_force=reading.total_force,
                        peak_taxel=reading.peak_taxel,
                        contact_balance=reading.contact_balance,
                        eccentric_warning=eccentric_warned,
                        elapsed_s=time.monotonic() - t_start,
                        torque_limited=True,
                        overshoot_releases=overshoot_releases,
                        estimated_stiffness_adc_per_mm=stiffness_est,
                        stiffness_class=classify_stiffness(stiffness_est),
                        final_force_n=reading.total_force_n,
                        preset_name=cfg.preset_name,
                        history=history,
                    )
                self._set_state(GraspState.FAILED, reading)
                return GraspResult(
                    success=False,
                    final_state=GraspState.FAILED,
                    reason="RS-00 torque limit hit without tactile contact (possible jam)",
                    final_position_mm=g_state.position_mm,
                    final_force=reading.total_force,
                    peak_taxel=reading.peak_taxel,
                    contact_balance=reading.contact_balance,
                    eccentric_warning=eccentric_warned,
                    elapsed_s=time.monotonic() - t_start,
                    torque_limited=True,
                    overshoot_releases=overshoot_releases,
                    estimated_stiffness_adc_per_mm=stiffness_est,
                    stiffness_class=classify_stiffness(stiffness_est),
                    final_force_n=reading.total_force_n,
                    preset_name=cfg.preset_name,
                    history=history,
                )

            # Stage 1: APPROACH (fast close until first touch, with bounded MIT lead)
            if self._state == GraspState.APPROACH:
                if reading.max_finger_force >= cfg.touch_force_threshold:
                    # Immediately brake & cancel any accumulated MIT position lag on first touch!
                    touch_pos_mm = g_state.position_mm
                    stiffness_samples.append((g_state.position_mm, reading.total_force))
                    self._cmd_pos_mm = max(cfg.min_position_mm, g_state.position_mm)
                    self.gripper.command_position(self._cmd_pos_mm, max_torque_nm=cfg.max_torque_nm)
                    self._set_state(GraspState.TOUCH_ALIGN, reading)
                else:
                    lead_floor = g_state.position_mm - max(cfg.approach_step_mm, cfg.approach_pos_lead_mm)
                    next_pos = max(self._cmd_pos_mm - cfg.approach_step_mm, lead_floor)
                    if next_pos <= cfg.min_position_mm:
                        self._cmd_pos_mm = cfg.min_position_mm
                        self.gripper.command_position(self._cmd_pos_mm, max_torque_nm=cfg.max_torque_nm)
                        self._set_state(GraspState.FAILED, reading)
                        return GraspResult(
                            success=False,
                            final_state=GraspState.FAILED,
                            reason="Reached min_position_mm without detecting object",
                            final_position_mm=self._cmd_pos_mm,
                            final_force=reading.total_force,
                            peak_taxel=reading.peak_taxel,
                            contact_balance=reading.contact_balance,
                            eccentric_warning=eccentric_warned,
                            elapsed_s=time.monotonic() - t_start,
                            preset_name=cfg.preset_name,
                            history=history,
                        )
                    self._cmd_pos_mm = next_pos
                    self.gripper.command_position(self._cmd_pos_mm, max_torque_nm=cfg.max_torque_nm)

            # Stage 2: TOUCH_ALIGN (slow down, detect single-sided eccentric contact)
            if self._state == GraspState.TOUCH_ALIGN:
                balance = reading.contact_balance
                if abs(balance) > cfg.eccentric_balance_threshold:
                    eccentric_warned = True
                    if self.on_eccentric is not None:
                        self.on_eccentric(balance, reading)

                if reading.any_contact:
                    if touch_pos_mm is None:
                        touch_pos_mm = g_state.position_mm
                    stiffness_samples.append((g_state.position_mm, reading.total_force))
                    stiffness_est = self._estimate_stiffness(stiffness_samples) or stiffness_est

                ready_for_force = reading.both_contact if cfg.require_both_fingers else reading.any_contact
                # When require_both_fingers=True and only 1 finger has touched so far, allow a small
                # self-centering margin (1.6x peak / 1.5x target) before bailing out to FORCE_REGULATE
                # so lightweight objects (e.g. paper cups) can slide into symmetric two-finger contact.
                single_finger_guard = (
                    reading.total_force >= cfg.target_force * 1.5
                    or reading.peak_taxel >= cfg.max_peak_taxel * 1.6
                )
                if ready_for_force or (
                    single_finger_guard
                    if cfg.require_both_fingers
                    else (reading.total_force >= cfg.target_force or reading.peak_taxel >= cfg.max_peak_taxel)
                ):
                    self._set_state(GraspState.FORCE_REGULATE, reading)
                else:
                    fine_lead = cfg.max_pos_lead_mm
                    next_pos = max(
                        self._cmd_pos_mm - cfg.fine_step_mm,
                        g_state.position_mm - max(cfg.fine_step_mm, fine_lead),
                    )
                    if next_pos <= cfg.min_position_mm:
                        # Single-sided contact reached floor -> transition to force regulate
                        self._set_state(GraspState.FORCE_REGULATE, reading)
                    else:
                        self._cmd_pos_mm = next_pos
                        self.gripper.command_position(self._cmd_pos_mm, max_torque_nm=cfg.max_torque_nm)

            # Stage 3: FORCE_REGULATE (bidirectional force convergence + anti-crush overshoot relief)
            if self._state == GraspState.FORCE_REGULATE:
                if reading.any_contact:
                    stiffness_samples.append((g_state.position_mm, reading.total_force))
                    est = self._estimate_stiffness(stiffness_samples)
                    if est is not None:
                        stiffness_est = est

                force_ok = reading.total_force >= cfg.target_force
                peak_hit = reading.peak_taxel >= cfg.max_peak_taxel
                force_overshoot = (
                    cfg.enable_bidirectional
                    and cfg.overshoot_ratio > 0.0
                    and reading.total_force > cfg.target_force * (1.0 + cfg.overshoot_ratio)
                )
                peak_overshoot = (
                    cfg.enable_bidirectional
                    and cfg.peak_overshoot_ratio > 1.0
                    and reading.peak_taxel > cfg.max_peak_taxel * cfg.peak_overshoot_ratio
                )
                can_release = (
                    overshoot_releases < cfg.max_release_steps
                    and (touch_pos_mm is None or (g_state.position_mm + cfg.release_step_mm) <= (touch_pos_mm + 0.25))
                )

                if (force_overshoot or peak_overshoot) and can_release:
                    # Bidirectional micro-relief: open slightly to protect fragile objects from overshoot
                    settle_count = 0
                    overshoot_releases += 1
                    next_open = g_state.position_mm + cfg.release_step_mm
                    if touch_pos_mm is not None:
                        next_open = min(next_open, touch_pos_mm + 0.25)
                    self._cmd_pos_mm = next_open
                    self.gripper.command_position(self._cmd_pos_mm, max_torque_nm=cfg.max_torque_nm)
                elif force_ok or peak_hit:
                    if settle_count == 0:
                        # Freeze jaw immediately at current physical position to stop MIT spring coasting
                        self._cmd_pos_mm = max(cfg.min_position_mm, g_state.position_mm)
                        self.gripper.command_position(self._cmd_pos_mm, max_torque_nm=cfg.max_torque_nm)
                    settle_count += 1
                    if settle_count >= cfg.settle_frames:
                        self._last_stiffness_adc_per_mm = stiffness_est
                        self.slip_detector.lock_reference(reading)
                        self._set_state(GraspState.HOLDING, reading)
                        reason = (
                            "Holding at anti-crush peak taxel ceiling"
                            if (peak_hit and not force_ok)
                            else "Target tactile hold force reached"
                        )
                        return GraspResult(
                            success=True,
                            final_state=GraspState.HOLDING,
                            reason=reason,
                            final_position_mm=g_state.position_mm,
                            final_force=reading.total_force,
                            peak_taxel=reading.peak_taxel,
                            contact_balance=reading.contact_balance,
                            eccentric_warning=eccentric_warned,
                            elapsed_s=time.monotonic() - t_start,
                            torque_limited=torque_limited,
                            overshoot_releases=overshoot_releases,
                            estimated_stiffness_adc_per_mm=stiffness_est,
                            stiffness_class=classify_stiffness(stiffness_est),
                            final_force_n=reading.total_force_n,
                            preset_name=cfg.preset_name,
                            history=history,
                        )
                else:
                    settle_count = 0
                    step_mm = self._compute_adaptive_step(cfg, reading.total_force, stiffness_est)
                    fine_lead = cfg.max_pos_lead_mm
                    next_pos = max(
                        self._cmd_pos_mm - step_mm,
                        g_state.position_mm - max(step_mm, fine_lead),
                    )
                    if next_pos <= cfg.min_position_mm:
                        self._cmd_pos_mm = cfg.min_position_mm
                        self.gripper.command_position(self._cmd_pos_mm, max_torque_nm=cfg.max_torque_nm)
                        self._last_stiffness_adc_per_mm = stiffness_est
                        if reading.any_contact:
                            self.slip_detector.lock_reference(reading)
                            self._set_state(GraspState.HOLDING, reading)
                            return GraspResult(
                                success=True,
                                final_state=GraspState.HOLDING,
                                reason="Holding at min_position_mm with contact",
                                final_position_mm=self._cmd_pos_mm,
                                final_force=reading.total_force,
                                peak_taxel=reading.peak_taxel,
                                contact_balance=reading.contact_balance,
                                eccentric_warning=eccentric_warned,
                                elapsed_s=time.monotonic() - t_start,
                                overshoot_releases=overshoot_releases,
                                estimated_stiffness_adc_per_mm=stiffness_est,
                                stiffness_class=classify_stiffness(stiffness_est),
                                final_force_n=reading.total_force_n,
                                preset_name=cfg.preset_name,
                                history=history,
                            )
                        self._set_state(GraspState.FAILED, reading)
                        return GraspResult(
                            success=False,
                            final_state=GraspState.FAILED,
                            reason="Lost object contact during force regulation",
                            final_position_mm=self._cmd_pos_mm,
                            final_force=reading.total_force,
                            peak_taxel=reading.peak_taxel,
                            contact_balance=reading.contact_balance,
                            eccentric_warning=eccentric_warned,
                            elapsed_s=time.monotonic() - t_start,
                            overshoot_releases=overshoot_releases,
                            estimated_stiffness_adc_per_mm=stiffness_est,
                            stiffness_class=classify_stiffness(stiffness_est),
                            final_force_n=reading.total_force_n,
                            preset_name=cfg.preset_name,
                            history=history,
                        )
                    self._cmd_pos_mm = next_pos
                    self.gripper.command_position(self._cmd_pos_mm, max_torque_nm=cfg.max_torque_nm)

            dt = time.monotonic() - tick_t0
            if dt < period:
                time.sleep(period - dt)

        self._last_stiffness_adc_per_mm = stiffness_est
        self._set_state(GraspState.FAILED, reading)
        return GraspResult(
            success=False,
            final_state=GraspState.FAILED,
            reason=f"Grasp timed out after {cfg.timeout_s:.1f}s",
            final_position_mm=self.gripper.get_state().position_mm,
            final_force=reading.total_force,
            peak_taxel=reading.peak_taxel,
            contact_balance=reading.contact_balance,
            eccentric_warning=eccentric_warned,
            elapsed_s=time.monotonic() - t_start,
            overshoot_releases=overshoot_releases,
            estimated_stiffness_adc_per_mm=stiffness_est,
            stiffness_class=classify_stiffness(stiffness_est),
            final_force_n=reading.total_force_n,
            preset_name=cfg.preset_name,
            history=history,
        )

    def _escalate_config_in_place(self, test_cfg: TestLiftConfig) -> Tuple[bool, str]:
        """Raise target force / safety ceilings by one preset tier or escalation factor."""
        cfg = self.config
        if test_cfg.escalate_by_preset and cfg.preset_name:
            try:
                cur = GraspPreset(cfg.preset_name)
                nxt = cur.next_level()
                if nxt != cur:
                    nxt_cfg = GraspConfig.from_preset(nxt)
                    cfg.preset_name = nxt.value
                    cfg.target_force = max(cfg.target_force * 1.15, nxt_cfg.target_force)
                    cfg.max_peak_taxel = max(cfg.max_peak_taxel, nxt_cfg.max_peak_taxel)
                    cfg.max_hold_force = max(cfg.max_hold_force, nxt_cfg.max_hold_force)
                    cfg.max_torque_nm = max(cfg.max_torque_nm, nxt_cfg.max_torque_nm)
                    cfg.fine_step_mm = nxt_cfg.fine_step_mm
                    cfg.slip_recovery_step_mm = nxt_cfg.slip_recovery_step_mm
                    cfg.kp_scale = nxt_cfg.kp_scale
                    if hasattr(self.gripper, "set_kp_scale"):
                        try:
                            self.gripper.set_kp_scale(float(cfg.kp_scale))
                        except Exception:
                            pass
                    return True, f"preset {cur.value} -> {nxt.value} (target={cfg.target_force:.0f})"
            except ValueError:
                pass

        # Fallback: multiplicative target boost within max_hold_force ceiling
        new_target = min(cfg.max_hold_force, cfg.target_force * max(1.1, test_cfg.force_escalation_factor))
        if new_target <= cfg.target_force + 1.0:
            return False, "Already at max_hold_force ceiling"
        cfg.target_force = new_target
        return True, f"target_force -> {cfg.target_force:.0f}"

    def _tighten_to_current_target(self, timeout_s: float = 2.0) -> bool:
        """Close gently until reaching the escalated ``config.target_force`` or safety guard."""
        cfg = self.config
        period = 1.0 / max(1.0, cfg.control_hz)
        deadline = time.monotonic() + max(0.1, float(timeout_s))
        g_state = self.gripper.get_state()
        self._cmd_pos_mm = min(self._cmd_pos_mm, g_state.position_mm)
        settle = 0

        while time.monotonic() < deadline:
            t0 = time.monotonic()
            reading = self.reader.read_latest()
            g_state = self.gripper.get_state()

            if g_state.torque_nm is not None and abs(g_state.torque_nm) >= (cfg.max_torque_nm - 1e-6):
                self._cmd_pos_mm = max(cfg.min_position_mm, g_state.position_mm)
                self.gripper.command_position(self._cmd_pos_mm, max_torque_nm=cfg.max_torque_nm)
                return reading.any_contact

            if reading.total_force >= cfg.target_force or reading.peak_taxel >= cfg.max_peak_taxel:
                if settle == 0:
                    self._cmd_pos_mm = max(cfg.min_position_mm, g_state.position_mm)
                    self.gripper.command_position(self._cmd_pos_mm, max_torque_nm=cfg.max_torque_nm)
                settle += 1
                if settle >= max(1, min(2, cfg.settle_frames)):
                    return True
            else:
                settle = 0
                step_mm = self._compute_adaptive_step(cfg, reading.total_force, self._last_stiffness_adc_per_mm)
                next_pos = max(
                    cfg.min_position_mm,
                    self._cmd_pos_mm - step_mm,
                    g_state.position_mm - max(step_mm, cfg.max_pos_lead_mm),
                )
                if next_pos <= cfg.min_position_mm:
                    self._cmd_pos_mm = cfg.min_position_mm
                    self.gripper.command_position(self._cmd_pos_mm, max_torque_nm=cfg.max_torque_nm)
                    return reading.any_contact
                self._cmd_pos_mm = next_pos
                self.gripper.command_position(self._cmd_pos_mm, max_torque_nm=cfg.max_torque_nm)

            dt = time.monotonic() - t0
            if dt < period:
                time.sleep(period - dt)
        return self.reader.read_latest().any_contact

    def test_lift_and_adapt(
        self,
        lift_fn: Callable[[], bool],
        *,
        lower_fn: Optional[Callable[[], bool]] = None,
        config: Optional[TestLiftConfig] = None,
        on_escalate: Optional[Callable[[int, str, DualTactileReading], None]] = None,
    ) -> TestLiftResult:
        """Perform a cautious micro-lift (e.g. +2 cm) while monitoring 50 Hz slip and auto-escalating force.

        If incipient slip occurs during the lift or post-lift hold window, the controller
        escalates grip force (stepping up the 6-level preset ladder or multiplying ``target_force``)
        within peak-taxel and RS-00 torque safety guardrails until the object holds cleanly.
        """
        tcfg = config or TestLiftConfig()
        t_start = time.monotonic()
        period = 1.0 / max(1.0, self.config.control_hz)

        ref_reading = self.reader.read_latest()
        ref_force = ref_reading.total_force
        self.slip_detector.lock_reference(ref_reading)
        self._set_state(GraspState.TEST_LIFT, ref_reading)

        # Monitor 50 Hz tactile slip concurrently while the arm executes the short micro-lift
        slip_events: List[SlipEvent] = []
        lost_contact = False
        mon_stop = threading.Event()

        def _monitor_during_lift() -> None:
            nonlocal lost_contact
            while not mon_stop.is_set():
                t0 = time.monotonic()
                rd = self.reader.read_latest()
                ev = self.slip_detector.update(rd)
                if ev.slipping:
                    slip_events.append(ev)
                if (
                    ref_force > self.config.touch_force_threshold
                    and not rd.any_contact
                    and rd.total_force < ref_force * tcfg.min_contact_ratio
                ):
                    lost_contact = True
                dt = time.monotonic() - t0
                if dt < period:
                    mon_stop.wait(period - dt)

        mon_thread = threading.Thread(target=_monitor_during_lift, name="tactile-test-lift-mon", daemon=True)
        mon_thread.start()
        try:
            lift_ok = bool(lift_fn())
        finally:
            mon_stop.set()
            mon_thread.join(timeout=1.0)

        if not lift_ok:
            rd = self.reader.read_latest()
            self._set_state(GraspState.HOLDING, rd)
            return TestLiftResult(
                success=False,
                slipped=bool(slip_events),
                escalations=0,
                final_force=rd.total_force,
                peak_taxel=rd.peak_taxel,
                final_position_mm=self.gripper.get_state().position_mm,
                reason="Test-lift motion callback failed",
                final_preset=self.config.preset_name,
                final_force_n=rd.total_force_n,
                elapsed_s=time.monotonic() - t_start,
            )

        # Observe post-lift stability and escalate force if slip occurred during lift or hold
        escalations = 0
        any_slipped = bool(slip_events)

        for attempt in range(tcfg.max_escalations + 1):
            rd = self.reader.read_latest()
            if lost_contact or (not rd.any_contact and rd.total_force < max(30.0, 0.4 * self.config.touch_force_threshold)):
                if lower_fn is not None:
                    try:
                        lower_fn()
                    except Exception:
                        pass
                self._set_state(GraspState.FAILED, rd)
                return TestLiftResult(
                    success=False,
                    slipped=True,
                    escalations=escalations,
                    final_force=rd.total_force,
                    peak_taxel=rd.peak_taxel,
                    final_position_mm=self.gripper.get_state().position_mm,
                    reason="Object lost contact during test-lift",
                    final_preset=self.config.preset_name,
                    final_force_n=rd.total_force_n,
                    elapsed_s=time.monotonic() - t_start,
                )

            # Observe steady hold at lifted height (if slip already happened during lift, escalate immediately)
            obs_slip = bool(slip_events) if attempt == 0 else False
            if not obs_slip:
                obs_deadline = time.monotonic() + max(0.05, float(tcfg.hold_observe_s))
                while time.monotonic() < obs_deadline:
                    t0 = time.monotonic()
                    rd = self.reader.read_latest()
                    ev = self.slip_detector.update(rd)
                    if ev.slipping:
                        obs_slip = True
                        any_slipped = True
                        break
                    if not rd.any_contact and rd.total_force < max(30.0, 0.4 * self.config.touch_force_threshold):
                        lost_contact = True
                        obs_slip = True
                        any_slipped = True
                        break
                    dt = time.monotonic() - t0
                    if dt < period:
                        time.sleep(period - dt)

            if not obs_slip:
                rd = self.reader.read_latest()
                self.slip_detector.lock_reference(rd)
                self._set_state(GraspState.HOLDING, rd)
                reason = (
                    f"Test-lift stabilized after {escalations} escalation(s)"
                    if escalations > 0
                    else "Test-lift stable with no slip"
                )
                return TestLiftResult(
                    success=True,
                    slipped=any_slipped,
                    escalations=escalations,
                    final_force=rd.total_force,
                    peak_taxel=rd.peak_taxel,
                    final_position_mm=self.gripper.get_state().position_mm,
                    reason=reason,
                    final_preset=self.config.preset_name,
                    final_force_n=rd.total_force_n,
                    elapsed_s=time.monotonic() - t_start,
                )

            if lost_contact or attempt >= tcfg.max_escalations:
                break

            # Escalate force level & re-tighten smoothly under peak/torque guardrails
            escalated, detail = self._escalate_config_in_place(tcfg)
            if not escalated:
                break
            escalations += 1
            self._set_state(GraspState.SLIP_RECOVERY, self.reader.read_latest())
            if on_escalate is not None:
                on_escalate(escalations, detail, self.reader.read_latest())
            still_contact = self._tighten_to_current_target(timeout_s=tcfg.tighten_timeout_s)
            rd_after = self.reader.read_latest()
            if not still_contact:
                lost_contact = True
                break
            self.slip_detector.lock_reference(rd_after)
            self._set_state(GraspState.TEST_LIFT, rd_after)

        rd = self.reader.read_latest()
        still_held = rd.any_contact and not lost_contact
        self.slip_detector.lock_reference(rd)
        self._set_state(GraspState.HOLDING if still_held else GraspState.FAILED, rd)
        return TestLiftResult(
            success=still_held,
            slipped=True,
            escalations=escalations,
            final_force=rd.total_force,
            peak_taxel=rd.peak_taxel,
            final_position_mm=self.gripper.get_state().position_mm,
            reason=(
                "Test-lift reached escalation ceiling while maintaining contact"
                if still_held
                else "Object slipped and lost contact despite escalation"
            ),
            final_preset=self.config.preset_name,
            final_force_n=rd.total_force_n,
            elapsed_s=time.monotonic() - t_start,
        )

    def step_hold(self) -> SlipEvent:
        """Execute ONE non-blocking hold/slip-suppression control tick.

        Call this inside your own B601-RS lift/transport loop at ~50 Hz.
        When `allow_slip_escalation=True` and slip repeats or hits the current tier's peak/hold
        ceiling (e.g. a heavy object inside a paper cup starts sliding during retreat), this
        automatically escalates one preset tier (e.g. `fragile -> soft`) within hardware safety
        limits so the gripper can save the object mid-air.
        """
        cfg = self.config
        self._last_slip_recovered = False
        self._last_slip_escalated = False
        reading = self.reader.read_latest()
        g_state = self.gripper.get_state()
        event = self.slip_detector.update(reading)

        if event.slipping:
            under_force_cap = (
                reading.total_force < cfg.max_hold_force
                and reading.peak_taxel < cfg.max_peak_taxel
            )
            under_torque_cap = (
                g_state.torque_nm is None or abs(g_state.torque_nm) < cfg.max_torque_nm
            )
            # Only auto-escalate preset mid-air for genuine slip (CoP shift or steep >=32% drop),
            # not mild ~20% viscoelastic relaxation of plush/foam objects, and cap soft/very_soft
            # objects at `standard` (L4) so they never ratchet up into `heavy`/`firm`.
            genuine_slip = (
                event.cop_shift >= 0.35
                or event.cop_width_shift >= 0.35
                or event.force_drop_ratio >= 0.32
            )
            soft_object_cap_hit = False
            if self._last_stiffness_adc_per_mm is not None and self._last_stiffness_adc_per_mm < 450.0:
                try:
                    if cfg.preset_name and GraspPreset(cfg.preset_name).level >= GraspPreset.STANDARD.level:
                        soft_object_cap_hit = True
                except ValueError:
                    pass
            needs_escalation = (
                cfg.allow_slip_escalation
                and genuine_slip
                and not soft_object_cap_hit
                and self._slip_escalations < cfg.max_slip_escalations
                and (
                    not under_force_cap
                    or self._slip_recoveries >= max(1, cfg.max_slip_recoveries - 2)
                )
            )
            if needs_escalation and under_torque_cap:
                escalated, _ = self._escalate_config_in_place(TestLiftConfig(escalate_by_preset=True))
                if escalated:
                    self._slip_escalations += 1
                    self._last_slip_escalated = True
                    cfg.max_slip_recoveries = max(cfg.max_slip_recoveries, self._slip_recoveries + 4)
                    under_force_cap = (
                        reading.total_force < cfg.max_hold_force
                        and reading.peak_taxel < cfg.max_peak_taxel
                    )
                    under_torque_cap = (
                        g_state.torque_nm is None or abs(g_state.torque_nm) < cfg.max_torque_nm
                    )

            if self._slip_recoveries < cfg.max_slip_recoveries and under_force_cap and under_torque_cap:
                self._set_state(GraspState.SLIP_RECOVERY, reading)
                base_pos = min(self._cmd_pos_mm, g_state.position_mm)
                self._cmd_pos_mm = max(cfg.min_position_mm, base_pos - cfg.slip_recovery_step_mm)
                self.gripper.command_position(self._cmd_pos_mm, max_torque_nm=cfg.max_torque_nm)
                self._slip_recoveries += 1
                self._last_slip_recovered = True
                # Re-lock slip baseline after micro-tighten so sustained CoP offset doesn't runaway
                time.sleep(0.01)
                self.slip_detector.lock_reference(self.reader.read_latest())
                self._set_state(GraspState.HOLDING, self.reader.read_latest())
            elif reading.total_force >= cfg.max_hold_force or reading.peak_taxel >= cfg.max_peak_taxel:
                # Already at escalated force/peak ceiling -> re-lock CoP baseline so it doesn't spam false slip forever
                self.slip_detector.lock_reference(reading)
        return event

    def hold_and_prevent_slip(
        self,
        duration_s: Optional[float] = None,
        stop_condition: Optional[Callable[[], bool]] = None,
        on_slip: Optional[Callable[[SlipEvent, DualTactileReading], None]] = None,
    ) -> int:
        """Blocking Stage 4 loop: hold object and suppress slip while lifting/moving.

        Args:
            duration_s: Hold for this many seconds (optional if `stop_condition` is set).
            stop_condition: Callable returning True when lift/transport finishes.
            on_slip: Optional callback triggered on each detected slip event.

        Returns:
            Number of slip-recovery micro-tightening actions executed.
        """
        if duration_s is None and stop_condition is None:
            raise ValueError("Provide either `duration_s` or `stop_condition`.")
        start_recoveries = self._slip_recoveries
        t0 = time.monotonic()
        period = 1.0 / max(1.0, self.config.control_hz)

        while True:
            if duration_s is not None and (time.monotonic() - t0) >= duration_s:
                break
            if stop_condition is not None and stop_condition():
                break

            tick_t0 = time.monotonic()
            event = self.step_hold()
            if event.slipping and on_slip is not None:
                on_slip(event, self.reader.read_latest())

            dt = time.monotonic() - tick_t0
            if dt < period:
                time.sleep(period - dt)

        return self._slip_recoveries - start_recoveries

    def release(self, open_position_mm: float = 80.0) -> None:
        """Open gripper and reset slip detector state."""
        self._cmd_pos_mm = float(open_position_mm)
        self.gripper.open(open_position_mm, max_torque_nm=self.config.max_torque_nm)
        self.slip_detector.reset()
        self._set_state(GraspState.RELEASED, self.reader.read_latest())
