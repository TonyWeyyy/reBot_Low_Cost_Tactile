"""Real-time OpenCV tactile heatmap, CoP, balance, and slip-detection studio viewer.

Requires `opencv-python` (`cv2`), imported lazily so the core `rebot_tactile` SDK stays
zero-dependency on OpenCV. Launch via CLI:

    rebot-tactile view
    rebot-tactile view --left-port /dev/tactile_left --right-port /dev/tactile_right
    rebot-tactile view --mock --dual
"""

from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional, Tuple

import numpy as np

from .controller import GraspConfig, GraspPreset
from .features import SlipDetector, SlipDetectorConfig
from .reader import DualTactileReader
from .sensor import MockSEN0705Sensor, SEN0705Sensor
from .types import DualTactileReading, FingerFeatures, SlipEvent

WINDOW_NAME = "reBot B601-RS | Dual SEN0705 Tactile Live Studio"


def _require_cv2():
    try:
        import cv2  # type: ignore
    except ImportError as exc:
        raise ImportError(
            "opencv-python is required for the live GUI viewer. Install with: pip install opencv-python"
        ) from exc
    return cv2


@dataclass
class _HistoryPoint:
    t: float
    f_total: float
    f_left: float
    f_right: float
    peak: float
    slipping: bool


class TactileDashboardRenderer:
    """Renders a 1120x700 dark-theme live tactile dashboard frame (BGR uint8)."""

    WIDTH = 1120
    HEIGHT = 700

    # Dark studio palette (BGR)
    BG = (34, 25, 22)
    PANEL = (46, 36, 31)
    BORDER = (72, 58, 50)
    TEXT = (240, 236, 230)
    MUTED = (165, 155, 145)
    CYAN = (235, 210, 70)
    GREEN = (120, 225, 110)
    BLUE = (240, 165, 95)
    AMBER = (65, 195, 250)
    RED = (80, 80, 245)

    def __init__(self, history_len: int = 200) -> None:
        self.history: Deque[_HistoryPoint] = deque(maxlen=max(20, int(history_len)))
        self._last_slip_time: float = -10.0
        self._last_slip_reason: str = ""
        self._slip_count: int = 0
        self._prev_slipping: bool = False

    def reset_history(self) -> None:
        self.history.clear()
        self._last_slip_time = -10.0
        self._last_slip_reason = ""
        self._slip_count = 0
        self._prev_slipping = False

    def push_sample(self, reading: DualTactileReading, slip: SlipEvent, now: Optional[float] = None) -> None:
        t = time.monotonic() if now is None else float(now)
        fl = reading.left_features.total_force if reading.left_features is not None else 0.0
        fr = reading.right_features.total_force if reading.right_features is not None else 0.0
        if slip.slipping:
            self._last_slip_time = t
            self._last_slip_reason = slip.reason or f"cop={slip.cop_shift:.2f}, drop={slip.force_drop_ratio:.0%}"
            if not self._prev_slipping:
                self._slip_count += 1
        self._prev_slipping = slip.slipping
        self.history.append(
            _HistoryPoint(
                t=t,
                f_total=reading.total_force,
                f_left=fl,
                f_right=fr,
                peak=reading.peak_taxel,
                slipping=slip.slipping,
            )
        )

    def render(
        self,
        reading: DualTactileReading,
        slip: SlipEvent,
        *,
        fps: float = 0.0,
        healthy: bool = True,
        locked: bool = False,
        ref_force: Optional[float] = None,
        ref_cop_l_left: Optional[float] = None,
        ref_cop_l_right: Optional[float] = None,
        cop_shift_threshold: float = 0.45,
        preset: GraspPreset = GraspPreset.STANDARD,
        preset_cfg: Optional[GraspConfig] = None,
        smooth: bool = True,
        color_scale: float = 2000.0,
        now: Optional[float] = None,
    ) -> np.ndarray:
        cv2 = _require_cv2()
        t_now = time.monotonic() if now is None else float(now)
        cfg = preset_cfg or GraspConfig.from_preset(preset)

        canvas = np.full((self.HEIGHT, self.WIDTH, 3), self.BG, dtype=np.uint8)

        # --- 1. Header bar ---
        cv2.rectangle(canvas, (0, 0), (self.WIDTH, 50), self.PANEL, -1)
        cv2.line(canvas, (0, 50), (self.WIDTH, 50), self.BORDER, 1)
        cv2.putText(
            canvas,
            "reBot B601-RS  |  Dual SEN0705 Tactile Studio",
            (18, 32),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.68,
            self.TEXT,
            2,
            cv2.LINE_AA,
        )

        # Status pills on top-right
        health_col = self.GREEN if healthy else self.RED
        self._draw_pill(canvas, 560, 12, 130, 28, f"{'OK' if healthy else 'STALE'} {fps:4.1f}Hz", health_col)
        preset_col = {
            GraspPreset.FRAGILE: self.CYAN,
            GraspPreset.STANDARD: self.GREEN,
            GraspPreset.FIRM: self.AMBER,
        }[preset]
        self._draw_pill(canvas, 702, 12, 155, 28, f"PRESET: {preset.value.upper()}", preset_col)

        slip_flash = (t_now - self._last_slip_time) < 0.65
        if slip_flash:
            slip_label = f"SLIP! (#{self._slip_count})"
            slip_col = self.RED
        elif locked:
            slip_label = "SLIP GUARD: LOCKED"
            slip_col = self.AMBER
        else:
            slip_label = "SLIP GUARD: IDLE"
            slip_col = self.MUTED
        self._draw_pill(canvas, 868, 12, 232, 28, slip_label, slip_col, filled=slip_flash)

        # --- 2. Dual 4x8 heatmaps ---
        hm_w, hm_h = 464, 204
        self._draw_finger_panel(
            canvas,
            x0=20,
            y0=62,
            hm_w=hm_w,
            hm_h=hm_h,
            title="LEFT FINGER",
            mat=reading.left.corrected if reading.left is not None else None,
            feat=reading.left_features,
            ref_cop_l=ref_cop_l_left if locked else None,
            cop_tol=cop_shift_threshold,
            smooth=smooth,
            scale=color_scale,
            accent=self.GREEN,
        )
        self._draw_finger_panel(
            canvas,
            x0=530,
            y0=62,
            hm_w=hm_w,
            hm_h=hm_h,
            title="RIGHT FINGER",
            mat=reading.right.corrected if reading.right is not None else None,
            feat=reading.right_features,
            ref_cop_l=ref_cop_l_right if locked else None,
            cop_tol=cop_shift_threshold,
            smooth=smooth,
            scale=color_scale,
            accent=self.BLUE,
        )
        self._draw_colorbar(canvas, x0=1046, y0=92, w=20, h=hm_h, scale=color_scale)

        # --- 3. Contact balance bar ---
        self._draw_balance_bar(
            canvas,
            x0=20,
            y0=344,
            w=1080,
            h=46,
            balance=reading.contact_balance,
            eccentric_thr=cfg.eccentric_balance_threshold,
            any_contact=reading.any_contact,
        )

        # --- 4. Live waveform plot ---
        self._draw_waveform_plot(
            canvas,
            x0=20,
            y0=404,
            w=1080,
            h=236,
            cfg=cfg,
            ref_force=ref_force if locked else None,
            slip_flash=slip_flash,
            slip_reason=self._last_slip_reason,
            slip_count=self._slip_count,
        )

        # --- 5. Footer hotkeys ---
        cv2.rectangle(canvas, (0, 654), (self.WIDTH, self.HEIGHT), self.PANEL, -1)
        cv2.line(canvas, (0, 654), (self.WIDTH, 654), self.BORDER, 1)
        footer = (
            "[T] Tare  |  [Space] Lock/Unlock Slip  |  [1/2/3] Fragile/Std/Firm  |  "
            "[M] Smooth/Grid  |  [+/-] Scale  |  [S] Snapshot  |  [Q] Quit"
        )
        cv2.putText(
            canvas,
            footer,
            (20, 682),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.46,
            self.MUTED,
            1,
            cv2.LINE_AA,
        )
        return canvas

    def _draw_pill(
        self,
        canvas: np.ndarray,
        x: int,
        y: int,
        w: int,
        h: int,
        text: str,
        color: Tuple[int, int, int],
        *,
        filled: bool = False,
    ) -> None:
        cv2 = _require_cv2()
        if filled:
            cv2.rectangle(canvas, (x, y), (x + w, y + h), color, -1)
            txt_col = (255, 255, 255)
        else:
            cv2.rectangle(canvas, (x, y), (x + w, y + h), color, 1)
            txt_col = color
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.48, 1)
        cv2.putText(
            canvas,
            text,
            (x + (w - tw) // 2, y + (h + th) // 2 - 1),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            txt_col,
            1 if not filled else 2,
            cv2.LINE_AA,
        )

    def _draw_finger_panel(
        self,
        canvas: np.ndarray,
        *,
        x0: int,
        y0: int,
        hm_w: int,
        hm_h: int,
        title: str,
        mat: Optional[np.ndarray],
        feat: Optional[FingerFeatures],
        ref_cop_l: Optional[float],
        cop_tol: float,
        smooth: bool,
        scale: float,
        accent: Tuple[int, int, int],
    ) -> None:
        cv2 = _require_cv2()
        panel_w = hm_w + 24
        panel_h = hm_h + 64
        cv2.rectangle(canvas, (x0, y0), (x0 + panel_w, y0 + panel_h), self.PANEL, -1)
        border_col = accent if (feat is not None and feat.in_contact) else self.BORDER
        cv2.rectangle(canvas, (x0, y0), (x0 + panel_w, y0 + panel_h), border_col, 2 if (feat and feat.in_contact) else 1)

        # Panel header + orientation cue
        cv2.putText(canvas, title, (x0 + 12, y0 + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.56, accent, 2, cv2.LINE_AA)
        cv2.putText(
            canvas,
            "<-- TIP (col 0)      BASE (col 7) -->",
            (x0 + 178, y0 + 21),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.41,
            self.MUTED,
            1,
            cv2.LINE_AA,
        )

        hx, hy = x0 + 12, y0 + 30
        arr = mat if mat is not None else np.zeros((4, 8), dtype=np.float32)
        # Gamma-lifted perceptual normalization so light touches glow clearly while heavy loads still separate
        norm_f = np.clip(arr / max(float(scale), 1.0), 0.0, 1.0)
        norm_u8 = np.clip(np.power(norm_f, 0.65) * 255.0, 0, 255).astype(np.uint8)
        interp = cv2.INTER_CUBIC if smooth else cv2.INTER_NEAREST
        resized = cv2.resize(norm_u8, (hm_w, hm_h), interpolation=interp)
        colored = cv2.applyColorMap(resized, cv2.COLORMAP_INFERNO)
        # Keep near-zero taxels a calm dark slate for sharp contrast
        quiet_mask = resized < 8
        colored[quiet_mask] = (32, 24, 20)
        canvas[hy : hy + hm_h, hx : hx + hm_w] = colored

        cell_w = hm_w / 8.0
        cell_h = hm_h / 4.0

        # Subtle 4x8 grid lines
        for c in range(1, 8):
            gx = int(round(hx + c * cell_w))
            cv2.line(canvas, (gx, hy), (gx, hy + hm_h), (65, 58, 52), 1)
        for r in range(1, 4):
            gy = int(round(hy + r * cell_h))
            cv2.line(canvas, (hx, gy), (hx + hm_w, gy), (65, 58, 52), 1)
        cv2.rectangle(canvas, (hx, hy), (hx + hm_w, hy + hm_h), self.BORDER, 1)

        # Locked reference CoP & slip tolerance band
        if ref_cop_l is not None:
            rx = int(round(hx + (ref_cop_l + 0.5) * cell_w))
            x_lo = max(hx, int(round(hx + (ref_cop_l - cop_tol + 0.5) * cell_w)))
            x_hi = min(hx + hm_w, int(round(hx + (ref_cop_l + cop_tol + 0.5) * cell_w)))
            overlay = canvas[hy : hy + hm_h, x_lo:x_hi].copy()
            tint = np.full_like(overlay, (40, 140, 210), dtype=np.uint8)
            cv2.addWeighted(tint, 0.22, overlay, 0.78, 0, dst=overlay)
            canvas[hy : hy + hm_h, x_lo:x_hi] = overlay
            cv2.line(canvas, (rx, hy), (rx, hy + hm_h), self.AMBER, 2)

        # Active cell numeric readouts
        for r in range(4):
            for c in range(8):
                val = float(arr[r, c])
                if val >= 15.0:
                    label = f"{int(round(val))}"
                    cx = int(round(hx + (c + 0.5) * cell_w))
                    cy = int(round(hy + (r + 0.5) * cell_h))
                    (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.42, 1)
                    txt_col = (20, 20, 20) if val > 0.65 * scale else (245, 245, 245)
                    cv2.putText(
                        canvas,
                        label,
                        (cx - tw // 2, cy + th // 2),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.42,
                        txt_col,
                        1,
                        cv2.LINE_AA,
                    )

        # Live CoP crosshair
        if feat is not None and feat.in_contact:
            cop_x = int(round(hx + (feat.cop_length + 0.5) * cell_w))
            cop_y = int(round(hy + (feat.cop_width + 0.5) * cell_h))
            cv2.circle(canvas, (cop_x, cop_y), 11, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.line(canvas, (cop_x - 16, cop_y), (cop_x + 16, cop_y), self.CYAN, 2, cv2.LINE_AA)
            cv2.line(canvas, (cop_x, cop_y - 16), (cop_x, cop_y + 16), self.CYAN, 2, cv2.LINE_AA)

        # Bottom telemetry row
        if feat is not None:
            stats = (
                f"F={feat.total_force:5.0f}  |  Peak={feat.peak_force:4.0f}  |  "
                f"Act={feat.active_taxels:2d}/32  |  CoP=({feat.cop_width:.2f}, {feat.cop_length:.2f})"
            )
            col = self.TEXT if feat.in_contact else self.MUTED
        else:
            stats = "DISCONNECTED / DISABLED"
            col = self.MUTED
        cv2.putText(canvas, stats, (x0 + 14, y0 + panel_h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.42, col, 1, cv2.LINE_AA)

    def _draw_colorbar(self, canvas: np.ndarray, *, x0: int, y0: int, w: int, h: int, scale: float) -> None:
        cv2 = _require_cv2()
        grad = np.linspace(255, 0, h, dtype=np.uint8)[:, None]
        grad_bar = np.repeat(grad, w, axis=1)
        colored = cv2.applyColorMap(grad_bar, cv2.COLORMAP_INFERNO)
        canvas[y0 : y0 + h, x0 : x0 + w] = colored
        cv2.rectangle(canvas, (x0, y0), (x0 + w, y0 + h), self.BORDER, 1)
        cv2.putText(canvas, f"{int(scale)}", (x0 - 6, y0 - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.38, self.MUTED, 1, cv2.LINE_AA)
        cv2.putText(canvas, "0", (x0 + 4, y0 + h + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.38, self.MUTED, 1, cv2.LINE_AA)

    def _draw_balance_bar(
        self,
        canvas: np.ndarray,
        *,
        x0: int,
        y0: int,
        w: int,
        h: int,
        balance: float,
        eccentric_thr: float,
        any_contact: bool,
    ) -> None:
        cv2 = _require_cv2()
        cv2.rectangle(canvas, (x0, y0), (x0 + w, y0 + h), self.PANEL, -1)
        cv2.rectangle(canvas, (x0, y0), (x0 + w, y0 + h), self.BORDER, 1)

        cv2.putText(canvas, "CONTACT BALANCE", (x0 + 14, y0 + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.50, self.TEXT, 1, cv2.LINE_AA)

        bx0, bx1 = x0 + 210, x0 + w - 220
        by0, by1 = y0 + 13, y0 + h - 13
        bcx = (bx0 + bx1) // 2
        half_w = (bx1 - bx0) / 2.0

        cv2.rectangle(canvas, (bx0, by0), (bx1, by1), (26, 20, 18), -1)
        # Safe center band
        safe_dx = int(round(eccentric_thr * half_w))
        cv2.rectangle(canvas, (bcx - safe_dx, by0), (bcx + safe_dx, by1), (38, 52, 38), -1)
        cv2.line(canvas, (bcx, by0 - 3), (bcx, by1 + 3), self.MUTED, 1)
        cv2.rectangle(canvas, (bx0, by0), (bx1, by1), self.BORDER, 1)

        # Positive balance = left heavy -> move indicator LEFT so it matches visual layout
        px = int(round(bcx - np.clip(balance, -1.0, 1.0) * half_w))
        eccentric = any_contact and abs(balance) > eccentric_thr
        ind_col = self.AMBER if eccentric else (self.GREEN if any_contact else self.MUTED)
        cv2.line(canvas, (bcx, (by0 + by1) // 2), (px, (by0 + by1) // 2), ind_col, 4)
        cv2.circle(canvas, (px, (by0 + by1) // 2), 7, ind_col, -1, cv2.LINE_AA)

        cv2.putText(canvas, "L", (bx0 - 18, y0 + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.48, self.GREEN, 1, cv2.LINE_AA)
        cv2.putText(canvas, "R", (bx1 + 8, y0 + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.48, self.BLUE, 1, cv2.LINE_AA)

        status = f"bal={balance:+.2f}" + ("  ECCENTRIC!" if eccentric else ("  CENTERED" if any_contact else "  IDLE"))
        cv2.putText(canvas, status, (x0 + w - 195, y0 + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.48, ind_col, 1, cv2.LINE_AA)

    def _draw_waveform_plot(
        self,
        canvas: np.ndarray,
        *,
        x0: int,
        y0: int,
        w: int,
        h: int,
        cfg: GraspConfig,
        ref_force: Optional[float],
        slip_flash: bool,
        slip_reason: str,
        slip_count: int,
    ) -> None:
        cv2 = _require_cv2()
        cv2.rectangle(canvas, (x0, y0), (x0 + w, y0 + h), self.PANEL, -1)
        cv2.rectangle(canvas, (x0, y0), (x0 + w, y0 + h), self.RED if slip_flash else self.BORDER, 2 if slip_flash else 1)

        # Legend
        cv2.putText(canvas, "LIVE FORCE & PEAK TRACE (last ~4s)", (x0 + 14, y0 + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.50, self.TEXT, 1, cv2.LINE_AA)
        legend_items = [
            ("F_total", self.CYAN),
            ("F_left", self.GREEN),
            ("F_right", self.BLUE),
            ("Peak", self.AMBER),
        ]
        lx = x0 + 360
        for name, col in legend_items:
            cv2.line(canvas, (lx, y0 + 17), (lx + 18, y0 + 17), col, 2)
            cv2.putText(canvas, name, (lx + 24, y0 + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.44, col, 1, cv2.LINE_AA)
            lx += 95

        px0, py0 = x0 + 62, y0 + 34
        pw, ph = w - 82, h - 48
        cv2.rectangle(canvas, (px0, py0), (px0 + pw, py0 + ph), (26, 20, 18), -1)

        max_hist = max((max(p.f_total, p.peak) for p in self.history), default=0.0)
        y_max = max(cfg.target_force * 1.45, cfg.max_peak_taxel * 1.30, max_hist * 1.12, 2000.0)

        def _y(val: float) -> int:
            frac = float(np.clip(val / y_max, 0.0, 1.0))
            return int(round(py0 + ph - frac * ph))

        # Horizontal grid + Y ticks
        for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
            gy = int(round(py0 + ph - frac * ph))
            cv2.line(canvas, (px0, gy), (px0 + pw, gy), (48, 40, 36), 1)
            cv2.putText(canvas, f"{int(round(frac * y_max)):4d}", (x0 + 10, gy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, self.MUTED, 1, cv2.LINE_AA)

        # Preset threshold reference lines
        self._draw_dashed_hline(canvas, px0, px0 + pw, _y(cfg.target_force), self.GREEN, f"Target F_total={int(cfg.target_force)}")
        self._draw_dashed_hline(canvas, px0, px0 + pw, _y(cfg.max_peak_taxel), self.RED, f"Max Peak={int(cfg.max_peak_taxel)}", align_right=True)
        if ref_force is not None and ref_force > 10.0:
            self._draw_dashed_hline(canvas, px0, px0 + pw, _y(ref_force), self.AMBER, f"Lock F={int(ref_force)}", align_center=True)

        # Plot curves
        n = len(self.history)
        if n >= 2:
            xs = np.linspace(px0, px0 + pw, n).astype(np.int32)
            # Slip vertical bands first
            for idx, pt in enumerate(self.history):
                if pt.slipping:
                    x_s = int(xs[idx])
                    cv2.line(canvas, (x_s, py0), (x_s, py0 + ph), (45, 45, 130), 3)

            for series, col, thick in (
                ([p.f_left for p in self.history], self.GREEN, 1),
                ([p.f_right for p in self.history], self.BLUE, 1),
                ([p.peak for p in self.history], self.AMBER, 2),
                ([p.f_total for p in self.history], self.CYAN, 2),
            ):
                pts = np.stack([xs, np.array([_y(v) for v in series], dtype=np.int32)], axis=1).reshape(-1, 1, 2)
                cv2.polylines(canvas, [pts], False, col, thick, cv2.LINE_AA)

        cv2.rectangle(canvas, (px0, py0), (px0 + pw, py0 + ph), self.BORDER, 1)

        # Live numeric readout overlay on top-right of plot
        if self.history:
            cur = self.history[-1]
            cur_txt = f"Now: F_total={cur.f_total:.0f}  (L={cur.f_left:.0f}, R={cur.f_right:.0f})  Peak={cur.peak:.0f}"
            cv2.putText(canvas, cur_txt, (px0 + 12, py0 + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, self.TEXT, 1, cv2.LINE_AA)

        # Slip alert banner
        if slip_flash:
            banner = f"SLIP DETECTED!  ({slip_reason})  [total={slip_count}]"
            (tw, _), _ = cv2.getTextSize(banner, cv2.FONT_HERSHEY_SIMPLEX, 0.56, 2)
            bx = px0 + (pw - tw) // 2 - 14
            by = py0 + 28
            cv2.rectangle(canvas, (bx, by), (bx + tw + 28, by + 34), self.RED, -1)
            cv2.putText(canvas, banner, (bx + 14, by + 23), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (255, 255, 255), 2, cv2.LINE_AA)

    def _draw_dashed_hline(
        self,
        canvas: np.ndarray,
        x0: int,
        x1: int,
        y: int,
        color: Tuple[int, int, int],
        label: str,
        *,
        align_right: bool = False,
        align_center: bool = False,
    ) -> None:
        cv2 = _require_cv2()
        for x in range(x0, x1, 14):
            cv2.line(canvas, (x, y), (min(x + 8, x1), y), color, 1)
        (tw, _), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.38, 1)
        if align_right:
            tx = x1 - tw - 6
        elif align_center:
            tx = (x0 + x1 - tw) // 2
        else:
            tx = x0 + 8
        cv2.putText(canvas, label, (tx, max(y - 4, 420)), cv2.FONT_HERSHEY_SIMPLEX, 0.38, color, 1, cv2.LINE_AA)


def run_live_viewer(
    *,
    left_port: Optional[str] = "/dev/tactile_left",
    right_port: Optional[str] = "/dev/tactile_right",
    left_addr: int = 1,
    right_addr: int = 1,
    baudrate: int = 115200,
    sample_rate_hz: int = 50,
    threshold: int = 20,
    preset: GraspPreset = GraspPreset.STANDARD,
    color_scale: float = 2000.0,
    no_tare: bool = False,
    mock: bool = False,
    dual_mock: bool = True,
) -> int:
    """Open an interactive OpenCV studio window displaying live 4x8 heatmaps, CoP, and slip guard."""
    cv2 = _require_cv2()

    if mock:
        left = MockSEN0705Sensor("left", noise_std=2.0)
        right = MockSEN0705Sensor("right", noise_std=2.0) if dual_mock else None
        left.connect()
        if right is not None:
            right.connect()
    else:
        left = (
            SEN0705Sensor(
                port=left_port,
                addr=left_addr,
                baudrate=baudrate,
                sample_rate_hz=sample_rate_hz,
                threshold=threshold,
            )
            if left_port
            else None
        )
        right = (
            SEN0705Sensor(
                port=right_port,
                addr=right_addr,
                baudrate=baudrate,
                sample_rate_hz=sample_rate_hz,
                threshold=threshold,
            )
            if right_port
            else None
        )

    slip_cfg = SlipDetectorConfig()
    slip_detector = SlipDetector(slip_cfg)
    renderer = TactileDashboardRenderer(history_len=max(100, int(sample_rate_hz * 4)))

    active_preset = preset
    preset_cfg = GraspConfig.from_preset(active_preset)
    smooth = True
    scale = float(color_scale)
    locked = False
    snapshot_idx = 0

    with DualTactileReader(left=left, right=right, sample_rate_hz=float(sample_rate_hz)) as reader:
        if not mock and not no_tare:
            reader.tare(samples=8)

        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW_NAME, TactileDashboardRenderer.WIDTH, TactileDashboardRenderer.HEIGHT)

        t0 = time.monotonic()
        frames = 0
        try:
            while True:
                if mock:
                    # Gentle synthetic breathing contact for offline preview
                    t_rel = time.monotonic() - t0
                    pulse = 550.0 + 350.0 * np.sin(t_rel * 1.8)
                    cop_l = 3.0 + 0.65 * np.sin(t_rel * 0.9)
                    assert isinstance(left, MockSEN0705Sensor)
                    left.set_contact(float(pulse), cop_width=1.5, cop_length=float(cop_l))
                    if isinstance(right, MockSEN0705Sensor):
                        right.set_contact(float(pulse * 0.92), cop_width=1.6, cop_length=float(cop_l))

                reading = reader.wait_next(timeout=0.5)
                frames += 1
                now = time.monotonic()
                fps = frames / max(now - t0, 1e-3)
                slip_ev = slip_detector.update(reading) if locked else SlipEvent(False, 0.0, 0.0)
                renderer.push_sample(reading, slip_ev, now=now)

                img = renderer.render(
                    reading,
                    slip_ev,
                    fps=fps,
                    healthy=reader.is_healthy(),
                    locked=locked,
                    ref_force=slip_detector._ref_force,
                    ref_cop_l_left=slip_detector._ref_cop_l_left,
                    ref_cop_l_right=slip_detector._ref_cop_l_right,
                    cop_shift_threshold=slip_cfg.cop_shift_threshold,
                    preset=active_preset,
                    preset_cfg=preset_cfg,
                    smooth=smooth,
                    color_scale=scale,
                    now=now,
                )
                cv2.imshow(WINDOW_NAME, img)

                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), ord("Q"), 27):
                    break
                if key in (ord("t"), ord("T")):
                    reader.tare(samples=8)
                    slip_detector.reset()
                    locked = False
                    print("[Viewer] Re-tared baseline (slip guard unlocked).")
                elif key in (ord(" "), ord("l"), ord("L")):
                    if not locked:
                        if reading.total_force < slip_cfg.min_reference_force:
                            print(
                                f"[Viewer] Press harder before locking slip guard "
                                f"(F_total={reading.total_force:.0f} < {slip_cfg.min_reference_force:.0f})."
                            )
                        else:
                            slip_detector.lock_reference(reading)
                            locked = True
                            print(
                                f"[Viewer] Slip guard LOCKED at F_total={reading.total_force:.0f}, "
                                f"CoP_L={reading.left_features.cop_length if reading.left_features else None}, "
                                f"CoP_R={reading.right_features.cop_length if reading.right_features else None}"
                            )
                    else:
                        slip_detector.reset()
                        locked = False
                        print("[Viewer] Slip guard UNLOCKED.")
                elif key == ord("1"):
                    active_preset = GraspPreset.FRAGILE
                    preset_cfg = GraspConfig.from_preset(active_preset)
                elif key == ord("2"):
                    active_preset = GraspPreset.STANDARD
                    preset_cfg = GraspConfig.from_preset(active_preset)
                elif key == ord("3"):
                    active_preset = GraspPreset.FIRM
                    preset_cfg = GraspConfig.from_preset(active_preset)
                elif key in (ord("m"), ord("M")):
                    smooth = not smooth
                elif key in (ord("+"), ord("=")):
                    scale = min(4095.0, scale + 400.0)
                elif key in (ord("-"), ord("_")):
                    scale = max(400.0, scale - 400.0)
                elif key in (ord("s"), ord("S")):
                    snapshot_idx += 1
                    fl = reading.left_features.total_force if reading.left_features else 0.0
                    fr = reading.right_features.total_force if reading.right_features else 0.0
                    print(
                        f"[Snapshot #{snapshot_idx}] preset={active_preset.value} | "
                        f"F_total={reading.total_force:.0f} (L={fl:.0f}, R={fr:.0f}) | "
                        f"peak={reading.peak_taxel:.0f} | bal={reading.contact_balance:+.2f}"
                    )
                if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                    break
        except KeyboardInterrupt:
            pass
        finally:
            cv2.destroyAllWindows()
    return 0
