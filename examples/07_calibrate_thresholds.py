#!/usr/bin/env python3
"""Interactive step-by-step mounted-finger tactile calibration wizard for B601-RS + dual SEN0705.

Upgraded 6-step calibration wizard (100% user-paced, zero motor motion):
  1. Idle zero-drift & Tare verification
  2. Left/Right & fingertip orientation (col 0) verification
  3. Left/Right equal-force sensitivity gain balancing (`left_gain`, `right_gain`)
  4. Optional physical force (g -> N) multi-point calibration curve fitting
  5. Multi-tier real-object pinch calibration + 6-level preset table interpolation
  6. 2D CoP (length + width) & force-drop slip sensitivity calibration

Usage:
    python3 examples/07_calibrate_thresholds.py
    python3 examples/07_calibrate_thresholds.py --mock   # automated offline smoke test
"""

from __future__ import annotations

import argparse
import json
import logging
import select
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

from rebot_tactile import (
    DualTactileReader,
    ForceCalibrationCurve,
    SlipDetector,
    SlipDetectorConfig,
    TactileCalibration,
    compute_balance_gains,
    interpolate_six_level_targets,
)
from rebot_tactile.types import DualTactileReading


def _fmt_opt(val: Optional[float], fmt: str = ".2f") -> str:
    return "N/A" if val is None else format(val, fmt)


def _format_live_reading(r: DualTactileReading) -> str:
    fl = r.left_features.total_force if r.left_features else 0.0
    fr = r.right_features.total_force if r.right_features else 0.0
    cop_l = r.left_features.cop_length if (r.left_features and r.left_features.in_contact) else None
    cop_r = r.right_features.cop_length if (r.right_features and r.right_features.in_contact) else None
    fn_str = f" ({r.total_force_n:.2f}N)" if r.total_force_n is not None else ""
    return (
        f"L={fl:6.0f} R={fr:6.0f} | F_tot={r.total_force:6.0f}{fn_str} | "
        f"pk={r.peak_taxel:5.0f} | bal={r.contact_balance:+.2f} | "
        f"CoP(L={_fmt_opt(cop_l, '.1f')},R={_fmt_opt(cop_r, '.1f')})"
    )


def _write_status_line(text: str, prev_len: int) -> int:
    del prev_len
    sys.stdout.write("\r\x1b[2K" + text)
    sys.stdout.flush()
    return len(text)


def _live_wait_enter(
    reader: DualTactileReader,
    status_fn: Callable[[DualTactileReading, float], str],
    *,
    on_reading: Optional[Callable[[DualTactileReading], None]] = None,
    auto_duration_s: Optional[float] = None,
    auto_return: str = "",
    refresh_hz: float = 15.0,
) -> Tuple[str, Optional[DualTactileReading]]:
    """Display a live single-line telemetry bar until user presses Enter (or mock auto-timer expires)."""
    t0 = time.monotonic()
    last_render = 0.0
    render_period = 1.0 / max(1.0, refresh_hz)
    prev_len = 0
    last_seq = (-1, -1)
    last_reading: Optional[DualTactileReading] = None

    while True:
        r = reader.read_latest()
        seq = (r.left.seq if r.left else -1, r.right.seq if r.right else -1)
        if seq != last_seq or last_reading is None:
            last_seq = seq
            last_reading = r
            if on_reading is not None:
                on_reading(r)

        now = time.monotonic()
        elapsed = now - t0
        if (now - last_render) >= render_period:
            line = status_fn(r, elapsed)
            prev_len = _write_status_line(line, prev_len)
            last_render = now

        if auto_duration_s is not None:
            if elapsed >= auto_duration_s:
                sys.stdout.write("\n")
                sys.stdout.flush()
                return auto_return, last_reading
            time.sleep(0.015)
            continue

        ready, _, _ = select.select([sys.stdin], [], [], 0.02)
        if ready:
            line_in = sys.stdin.readline()
            sys.stdout.write("\n")
            sys.stdout.flush()
            return line_in.strip().lower(), last_reading


def _summarize_frames(frames: List[DualTactileReading]) -> Dict[str, Any]:
    f_totals, f_lefts, f_rights, peaks, balances, actives = [], [], [], [], [], []
    cop_ls_l, cop_ls_r = [], []

    for r in frames:
        f_totals.append(float(r.total_force))
        peaks.append(float(r.peak_taxel))
        balances.append(float(r.contact_balance))
        if r.left_features is not None:
            f_lefts.append(float(r.left_features.total_force))
            actives.append(int(r.left_features.active_taxels))
            if r.left_features.in_contact:
                cop_ls_l.append(float(r.left_features.cop_length))
        if r.right_features is not None:
            f_rights.append(float(r.right_features.total_force))
            actives.append(int(r.right_features.active_taxels))
            if r.right_features.in_contact:
                cop_ls_r.append(float(r.right_features.cop_length))

    return {
        "frames": len(f_totals),
        "f_total_median": float(np.median(f_totals)) if f_totals else 0.0,
        "f_total_p90": float(np.percentile(f_totals, 90)) if f_totals else 0.0,
        "f_total_max": float(np.max(f_totals)) if f_totals else 0.0,
        "f_left_median": float(np.median(f_lefts)) if f_lefts else 0.0,
        "f_right_median": float(np.median(f_rights)) if f_rights else 0.0,
        "peak_median": float(np.median(peaks)) if peaks else 0.0,
        "peak_p95": float(np.percentile(peaks, 95)) if peaks else 0.0,
        "peak_max": float(np.max(peaks)) if peaks else 0.0,
        "balance_median": float(np.median(balances)) if balances else 0.0,
        "active_median": float(np.median(actives)) if actives else 0.0,
        "cop_l_left": float(np.median(cop_ls_l)) if cop_ls_l else None,
        "cop_l_right": float(np.median(cop_ls_r)) if cop_ls_r else None,
    }


def _wait_open_gripper_zero(reader: DualTactileReader, *, mock: bool = False) -> None:
    """Wait for user to release/open jaws completely, verify live force returns near zero, then press Enter."""
    print("  -> 请松开物体、完全打开夹爪，确认下方读数归零后按 [回车] 结束本轮：")
    _live_wait_enter(
        reader,
        lambda r, _t: (
            f"  [归零检查] {_format_live_reading(r)} | "
            f"{'✅ 已归零，按[回车]继续' if r.total_force < 45.0 else '⚠️ 仍有受力，请张开夹爪'}"
        ),
        auto_duration_s=0.15 if mock else None,
    )


def _ask_confirm_or_redo(step_name: str, *, allow_skip: bool = True, mock: bool = False) -> str:
    """Return 'ok', 'redo', or 'skip'."""
    if mock:
        print(f"  [确认] {step_name}: [auto -> 确认]")
        return "ok"
    opts = "[回车]=确认进入下一步 / r=重测本项" + (" / s=跳过本项" if allow_skip else "")
    while True:
        ans = input(f"  👉 {step_name} 是否满意？({opts}): ").strip().lower()
        if ans == "":
            return "ok"
        if ans == "r":
            return "redo"
        if allow_skip and ans == "s":
            return "skip"
        print("  请输入 回车、r" + (" 或 s" if allow_skip else "") + "。")


def _ask_ready_or_skip(step_desc: str, *, allow_skip: bool = True, mock: bool = False) -> bool:
    """Return True to run step, False to skip."""
    if mock or not allow_skip:
        return True
    ans = input(f"  准备开始【{step_desc}】？([回车]=开始 / s=跳过本项): ").strip().lower()
    return ans != "s"


def _run_step1_idle(reader: DualTactileReader, *, mock: bool) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    while True:
        print("\n" + "-" * 72)
        print("[步骤 1/6] 空载零漂与底噪标定")
        print("  请确保两只软指完全张开、不要触碰任何物体。")
        print("  确认实时读数稳定后按 [回车] 开始 Tare 去零漂：")
        raw_frames: List[DualTactileReading] = []
        _live_wait_enter(
            reader,
            lambda r, _t: f"  [Tare前实时] {_format_live_reading(r)} | 按[回车]开始Tare",
            on_reading=lambda r: raw_frames.append(r),
            auto_duration_s=0.25 if mock else None,
        )
        raw_before = _summarize_frames(raw_frames[-30:] if raw_frames else [reader.read_latest()])

        print("  正在执行 Tare (15 帧平均)...", flush=True)
        reader.tare(samples=15)

        print("  Tare 完成！正在采集空载底噪，观察 1~2 秒稳定后按 [回车] 结束本步采样：")
        idle_frames: List[DualTactileReading] = []
        _live_wait_enter(
            reader,
            lambda r, t: (
                f"  [底噪采样 {len(idle_frames):3d}帧 {t:4.1f}s] {_format_live_reading(r)} | "
                "稳定后按[回车]结束"
            ),
            on_reading=lambda r: idle_frames.append(r),
            auto_duration_s=0.4 if mock else None,
        )
        idle = _summarize_frames(idle_frames or [reader.read_latest()])

        print(
            f"  📊 Tare前预压: L_med={raw_before['f_left_median']:.1f}, "
            f"R_med={raw_before['f_right_median']:.1f}, peak_max={raw_before['peak_max']:.1f}"
        )
        print(
            f"  📊 Tare后底噪 ({idle['frames']}帧): F_total_max={idle['f_total_max']:.1f}, "
            f"peak_max={idle['peak_max']:.1f} (推荐最小触碰门槛 >= {max(60.0, idle['f_total_max'] * 2.5):.0f})"
        )
        if idle["f_total_max"] > 60.0:
            print("  ⚠️ 提示：空载底噪偏高 (>60)，建议检查手指是否碰到桌面或按 r 重做 Tare。")

        choice = _ask_confirm_or_redo("步骤 1 空载零漂", allow_skip=False, mock=mock)
        if choice == "ok":
            return raw_before, idle


def _run_step2_single_finger(
    reader: DualTactileReader, expected_side: str, label_cn: str, *, mock: bool
) -> Optional[Dict[str, Any]]:
    while True:
        print(f"\n  --- 子项：核验【{label_cn}】({expected_side}) ---")
        if not _ask_ready_or_skip(f"核验{label_cn}", allow_skip=True, mock=mock):
            return None

        if mock:
            if expected_side == "LEFT":
                reader._left_worker.sensor.set_contact(450.0, cop_width=1.5, cop_length=0.8)
                reader._right_worker.sensor.set_contact(0.0)
            else:
                reader._left_worker.sensor.set_contact(0.0)
                reader._right_worker.sensor.set_contact(450.0, cop_width=1.5, cop_length=0.8)

        print(f"  -> 请用手指稳稳按住【{label_cn}】最前端，确认读数明显上升后按 [回车] 开始采集：")
        _live_wait_enter(
            reader,
            lambda r, _t: f"  [预备-{label_cn}] {_format_live_reading(r)} | 按住后按[回车]开始采集",
            auto_duration_s=0.18 if mock else None,
        )

        print(f"  -> 保持按住【{label_cn}】约 1 秒后，按 [回车] 结束采集：")
        frames: List[DualTactileReading] = []
        _live_wait_enter(
            reader,
            lambda r, t: (
                f"  [采集中 {len(frames):3d}帧 {t:4.1f}s] {_format_live_reading(r)} | 按[回车]结束"
            ),
            on_reading=lambda r: frames.append(r),
            auto_duration_s=0.3 if mock else None,
        )

        if mock:
            reader._left_worker.sensor.set_contact(0.0)
            reader._right_worker.sensor.set_contact(0.0)

        _wait_open_gripper_zero(reader, mock=mock)

        stats = _summarize_frames(frames or [reader.read_latest()])
        fl, fr = stats["f_left_median"], stats["f_right_median"]
        detected = "LEFT" if fl >= fr else "RIGHT"
        cop_l = stats["cop_l_left"] if detected == "LEFT" else stats["cop_l_right"]
        side_ok = (detected == expected_side) and (max(fl, fr) >= 80.0)
        tip_ok = (cop_l is not None) and (cop_l <= 3.0)

        print(
            f"  📊 结果 ({stats['frames']}帧): 期望={expected_side}, 实测={detected} "
            f"(L={fl:.0f}, R={fr:.0f}, peak={stats['peak_median']:.0f})"
        )
        print(
            f"     方向判定: CoP_l={_fmt_opt(cop_l)} -> "
            f"{'✅ 左右正确' if side_ok else '⚠️ 左右不符或未按到！'} | "
            f"{'✅ col 0 = 指尖' if tip_ok else '⚠️ 偏指根(检查按压位置或需 flip_length: true)'}"
        )

        choice = _ask_confirm_or_redo(f"{label_cn}核验", allow_skip=True, mock=mock)
        if choice == "ok":
            return {
                "detected_side": detected,
                "f_left": fl,
                "f_right": fr,
                "peak": stats["peak_median"],
                "cop_length": cop_l,
                "side_ok": side_ok,
                "tip_ok": tip_ok,
            }
        if choice == "skip":
            return None


def _run_step3_gain_balance(reader: DualTactileReader, *, mock: bool) -> Optional[Dict[str, Any]]:
    """Calibrate symmetric left/right gain multipliers using an equal-force pinch on a rigid flat block."""
    while True:
        print("\n" + "-" * 72)
        print("[步骤 3/6] 左右指等力灵敏度增益配平（推荐必做！）")
        print("  原理：用双指夹住一块表面平整、居中对称的硬质方块（如积木/手机/铝块），")
        print("        由牛顿第三定律，左右两指受到完全相等的法向力；本步自动算出 left_gain / right_gain。")
        if not _ask_ready_or_skip("左右指增益配平", allow_skip=True, mock=mock):
            return None

        # Reset gains to 1.0 before measuring raw relative sensitivity
        reader.set_gains(1.0, 1.0)
        if mock:
            # Simulate a 30% sensitivity mismatch between left and right fingers
            reader._left_worker.sensor.set_contact(1100.0, cop_width=1.5, cop_length=3.2)
            reader._right_worker.sensor.set_contact(1550.0, cop_width=1.5, cop_length=3.2)

        print("  第 1 步（居中夹平）：让左右指居中夹紧一块平直硬方块（中等力度，L/R 均 > 300），稳定后按 [回车]：")
        _live_wait_enter(
            reader,
            lambda r, _t: f"  [配平预备] {_format_live_reading(r)} | 夹稳后按[回车]开始采集",
            auto_duration_s=0.2 if mock else None,
        )

        print("  第 2 步（稳态采样）：保持稳定夹持 1~2 秒后按 [回车]：")
        frames: List[DualTactileReading] = []
        _live_wait_enter(
            reader,
            lambda r, t: (
                f"  [配平采样 {len(frames):3d}帧 {t:4.1f}s] {_format_live_reading(r)} | 按[回车]结束"
            ),
            on_reading=lambda r: frames.append(r),
            auto_duration_s=0.35 if mock else None,
        )

        stats = _summarize_frames(frames or [reader.read_latest()])
        fl = stats["f_left_median"]
        fr = stats["f_right_median"]

        if fl < 80.0 or fr < 80.0:
            print(f"  ⚠️ 单侧读数过小 (L={fl:.0f}, R={fr:.0f})，无法计算配平增益，请按 r 重测！")
            if mock:
                reader._left_worker.sensor.set_contact(0.0)
                reader._right_worker.sensor.set_contact(0.0)
            _wait_open_gripper_zero(reader, mock=mock)
            choice = _ask_confirm_or_redo("步骤 3 增益配平", allow_skip=True, mock=mock)
            if choice == "skip":
                return None
            continue
        if min(fl, fr) < 300.0:
            print(
                f"  ⚠️ 提示：当前配平力度偏轻 (L={fl:.0f}, R={fr:.0f} < 300)，处于低量程噪声区；"
                "建议按 r 稍微夹紧到 400~1500 重测以获得更稳的增益系数。"
            )

        g_left, g_right = compute_balance_gains(fl, fr)
        reader.set_gains(g_left, g_right)
        reader.wait_next(timeout=0.3)
        r_after = reader.read_latest()

        if mock:
            reader._left_worker.sensor.set_contact(0.0)
            reader._right_worker.sensor.set_contact(0.0)

        print(
            f"  📊 配平前: L={fl:.0f}, R={fr:.0f}, bal={stats['balance_median']:+.3f}\n"
            f"  ✅ 计算增益: left_gain={g_left:.4f}, right_gain={g_right:.4f}\n"
            f"  📊 实时应用后校验: L={r_after.left_features.total_force:.0f}, "
            f"R={r_after.right_features.total_force:.0f}, bal={r_after.contact_balance:+.3f}"
        )
        _wait_open_gripper_zero(reader, mock=mock)

        choice = _ask_confirm_or_redo("步骤 3 左右增益配平", allow_skip=True, mock=mock)
        if choice == "ok":
            return {
                "raw_left_median": fl,
                "raw_right_median": fr,
                "balance_before": stats["balance_median"],
                "left_gain": round(g_left, 4),
                "right_gain": round(g_right, 4),
                "balance_after": float(r_after.contact_balance),
            }
        reader.set_gains(1.0, 1.0)
        if choice == "skip":
            return None


def _run_step4_force_curve(reader: DualTactileReader, *, mock: bool) -> Optional[Dict[str, Any]]:
    """Optional multi-point physical force calibration (grams -> Newtons) for single-finger ADC sum."""
    print("\n" + "-" * 72)
    print("[步骤 4/6] 物理力（克/牛顿）多点标定（可选：有砝码/电子秤/推拉力计时推荐做，没有可直接输入 s 跳过）")
    if not _ask_ready_or_skip("物理力多点标定", allow_skip=True, mock=mock):
        return None

    gram_points: List[Tuple[float, float]] = []
    if mock:
        sample_plan = [(100.0, 240.0), (300.0, 760.0), (600.0, 1650.0), (1000.0, 3100.0)]
        for g_val, adc_val in sample_plan:
            reader._left_worker.sensor.set_contact(adc_val, cop_width=1.5, cop_length=3.0)
            reader._right_worker.sensor.set_contact(0.0)
            time.sleep(0.05)
            rd = reader.read_latest()
            meas_adc = rd.left_features.total_force if rd.left_features else adc_val
            gram_points.append((meas_adc, g_val))
        reader._left_worker.sensor.set_contact(0.0)
        reader._right_worker.sensor.set_contact(0.0)
    else:
        print("  操作方法：把已知重量的砝码（或用推拉力计垂直按压）依次压在【左指】感应区正中；")
        print("            每测完一个点输入质量克数（如 200），全部测完直接按 [回车] 结束。")
        while True:
            raw_in = input("  请输入当前砝码/推拉力计克数 (g)，直接按 [回车] 结束本步: ").strip()
            if raw_in == "":
                break
            try:
                grams = float(raw_in)
                if grams <= 0.0:
                    raise ValueError
            except ValueError:
                print("  ⚠️ 请输入大于 0 的数字（例如 100、200、500）。")
                continue

            print(f"  -> 请将 {grams:.0f} g 稳稳压在左指感应区中央，数值稳定后按 [回车] 开始采集：")
            _live_wait_enter(
                reader,
                lambda r, _t: f"  [{grams:.0f}g 预备] {_format_live_reading(r)} | 稳定后按[回车]",
            )
            frames: List[DualTactileReading] = []
            _live_wait_enter(
                reader,
                lambda r, t: f"  [{grams:.0f}g 采样 {len(frames):3d}帧 {t:4.1f}s] {_format_live_reading(r)} | 按[回车]结束",
                on_reading=lambda r: frames.append(r),
            )
            stats = _summarize_frames(frames or [reader.read_latest()])
            adc_val = max(stats["f_left_median"], stats["f_right_median"])
            gram_points.append((adc_val, grams))
            print(f"  ✅ 已记录标定点: {grams:.0f} g ({grams * 9.80665 / 1000.0:.2f} N) -> ADC_sum={adc_val:.1f}")
            _wait_open_gripper_zero(reader, mock=False)

    if not gram_points:
        return None

    curve = ForceCalibrationCurve.from_grams_points(gram_points)
    reader.calibration.left_curve = curve
    reader.calibration.right_curve = curve
    print(f"  📊 已拟合 {len(curve.points)} 个物理力标定点（左右共享已配平曲线）：")
    for adc, fn in curve.points:
        print(f"     ADC={adc:7.1f}  <->  {fn:.2f} N ({fn / 9.80665 * 1000.0:.0f} g)")
    return {"shared_curve": curve.to_dict()}


def _run_step5_preset(
    reader: DualTactileReader, key: str, desc: str, *, mock: bool
) -> Optional[Dict[str, Any]]:
    while True:
        print(f"\n  --- [{key.upper()}] {desc} ---")
        if not _ask_ready_or_skip(f"{key.upper()} 档力度标定", allow_skip=True, mock=mock):
            return None

        if mock:
            val = {"fragile": 150.0, "standard": 1050.0, "firm": 3750.0}[key]
            reader._left_worker.sensor.set_contact(val, cop_width=1.5, cop_length=3.0)
            reader._right_worker.sensor.set_contact(val * 0.98, cop_width=1.5, cop_length=3.0)

        print("  第 1 步（调姿夹稳）：用手合拢软指夹住物体，观察下方左右读数大致均衡后按 [回车] 开始采集：")
        _live_wait_enter(
            reader,
            lambda r, _t: f"  [夹持预备-{key.upper()}] {_format_live_reading(r)} | 夹稳后按[回车]开始",
            auto_duration_s=0.2 if mock else None,
        )

        print("  第 2 步（稳态采集）：保持稳定夹持 1~2 秒，确认数值稳定后按 [回车] 结束采集：")
        frames: List[DualTactileReading] = []
        _live_wait_enter(
            reader,
            lambda r, t: (
                f"  [采集中 {len(frames):3d}帧 {t:4.1f}s] {_format_live_reading(r)} | 按[回车]结束"
            ),
            on_reading=lambda r: frames.append(r),
            auto_duration_s=0.35 if mock else None,
        )

        if mock:
            reader._left_worker.sensor.set_contact(0.0)
            reader._right_worker.sensor.set_contact(0.0)

        print("  第 3 步（打开夹爪确认归零）：")
        _wait_open_gripper_zero(reader, mock=mock)

        stats = _summarize_frames(frames or [reader.read_latest()])
        print(
            f"  📊 [{key.upper()}] 采样完成 ({stats['frames']}帧): "
            f"F_total_med={stats['f_total_median']:.0f} "
            f"(L={stats['f_left_median']:.0f}, R={stats['f_right_median']:.0f}) | "
            f"peak_med={stats['peak_median']:.0f} (p95={stats['peak_p95']:.0f}) | "
            f"bal={stats['balance_median']:+.2f} | active≈{stats['active_median']:.1f}/32"
        )
        if stats["f_total_median"] < 60.0:
            print("  ⚠️ 提示：采样总力极小 (<60)，疑似未夹住物体，强烈建议输入 r 重测！")
        elif abs(stats["balance_median"]) > 0.75:
            print(
                f"  ⚠️ 提示：左右受力严重偏心 (bal={stats['balance_median']:+.2f}，几乎仅单指接触)，"
                "建议调整物体居中后输入 r 重测！"
            )
        cop_l_max = max(
            v for v in (stats["cop_l_left"], stats["cop_l_right"], 0.0) if v is not None
        )
        if cop_l_max >= 6.2:
            print(
                f"  ⚠️ 提示：接触质心落在指根最边缘 (CoP_l={cop_l_max:.1f} ≥ 6.2)，"
                "物体可能滑出前端 23 mm 感应区落到后段非感应软指上！建议把物体往前移到指尖中部按 r 重测。"
            )

        choice = _ask_confirm_or_redo(f"{key.upper()} 档采样", allow_skip=True, mock=mock)
        if choice == "ok":
            return stats
        if choice == "skip":
            return None


def _run_step6_slip(reader: DualTactileReader, *, mock: bool) -> Optional[Dict[str, Any]]:
    while True:
        print("\n" + "-" * 72)
        print("[步骤 6/6] 真实 2D 滑移灵敏度标定（纵向 CoP + 横向旋转 CoP + 掉力）")
        if not _ask_ready_or_skip("滑移灵敏度标定", allow_skip=True, mock=mock):
            return None

        if mock:
            reader._left_worker.sensor.set_contact(1200.0, cop_width=1.5, cop_length=3.0)
            reader._right_worker.sensor.set_contact(1180.0, cop_width=1.5, cop_length=3.0)

        print("  第 1 步（夹稳物体）：双指稳稳夹住日常物体（如水瓶/方块），看下方读数稳定后按 [回车] 锁定参考点：")
        _, r_ref = _live_wait_enter(
            reader,
            lambda r, _t: f"  [滑移预备] {_format_live_reading(r)} | 夹稳后按[回车]锁定参考",
            auto_duration_s=0.2 if mock else None,
        )
        r0 = r_ref or reader.read_latest()
        det = SlipDetector(
            SlipDetectorConfig(
                cop_shift_threshold=0.38,
                cop_width_shift_threshold=0.45,
                force_drop_ratio_threshold=0.20,
            )
        )
        det.lock_reference(r0)
        cop_l0 = r0.left_features.cop_length if r0.left_features else None
        cop_r0 = r0.right_features.cop_length if r0.right_features else None
        print(
            f"  🔒 已锁定参考: F_ref={r0.total_force:.0f}, "
            f"CoP_L={_fmt_opt(cop_l0)}, CoP_R={_fmt_opt(cop_r0)}"
        )

        if mock:
            def _mock_pull():
                time.sleep(0.18)
                reader._left_worker.sensor.set_contact(820.0, cop_width=2.05, cop_length=3.85)
                reader._right_worker.sensor.set_contact(790.0, cop_width=2.05, cop_length=3.85)

            threading.Thread(target=_mock_pull, daemon=True).start()

        print("  第 2 步（慢拽测滑移）：慢慢把物体往下拽 3~5 mm（可轻拧测试旋转滑移），滑动后按 [回车] 结束：")
        state = {
            "max_cop": 0.0,
            "max_cop_w": 0.0,
            "max_drop": 0.0,
            "triggered": False,
            "first_reason": "",
            "frames": 0,
        }

        def _on_slip_frame(r: DualTactileReading) -> None:
            ev = det.update(r)
            state["frames"] += 1
            state["max_cop"] = max(state["max_cop"], float(ev.cop_shift))
            state["max_cop_w"] = max(state["max_cop_w"], float(ev.cop_width_shift))
            state["max_drop"] = max(state["max_drop"], float(ev.force_drop_ratio))
            if ev.slipping and not state["triggered"]:
                state["triggered"] = True
                state["first_reason"] = ev.reason

        _live_wait_enter(
            reader,
            lambda r, t: (
                f"  [滑移监测 {t:4.1f}s] F={r.total_force:6.0f}/{r0.total_force:.0f} | "
                f"max_CoP_l={state['max_cop']:.2f} CoP_w={state['max_cop_w']:.2f} | "
                f"max_drop={state['max_drop']:.0%} | "
                f"{'🚨 已触发SLIP!' if state['triggered'] else '等待滑动...'} (按[回车]结束)"
            ),
            on_reading=_on_slip_frame,
            auto_duration_s=0.45 if mock else None,
        )

        if mock:
            reader._left_worker.sensor.set_contact(0.0)
            reader._right_worker.sensor.set_contact(0.0)

        print("  第 3 步（打开夹爪确认归零）：")
        _wait_open_gripper_zero(reader, mock=mock)

        print(
            f"  📊 滑移结果 ({state['frames']}帧): F_ref={r0.total_force:.0f} | "
            f"max_cop_shift={state['max_cop']:.2f} pitch | "
            f"max_cop_w_shift={state['max_cop_w']:.2f} pitch | "
            f"max_force_drop={state['max_drop']:.0%} | "
            f"triggered={state['triggered']} ({state['first_reason'] or '未触发'})"
        )
        if r0.total_force < 150.0:
            print("  ⚠️ 提示：锁定参考力太小 (<150)，建议按 r 重测并确保双指夹稳后再按回车锁定。")

        choice = _ask_confirm_or_redo("步骤 6 滑移测试", allow_skip=True, mock=mock)
        if choice == "ok":
            return {
                "ref_force": float(r0.total_force),
                "max_cop_shift": state["max_cop"],
                "max_cop_width_shift": state["max_cop_w"],
                "max_force_drop_ratio": state["max_drop"],
                "default_triggered": state["triggered"],
                "first_reason": state["first_reason"],
            }
        if choice == "skip":
            return None


def main() -> int:
    parser = argparse.ArgumentParser(description="Interactive mounted SEN0705 tactile calibration wizard")
    parser.add_argument("--left-port", default="/dev/tactile_left")
    parser.add_argument("--right-port", default="/dev/tactile_right")
    parser.add_argument("--mock", action="store_true", help="Automated offline smoke test with mock sensors")
    parser.add_argument(
        "--out",
        default=str(Path(__file__).resolve().parents[1] / "configs" / "tactile_calibration_report.json"),
        help="Path to save JSON calibration report",
    )
    args = parser.parse_args()

    logging.getLogger("rebot_tactile.reader").setLevel(logging.ERROR)

    print("=" * 72)
    print("reBot B601-RS 双指 SEN0705 进阶 6 步交互式标定向导 (无电机运动，100% 安全)")
    print("新增：左右指等力增益配平 + 可选物理力(N)标定 + 6 级力控表自动生成")
    print("=" * 72)

    report: Dict[str, Any] = {
        "left_port": args.left_port,
        "right_port": args.right_port,
        "mock": bool(args.mock),
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
    }

    with DualTactileReader.from_ports(
        left_port=args.left_port,
        right_port=args.right_port,
        sample_rate_hz=50,
        mock=args.mock,
    ) as reader:
        # Step 1: Idle baseline & tare
        raw_before, idle = _run_step1_idle(reader, mock=args.mock)
        report["idle_raw_before_tare"] = raw_before
        report["idle_post_tare"] = idle

        # Step 2: Left/Right & fingertip orientation verification
        print("\n" + "-" * 72)
        print("[步骤 2/6] 左右指对应关系 & 指尖方向 (col 0) 核验")
        left_chk = _run_step2_single_finger(reader, "LEFT", "左指指尖", mock=args.mock)
        right_chk = _run_step2_single_finger(reader, "RIGHT", "右指指尖", mock=args.mock)
        report["orientation_check"] = {"left_press": left_chk, "right_press": right_chk}

        # Step 3: Left/Right equal-force gain balancing
        gain_res = _run_step3_gain_balance(reader, mock=args.mock)
        if gain_res is not None:
            report["gain_balance"] = gain_res

        # Step 4: Optional physical force curve calibration (grams -> Newtons)
        force_curve_res = _run_step4_force_curve(reader, mock=args.mock)
        if force_curve_res is not None:
            report["force_calibration"] = force_curve_res

        # Step 5: Three anchor tiers -> interpolate full 6-level preset table
        print("\n" + "-" * 72)
        print("[步骤 5/6] 三锚点真实物体力度标定（自动对数插值生成完整 6 级力控表）")
        presets_measured: Dict[str, Any] = {}
        prompts = [
            ("fragile", "L2 易碎品（如空纸杯 / 鸡蛋）—— 轻合双指到「刚好稳住不变形」"),
            ("standard", "L4 日常物体（如积木 / 空瓶）—— 合拢双指到「稳固不晃动」"),
            ("firm", "L6 重物/光滑硬物（如满水瓶 / 金属件）—— 较紧合拢到「用力拽不掉」"),
        ]
        for key, desc in prompts:
            res = _run_step5_preset(reader, key, desc, mock=args.mock)
            if res is not None:
                presets_measured[key] = res
        report["presets_measured"] = presets_measured

        # Generate full 6-level recommended profile table
        frag_f = presets_measured.get("fragile", {}).get("f_total_median", 260.0)
        std_f = presets_measured.get("standard", {}).get("f_total_median", 2100.0)
        firm_f = presets_measured.get("firm", {}).get("f_total_median", 7500.0)
        frag_p = max(presets_measured.get("fragile", {}).get("peak_p95", 100.0) * 1.35, 110.0)
        std_p = max(presets_measured.get("standard", {}).get("peak_p95", 500.0) * 1.35, 500.0)
        firm_p = max(presets_measured.get("firm", {}).get("peak_p95", 850.0) * 1.35, 950.0)
        six_levels = interpolate_six_level_targets(
            frag_f,
            std_f,
            firm_f,
            fragile_peak=frag_p,
            standard_peak=std_p,
            firm_peak=firm_p,
        )
        report["recommended_six_levels"] = six_levels

        # Step 6: Slip test
        slip_res = _run_step6_slip(reader, mock=args.mock)
        if slip_res is not None:
            report["slip_test"] = slip_res

        report["sensor_health"] = reader.health()

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    print("\n" + "=" * 72)
    print(f"✅ 6 步标定全部完成！报告已保存: {out_path}")
    print("=" * 72)
    g_l = report.get("gain_balance", {}).get("left_gain", 1.0)
    g_r = report.get("gain_balance", {}).get("right_gain", 1.0)
    print(f"左右增益配平: left_gain: {g_l:.4f}, right_gain: {g_r:.4f}")
    print("推荐 6 级力控配置（可直接填入 tactile_default.yaml / rebot_grasp/config/default.yaml）：")
    for lvl_name, vals in six_levels.items():
        print(
            f"  - {lvl_name:13s}: target_force={vals['target_force']:6.0f}, "
            f"max_peak_taxel={vals['max_peak_taxel']:5.0f}, max_hold_force={vals['max_hold_force']:6.0f}"
        )
    if "slip_test" in report:
        sr = report["slip_test"]
        print(
            f"  - slip         : max_cop_l={sr['max_cop_shift']:.2f}, "
            f"max_cop_w={sr.get('max_cop_width_shift', 0.0):.2f}, "
            f"max_drop={sr['max_force_drop_ratio']:.0%}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
