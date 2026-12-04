#!/usr/bin/env python3
"""Example 06: Interactive 50 Hz dual-finger tactile heatmap, CoP & slip-guard studio viewer.

Usage:
    python3 examples/06_live_heatmap_viewer.py
    python3 examples/06_live_heatmap_viewer.py --mock
    # Or directly via CLI:
    rebot-tactile view
"""

from __future__ import annotations

import argparse

from rebot_tactile.controller import GraspPreset
from rebot_tactile.viewer import run_live_viewer


def main() -> int:
    parser = argparse.ArgumentParser(description="Live dual SEN0705 tactile heatmap & slip studio")
    parser.add_argument("--left-port", default="/dev/tactile_left")
    parser.add_argument("--right-port", default="/dev/tactile_right")
    parser.add_argument("--preset", default="standard", choices=["fragile", "standard", "firm"])
    parser.add_argument("--scale", type=float, default=2000.0)
    parser.add_argument("--mock", action="store_true")
    args = parser.parse_args()

    return run_live_viewer(
        left_port=None if args.left_port in ("", "none", "None") else args.left_port,
        right_port=None if args.right_port in ("", "none", "None") else args.right_port,
        preset=GraspPreset(args.preset),
        color_scale=args.scale,
        mock=args.mock,
        dual_mock=True,
    )


if __name__ == "__main__":
    raise SystemExit(main())
