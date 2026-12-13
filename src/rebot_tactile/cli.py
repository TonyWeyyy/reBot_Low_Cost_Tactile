"""Command-line utility (`rebot-tactile`) for port discovery, udev rules, live monitoring & demos."""

from __future__ import annotations

import argparse
import sys
import time

from .controller import GraspConfig, GraspPreset, TactileGraspController
from .gripper import SimulatedB601Gripper
from .ports import discover_tactile_ports, generate_udev_rules, identify_adapter
from .reader import DualTactileReader
from .sensor import MockSEN0705Sensor, SEN0705Sensor


def _format_matrix(mat) -> str:
    return "\n".join(" ".join(f"{v:5.0f}" for v in row) for row in mat)


def _cmd_scan(args: argparse.Namespace) -> int:
    ports = discover_tactile_ports(
        probe_sen0705=args.probe,
        baudrate=args.baud,
        addr=args.addr,
        usb_only=not args.all_ports,
    )
    if not ports:
        print("No USB serial ports detected.")
        return 0

    print(f"Found {len(ports)} serial port(s):")
    for p in ports:
        vid_pid = f"{p.vid:04x}:{p.pid:04x}" if (p.vid is not None and p.pid is not None) else "n/a"
        chip = identify_adapter(p.vid, p.pid)
        chip_str = f" [{chip}]" if chip else ""
        sen_str = ""
        if p.is_sen0705 is True:
            sen_str = f"  [SEN0705 4x8 OK, fw=0x{p.firmware_version:04x}]"
        elif p.is_sen0705 is False:
            sen_str = "  [not SEN0705 / no reply]"
        print(f"  {p.device}  ({vid_pid}){chip_str}  {p.description}{sen_str}")
        if p.serial_number:
            print(f"      serial : {p.serial_number}")
        if p.by_id:
            print(f"      by-id  : {p.by_id}")
        if p.by_path:
            print(f"      by-path: {p.by_path}")
    return 0


def _cmd_udev_rules(args: argparse.Namespace) -> int:
    ports = discover_tactile_ports(probe_sen0705=False)
    by_dev = {p.device: p for p in ports}
    left_info = by_dev.get(args.left_port) if args.left_port else None
    right_info = by_dev.get(args.right_port) if args.right_port else None

    if args.left_port and left_info is None:
        print(f"Error: left port {args.left_port} not found in connected serial devices.", file=sys.stderr)
        return 1
    if args.right_port and right_info is None:
        print(f"Error: right port {args.right_port} not found in connected serial devices.", file=sys.stderr)
        return 1
    if left_info is None and right_info is None:
        print("Error: specify at least one of --left-port or --right-port.", file=sys.stderr)
        return 1

    rules = generate_udev_rules(
        left=left_info,
        right=right_info,
        left_symlink=args.left_name,
        right_symlink=args.right_name,
    )
    print(rules, end="")
    return 0


def _cmd_monitor(args: argparse.Namespace) -> int:
    if args.mock:
        left = MockSEN0705Sensor("left")
        right = MockSEN0705Sensor("right") if args.dual else None
        left.connect()
        left.set_contact(850.0, cop_width=1.5, cop_length=3.0)
        if right is not None:
            right.connect()
            right.set_contact(820.0, cop_width=1.5, cop_length=3.2)
    else:
        left = SEN0705Sensor(
            port=args.left_port,
            addr=args.left_addr,
            baudrate=args.baud,
            sample_rate_hz=args.rate,
            threshold=args.threshold,
        )
        right = (
            SEN0705Sensor(
                port=args.right_port,
                addr=args.right_addr,
                baudrate=args.baud,
                sample_rate_hz=args.rate,
                threshold=args.threshold,
            )
            if args.right_port
            else None
        )

    with DualTactileReader(left=left, right=right, sample_rate_hz=args.rate) as reader:
        if not args.mock and not args.no_tare:
            reader.tare(samples=8)
        t0 = time.monotonic()
        frames = 0
        try:
            while True:
                r = reader.wait_next(timeout=0.5)
                frames += 1
                fps = frames / max(time.monotonic() - t0, 1e-3)
                health = "OK" if reader.is_healthy() else "STALE"
                print("\033[H\033[J", end="")
                print(
                    f"rebot-tactile monitor | {health} | ~{fps:.1f} Hz | "
                    f"F_total={r.total_force:.0f} | peak={r.peak_taxel:.0f} | balance={r.contact_balance:+.2f}"
                )
                if r.left is not None and r.left_features is not None:
                    lf = r.left_features
                    print(
                        f"\n[LEFT]  F_sum={lf.total_force:6.0f}  F_max={lf.peak_force:5.0f}  "
                        f"active={lf.active_taxels:2d}  CoP=({lf.cop_width:.2f}, {lf.cop_length:.2f})"
                    )
                    print(_format_matrix(r.left.corrected))
                if r.right is not None and r.right_features is not None:
                    rf = r.right_features
                    print(
                        f"\n[RIGHT] F_sum={rf.total_force:6.0f}  F_max={rf.peak_force:5.0f}  "
                        f"active={rf.active_taxels:2d}  CoP=({rf.cop_width:.2f}, {rf.cop_length:.2f})"
                    )
                    print(_format_matrix(r.right.corrected))
                if args.once:
                    break
        except KeyboardInterrupt:
            pass
    return 0


def _cmd_demo(args: argparse.Namespace) -> int:
    preset = GraspPreset(args.preset)
    left = MockSEN0705Sensor("left", noise_std=1.5)
    right = MockSEN0705Sensor("right", noise_std=1.5)
    gripper = SimulatedB601Gripper(
        left_sensor=left,
        right_sensor=right,
        initial_position_mm=80.0,
        object_width_mm=args.object_width,
        eccentric_offset_mm=args.eccentric,
    )

    def on_state(st, reading):
        print(
            f"  [STATE -> {st.value:14s}] F_total={reading.total_force:6.1f}  "
            f"peak={reading.peak_taxel:5.1f}  bal={reading.contact_balance:+.2f}"
        )

    with DualTactileReader(left=left, right=right, sample_rate_hz=50.0) as reader:
        ctrl = TactileGraspController(
            reader=reader,
            gripper=gripper,
            config=GraspConfig.from_preset(preset),
            on_state_change=on_state,
        )
        print(f"=== Route 1 Closed-Loop Tactile Grasp Demo (preset={preset.value}, obj={args.object_width}mm) ===")
        res = ctrl.grasp()
        print(
            f"Grasp result: success={res.success} | state={res.final_state.value} | "
            f"pos={res.final_position_mm:.2f}mm | F_total={res.final_force:.1f} | "
            f"stiffness={res.stiffness_class}({res.estimated_stiffness_adc_per_mm or 0.0:.0f} ADC/mm) | "
            f"releases={res.overshoot_releases} | eccentric={res.eccentric_warning} | reason={res.reason}"
        )
        if res.success:
            print("\n--- Simulating object slip during lift ---")
            gripper.inject_slip(cop_length_shift=0.9, force_scale=0.68)
            recoveries = ctrl.hold_and_prevent_slip(
                duration_s=0.4,
                on_slip=lambda ev, rd: print(
                    f"  [SLIP DETECTED] {ev.reason} -> tightening to {gripper.get_state().position_mm:.2f}mm"
                ),
            )
            print(
                f"Slip suppression finished: recoveries={recoveries} | "
                f"final_pos={gripper.get_state().position_mm:.2f}mm | "
                f"final_force={reader.read_latest().total_force:.1f}"
            )
            ctrl.release()
    return 0


def _cmd_set_addr(args: argparse.Namespace) -> int:
    with SEN0705Sensor(port=args.port, addr=args.old_addr, baudrate=args.baud, verify_model=False) as s:
        s.set_device_address(args.new_addr)
        print(f"Changed SEN0705 on {args.port} from addr={args.old_addr} to addr={args.new_addr}.")
    return 0


def _cmd_view(args: argparse.Namespace) -> int:
    from .viewer import run_live_viewer

    return run_live_viewer(
        left_port=None if args.left_port in ("", "none", "None") else args.left_port,
        right_port=None if args.right_port in ("", "none", "None") else args.right_port,
        left_addr=args.left_addr,
        right_addr=args.right_addr,
        baudrate=args.baud,
        sample_rate_hz=args.rate,
        threshold=args.threshold,
        preset=GraspPreset(args.preset),
        color_scale=args.scale,
        no_tare=args.no_tare,
        mock=args.mock,
        dual_mock=args.dual or True,
    )


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        prog="rebot-tactile",
        description="reBot B601-RS + DFRobot SEN0705 Tactile SDK CLI",
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_scan = sub.add_parser("scan", help="List USB serial ports and optionally probe SEN0705 sensors")
    p_scan.add_argument("--probe", action="store_true", help="Send Modbus query to detect SEN0705 sensors")
    p_scan.add_argument("--all-ports", action="store_true", help="Include non-USB /dev/ttyS* and camera serial endpoints")
    p_scan.add_argument("--baud", type=int, default=115200)
    p_scan.add_argument("--addr", type=int, default=1)
    p_scan.set_defaults(func=_cmd_scan)

    p_udev = sub.add_parser("udev-rules", help="Generate persistent /dev/tactile_left & /dev/tactile_right udev rules")
    p_udev.add_argument("--left-port", default=None, help="Current left finger port (e.g. /dev/ttyACM2 or /dev/ttyUSB0)")
    p_udev.add_argument("--right-port", default=None, help="Current right finger port (e.g. /dev/ttyACM3 or /dev/ttyUSB1)")
    p_udev.add_argument("--left-name", default="tactile_left")
    p_udev.add_argument("--right-name", default="tactile_right")
    p_udev.set_defaults(func=_cmd_udev_rules)

    p_mon = sub.add_parser("monitor", help="Stream live 4x8 tactile matrix in terminal")
    p_mon.add_argument("--left-port", default="/dev/tactile_left")
    p_mon.add_argument("--right-port", default=None)
    p_mon.add_argument("--left-addr", type=int, default=1)
    p_mon.add_argument("--right-addr", type=int, default=1)
    p_mon.add_argument("--baud", type=int, default=115200)
    p_mon.add_argument("--rate", type=int, default=50, choices=[20, 50])
    p_mon.add_argument("--threshold", type=int, default=20)
    p_mon.add_argument("--no-tare", action="store_true", help="Disable initial zero-baseline tare")
    p_mon.add_argument("--mock", action="store_true", help="Run with simulated mock sensors")
    p_mon.add_argument("--dual", action="store_true", help="Use two mock sensors with --mock")
    p_mon.add_argument("--once", action="store_true", help="Print a single frame and exit")
    p_mon.set_defaults(func=_cmd_monitor)

    preset_choices = [p.value for p in GraspPreset.ordered()]

    p_demo = sub.add_parser("demo", help="Run offline Route 1 closed-loop grasp & slip demo")
    p_demo.add_argument("--preset", default="fragile", choices=preset_choices)
    p_demo.add_argument("--object-width", type=float, default=42.0)
    p_demo.add_argument("--eccentric", type=float, default=0.0)
    p_demo.set_defaults(func=_cmd_demo)

    p_addr = sub.add_parser("set-addr", help="Change SEN0705 Modbus RTU slave address (for cascading)")
    p_addr.add_argument("--port", required=True)
    p_addr.add_argument("--old-addr", type=int, default=1)
    p_addr.add_argument("--new-addr", type=int, required=True)
    p_addr.add_argument("--baud", type=int, default=115200)
    p_addr.set_defaults(func=_cmd_set_addr)

    p_view = sub.add_parser("view", help="Open real-time OpenCV heatmap, CoP & slip-detection studio window")
    p_view.add_argument("--left-port", default="/dev/tactile_left", help="Left finger port (or 'none' to disable)")
    p_view.add_argument("--right-port", default="/dev/tactile_right", help="Right finger port (or 'none' to disable)")
    p_view.add_argument("--left-addr", type=int, default=1)
    p_view.add_argument("--right-addr", type=int, default=1)
    p_view.add_argument("--baud", type=int, default=115200)
    p_view.add_argument("--rate", type=int, default=50, choices=[20, 50])
    p_view.add_argument("--threshold", type=int, default=20)
    p_view.add_argument("--preset", default="standard", choices=preset_choices)
    p_view.add_argument("--scale", type=float, default=2000.0, help="Heatmap color ceiling (ADC units)")
    p_view.add_argument("--no-tare", action="store_true", help="Disable initial zero-baseline tare")
    p_view.add_argument("--mock", action="store_true", help="Preview with simulated synthetic contact")
    p_view.add_argument("--dual", action="store_true", help="Use dual mock sensors with --mock")
    p_view.set_defaults(func=_cmd_view)

    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    sys.exit(main())
