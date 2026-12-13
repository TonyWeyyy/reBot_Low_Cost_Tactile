#!/usr/bin/env python3
"""Example 01: Read single or dual DFRobot SEN0705 sensors at 50 Hz using rebot_tactile SDK.

Hardware usage:
    python3 examples/01_read_sensor.py
    python3 examples/01_read_sensor.py --left-port /dev/tactile_left --right-port /dev/tactile_right
    python3 examples/01_read_sensor.py --left-port /dev/ttyACM2 --right-port none

Offline mock usage (no hardware required):
    python3 examples/01_read_sensor.py --mock
"""

import argparse
import time

from rebot_tactile import DualTactileReader, MockSEN0705Sensor, SEN0705Sensor


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--left-port", default="/dev/tactile_left")
    parser.add_argument("--right-port", default="/dev/tactile_right", help="Right finger port (or 'none' for single-finger)")
    parser.add_argument("--mock", action="store_true")
    parser.add_argument("--seconds", type=float, default=5.0)
    args = parser.parse_args()

    if args.mock:
        left = MockSEN0705Sensor("left")
        right = MockSEN0705Sensor("right")
    else:
        right_port = None if (not args.right_port or args.right_port.lower() == "none") else args.right_port
        left = SEN0705Sensor(port=args.left_port, sample_rate_hz=50, threshold=20)
        right = (
            SEN0705Sensor(port=right_port, sample_rate_hz=50, threshold=20)
            if right_port
            else None
        )

    with DualTactileReader(left=left, right=right, sample_rate_hz=50.0) as reader:
        reader.tare(samples=8)
        if args.mock:
            left.set_contact(total_force=750.0, cop_width=1.5, cop_length=2.8)
            right.set_contact(total_force=720.0, cop_width=1.5, cop_length=3.0)

        t0 = time.monotonic()
        while time.monotonic() - t0 < args.seconds:
            r = reader.wait_next(timeout=0.5)
            print(
                f"F_total={r.total_force:6.1f}  peak={r.peak_taxel:5.1f}  "
                f"both_contact={r.both_contact}  balance={r.contact_balance:+.2f}  "
                f"vec_norm_max={r.to_vector().max():.3f}"
            )
            time.sleep(0.1)


if __name__ == "__main__":
    main()
