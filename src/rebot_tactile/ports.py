"""USB serial port discovery & Linux udev rule generator for dual CH343P / CP2102 / SEN0705 setups.

When using two identical USB-to-TTL adapters (e.g. two WCH CH343P `/dev/ttyACM*` or Waveshare CP2102
`/dev/ttyUSB*` Type-C boards), device numbers can swap order across reboots, and Ubuntu `ModemManager`
may probe newly connected `ttyACM*` ports with `AT` commands. This module identifies connected SEN0705
sensors and generates persistent `/dev/tactile_left` and `/dev/tactile_right` symlinks via udev rules
with `ModemManager` ignore flags enabled automatically.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from .sensor import SEN0705Sensor

# Known USB-to-TTL serial adapters used with DFRobot SEN0705 tactile fingers
KNOWN_USB_TTL_ADAPTERS: Dict[Tuple[int, int], str] = {
    (0x1A86, 0x55D3): "CH343P",
    (0x1A86, 0x55D4): "CH9102",
    (0x1A86, 0x7523): "CH340/CH341",
    (0x10C4, 0xEA60): "CP2102",
    (0x0403, 0x6001): "FT232",
    (0x0403, 0x6015): "FT231X",
}


def identify_adapter(vid: Optional[int], pid: Optional[int]) -> Optional[str]:
    """Return human-readable USB-TTL adapter chip name (e.g. 'CH343P', 'CP2102') if recognized."""
    if vid is None or pid is None:
        return None
    return KNOWN_USB_TTL_ADAPTERS.get((vid, pid))


@dataclass(frozen=True)
class SerialPortInfo:
    """Metadata for a discovered USB serial port."""

    device: str
    description: str
    hwid: str
    vid: Optional[int] = None
    pid: Optional[int] = None
    serial_number: Optional[str] = None
    location: Optional[str] = None
    by_id: Optional[str] = None
    by_path: Optional[str] = None
    is_sen0705: Optional[bool] = None
    firmware_version: Optional[int] = None


def _resolve_symlink_map(directory: str) -> dict[str, str]:
    """Map real device path (e.g. '/dev/ttyUSB0') -> stable symlink path."""
    mapping: dict[str, str] = {}
    root = Path(directory)
    if not root.is_dir():
        return mapping
    for entry in sorted(root.iterdir()):
        try:
            target = str(entry.resolve())
            mapping[target] = str(entry)
        except OSError:
            continue
    return mapping


def _discover_linux_sysfs_ports() -> List[SerialPortInfo]:
    """Zero-dependency Linux fallback scanning `/sys/class/tty/ttyUSB*` & `ttyACM*`."""
    by_id_map = _resolve_symlink_map("/dev/serial/by-id")
    by_path_map = _resolve_symlink_map("/dev/serial/by-path")
    sys_tty = Path("/sys/class/tty")
    if not sys_tty.is_dir():
        return []

    results: List[SerialPortInfo] = []
    for entry in sorted(sys_tty.iterdir()):
        name = entry.name
        if not (name.startswith("ttyUSB") or name.startswith("ttyACM")):
            continue
        dev = f"/dev/{name}"
        vid: Optional[int] = None
        pid: Optional[int] = None
        serial_num: Optional[str] = None
        desc = "USB Serial"
        location: Optional[str] = None
        try:
            usb_dir = (entry / "device").resolve()
            # Walk up to find idVendor/idProduct
            for cand in (usb_dir, usb_dir.parent, usb_dir.parent.parent):
                v_file = cand / "idVendor"
                p_file = cand / "idProduct"
                if v_file.is_file() and p_file.is_file():
                    vid = int(v_file.read_text(encoding="utf-8").strip(), 16)
                    pid = int(p_file.read_text(encoding="utf-8").strip(), 16)
                    s_file = cand / "serial"
                    if s_file.is_file():
                        serial_num = s_file.read_text(encoding="utf-8").strip() or None
                    prod_file = cand / "product"
                    if prod_file.is_file():
                        desc = prod_file.read_text(encoding="utf-8").strip() or desc
                    location = cand.name
                    break
        except OSError:
            pass
        results.append(
            SerialPortInfo(
                device=dev,
                description=desc,
                hwid=f"USB VID:PID={vid:04x}:{pid:04x}" if (vid is not None and pid is not None) else "",
                vid=vid,
                pid=pid,
                serial_number=serial_num,
                location=location,
                by_id=by_id_map.get(dev),
                by_path=by_path_map.get(dev),
            )
        )
    return results


def discover_tactile_ports(
    *,
    probe_sen0705: bool = False,
    baudrate: int = 115200,
    addr: int = 1,
    timeout: float = 0.15,
    usb_only: bool = True,
) -> List[SerialPortInfo]:
    """List available USB serial ports and optionally probe each for a DFRobot SEN0705.

    When `usb_only=True` (default), non-USB motherboard ports (`/dev/ttyS*`) are skipped,
    and `--probe` avoids sending Modbus frames to non-UART USB devices (e.g. USB cameras
    exposing unrelated `/dev/ttyACM*` endpoints) unless their VID:PID is a recognized USB-TTL
    bridge (CH343P, CP2102, CH340, FTDI, etc.).
    """
    try:
        from serial.tools import list_ports  # type: ignore
    except ImportError:
        if probe_sen0705:
            raise ImportError(
                "pyserial is required for --probe Modbus scanning. Install with: pip install pyserial"
            )
        return _discover_linux_sysfs_ports()

    by_id_map = _resolve_symlink_map("/dev/serial/by-id")
    by_path_map = _resolve_symlink_map("/dev/serial/by-path")
    results: List[SerialPortInfo] = []

    for p in sorted(list_ports.comports(), key=lambda x: x.device):
        if usb_only and p.vid is None:
            continue
        real_dev = str(Path(p.device).resolve()) if Path(p.device).exists() else p.device
        is_sen: Optional[bool] = None
        fw_ver: Optional[int] = None

        desc_l = (p.description or "").lower()
        looks_like_camera = "camera" in desc_l or "webcam" in desc_l
        should_probe = probe_sen0705 and (not usb_only or identify_adapter(p.vid, p.pid) is not None or not looks_like_camera)

        if should_probe:
            try:
                sensor = SEN0705Sensor(
                    port=p.device,
                    addr=addr,
                    baudrate=baudrate,
                    timeout=timeout,
                    threshold=None,
                    verify_model=True,
                )
                sensor.connect()
                try:
                    info = sensor.get_device_info()
                    is_sen = info.model == 0
                    fw_ver = info.version
                finally:
                    sensor.disconnect()
            except Exception:
                is_sen = False

        results.append(
            SerialPortInfo(
                device=p.device,
                description=p.description or "",
                hwid=p.hwid or "",
                vid=p.vid,
                pid=p.pid,
                serial_number=p.serial_number,
                location=p.location,
                by_id=by_id_map.get(real_dev),
                by_path=by_path_map.get(real_dev),
                is_sen0705=is_sen,
                firmware_version=fw_ver,
            )
        )
    return results


def _udev_rule_line(info: SerialPortInfo, symlink_name: str, prefer_serial: bool = True) -> str:
    """Build one udev rule binding `info` to `/dev/<symlink_name>`."""
    clauses = ['SUBSYSTEM=="tty"']
    if info.vid is not None:
        clauses.append(f'ATTRS{{idVendor}}=="{info.vid:04x}"')
    if info.pid is not None:
        clauses.append(f'ATTRS{{idProduct}}=="{info.pid:04x}"')

    if prefer_serial and info.serial_number:
        clauses.append(f'ATTRS{{serial}}=="{info.serial_number}"')
    elif info.by_path:
        # Extract stable ID_PATH from /dev/serial/by-path/<id_path>-port0
        id_path = Path(info.by_path).name
        if "-port" in id_path:
            id_path = id_path.rsplit("-port", 1)[0]
        clauses.append(f'ENV{{ID_PATH}}=="{id_path}"')
    elif info.location:
        clauses.append(f'KERNELS=="{info.location}"')

    clauses.append('ENV{ID_MM_DEVICE_IGNORE}="1"')
    clauses.append('ENV{ID_MM_PORT_IGNORE}="1"')
    clauses.append(f'SYMLINK+="{symlink_name}"')
    clauses.append('MODE="0666"')
    return ", ".join(clauses)


def generate_udev_rules(
    left: Optional[SerialPortInfo] = None,
    right: Optional[SerialPortInfo] = None,
    *,
    left_symlink: str = "tactile_left",
    right_symlink: str = "tactile_right",
) -> str:
    """Generate `/etc/udev/rules.d/99-rebot-tactile.rules` content for left/right CP2102 ports.

    Automatically falls back from `ATTRS{serial}` to USB physical port (`ENV{ID_PATH}`)
    if two CP2102 adapters share the exact same factory serial string (e.g. `0001`).
    """
    if left is None and right is None:
        raise ValueError("Provide at least one of `left` or `right` SerialPortInfo.")

    duplicate_serial = (
        left is not None
        and right is not None
        and left.serial_number is not None
        and left.serial_number == right.serial_number
    )
    prefer_serial = not duplicate_serial

    lines = [
        "# Persistent udev symlinks for reBot B601-RS DFRobot SEN0705 tactile fingers (CH343P / CP2102)",
        "# Install: sudo tee /etc/udev/rules.d/99-rebot-tactile.rules && sudo udevadm control --reload-rules && sudo udevadm trigger && sudo udevadm settle",
    ]
    if duplicate_serial:
        lines.append(
            "# Note: Both USB-TTL adapters share the same factory serial number; binding by physical USB port (ID_PATH)."
        )
    if left is not None:
        lines.append(f"# Left finger (currently {left.device}: {left.description})")
        lines.append(_udev_rule_line(left, left_symlink, prefer_serial=prefer_serial))
    if right is not None:
        lines.append(f"# Right finger (currently {right.device}: {right.description})")
        lines.append(_udev_rule_line(right, right_symlink, prefer_serial=prefer_serial))
    return "\n".join(lines) + "\n"
