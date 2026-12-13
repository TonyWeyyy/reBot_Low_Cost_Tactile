"""Tests for config loading, health diagnostics, signed torque safety, heatmaps, and udev rules."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from rebot_tactile import (
    CallbackGripperAdapter,
    DualTactileReader,
    GraspConfig,
    GraspPreset,
    GripperState,
    MockSEN0705Sensor,
    SerialPortInfo,
    TactileGraspController,
    TactileSystemConfig,
    generate_udev_rules,
)
from rebot_tactile.cli import main as cli_main


def test_tactile_system_config_from_dict_and_yaml(tmp_path):
    cfg = TactileSystemConfig.from_dict(
        {
            "tactile": {
                "enabled": True,
                "left_port": "/dev/tactile_left",
                "right_port": None,
                "preset": "fragile",
                "mock": True,
                "grasp_overrides": {"target_force": 900.0},
                "slip_overrides": {"confirm_frames": 3},
            }
        }
    )
    assert cfg.preset == "fragile"
    assert cfg.right_port is None
    gcfg = cfg.build_grasp_config()
    assert gcfg.target_force == 900.0
    assert gcfg.max_torque_nm == GraspConfig.from_preset(GraspPreset.FRAGILE).max_torque_nm
    assert gcfg.slip_config is not None and gcfg.slip_config.confirm_frames == 3

    with cfg.create_reader() as reader:
        assert reader.is_healthy() is True
        assert reader.has_left is True
        assert reader.has_right is False


def test_tactile_system_config_default_yaml_file():
    default_yaml = Path(__file__).resolve().parents[1] / "configs" / "tactile_default.yaml"
    cfg = TactileSystemConfig.from_yaml(default_yaml)
    assert cfg.left_port == "/dev/tactile_left"
    assert cfg.right_port == "/dev/tactile_right"
    assert cfg.sample_rate_hz == 50


def test_signed_negative_rs_torque_triggers_guard():
    """Verify negative RS-00 closing torque (-4.0 N*m) still trips max_torque_nm=3.0."""
    left = MockSEN0705Sensor("left", noise_std=0.0)
    with DualTactileReader(left=left, sample_rate_hz=80.0) as reader:
        left.set_contact(300.0)
        reader.wait_next(timeout=0.3)

        gripper = CallbackGripperAdapter(
            get_state=lambda: GripperState(position_mm=45.0, torque_nm=-4.0),
            set_position=lambda pos, tq: None,
        )
        cfg = GraspConfig(max_torque_nm=3.0, auto_tare=False)
        ctrl = TactileGraspController(reader, gripper, cfg)
        res = ctrl.grasp()
        assert res.success is True
        assert res.torque_limited is True


def test_summary_dict_and_heatmap_rgb():
    left = MockSEN0705Sensor("left", noise_std=0.0, baseline_offset=0.0)
    right = MockSEN0705Sensor("right", noise_std=0.0, baseline_offset=0.0)
    with DualTactileReader(left=left, right=right, sample_rate_hz=80.0) as reader:
        left.set_contact(2000.0, cop_width=1.0, cop_length=2.0)
        right.set_contact(1000.0, cop_width=2.0, cop_length=5.0)
        reader.wait_next(timeout=0.3)
        rd = reader.read_latest()

        summary = rd.to_summary_dict()
        assert len(summary) == 11
        assert summary["tactile_left.force_sum"] > summary["tactile_right.force_sum"]
        assert summary["tactile.balance"] > 0.0

        rgb = rd.to_heatmap_rgb(height=48, width=96)
        assert rgb.shape == (48, 96, 3)
        assert rgb.dtype == np.uint8
        assert int(rgb.max()) > 50


def test_udev_rules_unique_vs_duplicate_cp2102_serials():
    # Case 1: Unique serial numbers -> bind by ATTRS{serial}
    p_l = SerialPortInfo(
        device="/dev/ttyUSB0",
        description="CP2102 USB to UART",
        hwid="USB VID:PID=10C4:EA60",
        vid=0x10C4,
        pid=0xEA60,
        serial_number="SN_LEFT_01",
        by_path="/dev/serial/by-path/pci-0000:00:14.0-usb-0:1:1.0-port0",
    )
    p_r = SerialPortInfo(
        device="/dev/ttyUSB1",
        description="CP2102 USB to UART",
        hwid="USB VID:PID=10C4:EA60",
        vid=0x10C4,
        pid=0xEA60,
        serial_number="SN_RIGHT_02",
        by_path="/dev/serial/by-path/pci-0000:00:14.0-usb-0:2:1.0-port0",
    )
    rules_unique = generate_udev_rules(p_l, p_r)
    assert 'ATTRS{serial}=="SN_LEFT_01"' in rules_unique
    assert 'ATTRS{serial}=="SN_RIGHT_02"' in rules_unique
    assert 'SYMLINK+="tactile_left"' in rules_unique
    assert 'SYMLINK+="tactile_right"' in rules_unique

    # Case 2: Both Waveshare CP2102 boards share factory serial "0001" -> auto fallback to ID_PATH!
    p_l_dup = SerialPortInfo(
        device="/dev/ttyUSB0",
        description="CP2102",
        hwid="",
        vid=0x10C4,
        pid=0xEA60,
        serial_number="0001",
        by_path="/dev/serial/by-path/pci-0000:00:14.0-usb-0:1:1.0-port0",
    )
    p_r_dup = SerialPortInfo(
        device="/dev/ttyUSB1",
        description="CP2102",
        hwid="",
        vid=0x10C4,
        pid=0xEA60,
        serial_number="0001",
        by_path="/dev/serial/by-path/pci-0000:00:14.0-usb-0:2:1.0-port0",
    )
    rules_dup = generate_udev_rules(p_l_dup, p_r_dup)
    assert "ATTRS{serial}" not in rules_dup
    assert 'ENV{ID_PATH}=="pci-0000:00:14.0-usb-0:1:1.0"' in rules_dup
    assert 'ENV{ID_PATH}=="pci-0000:00:14.0-usb-0:2:1.0"' in rules_dup


def test_udev_rules_ch343p_ttyacm_modem_manager_ignore():
    """Verify WCH CH343P (/dev/ttyACM*, VID 1a86:55d3) udev rules block Ubuntu ModemManager probing."""
    p_l = SerialPortInfo(
        device="/dev/ttyACM0",
        description="USB Single Serial (CH343)",
        hwid="USB VID:PID=1A86:55D3",
        vid=0x1A86,
        pid=0x55D3,
        serial_number="586A012345",
        by_path="/dev/serial/by-path/pci-0000:00:14.0-usb-0:3:1.0",
    )
    p_r = SerialPortInfo(
        device="/dev/ttyACM1",
        description="USB Single Serial (CH343)",
        hwid="USB VID:PID=1A86:55D3",
        vid=0x1A86,
        pid=0x55D3,
        serial_number="586A012346",
        by_path="/dev/serial/by-path/pci-0000:00:14.0-usb-0:4:1.0",
    )
    rules = generate_udev_rules(p_l, p_r)
    assert 'ATTRS{idVendor}=="1a86"' in rules
    assert 'ATTRS{idProduct}=="55d3"' in rules
    assert 'ATTRS{serial}=="586A012345"' in rules
    assert 'ENV{ID_MM_DEVICE_IGNORE}="1"' in rules
    assert 'ENV{ID_MM_PORT_IGNORE}="1"' in rules
    assert "udevadm settle" in rules


def test_identify_adapter_and_v2_version():
    import rebot_tactile

    assert rebot_tactile.__version__ == "2.0.0"
    assert rebot_tactile.identify_adapter(0x1A86, 0x55D3) == "CH343P"
    assert rebot_tactile.identify_adapter(0x10C4, 0xEA60) == "CP2102"
    assert rebot_tactile.identify_adapter(0x1234, 0x5678) is None


def test_cli_demo_and_monitor_mock():
    assert cli_main(["demo", "--preset", "fragile", "--object-width", "42"]) == 0
    assert cli_main(["monitor", "--mock", "--dual", "--once"]) == 0
