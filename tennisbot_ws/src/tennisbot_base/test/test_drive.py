import struct
from unittest.mock import patch

from fake_firmware import FakeBus
import pytest
from tennisbot_base.drive import DriveConfig, DualDrive
from tennisbot_base.v4 import Command, Fault, MotorError, rpm_packet, State, Telemetry


@pytest.fixture(autouse=True)
def no_sleep():
    with patch('time.sleep'):
        yield


@pytest.fixture
def bus():
    return FakeBus()


def make(bus, **overrides):
    return DualDrive(bus, DriveConfig(**overrides), log=lambda text: None)


def test_telemetry_decode():
    t = Telemetry.decode(struct.pack('<BBBBHhhhi', 0xA5, 4, 5, 0, 12345, -600, 600, -1000, -4096))
    assert (t.state, t.angle_deg, t.rpm, t.target_rpm, t.vq_v, t.counts) == (
        State.RUNNING, 123.45, -60, 60, -1, -4096)
    with pytest.raises(MotorError):
        Telemetry.decode(bytes(16))


def test_rpm_packet():
    assert rpm_packet(-60.04) == struct.pack('<Bh', 0x10, -600)


def test_bring_up_from_power_on(bus):
    drive = make(bus)
    drive.bring_up()
    for node in bus.nodes.values():
        assert node.state == State.ARMED
        assert (node.bus_mv, node.cap_mv) == (12000, 3000)
        assert node.settings[5] == 1500         # align_mv from config
        assert node.calibrations == 1


def test_restart_does_not_recalibrate(bus):
    make(bus).bring_up()
    make(bus).stop()
    make(bus).bring_up()
    assert [n.calibrations for n in bus.nodes.values()] == [1, 1]
    assert all(n.state == State.ARMED for n in bus.nodes.values())


def test_recovers_from_watchdog_fault(bus):
    drive = make(bus)
    drive.bring_up()
    bus.nodes[0x11].latch(Fault.WATCHDOG)
    drive.bring_up()
    assert all(n.state == State.ARMED for n in bus.nodes.values())
    assert bus.nodes[0x11].calibrations == 2    # a fault loses calibration
    assert bus.nodes[0x10].calibrations == 1


def test_recalibrate_forces_calibration(bus):
    drive = make(bus)
    drive.bring_up()
    drive.recalibrate()
    assert [n.calibrations for n in bus.nodes.values()] == [2, 2]
    assert all(n.state == State.READY for n in bus.nodes.values())


def test_init_fault_is_not_cleared(bus):
    bus.nodes[0x10].latch(Fault.INIT)
    with pytest.raises(MotorError):
        make(bus).bring_up()


def test_command_applies_signs_and_clamps(bus):
    drive = make(bus, max_rpm=100)
    drive.bring_up()
    drive.command(60, 60)
    assert (bus.nodes[0x10].target, bus.nodes[0x11].target) == (60, -60)
    drive.command(500, -500)                    # above max_rpm must not fault the firmware
    assert (bus.nodes[0x10].target, bus.nodes[0x11].target) == (100, 100)
    assert all(n.state == State.RUNNING for n in bus.nodes.values())


def test_stop_reaches_both(bus):
    drive = make(bus)
    drive.bring_up()
    drive.command(50, 50)
    drive.stop()
    assert all(n.state == State.READY and n.log[-1] == Command.STOP for n in bus.nodes.values())


STORED = dict(left_direction=1, left_zero_deg=235.9, right_direction=-1, right_zero_deg=279.3)


def test_stored_zero_skips_the_sweep(bus):
    drive = make(bus, **STORED)
    drive.bring_up()
    for node, (direction, zero_cd) in zip(bus.nodes.values(), ((1, 23590), (-1, 27930))):
        assert node.state == State.ARMED
        assert node.calibrations == 0
        assert node.zero_sets == 1
        assert (node.direction, node.zero_cd) == (direction, zero_cd)


def test_stored_zero_recovers_from_a_fault_without_a_sweep(bus):
    drive = make(bus, **STORED)
    drive.bring_up()
    bus.nodes[0x11].latch(Fault.WATCHDOG)
    drive.bring_up()
    assert bus.nodes[0x11].state == State.ARMED
    assert bus.nodes[0x11].calibrations == 0
    assert bus.nodes[0x11].zero_sets == 2


def test_old_firmware_falls_back_to_the_sweep(bus):
    for node in bus.nodes.values():
        node.supports_zero = False
    drive = make(bus, **STORED)
    drive.bring_up()
    assert all(n.state == State.ARMED and n.calibrations == 1 for n in bus.nodes.values())


def test_no_stored_zero_means_sweep(bus):
    drive = make(bus)
    drive.bring_up()
    assert all(n.calibrations == 1 and n.zero_sets == 0 for n in bus.nodes.values())


def test_set_zero_packet(bus):
    drive = make(bus)
    drive.left.set_zero(-1, 279.3)
    node = bus.nodes[0x10]
    assert node.log[-1] == Command.SET_ZERO
    with pytest.raises(ValueError):
        drive.left.set_zero(0, 10.0)


def test_higher_cap_on_firmware_v4_2(bus):
    drive = make(bus, voltage_cap=5.4)          # 45% of a 12 V supply: accepted
    drive.bring_up()
    for node in bus.nodes.values():
        assert node.cap_mv == 5400


def test_cap_above_45_percent_of_supply_is_refused(bus):
    with pytest.raises(MotorError):
        make(bus, voltage_cap=5.5).bring_up()
