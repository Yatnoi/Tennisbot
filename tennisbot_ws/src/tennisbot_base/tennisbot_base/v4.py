"""TennisBot V4 motor controller I2C protocol. No ROS dependency.

Mirrors firmware/TennisBot_Left_V4/TennisBot_Left_V4.ino. Each controller is
an I2C slave. A write is a command; a read returns 16 bytes of telemetry,
unless the previous write was READ_CONFIG or READ_PARAM.
"""
from dataclasses import dataclass
from enum import IntEnum, IntFlag
import fcntl
import os
import struct
import time

VERSION = 4
COUNTS_PER_REV = 4096
MAX_WIRE_RPM = 467.0

# The firmware has a one-command mailbox it empties once per loop. After a
# setup command, wait this long before the next command or a readback.
SETTLE_S = 0.012


class State(IntEnum):
    UNCONFIGURED = 0
    UNCALIBRATED = 1
    CALIBRATING = 2
    READY = 3
    ARMED = 4
    RUNNING = 5
    FAULT = 6


class Fault(IntFlag):
    DRIVER = 1
    ENCODER = 2
    WATCHDOG = 4
    STALL = 8
    OVERSPEED = 16
    ALIGNMENT = 32
    INIT = 64
    BAD_COMMAND = 128


class Command(IntEnum):
    STOP = 0x03
    CONFIG = 0x04
    CALIBRATE = 0x05
    KEEPALIVE = 0x07
    SET_RPM = 0x10
    SET_VQ = 0x11
    SET_PI = 0x12
    READ_CONFIG = 0x13
    ARM = 0x14
    CLEAR_FAULT = 0x15
    READ_PARAM = 0x16
    SET_PARAM = 0x17
    SET_ZERO = 0x18         # firmware V4.1: stored direction + electrical zero, no sweep


# Firmware settings table: name -> (id, min, max). Values are integers.
PARAMS = {
    name: (index, low, high)
    for index, (name, low, high) in enumerate([
        ('max_rpm', 10, 467),
        ('rpm_ramp', 10, 1000),               # RPM per second
        ('vq_ramp_mv_s', 100, 20000),
        ('filter_ms', 5, 150),
        ('align_mv', 300, 1500),
        ('stall_ms', 250, 1500),
        ('stall_fraction_permille', 200, 900),
        ('stall_move_cd', 100, 600),
        ('cal_hold_ms', 300, 1500),
        ('cal_sweep_ms', 700, 3000),
        ('cal_settle_ms', 100, 1000),
        ('cal_final_ms', 300, 1500),
        ('cal_electrical_error_mrad', 100, 700),
        ('cal_return_error_mrad', 10, 80),
    ], start=1)
}


class MotorError(RuntimeError):
    """The controller answered, but not with what was expected."""


def fault_text(faults):
    return Fault(faults).name if faults else 'none'


@dataclass(frozen=True)
class Telemetry:
    state: State
    faults: int
    angle_deg: float
    rpm: float          # measured, raw encoder direction
    target_rpm: float
    vq_v: float
    counts: int         # cumulative encoder counts, raw encoder direction

    @classmethod
    def decode(cls, data):
        if len(data) != 16:
            raise MotorError('Telemetry must be 16 bytes')
        header, version, state, faults, angle, rpm, target, vq, counts = struct.unpack(
            '<BBBBHhhhi', bytes(data))
        if header != 0xA5 or version != VERSION or state > State.FAULT:
            raise MotorError(f'Not V4 telemetry: {bytes(data).hex(" ")}')
        return cls(State(state), faults, angle / 100, rpm / 10, target / 10, vq / 1000, counts)

    def __str__(self):
        return (f'{self.state.name} faults={fault_text(self.faults)} rpm={self.rpm:+.1f} '
                f'target={self.target_rpm:+.1f} vq={self.vq_v:+.3f}V counts={self.counts}')


@dataclass(frozen=True)
class Config:
    encoder_valid: bool
    calibrated: bool
    gate_on: bool
    library_ok: bool
    voltage_mode: bool
    direction: int
    bus_mv: int
    cap_mv: int
    zero_deg: float
    pole_pairs: float
    kp: float
    ki: float

    @classmethod
    def decode(cls, data):
        header, version, flags, direction, bus, cap, zero, pairs, kp, ki = struct.unpack(
            '<BBBbHHHHHH', bytes(data))
        if (header, version) != (0xA6, VERSION):
            raise MotorError(f'Not a V4 config reply: {bytes(data).hex(" ")}')
        return cls(bool(flags & 1), bool(flags & 2), bool(flags & 4), bool(flags & 8),
                   bool(flags & 16), direction, bus, cap, zero / 100, pairs / 100,
                   kp / 1000, ki / 1000)


def rpm_packet(rpm):
    return struct.pack('<Bh', Command.SET_RPM, round(rpm * 10))


class I2CBus:
    """Raw I2C access through smbus2, with a lock so only one program drives the motors."""

    def __init__(self, bus_number=1):
        from smbus2 import SMBus, i2c_msg
        self._msg = i2c_msg
        lock_path = f'/tmp/tennisbot_i2c_{bus_number}.lock'
        self._lock = os.open(lock_path, os.O_CREAT | os.O_RDWR, 0o600)
        try:
            fcntl.flock(self._lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            os.close(self._lock)
            raise MotorError('Another TennisBot program is already using the motors') from None
        self._bus = SMBus(bus_number)

    def write(self, address, data):
        self._bus.i2c_rdwr(self._msg.write(address, bytes(data)))

    def read(self, address, length):
        message = self._msg.read(address, length)
        self._bus.i2c_rdwr(message)
        return bytes(message)

    def close(self):
        self._bus.close()
        os.close(self._lock)


class Motor:
    """One V4 controller. `bus` needs write(address, data) and read(address, length)."""

    def __init__(self, bus, address):
        self.bus = bus
        self.address = address

    def _send(self, *data):
        self.bus.write(self.address, bytes(data))

    def status(self):
        return Telemetry.decode(self.bus.read(self.address, 16))

    def read_config(self):
        self._send(Command.READ_CONFIG)
        time.sleep(0.002)
        return Config.decode(self.bus.read(self.address, 16))

    def read_param(self, name):
        index = PARAMS[name][0]
        self._send(Command.READ_PARAM, index)
        time.sleep(0.002)
        reply = self.bus.read(self.address, 16)
        if reply[:3] != bytes([0xA7, VERSION, index]):
            raise MotorError(f'Bad reply reading {name}')
        return struct.unpack_from('<H', reply, 3)[0]

    def stop(self):
        """Disable the output. Keeps calibration (state goes back to READY)."""
        self._send(Command.STOP)

    def arm(self):
        self._send(Command.ARM)

    def keepalive(self):
        self._send(Command.KEEPALIVE)

    def calibrate(self):
        self._send(Command.CALIBRATE)

    def set_zero(self, direction, zero_deg):
        """Use a stored calibration (from CALIBRATE, read back with read_config).

        Firmware V4.1 becomes READY without moving; older firmware ignores it.
        """
        if direction not in (1, -1):
            raise ValueError(f'direction must be 1 or -1, got {direction}')
        centi = round(zero_deg * 100) % 36000
        self.bus.write(self.address, struct.pack('<BbH', Command.SET_ZERO, direction, centi))

    def clear_fault(self):
        self._send(Command.CLEAR_FAULT)

    def set_rpm(self, rpm):
        """Velocity command in raw encoder direction. Zero coasts; it does not brake."""
        self.bus.write(self.address, rpm_packet(rpm))

    def configure(self, bus_mv, cap_mv):
        self.bus.write(self.address, struct.pack('<BHH', Command.CONFIG, bus_mv, cap_mv))

    def set_pi(self, kp, ki):
        self.bus.write(self.address,
                       struct.pack('<BHH', Command.SET_PI, round(kp * 1000), round(ki * 1000)))

    def set_param(self, name, value):
        index, low, high = PARAMS[name]
        if not low <= value <= high:
            raise ValueError(f'{name} must be between {low} and {high}, got {value}')
        self.bus.write(self.address, struct.pack('<BBH', Command.SET_PARAM, index, int(value)))

    def wait_for(self, states, timeout_s):
        """Poll until the motor is in one of `states`; return the last telemetry."""
        deadline = time.monotonic() + timeout_s
        while True:
            telemetry = self.status()
            if telemetry.state in states:
                return telemetry
            if time.monotonic() >= deadline:
                raise MotorError(f'0x{self.address:02x}: wanted {[s.name for s in states]}, '
                                 f'got {telemetry}')
            time.sleep(0.01)
