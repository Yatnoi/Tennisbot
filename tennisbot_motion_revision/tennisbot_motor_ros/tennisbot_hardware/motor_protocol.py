"""TennisBot V4 wire protocol; no ROS dependency."""
import math
import struct
import time
from dataclasses import dataclass

VERSION = 4
STATES = ('UNCONFIGURED', 'UNCALIBRATED', 'CALIBRATING', 'READY',
          'ARMED', 'RUNNING', 'FAULT')
FAULTS = {1: 'DRIVER', 2: 'ENCODER', 4: 'WATCHDOG', 8: 'STALL',
          16: 'OVERSPEED', 32: 'ALIGNMENT', 64: 'INIT', 128: 'BAD_COMMAND'}
IDLE_STATES = (0, 1, 3, 6)
ACTIVE_STATES = (4, 5)
COUNTS_PER_REV = 4096


@dataclass(frozen=True)
class Telemetry:
    state: int
    faults: int
    angle_deg: float
    rpm: float
    target_rpm: float
    vq_v: float
    counts: int

    @classmethod
    def decode(cls, data):
        h, v, s, f, a, r, t, q, c = struct.unpack('<BBBBHhhhi', data)
        if h != 0xA5 or v != VERSION or s >= len(STATES) or a >= 36000:
            raise ValueError(f'Invalid V4 telemetry: {bytes(data).hex(" ")}')
        return cls(s, f, a / 100, r / 10, t / 10, q / 1000, c)

    @property
    def fault_text(self):
        return '|'.join(name for bit, name in FAULTS.items() if self.faults & bit) or 'none'


@dataclass(frozen=True)
class Config:
    flags: int
    direction: int
    bus_mv: int
    cap_mv: int
    zero_cd: int
    pole_pairs_x100: int
    kp_x1000: int
    ki_x1000: int

    @classmethod
    def decode(cls, data):
        h, v, *fields = struct.unpack('<BBBbHHHHHH', data)
        if (h, v) != (0xA6, VERSION):
            raise ValueError(f'Invalid V4 config: {bytes(data).hex(" ")}')
        return cls(*fields)

    @property
    def ready_disabled(self):
        # encoder valid, calibrated, library initialized; gate and voltage mode off
        return (self.flags & 0x1f) == 0x0b


def rpm_packet(rpm):
    if not math.isfinite(rpm) or abs(rpm) > 467:
        raise ValueError('RPM outside V4 wire range')
    return struct.pack('<Bh', 0x10, round(rpm * 10))


def count_delta(current, previous):
    """Signed modulo-2^32 difference (cannot identify arbitrary MCU resets)."""
    return (current - previous + 2**31) % 2**32 - 2**31


def command_deadline(stamp_ns, now_ns, monotonic_now, timeout_s, after_ns):
    """Return the remaining source lease as a monotonic deadline, or None.

    Duplicate/out-of-order/pre-arm messages never renew a lease. Slight future
    clock skew is tolerated but never grants more than timeout_s.
    """
    age = (now_ns - stamp_ns) / 1e9
    if stamp_ns <= max(0, after_ns) or not -0.05 <= age < timeout_s:
        return None
    return monotonic_now + timeout_s - max(0.0, age)


class Motor:
    def __init__(self, bus, address):
        from smbus2 import i2c_msg
        self.bus = bus
        self.address = address
        self.msg = i2c_msg

    def write(self, packet):
        self.bus.i2c_rdwr(self.msg.write(self.address, packet))

    def read(self):
        msg = self.msg.read(self.address, 16)
        self.bus.i2c_rdwr(msg)
        return bytes(msg)

    def status(self):
        return Telemetry.decode(self.read())

    def config(self):
        self.write([0x13])
        time.sleep(0.012)
        return Config.decode(self.read())

    def stop(self):
        self.write([0x03])

    def arm(self):
        self.write([0x14])

    def rpm(self, value):
        self.write(rpm_packet(value))
