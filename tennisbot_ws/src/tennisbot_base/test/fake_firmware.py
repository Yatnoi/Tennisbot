"""A small stand-in for the two V4 controllers, following the firmware's state machine."""
import struct

from tennisbot_base.v4 import Command, Fault, PARAMS, State, VERSION

DEFAULTS = [0, 200, 80, 3000, 30, 1000, 500, 500, 300, 700, 1500, 250, 700, 500, 50]


class FakeController:
    def __init__(self):
        self.state = State.UNCONFIGURED
        self.faults = 0
        self.bus_mv = self.cap_mv = 0
        self.kp, self.ki = 80, 500
        self.settings = list(DEFAULTS)
        self.calibrated = False
        self.calibrations = 0
        self.zero_sets = 0
        self.supports_zero = True       # False = firmware older than V4.1
        self.direction, self.zero_cd = 0, 0
        self.cal_reads_left = 0
        self.target = 0.0
        self.counts = 0
        self.reply = None
        self.log = []

    def latch(self, fault):
        self.faults |= fault
        self.calibrated = False
        self.state = State.FAULT
        self.target = 0.0

    def idle_state(self):
        if not self.bus_mv:
            return State.UNCONFIGURED
        return State.READY if self.calibrated else State.UNCALIBRATED

    def write(self, data):
        command = data[0]
        self.log.append(Command(command))
        self.reply = None
        if command == Command.READ_CONFIG:
            self.reply = 'config'
        elif command == Command.READ_PARAM:
            self.reply = data[1]
        elif command == Command.STOP:
            self.target = 0.0
            self.state = State.FAULT if self.faults else self.idle_state()
        elif command == Command.CLEAR_FAULT:
            if self.state == State.FAULT and not self.faults & Fault.INIT:
                self.faults = 0
                self.state = self.idle_state()
        elif self.faults:
            return
        elif command == Command.CONFIG:
            bus, cap = struct.unpack('<HH', data[1:])
            # Firmware V4.2 rule: cap up to 6 V and at most 45% of the supply.
            if not (8000 <= bus <= 16800 and 100 <= cap <= 6000 and cap * 20 <= bus * 9):
                return self.latch(Fault.BAD_COMMAND)
            if bus != self.bus_mv:
                self.calibrated = False
            self.bus_mv, self.cap_mv = bus, cap
            self.state = self.idle_state()
        elif command == Command.SET_PARAM:
            index, value = struct.unpack('<BH', data[1:])
            self.settings[index] = value
        elif command == Command.SET_PI:
            self.kp, self.ki = struct.unpack('<HH', data[1:])
        elif command == Command.CALIBRATE:
            if self.state in (State.UNCALIBRATED, State.READY):
                self.state = State.CALIBRATING
                self.cal_reads_left = 3
                self.calibrations += 1
        elif command == Command.SET_ZERO:
            if not self.supports_zero or self.state not in (State.UNCALIBRATED, State.READY):
                return
            direction, zero_cd = struct.unpack('<bH', data[1:])
            if direction not in (1, -1) or zero_cd >= 36000:
                return self.latch(Fault.BAD_COMMAND)
            self.direction, self.zero_cd = direction, zero_cd
            self.calibrated = True
            self.state = State.READY
            self.zero_sets += 1
        elif command == Command.ARM:
            if self.state == State.READY:
                self.state = State.ARMED
        elif command == Command.SET_RPM:
            if self.state not in (State.ARMED, State.RUNNING):
                return
            value = struct.unpack('<h', data[1:])[0]
            if abs(value) > self.settings[1] * 10:
                return self.latch(Fault.BAD_COMMAND)
            self.target = value / 10
            self.state = State.RUNNING if value else State.ARMED

    def read(self):
        reply, self.reply = self.reply, None
        if reply == 'config':
            flags = 1 | (2 if self.calibrated else 0) | 8
            return struct.pack('<BBBbHHHHHH', 0xA6, VERSION, flags, self.direction or 1,
                               self.bus_mv, self.cap_mv, self.zero_cd, 1100, self.kp, self.ki)
        if reply:
            return struct.pack('<BBBH', 0xA7, VERSION, reply, self.settings[reply]) + bytes(11)
        if self.state == State.CALIBRATING:
            self.cal_reads_left -= 1
            if self.cal_reads_left <= 0:
                self.calibrated = True
                self.state = State.READY
        return struct.pack('<BBBBHhhhi', 0xA5, VERSION, self.state, self.faults, 0,
                           round(self.target * 10), round(self.target * 10), 0, self.counts)


class FakeGyro:
    """MPU6500 that reports a yaw rate set by the test."""

    def __init__(self):
        self.rate_dps = 0.0
        self.register = 0

    def write(self, data):
        self.register = data[0]

    def read(self):
        if self.register == 0x75:
            return bytes([0x70])
        if self.register == 0x47:
            return struct.pack('>h', round(self.rate_dps * 65.5))
        return bytes(2)


class FakeBus:
    def __init__(self):
        self.gyro = FakeGyro()
        self.nodes = {0x10: FakeController(), 0x11: FakeController()}

    def device(self, address):
        return self.gyro if address == 0x68 else self.nodes[address]

    def write(self, address, data):
        self.device(address).write(bytes(data))

    def read(self, address, length):
        return self.device(address).read()


assert len(PARAMS) == len(DEFAULTS) - 1
