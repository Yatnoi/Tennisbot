"""Both wheel motors as one drive: bring-up, commands, stop. No ROS dependency."""
from dataclasses import dataclass, fields
import time

from .v4 import Fault, Motor, MotorError, SETTLE_S, State

IDLE_STATES = (State.UNCONFIGURED, State.UNCALIBRATED, State.READY)


@dataclass
class DriveConfig:
    """Everything the motors need. base.yaml overrides these defaults."""

    left_address: int = 0x10
    right_address: int = 0x11
    left_sign: int = 1         # +1 if positive RPM drives that wheel forward
    right_sign: int = -1
    bus_voltage: float = 12.0
    voltage_cap: float = 3.0   # firmware V4.2 ceiling: 6.0 V and 45% of bus_voltage (V4.1: 3.0 V)
    kp: float = 0.08
    ki: float = 0.5
    max_rpm: int = 200         # firmware faults on any command above this
    rpm_ramp: int = 80         # acceleration limit inside the firmware, RPM per second
    align_mv: int = 1500       # calibration field strength; firmware default 1000, max 1500
    vq_ramp_mv_s: int = 3000   # how fast the speed loop may change motor voltage, mV/s
    filter_ms: int = 30        # speed measurement filter (firmware default)
    # Stored calibration (firmware V4.1). direction 0 = none stored: calibrate by sweep.
    # Measure with `motor_cli calibrate` (wheels lifted) and paste the printed values.
    left_direction: int = 0
    left_zero_deg: float = 0.0
    right_direction: int = 0
    right_zero_deg: float = 0.0

    @classmethod
    def from_dict(cls, values):
        names = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in values.items() if k in names})


class DualDrive:
    """Left and right motor. Wheel speeds are in RPM, positive = robot forward."""

    def __init__(self, bus, config=None, log=print):
        self.config = config or DriveConfig()
        self.log = log
        self.left = Motor(bus, self.config.left_address)
        self.right = Motor(bus, self.config.right_address)
        self.motors = (self.left, self.right)
        self.signs = (self.config.left_sign, self.config.right_sign)

    def read(self):
        """Return (left, right) telemetry."""
        return self.left.status(), self.right.status()

    def stop(self):
        """Disable both outputs. Tries both even if one fails."""
        error = None
        for motor in self.motors:
            try:
                motor.stop()
            except OSError as exc:
                error = exc
        if error:
            raise error

    def command(self, left_rpm, right_rpm):
        """Send wheel speeds, clamped to max_rpm. Call at 10 Hz or faster while armed."""
        limit = self.config.max_rpm
        for motor, sign, rpm in zip(self.motors, self.signs, (left_rpm, right_rpm)):
            motor.set_rpm(sign * max(-limit, min(limit, rpm)))

    def bring_up(self):
        """Take both motors from any state to ARMED.

        Clears faults, configures, calibrates only if needed (the wheels move
        about 2 cm back and forth), then arms. After this returns, command()
        must be called repeatedly or the firmware watchdog trips after 200 ms.
        """
        for motor in self.motors:
            self._prepare(motor)
        self._calibrate()
        for motor in self.motors:
            motor.arm()
        for motor in self.motors:
            motor.wait_for((State.ARMED,), 0.3)
            motor.set_rpm(0)

    def _prepare(self, motor):
        name = f'0x{motor.address:02x}'
        telemetry = motor.status()

        if telemetry.state == State.FAULT:
            if telemetry.faults & Fault.INIT:
                raise MotorError(f'{name}: INIT fault, power-cycle the controller')
            self.log(f'{name}: clearing fault {Fault(telemetry.faults).name}')
            # The firmware only clears once the wheel has nearly stopped.
            deadline = time.monotonic() + 3.0
            while telemetry.state == State.FAULT:
                if time.monotonic() > deadline:
                    raise MotorError(f'{name}: fault will not clear: {telemetry}')
                motor.clear_fault()
                time.sleep(0.05)
                telemetry = motor.status()
        elif telemetry.state not in IDLE_STATES:
            motor.stop()
            telemetry = motor.wait_for(IDLE_STATES, 0.3)

        cfg = self.config
        bus_mv, cap_mv = round(cfg.bus_voltage * 1000), round(cfg.voltage_cap * 1000)
        current = motor.read_config()
        configured = (current.bus_mv, current.cap_mv) == (bus_mv, cap_mv)
        if telemetry.state == State.UNCONFIGURED or not configured:
            motor.configure(bus_mv, cap_mv)
            time.sleep(SETTLE_S)

        for param in ('max_rpm', 'rpm_ramp', 'align_mv', 'vq_ramp_mv_s', 'filter_ms'):
            wanted = getattr(cfg, param)
            if motor.read_param(param) != wanted:
                motor.set_param(param, wanted)
                time.sleep(SETTLE_S)

        if abs(current.kp - cfg.kp) > 0.0005 or abs(current.ki - cfg.ki) > 0.0005:
            motor.set_pi(cfg.kp, cfg.ki)
            time.sleep(SETTLE_S)

        telemetry = motor.status()
        if telemetry.state not in (State.UNCALIBRATED, State.READY):
            raise MotorError(f'{name}: configuration rejected: {telemetry}')

    def recalibrate(self):
        """Calibrate both motors again, even if they are already calibrated."""
        self.stop()
        for motor in self.motors:
            self._prepare(motor)
        return [self._calibrate_one(motor) for motor in self.motors]

    def _calibrate(self):
        """Make each uncalibrated motor READY: stored zero if there is one, else a sweep."""
        for motor in self.motors:
            if motor.status().state != State.UNCALIBRATED:
                continue
            if not self._use_stored_zero(motor):
                self._calibrate_one(motor)

    def _use_stored_zero(self, motor):
        """Send the stored direction and zero. Return False if none is stored or the
        firmware ignored it (older than V4.1), so the caller falls back to a sweep."""
        side = 'left' if motor is self.left else 'right'
        direction = getattr(self.config, f'{side}_direction')
        zero = getattr(self.config, f'{side}_zero_deg')
        name = f'0x{motor.address:02x}'
        if direction not in (1, -1):
            return False
        motor.set_zero(direction, zero)
        for _ in range(40):         # initFOC takes a moment; allow about 2 s
            time.sleep(0.05)
            telemetry = motor.status()
            if telemetry.state == State.READY:
                self.log(f'{name}: using stored calibration (direction {direction:+d}, '
                         f'zero {zero:.1f} deg)')
                return True
            if telemetry.state == State.FAULT:
                raise MotorError(f'{name}: stored calibration rejected: {telemetry}')
        self.log(f'{name}: firmware ignored the stored calibration (older than V4.1?); '
                 'calibrating by sweep')
        return False

    def _calibrate_one(self, motor):
        name = f'0x{motor.address:02x}'
        self.log(f'{name}: calibrating; the wheel will move slightly')
        motor.calibrate()
        time.sleep(SETTLE_S)
        deadline = time.monotonic() + 12.0
        while True:
            motor.keepalive()   # calibration is also under the 200 ms watchdog
            telemetry = motor.status()
            if telemetry.state != State.CALIBRATING:
                break
            if time.monotonic() > deadline:
                self.stop()
                raise MotorError(f'{name}: calibration timed out')
            time.sleep(0.04)
        if telemetry.state != State.READY:
            # Expected 11. The firmware rejects roughly anything outside 10.2 to 11.9.
            pole_pairs = motor.read_config().pole_pairs
            self.stop()
            raise MotorError(f'{name}: calibration failed (measured {pole_pairs:.2f} pole pairs, '
                             f'expected 11): {telemetry}')
        config = motor.read_config()
        self.log(f'{name}: calibrated, measured {config.pole_pairs:.2f} pole pairs (expected 11), '
                 f'electrical zero {config.zero_deg:.1f} deg, direction {config.direction:+d}')
        return config
