"""MPU6500 gyro, yaw axis only. No ROS dependency."""
import math
import struct
import time

WHO_AM_I = 0x75
PWR_MGMT_1 = 0x6B
SMPLRT_DIV = 0x19
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
GYRO_ZOUT_H = 0x47

LSB_PER_DPS = 65.5          # at +-500 deg/s full scale
RAD_PER_LSB = math.radians(1 / LSB_PER_DPS)


class Gyro:
    """Yaw rate in rad/s, positive = counter-clockwise (left) seen from above."""

    def __init__(self, bus, address=0x68, sign=1):
        self.bus = bus
        self.address = address
        self.sign = sign
        self.bias = 0.0
        who = self._read(WHO_AM_I, 1)[0]
        if who not in (0x70, 0x71, 0x68):      # MPU6500, MPU9250, MPU6050
            raise OSError(f'Unexpected IMU WHO_AM_I 0x{who:02x} at 0x{address:02x}')
        self._write(PWR_MGMT_1, 0x01)     # wake up, gyro PLL clock
        time.sleep(0.05)
        self._write(CONFIG, 0x05)         # 10 Hz low-pass: smooth enough to sample at 30 Hz
        self._write(SMPLRT_DIV, 9)        # 100 Hz internal rate
        self._write(GYRO_CONFIG, 0x08)    # +-500 deg/s
        time.sleep(0.1)

    def _write(self, register, value):
        self.bus.write(self.address, bytes([register, value]))

    def _read(self, register, length):
        self.bus.write(self.address, bytes([register]))
        return self.bus.read(self.address, length)

    def raw_rate(self):
        """Yaw rate without bias correction, rad/s."""
        value = struct.unpack('>h', self._read(GYRO_ZOUT_H, 2))[0]
        return self.sign * value * RAD_PER_LSB

    def rate(self):
        return self.raw_rate() - self.bias

    def calibrate(self, seconds=1.0):
        """Measure the zero offset. The robot must be still."""
        samples = []
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            samples.append(self.raw_rate())
            time.sleep(0.01)
        self.bias = sum(samples) / len(samples)
        spread = max(samples) - min(samples)
        return self.bias, spread

    def track_bias(self, raw, weight=0.01):
        """Slowly follow the zero offset while the robot is known to be still."""
        self.bias += weight * (raw - self.bias)
