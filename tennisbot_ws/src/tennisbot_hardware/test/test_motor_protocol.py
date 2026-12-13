import math
import struct
import unittest
from tennisbot_hardware.motor_protocol import Telemetry, Config, rpm_packet, count_delta, command_deadline


class ProtocolTest(unittest.TestCase):
    def test_telemetry(self):
        packet = struct.pack('<BBBBHhhhi', 0xA5, 4, 3, 0, 12345, -200, 100, -900, -4096)
        t = Telemetry.decode(packet)
        self.assertEqual((t.angle_deg, t.rpm, t.target_rpm, t.vq_v, t.counts),
                         (123.45, -20., 10., -.9, -4096))
        with self.assertRaises(ValueError):
            Telemetry.decode(bytes([0xa5, 3]) + packet[2:])

    def test_configuration(self):
        data = struct.pack('<BBBbHHHHHH', 0xa6, 4, 0x0b, -1, 12000, 1000, 120, 1100, 80, 500)
        c = Config.decode(data)
        self.assertTrue(c.ready_disabled)
        self.assertEqual(c.cap_mv, 1000)
        self.assertFalse(Config.decode(data[:2] + b'\x0f' + data[3:]).ready_disabled)

    def test_rpm(self):
        self.assertEqual(rpm_packet(-20), bytes.fromhex('10 38 ff'))
        self.assertEqual(rpm_packet(0), bytes.fromhex('10 00 00'))
        for value in (math.nan, math.inf, 468):
            with self.assertRaises(ValueError):
                rpm_packet(value)

    def test_source_lease(self):
        self.assertAlmostEqual(command_deadline(1_000_000_000, 1_200_000_000, 10., .3, 0), 10.1)
        self.assertIsNone(command_deadline(1_000_000_000, 1_200_000_000, 10., .3, 1_000_000_000))
        self.assertIsNone(command_deadline(900_000_000, 1_200_000_000, 10., .3, 1_000_000_000))
        self.assertIsNone(command_deadline(1_000_000_000, 1_310_000_000, 10., .3, 0))
        self.assertAlmostEqual(command_deadline(1_220_000_000, 1_200_000_000, 10., .3, 0), 10.3)
        self.assertIsNone(command_deadline(1_300_000_000, 1_200_000_000, 10., .3, 0))

    def test_count_wrap(self):
        self.assertEqual(count_delta(-2147483648, 2147483647), 1)
        self.assertEqual(count_delta(2147483647, -2147483648), -1)


if __name__ == '__main__':
    unittest.main()
