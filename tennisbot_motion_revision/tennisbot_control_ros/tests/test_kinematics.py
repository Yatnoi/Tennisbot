"""Pure mathematical unit tests; no ROS, hardware, or mock backend."""
import math
import unittest
from tennisbot_control.kinematics import wheels, body, integrate


class KinematicsTests(unittest.TestCase):
    def test_forward(self):
        self.assertEqual(wheels(0.1, 0., .05, .2, 20.), (2., 2.))

    def test_pivot(self):
        l, r = wheels(0., 1., .05, .2, 20.)
        self.assertAlmostEqual(l, -2.)
        self.assertAlmostEqual(r, 2.)

    def test_roundtrip(self):
        l, r = wheels(.12, -.7, .035, .18, 50.)
        v, w = body(l, r, .035, .18)
        self.assertAlmostEqual(v, .12)
        self.assertAlmostEqual(w, -.7)

    def test_saturation(self):
        a = wheels(.2, 1., .035, .18, 50.)
        b = wheels(.2, 1., .035, .18, 3.)
        self.assertAlmostEqual(max(map(abs, b)), 3.)
        self.assertAlmostEqual(a[0] / a[1], b[0] / b[1])

    def test_straight(self):
        x, y, yaw = integrate(0., 0., 0., 1., 0.)
        self.assertEqual((x, y, yaw), (1., 0., 0.))

    def test_arc(self):
        x, y, yaw = integrate(0., 0., 0., math.pi / 2, math.pi / 2)
        self.assertAlmostEqual(x, 1.)
        self.assertAlmostEqual(y, 1.)
        self.assertAlmostEqual(yaw, math.pi / 2)

    def test_new_geometry_and_design_speed(self):
        l, r = wheels(1.5, 0., .04, .135, 360 * 2 * math.pi / 60)
        self.assertAlmostEqual(l, 37.5)
        self.assertAlmostEqual(r, 37.5)
        l, r = wheels(1.5, 0., .04, .135, 200 * 2 * math.pi / 60)
        self.assertAlmostEqual(body(l, r, .04, .135)[0], 200 * 2 * math.pi / 60 * .04)

    def test_invalid(self):
        with self.assertRaises(ValueError):
            wheels(float('nan'), 0., .035, .18, 5.)
