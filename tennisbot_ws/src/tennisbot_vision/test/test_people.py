import unittest

import numpy as np
from tennisbot_vision.people import decode, letterbox


class TestPeople(unittest.TestCase):
    def test_letterbox_keeps_aspect(self):
        image, scale, offset = letterbox(np.zeros((1080, 1920, 3), np.uint8), 320)
        self.assertEqual(image.shape, (320, 320, 3))
        self.assertAlmostEqual(scale, 320 / 1920)
        self.assertEqual(offset, (0, 70))

    def test_decode_maps_back_to_full_frame(self):
        scale, offset = 320 / 1920, (0, 70)
        output = np.zeros((1, 84, 3), np.float32)
        # One person centred at (160, 160) in the 320 px input, 40 x 80 px.
        output[0, :4, 0] = [160, 160, 40, 80]
        output[0, 4, 0] = .9
        # A duplicate box that NMS should drop, and a weak one below the threshold.
        output[0, :4, 1] = [161, 161, 40, 80]
        output[0, 4, 1] = .8
        output[0, :4, 2] = [50, 100, 20, 40]
        output[0, 4, 2] = .1
        people = decode(output, scale, offset, min_score=.4)
        self.assertEqual(len(people), 1)
        self.assertAlmostEqual(people[0].x, 960, delta=1)
        self.assertAlmostEqual(people[0].y, (160 - 70) / scale, delta=1)
        self.assertAlmostEqual(people[0].width, 240, delta=1)
        self.assertAlmostEqual(people[0].score, .9, places=5)

    def test_decode_ignores_other_classes(self):
        output = np.zeros((1, 84, 1), np.float32)
        output[0, :4, 0] = [160, 160, 40, 40]
        output[0, 4 + 32, 0] = .9       # sports ball, not person
        self.assertEqual(decode(output, 1., (0, 0)), [])
