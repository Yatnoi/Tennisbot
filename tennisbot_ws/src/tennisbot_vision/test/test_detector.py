import unittest

import cv2
import numpy as np
from tennisbot_vision.detector import detect

BALL_COLOR = (0, 255, 220)   # BGR


class TestDetector(unittest.TestCase):
    def test_two_balls(self):
        image = np.zeros((240, 320, 3), np.uint8)
        cv2.circle(image, (80, 90), 15, BALL_COLOR, -1)
        cv2.circle(image, (200, 140), 10, BALL_COLOR, -1)
        out = detect(image)
        self.assertEqual(len(out), 2)
        self.assertEqual({round(b.x) for b in out}, {80, 200})

    def test_empty(self):
        self.assertEqual(detect(np.zeros((100, 100, 3), np.uint8)), [])

    def test_line_and_edge(self):
        image = np.zeros((100, 100, 3), np.uint8)
        cv2.rectangle(image, (20, 40), (80, 46), BALL_COLOR, -1)
        cv2.circle(image, (0, 80), 10, BALL_COLOR, -1)
        self.assertEqual(detect(image), [])

    def test_ball_with_shadowed_side(self):
        image = np.zeros((200, 200, 3), np.uint8)
        cv2.circle(image, (100, 100), 30, BALL_COLOR, -1)
        # The dark lower half and a logo drop out of the mask.
        cv2.ellipse(image, (100, 115), (25, 12), 0, 0, 360, (0, 0, 0), -1)
        cv2.rectangle(image, (85, 92), (110, 98), (0, 0, 0), -1)
        out = detect(image)
        self.assertEqual(len(out), 1)
        self.assertAlmostEqual(out[0].x, 100, delta=2)

    def test_ring_is_rejected(self):
        image = np.zeros((200, 200, 3), np.uint8)
        cv2.circle(image, (100, 100), 30, BALL_COLOR, 3)
        self.assertEqual(detect(image), [])

    def test_ball_with_reflection_below(self):
        image = np.zeros((300, 200, 3), np.uint8)
        cv2.circle(image, (100, 100), 30, BALL_COLOR, -1)
        # A dimmer, squashed reflection on a shiny floor, touching the ball.
        cv2.ellipse(image, (100, 150), (26, 25), 0, 0, 360, (0, 160, 140), -1)
        out = detect(image)
        self.assertEqual(len(out), 1)
        self.assertAlmostEqual(out[0].y, 100, delta=4)
        self.assertAlmostEqual(out[0].height, out[0].width, delta=4)

    def test_ground_check(self):
        image = np.zeros((400, 400, 3), np.uint8)
        cv2.circle(image, (100, 240), 20, BALL_COLOR, -1)     # 40 px ball, 40 px below horizon
        cv2.circle(image, (300, 60), 20, BALL_COLOR, -1)      # same size, above the horizon
        cv2.circle(image, (200, 340), 6, BALL_COLOR, -1)      # too small for that low
        out = detect(image, horizon_y=200)
        self.assertEqual([(round(b.x), round(b.y)) for b in out], [(100, 240)])
