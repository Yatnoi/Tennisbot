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
