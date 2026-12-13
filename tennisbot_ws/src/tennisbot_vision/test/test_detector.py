import unittest
import cv2
import numpy as np
from tennisbot_vision.detector import detect

class TestDetector(unittest.TestCase):
    def test_two_balls(self):
        im=np.zeros((240,320,3),np.uint8)
        cv2.circle(im,(80,90),15,(0,255,220),-1)
        cv2.circle(im,(200,140),10,(0,255,220),-1)
        out=detect(im)
        self.assertEqual(len(out),2)
        self.assertEqual({round(b.x) for b in out},{80,200})
    def test_empty(self):
        self.assertEqual(detect(np.zeros((100,100,3),np.uint8)),[])
    def test_line_and_edge(self):
        im=np.zeros((100,100,3),np.uint8)
        cv2.rectangle(im,(20,40),(80,46),(0,255,220),-1)
        cv2.circle(im,(0,80),10,(0,255,220),-1)
        self.assertEqual(detect(im),[])
