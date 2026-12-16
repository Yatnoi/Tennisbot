"""Try out gestures: print what the pose model sees, a few times a second.

    ros2 run tennisbot_vision gesture_probe     (model: -p model:=<path to a pose .onnx>)

Needs the camera node running (the ball detector does not). For each person it
prints distance, direction and the gestures recognised, with how long each has
been held. The first frame of each new gesture is saved, with the skeleton drawn,
to ~/tennisbot_logs/gestures/.
"""
import json
import os
import threading
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from .gestures import bearing_deg, distance_m, gestures
from .people import PersonDetector

# Lines between COCO keypoints, for the saved pictures.
SKELETON = ((5, 6), (5, 7), (7, 9), (6, 8), (8, 10), (5, 11), (6, 12), (11, 12),
            (11, 13), (13, 15), (12, 14), (14, 16), (0, 5), (0, 6))


class GestureProbe(Node):
    def __init__(self):
        super().__init__('gesture_probe')
        self.model = os.path.expanduser(self.declare_parameter(
            'model', '~/yolo_models/yolo11n-pose_416.onnx').value)
        self.threads = self.declare_parameter('threads', 3).value
        self.rate_hz = self.declare_parameter('rate_hz', 4.).value
        self.min_score = self.declare_parameter('min_score', .4).value
        self.focal_px = self.declare_parameter('focal_px', 1420.).value
        self.save_dir = os.path.expanduser(self.declare_parameter(
            'save_dir', '~/tennisbot_logs/gestures').value)
        os.makedirs(self.save_dir, exist_ok=True)
        # Every skeleton seen, one JSON line per check, for retuning the rules later.
        self.record = open(os.path.join(self.save_dir, 'keypoints.jsonl'), 'a')

        self.detector = PersonDetector(self.model, self.threads)
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.latest = None
        self.held_since = {}    # gesture -> time it was first seen without a break
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, best_effort)
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()
        self.get_logger().info(f'Watching for gestures with {os.path.basename(self.model)}')

    def on_image(self, msg):
        with self.lock:
            self.latest = msg

    def loop(self):
        period = 1 / self.rate_hz
        while not self.stopping.is_set():
            start = time.monotonic()
            with self.lock:
                msg, self.latest = self.latest, None
            if msg is not None:
                try:
                    self.check(msg, start)
                except Exception as exc:    # keep probing after a bad frame
                    self.get_logger().error(f'Probe failed: {exc}')
            self.stopping.wait(max(0., period - (time.monotonic() - start)))

    def check(self, msg, now):
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        t0 = time.monotonic()
        people = self.detector.detect_pose(bgr, self.min_score)
        ms = (time.monotonic() - t0) * 1000
        seen = set()
        parts = []
        for i, (box, points) in enumerate(people):
            found = gestures(points)
            seen |= found
            dist = distance_m(box, points, self.focal_px)
            bearing = bearing_deg(box, bgr.shape[1], self.focal_px)
            names = ', '.join(sorted(found)) or '-'
            parts.append(f'#{i} {dist:4.1f} m {bearing:+4.0f} deg score {box.score:.2f}: {names}')
        self.record.write(json.dumps({
            't': round(time.time(), 2), 'width': bgr.shape[1],
            'people': [{'box': [round(v, 1) for v in (b.x, b.y, b.width, b.height)],
                        'score': round(b.score, 3),
                        'points': [[round(float(v), 2) for v in row] for row in p]}
                       for b, p in people]}) + '\n')
        self.record.flush()
        new = seen - set(self.held_since)
        self.held_since = {g: self.held_since.get(g, now) for g in seen}
        held = ' '.join(f'{g}={now - t:.1f}s' for g, t in sorted(self.held_since.items()))
        line = ' | '.join(parts) if parts else 'nobody'
        self.get_logger().info(f'{ms:3.0f} ms  {line}' + (f'  [held {held}]' if held else ''))
        if new:
            self.save(bgr, people, sorted(new))

    def save(self, bgr, people, names):
        for box, points in people:
            for a, b in SKELETON:
                if points[a, 2] >= .5 and points[b, 2] >= .5:
                    cv2.line(bgr, (int(points[a, 0]), int(points[a, 1])),
                             (int(points[b, 0]), int(points[b, 1])), (0, 255, 0), 3)
            for x, y, c in points:
                if c >= .5:
                    cv2.circle(bgr, (int(x), int(y)), 6, (0, 0, 255), -1)
            top_left = (int(box.x - box.width / 2), int(box.y - box.height / 2))
            cv2.rectangle(bgr, top_left, (int(box.x + box.width / 2),
                                          int(box.y + box.height / 2)), (255, 0, 0), 2)
        path = os.path.join(self.save_dir,
                            time.strftime('%H%M%S_') + '_'.join(names) + '.jpg')
        cv2.imwrite(path, bgr)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GestureProbe()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stopping.set()
            node.thread.join(timeout=2.)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
