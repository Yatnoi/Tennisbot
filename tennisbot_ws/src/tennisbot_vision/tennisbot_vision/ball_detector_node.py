"""Find tennis balls (HSV, every frame) and people (YOLO, on demand) in camera images.

Subscribes:  /camera/image_raw, /camera/camera_info
Publishes:   /vision/balls_2d   every ball candidate, in pixels
             /vision/balls_3d   confirmed balls, in the camera optical frame
             /vision/people     people, in pixels (only while enabled)
             /vision/debug_image, /vision/status
Services:    /vision/people/enable (SetBool)  start or stop people detection
"""
import math
import os
import threading
import time

import cv2
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import SetBool
from vision_msgs.msg import (Detection2D, Detection2DArray, Detection3D, Detection3DArray,
                             ObjectHypothesisWithPose)

from .detector import detect
from .localization import sphere_center
from .people import PersonDetector
from .tracking import Tracker

RED = (0, 0, 255)
AMBER = (0, 180, 255)
BLUE = (255, 120, 0)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class BallDetector(Node):
    def __init__(self):
        super().__init__('ball_detector_node')
        defaults = {
            'hsv_lower': [22, 75, 80],
            'hsv_upper': [85, 255, 255],
            'min_diameter_px': 6.,
            'min_circularity': .60,
            'min_fill': .60,
            'min_aspect': .65,
            'min_solidity': .5,
            'horizon_y_px': -1.,            # below 0: ground check off
            'horizon_tolerance_px': 30.,
            'max_image_age_s': .25,
            'debug_image': False,
            'track_retention_s': .25,
            'track_alpha': .65,
            'ball_diameter_m': .067,
            'people_model': '~/yolo_models/yolo11n_416.onnx',
            'people_threads': 2,
            'people_rate_hz': 2.,
            'people_min_score': .4,
            'people_enabled': False,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        p = {name: self.get_parameter(name).value for name in defaults}
        self.p = p
        self.check_parameters(p)

        self.bridge = CvBridge()
        self.tracker = Tracker(p['track_retention_s'], p['track_alpha'])
        self.calibrated = False
        self.info = None
        self.last_ok = None
        self.count = 0

        # People detection runs on its own thread so it never delays ball detection.
        self.people_detector = None
        self.people_enabled = False
        self.people = []
        self.latest = None          # (bgr, header) of the newest processed frame
        self.lock = threading.Lock()
        self.stopping = threading.Event()

        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.balls_3d_pub = self.create_publisher(
            Detection3DArray, '/vision/balls_3d', best_effort)
        self.balls_2d_pub = self.create_publisher(
            Detection2DArray, '/vision/balls_2d', best_effort)
        self.status_pub = self.create_publisher(DiagnosticArray, '/vision/status', 10)
        self.debug_pub = None
        if p['debug_image']:
            self.debug_pub = self.create_publisher(Image, '/vision/debug_image', reliable)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, best_effort)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, best_effort)
        self.people_pub = self.create_publisher(Detection2DArray, '/vision/people', best_effort)
        self.create_service(SetBool, '/vision/people/enable', self.on_people_enable)
        self.create_timer(.5, self.publish_status)
        # A plain thread: rclpy's multi-threaded executor costs noticeable CPU.
        self.people_thread = threading.Thread(target=self.people_loop, daemon=True)
        self.people_thread.start()
        if p['people_enabled']:
            ok, message = self.set_people_enabled(True)
            if not ok:
                self.get_logger().error(message)

    @staticmethod
    def check_parameters(p):
        lower, upper = p['hsv_lower'], p['hsv_upper']
        hsv_ok = len(lower) == 3 and len(upper) == 3 and all(
            0 <= lo <= hi <= limit for lo, hi, limit in zip(lower, upper, [179, 255, 255]))
        if not hsv_ok:
            raise ValueError('Invalid HSV bounds')
        fractions = ('min_circularity', 'min_fill', 'min_aspect', 'min_solidity')
        fractions_ok = all(0 < p[k] <= 1 for k in fractions)
        positive_ok = all(math.isfinite(p[k]) and p[k] > 0
                          for k in ('min_diameter_px', 'max_image_age_s'))
        if not (fractions_ok and positive_ok):
            raise ValueError('Invalid detector settings')
        if not (0 < p['track_retention_s'] <= 1 and 0 < p['track_alpha'] <= 1
                and .05 < p['ball_diameter_m'] < .09):
            raise ValueError('Invalid tracking or diameter settings')
        if not (1 <= p['people_threads'] <= 4 and 0 < p['people_rate_hz'] <= 10
                and 0 < p['people_min_score'] < 1):
            raise ValueError('Invalid people detection settings')

    def on_info(self, msg):
        self.info = msg

    def fresh(self, header):
        """Return True if the image is recent enough to act on."""
        stamp = seconds(header.stamp)
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        return stamp > 0 and bool(header.frame_id) and -.05 <= age <= self.p['max_image_age_s']

    def camera_calibrated(self, image):
        """Return True if camera_info matches this image and is a plain full-frame calibration."""
        info = self.info
        return (info is not None
                and info.header.frame_id == image.header.frame_id
                and info.width == image.width and info.height == image.height
                and info.k[0] > 0 and info.k[4] > 0
                and not info.roi.do_rectify and not info.roi.width and not info.roi.height
                and info.binning_x in (0, 1) and info.binning_y in (0, 1))

    def on_image(self, msg):
        if not self.fresh(msg.header):
            return
        p = self.p
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            balls = detect(bgr, p['hsv_lower'], p['hsv_upper'], p['min_diameter_px'],
                           p['min_circularity'], p['min_fill'], p['min_aspect'],
                           p['min_solidity'],
                           p['horizon_y_px'] if p['horizon_y_px'] >= 0 else None,
                           p['horizon_tolerance_px'])
        except Exception as exc:
            self.get_logger().error(f'Image processing failed: {exc}', throttle_duration_sec=2.)
            return
        if not self.fresh(msg.header):
            return      # processing took too long; the result is already stale

        fresh, retained = self.tracker.update(balls, seconds(msg.header.stamp))
        self.calibrated = self.camera_calibrated(msg)
        info = self.info

        balls_2d = Detection2DArray(header=msg.header)
        balls_3d = Detection3DArray(header=msg.header)
        for track, ball in fresh:
            detection = Detection2D(header=msg.header)
            detection.id = track.id
            detection.bbox.center.position.x = ball.x
            detection.bbox.center.position.y = ball.y
            detection.bbox.size_x = ball.width
            detection.bbox.size_y = ball.height
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = 'tennis_ball'
            hypothesis.hypothesis.score = ball.score
            detection.results.append(hypothesis)
            balls_2d.detections.append(detection)

            # A 3D position needs a calibrated camera and a ball seen at least twice.
            if not (self.calibrated and track.hits >= 2):
                continue
            try:
                x, y, z = sphere_center(ball, info.k, info.d, info.distortion_model,
                                        p['ball_diameter_m'])
            except (ValueError, cv2.error):
                continue
            position = Detection3D(header=msg.header, id=track.id)
            position.bbox.center.position.x = x
            position.bbox.center.position.y = y
            position.bbox.center.position.z = z
            position.bbox.center.orientation.w = 1.
            position.bbox.size.x = p['ball_diameter_m']
            position.bbox.size.y = p['ball_diameter_m']
            position.bbox.size.z = p['ball_diameter_m']
            balls_3d.detections.append(position)

        self.balls_3d_pub.publish(balls_3d)
        self.balls_2d_pub.publish(balls_2d)
        self.last_ok = self.get_clock().now()
        self.count = len(balls)
        with self.lock:
            self.latest = (bgr, msg.header)
        if self.debug_pub is not None and self.debug_pub.get_subscription_count():
            self.publish_debug(bgr.copy(), msg.header, fresh, retained)

    def set_people_enabled(self, enable):
        if enable and self.people_detector is None:
            path = os.path.expanduser(self.p['people_model'])
            try:
                self.people_detector = PersonDetector(path, self.p['people_threads'])
            except Exception as exc:
                return False, f'Could not load people model {path}: {exc}'
        self.people_enabled = enable
        if not enable:
            self.people = []
        return True, 'People detection ' + ('on' if enable else 'off')

    def on_people_enable(self, request, response):
        response.success, response.message = self.set_people_enabled(request.data)
        self.get_logger().info(response.message)
        return response

    def people_loop(self):
        period = 1 / self.p['people_rate_hz']
        deadline = time.monotonic()
        while rclpy.ok():
            deadline = max(deadline + period, time.monotonic())
            if self.stopping.wait(deadline - time.monotonic()):
                return
            if self.people_enabled:
                try:
                    self.detect_people()
                except Exception:
                    if not rclpy.ok():
                        return      # shutting down mid-publish
                    raise

    def detect_people(self):
        with self.lock:
            latest, self.latest = self.latest, None
        if latest is None or not self.fresh(latest[1]):
            return
        bgr, header = latest
        try:
            people = self.people_detector.detect(bgr, self.p['people_min_score'])
        except Exception as exc:
            self.get_logger().error(f'People detection failed: {exc}', throttle_duration_sec=2.)
            return
        self.people = people
        out = Detection2DArray(header=header)
        for person in people:
            detection = Detection2D(header=header)
            detection.bbox.center.position.x = person.x
            detection.bbox.center.position.y = person.y
            detection.bbox.size_x = person.width
            detection.bbox.size_y = person.height
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = 'person'
            hypothesis.hypothesis.score = person.score
            detection.results.append(hypothesis)
            out.detections.append(detection)
        self.people_pub.publish(out)

    def publish_debug(self, bgr, header, fresh, retained):
        """Red outline = ball seen this frame, amber = ball remembered, blue box = person."""
        def outline(ball, color):
            center = (round(ball.x), round(ball.y))
            axes = (round(ball.width / 2), round(ball.height / 2))
            cv2.ellipse(bgr, center, axes, 0, 0, 360, color, 2)

        for track, ball in fresh:
            outline(ball, RED)
            label = f'#{track.id} {min(ball.width, ball.height):.0f}px'
            origin = (round(ball.x), max(15, round(ball.y - ball.height / 2) - 5))
            cv2.putText(bgr, label, origin, cv2.FONT_HERSHEY_SIMPLEX, .45, RED, 1)
        for track in retained:
            outline(track.ball, AMBER)
        for person in self.people:
            top_left = (round(person.x - person.width / 2), round(person.y - person.height / 2))
            bottom_right = (round(person.x + person.width / 2),
                            round(person.y + person.height / 2))
            cv2.rectangle(bgr, top_left, bottom_right, BLUE, 2)
        image = self.bridge.cv2_to_imgmsg(bgr, encoding='bgr8')
        image.header = header
        self.debug_pub.publish(image)

    def publish_status(self):
        now = self.get_clock().now()
        healthy = (self.last_ok is not None
                   and 0 <= (now - self.last_ok).nanoseconds * 1e-9 <= self.p['max_image_age_s'])
        status = DiagnosticStatus(
            name='vision/ball_detector',
            hardware_id='IMX708',
            level=DiagnosticStatus.OK if healthy else DiagnosticStatus.STALE,
            message='Receiving fresh images' if healthy else 'No fresh processed image',
            values=[KeyValue(key='last_candidate_count', value=str(self.count)),
                    KeyValue(key='camera_calibrated', value=str(self.calibrated)),
                    KeyValue(key='people_enabled', value=str(self.people_enabled)),
                    KeyValue(key='people_count', value=str(len(self.people)))])
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = now.to_msg()
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BallDetector()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise       # a real error; otherwise a callback was cut off by shutdown
    finally:
        if node is not None:
            node.stopping.set()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
