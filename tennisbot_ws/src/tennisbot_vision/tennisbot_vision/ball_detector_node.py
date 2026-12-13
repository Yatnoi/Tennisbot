"""ROS image subscriber and timestamp-preserving candidate publisher."""
import math
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import Image, CameraInfo
from vision_msgs.msg import Detection2DArray, Detection2D, Detection3DArray, Detection3D, ObjectHypothesisWithPose
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from cv_bridge import CvBridge
from .detector import detect
from .tracking import Tracker
from .localization import sphere_center


class BallDetector(Node):
    def __init__(self):
        super().__init__('ball_detector_node')
        defaults = {'hsv_lower':[22,75,80], 'hsv_upper':[85,255,255],
                    'min_diameter_px':6., 'min_circularity':.60, 'min_fill':.60,
                    'min_aspect':.65, 'max_image_age_s':.25, 'debug_image':False,
                    'track_retention_s':.25, 'track_alpha':.65, 'ball_diameter_m':.067}
        for k,v in defaults.items():
            self.declare_parameter(k,v,ParameterDescriptor(read_only=True))
        self.p = {k:self.get_parameter(k).value for k in defaults}
        lo,hi = self.p['hsv_lower'],self.p['hsv_upper']
        if len(lo)!=3 or len(hi)!=3 or any(not 0<=a<=b<=m for a,b,m in zip(lo,hi,[179,255,255])):
            raise ValueError('Invalid HSV bounds')
        if any(not 0 < self.p[k] <= 1 for k in ('min_circularity','min_fill','min_aspect')) or not all(math.isfinite(self.p[k]) and self.p[k]>0 for k in ('min_diameter_px','max_image_age_s')):
            raise ValueError('Invalid detector settings')
        qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.bridge = CvBridge()
        if not (0 < self.p['track_retention_s'] <= 1 and 0 < self.p['track_alpha'] <= 1 and .05 < self.p['ball_diameter_m'] < .09):
            raise ValueError('Invalid tracking or diameter settings')
        self.tracker = Tracker(self.p['track_retention_s'], self.p['track_alpha'])
        self.calibrated = False
        self.info = None
        self.info_sub = self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos)
        self.positions = self.create_publisher(Detection3DArray, '/vision/balls_3d', qos)
        self.out = self.create_publisher(Detection2DArray,'/vision/balls_2d',qos)
        self.debug = self.create_publisher(Image,'/vision/debug_image',QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE)) if self.p['debug_image'] else None
        self.status = self.create_publisher(DiagnosticArray,'/vision/status',10)
        self.sub = self.create_subscription(Image,'/camera/image_raw',self.on_image,qos)
        self.last_ok = None
        self.count = 0
        self.create_timer(.5,self.diagnostics)

    def on_info(self, msg):
        self.info = msg

    def fresh(self, header):
        stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        return stamp > 0 and bool(header.frame_id) and -.05 <= age <= self.p['max_image_age_s']

    def on_image(self,msg):
        if not self.fresh(msg.header):
            return
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
            balls = detect(bgr,self.p['hsv_lower'],self.p['hsv_upper'],self.p['min_diameter_px'],self.p['min_circularity'],self.p['min_fill'],self.p['min_aspect'])
        except Exception as exc:
            self.get_logger().error(f'Image processing failed: {exc}',throttle_duration_sec=2.)
            return
        if not self.fresh(msg.header):
            return
        output = Detection2DArray(header=msg.header)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        fresh, retained = self.tracker.update(balls, stamp)
        spatial = Detection3DArray(header=msg.header)
        info = self.info
        calibrated = (info is not None and info.header.frame_id == msg.header.frame_id
                      and info.width == msg.width and info.height == msg.height
                      and info.k[0] > 0 and info.k[4] > 0
                      and not info.roi.do_rectify and not info.roi.width and not info.roi.height
                      and info.binning_x in (0,1) and info.binning_y in (0,1))
        self.calibrated = calibrated
        for track, b in fresh:
            d = Detection2D(header=msg.header)
            d.id = track.id
            d.bbox.center.position.x = b.x
            d.bbox.center.position.y = b.y
            d.bbox.size_x = b.width
            d.bbox.size_y = b.height
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = 'tennis_ball'
            hypothesis.hypothesis.score = b.score
            d.results.append(hypothesis)
            output.detections.append(d)
            if calibrated and track.hits >= 2:
                try:
                    x,y,z = sphere_center(b, info.k, info.d, info.distortion_model, self.p['ball_diameter_m'])
                except (ValueError, cv2.error):
                    continue
                pos = Detection3D(header=msg.header, id=track.id)
                pos.bbox.center.position.x = x
                pos.bbox.center.position.y = y
                pos.bbox.center.position.z = z
                pos.bbox.center.orientation.w = 1.
                pos.bbox.size.x = pos.bbox.size.y = pos.bbox.size.z = self.p['ball_diameter_m']
                spatial.detections.append(pos)
        self.positions.publish(spatial)
        self.out.publish(output)
        self.last_ok = self.get_clock().now()
        self.count = len(balls)
        if self.debug is not None and self.debug.get_subscription_count():
            for track, b in fresh:
                cv2.ellipse(bgr,(round(b.x),round(b.y)),(round(b.width/2),round(b.height/2)),0,0,360,(0,0,255),2)
                cv2.putText(bgr, f'#{track.id} {min(b.width,b.height):.0f}px', (round(b.x),max(15,round(b.y-b.height/2)-5)), cv2.FONT_HERSHEY_SIMPLEX,.45,(0,0,255),1)
            for track in retained:
                b = track.ball
                cv2.ellipse(bgr,(round(b.x),round(b.y)),(round(b.width/2),round(b.height/2)),0,0,360,(0,180,255),2)
            img = self.bridge.cv2_to_imgmsg(bgr,encoding='bgr8')
            img.header = msg.header
            self.debug.publish(img)

    def diagnostics(self):
        now = self.get_clock().now()
        healthy = self.last_ok is not None and 0 <= (now-self.last_ok).nanoseconds*1e-9 <= self.p['max_image_age_s']
        d = DiagnosticStatus(name='vision/ball_detector',hardware_id='IMX708',level=DiagnosticStatus.OK if healthy else DiagnosticStatus.STALE,message='Receiving fresh images' if healthy else 'No fresh processed image',values=[KeyValue(key='last_candidate_count',value=str(self.count)), KeyValue(key='camera_calibrated',value=str(self.calibrated))])
        arr = DiagnosticArray(status=[d]); arr.header.stamp = now.to_msg(); self.status.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BallDetector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
