"""Odometry-guided straight capture primitive; owns cmd_vel during a run."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from std_srvs.srv import Trigger
from .common import parameters


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def control(origin, pose, distance, speed, gain, tolerance):
    x, y, yaw = pose
    x0, y0, h = origin
    dx, dy = x-x0, y-y0
    along = dx*math.cos(h)+dy*math.sin(h)
    lateral = -dx*math.sin(h)+dy*math.cos(h)
    remaining = distance-along
    error = wrap(h-yaw)
    v = min(speed, max(0., 2.0*remaining)) if remaining > tolerance else 0.
    w = max(-0.6, min(0.6, gain*error-4.0*lateral)) if v else 0.
    return along, lateral, error, v, w


class Capture(Node):
    def __init__(self):
        super().__init__('capture_controller')
        defaults = dict(distance_m=.10, speed_m_s=.08, heading_gain=2., tolerance_m=.005,
                        odom_timeout_s=.25, max_lateral_m=.025, max_heading_rad=.25,
                        settle_s=.3)
        self.p = parameters(self, defaults)
        if not all(math.isfinite(v) and v>0 for v in self.p.values()):
            raise ValueError('Parameters must be positive and finite')
        if self.p['tolerance_m'] >= self.p['distance_m'] or self.p['odom_timeout_s'] > .5:
            raise ValueError('Invalid distance tolerance or odometry timeout')
        self.pose = None
        self.odom_stamp = 0
        self.rx = self.diag_rx = self.motor_rx = -math.inf
        self.odom_ok = self.motor_ok = self.armed = False
        self.state = 'idle'
        self.origin = None
        self.future = None
        self.pub = self.create_publisher(TwistStamped,'/cmd_vel',1)
        self.create_subscription(Odometry,'/odom',self.odom,10)
        self.create_subscription(DiagnosticArray,'/odom/status',self.diag,10)
        self.create_subscription(DiagnosticArray,'/motor/status',self.motor,10)
        self.arm = self.create_client(Trigger,'/motor/arm')
        self.stop = self.create_client(Trigger,'/motor/stop')
        self.create_service(Trigger,'/capture/start',self.start)
        self.create_service(Trigger,'/capture/cancel',self.cancel)
        self.create_service(Trigger,'/capture/status',self.status)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.04,self.tick,clock=self.steady)
        self.result = 'No run yet'
        self.get_logger().info('Idle; call /capture/start to request a run.')

    def fresh(self, header):
        t=header.stamp.sec*10**9+header.stamp.nanosec
        return t>0 and -.05 <= (self.get_clock().now().nanoseconds-t)/1e9 <= self.p['odom_timeout_s']

    def odom(self,msg):
        q=msg.pose.pose.orientation
        x,y=msg.pose.pose.position.x,msg.pose.pose.position.y
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        t=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if (msg.header.frame_id!='odom' or msg.child_frame_id!='base_link' or not self.fresh(msg.header)
            or not all(math.isfinite(v) for v in (x,y,yaw,q.x,q.y,q.z,q.w))
            or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.01):
            self.rx=-math.inf
            return
        if t<=self.odom_stamp:
            return
        self.odom_stamp=t
        self.pose=(x,y,yaw)
        self.velocity=(msg.twist.twist.linear.x,msg.twist.twist.angular.z)
        self.rx=time.monotonic()

    def diag(self,msg):
        self.odom_ok=self.fresh(msg.header) and any(s.name=='wheel_odometry' and s.level==DiagnosticStatus.OK for s in msg.status)
        self.diag_rx=time.monotonic()

    def motor(self,msg):
        states={s.name:s for s in msg.status}
        pair=[states.get('motor/'+n) for n in ('left','right')]
        self.motor_ok=self.fresh(msg.header) and all(s is not None and s.level==DiagnosticStatus.OK for s in pair)
        self.armed=self.motor_ok and all(dict((v.key,v.value) for v in s.values).get('host_armed')=='True' for s in pair)
        self.motor_rx=time.monotonic()

    def healthy(self):
        now=time.monotonic()
        return (self.pose is not None and self.odom_ok and self.motor_ok
                and now-self.rx<=self.p['odom_timeout_s']
                and now-self.diag_rx<=.35 and now-self.motor_rx<=.35
                and -.05 <= (self.get_clock().now().nanoseconds-self.odom_stamp)/1e9 <= self.p['odom_timeout_s'])

    def send(self,v=0.,w=0.):
        m=TwistStamped(); m.header.stamp=self.get_clock().now().to_msg(); m.header.frame_id='base_link'
        m.twist.linear.x=v; m.twist.angular.z=w; self.pub.publish(m)

    def start(self,req,res):
        if self.state!='idle' or not self.healthy() or self.armed or self.count_publishers('/cmd_vel')!=1 or not self.arm.service_is_ready() or not self.stop.service_is_ready() or not all(math.isfinite(v) and abs(v)<lim for v,lim in zip(self.velocity,(.015,.08))):
            res.message='Not idle, healthy, disarmed, stationary or exclusive cmd_vel owner; check diagnostics/services'; return res
        self.origin=self.pose; self.started=time.monotonic(); self.state='arming'; self.result='Arming'
        self.send(); self.future=self.arm.call_async(Trigger.Request())
        res.success=True; res.message='Run accepted; monitor /capture/status'; return res

    def cancel(self,req,res):
        if self.state not in ('idle','stopping','locked'):
            self.finish('Cancelled')
        res.success=True; res.message=self.result; return res

    def status(self,req,res):
        res.success=self.state=='idle' and self.result.startswith('Completed')
        res.message=f'{self.state}: {self.result}'; return res

    def finish(self,reason):
        self.send(); self.result=reason; self.state='stopping'; self.stop_started=time.monotonic()
        # Wait for in-flight ARM before STOP so a late ARM cannot follow STOP.
        self.pending_arm=self.future if self.future is not None and not self.future.done() else None
        self.future=None

    def tick(self):
        if self.state in ('idle','locked'): return
        now=time.monotonic()
        if self.state=='stopping':
            self.send()
            if self.pending_arm is not None and not self.pending_arm.done():
                if now-self.stop_started>2.: self.result+='; ARM response pending, watchdog fallback'; self.state='locked'
                return
            if self.future is None:
                if self.stop.service_is_ready(): self.future=self.stop.call_async(Trigger.Request())
            elif self.future.done():
                try:
                    if not self.future.result().success: self.result+='; STOP not confirmed'
                except Exception: self.result+='; STOP response failed'
                self.state='idle'; self.future=None; self.get_logger().info(self.result); return
            if now-self.stop_started>3.: self.result+='; STOP unconfirmed, watchdog fallback'; self.state='locked'; self.future=None
            return
        if not self.healthy() or self.count_publishers('/cmd_vel')!=1:
            self.finish('Aborted: feedback invalid or competing command publisher'); return
        if now-self.started>max(5., 3*self.p['distance_m']/self.p['speed_m_s']+3.):
            self.finish('Aborted: travel deadline exceeded'); return
        if self.state=='arming':
            self.send()
            if self.future is not None and self.future.done():
                try: ok=self.future.result().success
                except Exception: ok=False
                self.future=None
                if not ok: self.finish('ARM refused'); return
                self.state='waiting_armed'
            elif now-self.started>1.: self.finish('ARM response timeout')
            return
        if self.state=='waiting_armed':
            self.send()
            if self.armed: self.state='driving'
            elif now-self.started>2.: self.finish('ARM telemetry timeout')
            return
        if not self.armed: self.finish('Aborted: motors disarmed'); return
        along,lat,err,v,w=control(self.origin,self.pose,self.p['distance_m'],self.p['speed_m_s'],self.p['heading_gain'],self.p['tolerance_m'])
        self.result=f'travel={along:.4f} m lateral={lat:.4f} m heading_error={math.degrees(err):.2f} deg'
        if abs(lat)>self.p['max_lateral_m'] or abs(err)>self.p['max_heading_rad']:
            self.finish('Aborted: alignment exceeded; '+self.result); return
        if self.state=='settling':
            self.send()
            if now-self.settle_started>=self.p['settle_s']:
                ok=abs(along-self.p['distance_m'])<=self.p['tolerance_m'] and all(math.isfinite(v) and abs(v)<lim for v,lim in zip(self.velocity,(.015,.08)))
                self.finish(('Completed: ' if ok else 'Outside final tolerance: ')+self.result)
            return
        if v==0.:
            self.state='settling'; self.settle_started=now; self.send(); return
        self.send(v,w)


def main(args=None):
    rclpy.init(args=args); node=Capture()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): node.send(); node.destroy_node(); rclpy.shutdown()
