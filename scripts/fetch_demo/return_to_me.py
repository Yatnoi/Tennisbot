"""Throwaway test: find the nearest person, drive to about 1 m from them, open the arm,
back away (drop-and-reverse delivery). Uses only existing nodes: base, arm, detector."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool, Trigger
from vision_msgs.msg import Detection2DArray
from rclpy.qos import qos_profile_sensor_data

FOCAL, CX, HORIZON, CAM_H = 1420., 960., 432., .10
STOP_AT = 1.0

rclpy.init()
n = rclpy.create_node('return_to_me')
pub = n.create_publisher(Twist, '/cmd_vel', 10)
latest = {'t': 0., 'box': None}


def on_people(msg):
    if msg.detections:
        b = max(msg.detections, key=lambda d: d.bbox.size_y).bbox
        latest.update(t=time.time(), box=(b.center.position.x, b.center.position.y,
                                          b.size_x, b.size_y))


n.create_subscription(Detection2DArray, '/vision/people', on_people, qos_profile_sensor_data)


def call(client, req):
    client.wait_for_service(timeout_sec=10)
    f = client.call_async(req)
    rclpy.spin_until_future_complete(n, f, timeout_sec=5)
    return f.result()


def drive(v, w, secs):
    end = time.time() + secs
    while time.time() < end:
        t = Twist()
        t.linear.x, t.angular.z = v, w
        pub.publish(t)
        rclpy.spin_once(n, timeout_sec=.1)


def person():
    """(bearing rad, +left; distance m) of the newest sighting under 1 s old, else None."""
    if latest['box'] is None or time.time() - latest['t'] > 1.:
        return None
    x, y, w, h = latest['box']
    feet = y + h / 2
    d = CAM_H * FOCAL / (feet - HORIZON) if feet > HORIZON + 20 else 1.7 * FOCAL / h
    return -math.atan((x - CX) / FOCAL), d, h


en = n.create_client(SetBool, '/vision/people/enable')
call(en, SetBool.Request(data=True))
print('people detection on')
try:
    def look():
        """Check ahead, then turn ~30 deg at a time, pausing so the 2 Hz detector gets a clean look."""
        for step in range(13):
            drive(0., 0., 1.5)
            if person():
                return person()
            drive(0., .8, .65)
        return None

    def approach():
        """Steer on the bearing; stop about 1 m out. False if the person is lost for 2 s."""
        start, lost_since = time.time(), None
        while time.time() - start < 30:
            p = person()
            if not p:
                lost_since = lost_since or time.time()
                if time.time() - lost_since > 4:
                    return False
                drive(0., 0., .1)
                continue
            lost_since = None
            b, d, h = p
            if d <= STOP_AT or h > 1000:
                print(f'arrived: {d:.2f} m, box {h:.0f} px')
                return True
            w = max(-.6, min(.6, 1.2 * b))
            v = .3 if abs(b) < math.radians(15) else 0.
            drive(v, w, .1)
        return False

    for attempt in range(4):
        p = look()
        if not p:
            raise SystemExit('nobody found')
        print(f'person at {math.degrees(p[0]):+.0f} deg, {p[1]:.2f} m')
        if approach():
            break
        print('lost the person; looking again')
    else:
        raise SystemExit('gave up reaching the person')
    drive(0., 0., .3)

    # Deliver: open the arm, back away from the ball.
    print('opening arm:', call(n.create_client(Trigger, '/arm/open'), Trigger.Request()).message)
    drive(0., 0., .8)
    drive(-.25, 0., 1.4)
    drive(0., 0., .3)
    print('delivered')
finally:
    drive(0., 0., .2)
    call(en, SetBool.Request(data=False))
    n.destroy_node()
    rclpy.shutdown()
