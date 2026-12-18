"""Wait for the 'throw': go once no ball has been seen within 1.0 m for 2 s (min 4 s, max 20 s)."""
import time, rclpy
from vision_msgs.msg import Detection2DArray
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n = rclpy.create_node('wait_throw')
start = last_near = time.time()
def on(msg):
    global last_near
    if any(1420 * .067 / max(d.bbox.size_x, 1) < 1.0 for d in msg.detections):
        last_near = time.time()
n.create_subscription(Detection2DArray, '/vision/balls_2d', on, qos_profile_sensor_data)
while True:
    rclpy.spin_once(n, timeout_sec=.1); now = time.time()
    if now - start > 20: print('waited 20 s, going anyway'); break
    if now - start > 4 and now - last_near > 2: print('ball is away, fetching'); break
