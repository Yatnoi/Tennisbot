import sys, time, rclpy
from std_srvs.srv import Trigger
rclpy.init(); n = rclpy.create_node('go_client')
name = sys.argv[1] if len(sys.argv) > 1 else '/retrieve/start'
c = n.create_client(Trigger, name)
if not c.wait_for_service(timeout_sec=20): print('no service'); sys.exit(1)
f = c.call_async(Trigger.Request()); rclpy.spin_until_future_complete(n, f, timeout_sec=5)
print(name, f.result())
