"""Call a Trigger service (default /retrieve/start), retrying for 10 s while it refuses."""
import sys
import time

import rclpy
from std_srvs.srv import Trigger

rclpy.init()
n = rclpy.create_node('go_client')
name = sys.argv[1] if len(sys.argv) > 1 else '/retrieve/start'
c = n.create_client(Trigger, name)
if not c.wait_for_service(timeout_sec=20):
    sys.exit(f'{name}: no service')
end = time.time() + 10
while True:
    f = c.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(n, f, timeout_sec=5)
    r = f.result()
    if r is None:       # no reply: it may still have been accepted, so don't send it twice
        sys.exit(f'{name}: no reply')
    if r.success or time.time() > end:
        break
    time.sleep(.2)
print(f'{name} success={r.success} {r.message}')
sys.exit(0 if r.success else 1)
