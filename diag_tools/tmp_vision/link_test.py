import sys, rclpy, time
from rclpy.node import Node
from std_msgs.msg import String
mode = sys.argv[1]
rclpy.init()
n = Node('link_' + mode)
dds_ok = True
if mode == 'pub':
    p = n.create_publisher(String, '/test_link', 10)
    t0 = time.time()
    while time.time() - t0 < 8:
        p.publish(String(data='ping %d' % int(time.time())))
        time.sleep(0.5)
else:
    got = []
    def cb(m): got.append(m.data)
    s = n.create_subscription(String, '/test_link', cb, 10)
    t0 = time.time()
    while time.time() - t0 < 8 and not got:
        rclpy.spin_once(n, timeout_sec=0.5)
    print('RECEIVED:', got if got else 'NOTHING')
n.destroy_node(); rclpy.shutdown()
