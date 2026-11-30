import rclpy, time
from rclpy.node import Node
rclpy.init()
n = Node('disc_probe')
t0 = time.time()
names = []
while time.time() - t0 < 6.0:
    rclpy.spin_once(n, timeout_sec=0.5)
    names = n.get_topic_names_and_types()
print(len(names))
for nm, ty in sorted(names): print(nm, ty[0].split('/')[-1])
n.destroy_node(); rclpy.shutdown()
