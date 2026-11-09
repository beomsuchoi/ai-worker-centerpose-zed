import sys, time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, CompressedImage
from vision_msgs.msg import Detection3DArray
rclpy.init(); n = Node('hzraw')
topics = {'/zed/zed_node/rgb/color/rect/image': Image, '/centerpose/input/image': Image,
          '/centerpose/detections': Detection3DArray, '/centerpose/image_visualized': Image,
          '/centerpose/image_visualized/compressed': CompressedImage}
cnt = {t: [] for t in topics}
for t, ty in topics.items():
    n.create_subscription(ty, t, lambda m, t=t: cnt[t].append(time.time()), 10, raw=True)
t0 = time.time()
while time.time() - t0 < float(sys.argv[1] if len(sys.argv) > 1 else 10):
    rclpy.spin_once(n, timeout_sec=0.05)
for t, ts in cnt.items():
    if len(ts) > 2:
        import numpy as np; d = np.diff(ts)
        print(f'{t}: {len(ts)/(ts[-1]-t0):.1f} Hz  max_gap={d.max()*1000:.0f}ms')
    else:
        print(f'{t}: {len(ts)} msgs')
