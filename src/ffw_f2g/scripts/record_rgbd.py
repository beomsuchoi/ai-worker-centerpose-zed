"""Record matched ZED frames for frame-for-frame replay inside Isaac ROS."""
import argparse
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from message_filters import Subscriber, TimeSynchronizer
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('folder', type=Path)
parser.add_argument('--frames', type=int, default=300)
args = parser.parse_args()
if args.frames < 2:
    parser.error('At least two frames are needed to measure frequency')
root = args.folder
root.mkdir()
rclpy.init()
node = rclpy.create_node('record_zed_rgbd')
subs = [Subscriber(node, kind, '/zed/zed_node/' + topic, qos_profile=qos_profile_sensor_data)
        for kind, topic in [(Image, 'rgb/color/rect/image'), (Image, 'depth/depth_registered'),
                            (CameraInfo, 'rgb/color/rect/camera_info'), (CameraInfo, 'depth/camera_info')]]
sync = TimeSynchronizer(subs, 6)
seen = []
bridge = CvBridge()


def recv(im, z, info, di):
    if not (im.header == z.header == info.header == di.header
            and np.allclose(info.p, di.p) and z.encoding == '32FC1'
            and (im.width, im.height) == (z.width, z.height) == (info.width, info.height)
            and (di.width, di.height) == (im.width, im.height)):
        raise ValueError('Expected registered ZED metric depth and matching calibration')
    stamp = im.header.stamp.sec * 10**9 + im.header.stamp.nanosec
    bgr = bridge.imgmsg_to_cv2(im, 'bgr8')
    depth = bridge.imgmsg_to_cv2(z)
    if len(seen) in (0, args.frames // 2, args.frames-1):
        cv2.imwrite(str(root / f'{len(seen)}.jpg'), cv2.resize(bgr, (640, 360)))
        print(len(seen), stamp, im.header.frame_id, info.p, np.isfinite(depth).mean(), flush=True)
    np.savez(root / f'{stamp}.npz', bgr=bgr, depth=depth, k=np.array(info.p).reshape(3, 4)[:, :3],
             frame=im.header.frame_id, stamp=stamp)
    seen.append(stamp)


sync.registerCallback(recv)
while len(seen) < args.frames:
    rclpy.spin_once(node)
print(len(seen), 'frames', (len(seen)-1)*1e9/(seen[-1]-seen[0]), 'Hz')
node.destroy_node()
rclpy.shutdown()
