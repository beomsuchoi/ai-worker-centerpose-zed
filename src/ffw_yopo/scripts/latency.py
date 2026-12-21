"""Measure ROS delivery age using source stamps and the same PC's wall clock."""
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection3DArray


def main():
    rclpy.init()
    node = rclpy.create_node('timing_yopo')
    traces = {}

    def observe(topic, kind):
        samples = traces[topic] = []

        def update(msg):
            t = msg.header.stamp
            now = time.time()
            samples.append((now, (now - t.sec - t.nanosec*1.e-9) * 1000))

        node.create_subscription(kind, topic, update, qos_profile_sensor_data)

    observe('/zed/zed_node/rgb/color/rect/image', Image)
    observe('/yopo/detections', Detection3DArray)
    observe('/yopo/image_depth_visualized', Image)
    try:
        end = time.monotonic() + 14.
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.2)
        for topic, values in traces.items():
            if len(values) < 2:
                print(topic, 'no stream')
                continue
            fps = (len(values)-1) / (values[-1][0]-values[0][0])
            stats = np.percentile(np.array(values)[:, 1], [50, 95])
            print(f'{topic}: {len(values)} frames at {fps:.2f} Hz, '
                  f'median {stats[0]:.1f} ms, p95 {stats[1]:.1f} ms')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
