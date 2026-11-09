#!/usr/bin/env python3
"""CenterPose 시각화 영상에 물체 좌표축을 올려 그린다.

Isaac ROS 4.6 CenterPoseVisualizer 의 축 그리기(DrawAxes)에는 버그가 있다:
  keypoints3d << points_3d_cam_mean, points_3d_cam;   (3x1 과 8x3 을 9x3 에 comma-init)
이 때문에 축 원점/방향이 쓰레기 값이 되어 튀거나 안 보인다(5.0 에서 수정됨). 박스는 영향 없음.
그래서 Isaac 쪽 show_axes 는 끄고, 여기서 /centerpose/detections 의 pose 로 직접 그린다.

입력 : /centerpose/image_visualized/compressed (박스가 그려진 영상), /centerpose/detections, camera_info
출력 : /centerpose/image_axes/compressed
축   : X=빨강, Y=초록, Z=파랑 (RViz 관례), 원점=박스 중심, 길이=물체 높이(size.y)의 절반
"""
from collections import OrderedDict

import cv2
import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, CompressedImage
from vision_msgs.msg import Detection3DArray


def stamp_key(h):
    return h.stamp.sec * 1_000_000_000 + h.stamp.nanosec


class AxesOverlay(Node):

    def __init__(self):
        super().__init__('axes_overlay')
        info_topic = self.declare_parameter(
            'camera_info_topic', '/zed/zed_node/rgb/color/rect/camera_info').value
        self.quality = int(self.declare_parameter('jpeg_quality', 80).value)
        self.K = None
        self.dets = OrderedDict()   # stamp -> Detection3DArray
        self.imgs = OrderedDict()   # stamp -> CompressedImage
        self.pub = self.create_publisher(CompressedImage, '/centerpose/image_axes/compressed', 5)
        self.create_subscription(CameraInfo, info_topic, self.on_info, 5)
        self.create_subscription(Detection3DArray, '/centerpose/detections', self.on_det, 10)
        self.create_subscription(
            CompressedImage, '/centerpose/image_visualized/compressed', self.on_img, 5)

    def on_info(self, msg):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)

    def on_det(self, msg):
        self.dets[stamp_key(msg.header)] = msg
        while len(self.dets) > 30:
            self.dets.popitem(last=False)
        self.try_emit()

    def on_img(self, msg):
        self.imgs[stamp_key(msg.header)] = msg
        while len(self.imgs) > 5:
            self.imgs.popitem(last=False)
        self.try_emit()

    def try_emit(self):
        for k in list(self.imgs.keys()):
            if k in self.dets:
                img_msg = self.imgs.pop(k)
                self.publish(img_msg, self.dets[k])

    def publish(self, img_msg, dets):
        if not dets.detections or self.K is None:
            self.pub.publish(img_msg)   # 그릴 게 없으면 그대로 전달 (재인코딩 없음)
            return
        img = cv2.imdecode(np.frombuffer(img_msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        for d in dets.detections:
            p, q, s = d.bbox.center.position, d.bbox.center.orientation, d.bbox.size
            if q.x == q.y == q.z == q.w == 0:
                continue
            c = np.array([p.x, p.y, p.z])
            R = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            L = 0.5 * max(s.y, 1e-6)
            pts = [c] + [c + R[:, i] * L for i in range(3)]
            if any(pt[2] <= 1e-3 for pt in pts):   # 카메라 뒤로 넘어가는 점은 그리지 않음
                continue
            uv = [(self.K @ pt) for pt in pts]
            uv = [(int(round(u[0] / u[2])), int(round(u[1] / u[2]))) for u in uv]
            # 이미지는 bgr 로 디코딩됨: 빨강/초록/파랑
            for i, col in enumerate([(0, 0, 255), (0, 255, 0), (255, 0, 0)]):
                cv2.line(img, uv[0], uv[i + 1], col, 4, cv2.LINE_AA)
            cv2.circle(img, uv[0], 5, (255, 255, 255), -1)
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return
        out = CompressedImage()
        out.header = img_msg.header
        out.format = img_msg.format   # 원본과 동일 (예: 'rgb8; jpeg compressed bgr8')
        out.data = buf.tobytes()
        self.pub.publish(out)


def main():
    rclpy.init()
    n = AxesOverlay()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
