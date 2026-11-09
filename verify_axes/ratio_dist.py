import sys, time, numpy as np, rclpy, cv2
sys.path.insert(0, '/workspaces/isaac_ros-dev/src/zedm_centerpose_eval/scripts')
from depth_scale_node import cuboid_corners, render_cuboid_depth
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from vision_msgs.msg import Detection3DArray
from scipy.spatial.transform import Rotation
rclpy.init(); n = Node('rd'); D = {}; T = {}; K = {}
n.create_subscription(CameraInfo, '/zed/zed_node/rgb/color/rect/camera_info', lambda m: K.setdefault('k', np.array(m.k).reshape(3, 3)), 5)
n.create_subscription(Image, '/zed/zed_node/depth/depth_registered', lambda m: D.__setitem__((m.header.stamp.sec, m.header.stamp.nanosec), np.frombuffer(m.data, np.float32).reshape(m.height, m.width).copy()), qos_profile_sensor_data)
n.create_subscription(Detection3DArray, '/centerpose/detections', lambda m: T.__setitem__((m.header.stamp.sec, m.header.stamp.nanosec), m), 20)
allr = []; frames = 0; t0 = time.time()
while time.time() - t0 < 10 and frames < 30:
    rclpy.spin_once(n, timeout_sec=0.02)
    for key in [k for k in T if k in D]:
        m, depth = T.pop(key), D.pop(key)
        if not m.detections or 'k' not in K: continue
        d = m.detections[0]; p, q, s = d.bbox.center.position, d.bbox.center.orientation, d.bbox.size
        R = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); t = np.array([p.x, p.y, p.z])
        H, W = depth.shape
        us, vs = np.meshgrid(np.arange(0, W, 2.0), np.arange(0, H, 2.0)); us, vs = us.ravel(), vs.ravel()
        dp = render_cuboid_depth(R, t, (s.x, s.y, s.z), K['k'], us, vs)
        dz = depth[vs.astype(int), us.astype(int)]
        ok = np.isfinite(dp) & np.isfinite(dz) & (dz > 0)
        allr.append(dz[ok] / dp[ok]); frames += 1
        if frames == 1:   # 비율 지도 저장
            img = np.full((H, W), np.nan); img[vs[ok].astype(int), us[ok].astype(int)] = dz[ok] / dp[ok]
            k0 = np.median(dz[ok] / dp[ok]); vis = np.clip((img / k0 - 0.8) / 0.4 * 255, 0, 255)
            vis = cv2.applyColorMap(np.nan_to_num(vis).astype(np.uint8), cv2.COLORMAP_JET); vis[~np.isfinite(img)] = 0
            vis = cv2.dilate(vis, np.ones((2, 2), np.uint8)); cv2.imwrite('/workspaces/isaac_ros-dev/verify_axes/ratio_map.jpg', vis)
    for dct in (D, T):
        while len(dct) > 15: dct.pop(next(iter(dct)))
r = np.concatenate(allr); med = np.median(r)
print(f'frames={frames} pixels={r.size}')
print('ratio/median 분위수: ' + '  '.join(f'p{q}={np.percentile(r, q) / med:.3f}' for q in (5, 10, 20, 30, 50, 70, 90)))
print(f'k 후보: p10={np.percentile(r,10):.4f}  p20={np.percentile(r,20):.4f}  median={med:.4f}')
