#!/usr/bin/env python3
"""Pick upright bottles / small boxes out of an open tote with MoveIt (top-down grasps).

Perception, TF, depth-scaled cuboid centers, arm selection and gripper control come from
ffw_centerpose.PickPlaceNodeBase; this node replaces the MoveL motion with MoveIt plans:

  pregrasp (OMPL, above the rim) -> straight down (Pilz LIN) -> close -> attach object
  -> straight up until the object clears the rim (LIN, object collision-checked)
  -> place hover (OMPL) -> lower (LIN) -> open -> detach -> back up (LIN) -> ready (joint goal)

Services
  ~/capture : snapshot the current detections (grasp + arm per object, rejects explained)
  ~/plan    : plan the whole sequence for the captured objects and show it in RViz (no motion)
  ~/test_virtual : no camera needed: pick one virtual object (calibration virtual_test:) in a
              virtual tote; planned only, or executed when execute_motion:=true
  ~/execute : plan and execute (needs execute_motion:=true and no MoveL controller running)
  ~/cancel  : stop between / during trajectories
"""
import math
import os
import threading
import time

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from ffw_bin_pick.depth_top import estimate_top
from ffw_bin_pick.grasp import (
    compute_topdown_grasp,
    eef_rotation,
    GraspRejected,
    GraspSettings,
    object_in_eef,
    quaternion_to_rotation,
    rotation_to_quaternion,
    tilted_grasp,
    Tote,
    wrap as wrap_angle,
)
from ffw_bin_pick.moveit_client import (
    last_joint_state,
    MoveItClient,
    MoveItError,
    pose_stamped,
    yaw_quaternion,
)
from ffw_bin_pick.robot_check import RobotStateCheck
from ffw_centerpose.pick_place_base import load_camera_topics, PickPlaceNodeBase
from moveit_msgs.msg import DisplayTrajectory
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformException
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml


def eef_quaternion(yaw, tilt=0.0):
    # Gripper pointing down (eef_rotation) as [x, y, z, w].
    if not tilt:
        return yaw_quaternion(yaw)
    return list(rotation_to_quaternion(eef_rotation(yaw, tilt)))


class NotReachable(MoveItError):
    """No grasp could be planned; raised before anything moved."""


class BinPickNode(PickPlaceNodeBase):
    _OBJECT_LABEL_PLURAL = 'object(s)'
    # pose_backend:=yopo: take every YOPO class. Classes that are not pick targets (see
    # object_type) still go into the planning scene as obstacles.
    _YOPO_CLASSES = ('box', 'bottle', 'can')
    # depth_top: CenterPose gives the 2D footprint + orientation, depth gives top height + xy.
    _POSITION_SOURCES = ('depth_top', 'cuboid_center', 'surface_depth')
    _GROUPS = {'left': 'arm_l', 'right': 'arm_r'}
    _GRIPPER_LINKS = {
        side: [f'gripper_{s}_rh_p12_rn_{part}' for part in ('base', 'r1', 'r2', 'l1', 'l2')]
        + [f'end_effector_{s}_link']
        for side, s in (('left', 'l'), ('right', 'r'))
    }

    def __init__(self):
        super().__init__('bin_pick')
        camera = load_camera_topics()

        # --- Parameters ---
        # box | bottle (CenterPose: the model in use) | auto (YOPO: each detection's own class)
        # empty = box with CenterPose, auto with YOPO
        self.declare_parameter('object_type', '')
        self.declare_parameter('detections_topic', '')
        self.declare_parameter('camera_info_topic', camera['camera_info'])
        self.declare_parameter('depth_topic', camera['depth'])
        self.declare_parameter('depth_window', 5)
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('target_frame', 'base_link')
        self.declare_parameter('projection_frame', '')
        self.declare_parameter('detection_timeout', 10.0)
        self.declare_parameter('max_grasp_x', 0.7)
        self.declare_parameter('execute_motion', False)
        self.declare_parameter('velocity_scaling', 0.2)
        self.declare_parameter('lin_velocity_scaling', 0.1)
        # Point cloud -> MoveIt octomap: republish the cloud in base_link without the target.
        self.declare_parameter('obstacle_cloud_input', '')   # e.g. /centerpose/cloud_cropped
        self.declare_parameter('obstacle_cloud_output', '/bin_pick/obstacle_cloud')
        self.declare_parameter('obstacle_cloud_rate', 5.0)
        # Unused here (MoveIt executes arm motion) but required by the shared base class.
        self.declare_parameter('movel_topic', '/l_goal_move')
        self.declare_parameter(
            'left_arm_joint_trajectory_topic',
            '/leader/joint_trajectory_command_broadcaster_left/joint_trajectory',
        )

        self.object_type = self.get_parameter('object_type').value
        self.detections_topic = self.get_parameter('detections_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.depth_topic = self.get_parameter('depth_topic').value
        self.depth_window = int(self.get_parameter('depth_window').value)
        self.target_frame = self.get_parameter('target_frame').value
        self.projection_frame = self.get_parameter('projection_frame').value
        self.detection_timeout = float(self.get_parameter('detection_timeout').value)
        self.max_grasp_x = float(self.get_parameter('max_grasp_x').value)
        self.execute_motion = self._bool_parameter('execute_motion')
        self.velocity_scaling = float(self.get_parameter('velocity_scaling').value)
        self.lin_velocity_scaling = float(self.get_parameter('lin_velocity_scaling').value)
        self.movel_topic = self.get_parameter('movel_topic').value
        self.left_arm_joint_trajectory_topic = self.get_parameter(
            'left_arm_joint_trajectory_topic').value

        # --- Calibration ---
        calib = self._load_calibration('bin_pick_calibration.yaml')
        calib = self._apply_pose_backend(calib)
        self.fixed_grasp_z = 0.0          # base-class hook; grasp z comes from the cuboid
        self._init_position_source(calib)
        if self.position_source not in ('depth_top', 'cuboid_center'):
            raise ValueError('bin picking needs position_source: depth_top or cuboid_center')
        # The tote / table are measured with the camera like the objects, so they get the same
        # camera -> arm correction as every detected object (grasp_offset_xyz, top level).
        self.scene_offset = np.array(
            [float(v) for v in calib.get('grasp_offset_xyz', [0.0, 0.0, 0.0])])
        self.table = calib.get('table')
        self.tote = self._tote_from(calib, offset=self.scene_offset)
        self.objects_calib = calib['objects']
        if not self.object_type:
            self.object_type = 'auto' if self.pose_backend == 'yopo' else 'box'
        if self.object_type == 'auto':
            if self.pose_backend != 'yopo':
                raise ValueError('object_type auto needs pose_backend:=yopo (CenterPose '
                                 'detections carry no class); use box or bottle')
        elif self.object_type not in self.objects_calib:
            raise ValueError(
                f'object_type must be auto or one of {list(self.objects_calib)}')
        self.grasp_calib = calib
        # Defaults for items without their own settings (virtual test fallbacks etc.).
        default_type = (self.object_type if self.object_type != 'auto'
                        else next(iter(self.objects_calib)))
        self.grasp_settings = self._grasp_settings(default_type)
        self.gripper_open_position = float(calib['gripper_open_position'])
        self.gripper_closed_position = float(
            self.objects_calib[default_type]['gripper_closed_position'])
        self.virtual_test = calib.get('virtual_test')
        self.bottom_check_tolerance = float(calib['bottom_check_tolerance'])
        # Lift heights tried (nearest to the current one first) when an object is out of reach.
        self.lift_candidates = [float(v) for v in calib.get('lift_candidates', [])]
        # Objects this close to arm_split_y are retried with the other arm if out of reach.
        self.other_arm_band = float(calib.get('other_arm_band', 0.0))
        self.return_lift = bool(calib.get('return_lift', True))
        self._lift_override = None   # lift height assumed while planning ahead (None = actual)
        self.arm_cfg = self._init_arms(calib, self._read_arm_calibration)

        self._setup_common()
        self.moveit = MoveItClient(self, base_frame=self.target_frame)
        self.state_check = RobotStateCheck(self)
        # Gripper through the same arm controller's action with only the gripper joint.
        # (The base class streams all 8 joints on the command topic; on a
        # JointTrajectoryController a late topic message cancels the next MoveIt goal.)
        self.gripper_clients = {
            arm: ActionClient(self, FollowJointTrajectory,
                              f'/arm_{"l" if arm == "left" else "r"}_controller/'
                              'follow_joint_trajectory')
            for arm in self.arms
        }
        self.display_pub = self.create_publisher(DisplayTrajectory, '/display_planned_path', 10)
        self.create_service(Trigger, '~/plan', self._plan_callback)
        self.create_service(Trigger, '~/test_virtual', self._test_virtual_callback)
        self.create_service(Trigger, '~/recover', self._recover_callback)
        self._scene_ids = set()       # detection boxes this node put into the planning scene
        with open(os.path.join(get_package_share_directory('ffw_bin_pick'), 'config',
                               'bin_pick_initial_positions.yaml')) as f:
            lift_cfg = yaml.safe_load(f)['lift_joint_trajectory_executor']['ros__parameters']
        self.home_lift = float(lift_cfg[lift_cfg['step_names'][0]][0])
        # Current step ('idle' when nothing runs), for UIs / the demo runner.
        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.create_timer(0.2, lambda: self.status_pub.publish(String(data=self.execution_step)))

        # Optional obstacle cloud for the MoveIt octomap.
        self._exclude_boxes = []          # [(center, rotation, half_size)] removed from the cloud
        self._exclude_lock = threading.Lock()
        self._last_cloud_time = 0.0
        cloud_in = self.get_parameter('obstacle_cloud_input').value
        if cloud_in:
            self.cloud_pub = self.create_publisher(
                PointCloud2, self.get_parameter('obstacle_cloud_output').value, 1)
            self.cloud_period = 1.0 / float(self.get_parameter('obstacle_cloud_rate').value)
            self.create_subscription(PointCloud2, cloud_in, self._cloud_callback, 1)

        self.get_logger().info(
            f'BinPick ({self.object_type}, {"/".join(self.arms)} arm) ready; '
            f'execute_motion={self.execute_motion}')
        self.get_logger().info(f'  detections: {self.detections_topic}')
        self.get_logger().info(
            f'  tote center={self.tote.center_xy} inner={self.tote.inner_size} '
            f'rim z={self.tote.rim_z:.3f} floor z={self.tote.floor_z:.3f}'
            + (f' table top z={self.tote.table["top_z"]:.3f}' if self.tote.table else '')
            + f' (measured values + grasp_offset_xyz {self.scene_offset.tolist()})')
        if cloud_in:
            self.get_logger().info(
                f'  obstacle cloud: {cloud_in} -> '
                f'{self.get_parameter("obstacle_cloud_output").value}')
        self.get_logger().warn(
            'MoveIt executes on arm_<l|r>_controller: do NOT run the MoveL controller '
            '(ai_worker_controller.launch.py controller_type:=movel) at the same time.')

    # --- Calibration ---
    def _load_calibration(self, filename):
        # calibration_file: another YAML with the same layout (tests); default = package config.
        if not self.has_parameter('calibration_file'):
            self.declare_parameter('calibration_file', '')
        path = (self.get_parameter('calibration_file').value
                or os.path.join(get_package_share_directory('ffw_bin_pick'), 'config', filename))
        self.get_logger().info(f'  calibration: {path}')
        with open(path) as f:
            return yaml.safe_load(f)[self.get_name()]['ros__parameters']

    def _read_arm_calibration(self, calib):
        return self._calibration_namespace(
            ready_joints=[float(v) for v in calib['ready_joints']],
            place_hover_xyz=[float(v) for v in calib['place_hover_xyz']],
            place_yaw_deg=float(calib['place_yaw_deg']),
            place_lower_distance=float(calib['place_lower_distance']),
            yaw_bias_deg=float(calib.get('yaw_bias_deg', 0.0)),
            # Residual correction added to every measured object center (camera mounting etc.)
            grasp_offset_xyz=np.array(
                [float(v) for v in calib.get('grasp_offset_xyz', [0.0, 0.0, 0.0])]),
        )

    def _grasp_settings(self, object_type):
        obj = self.objects_calib[object_type]
        calib = self.grasp_calib
        return GraspSettings(
            object_type=obj['grasp_type'],
            grasp_depth=float(obj['grasp_depth']),
            approach_clearance=float(calib['approach_clearance']),
            lift_clearance=float(calib['lift_clearance']),
            floor_clearance=float(calib['floor_clearance']),
            inside_margin=float(calib['inside_margin']),
            max_tilt_deg=float(calib['max_tilt_deg']),
            round_yaw_candidates_deg=list(obj.get('yaw_candidates_deg', [0.0])),
        )

    def _grasp_tilts(self, object_type):
        # Fallback grasp tilts (deg -> rad), tried only when the vertical grasp is out of reach.
        obj = self.objects_calib[object_type]
        values = obj.get('tilt_candidates_deg', self.grasp_calib.get('tilt_candidates_deg', []))
        return [math.radians(float(v)) for v in values if abs(float(v)) > 1e-6]

    @staticmethod
    def _tote_from(calib, table=None, offset=None):
        # offset: shift (x, y, z) applied to the tote and its table (camera -> arm frame).
        dx, dy, dz = (float(v) for v in (offset if offset is not None else (0, 0, 0)))
        table = calib.get('table', table)
        if table:
            table = {'x_range': [float(v) + dx for v in table['x_range']],
                     'y_range': [float(v) + dy for v in table['y_range']],
                     'top_z': float(table['top_z']) + dz}
        cx, cy = (float(v) for v in calib['tote_center_xy'])
        return Tote(
            table=table,
            center_xy=(cx + dx, cy + dy),
            yaw=math.radians(float(calib['tote_yaw_deg'])),
            inner_size=tuple(calib['tote_inner_size']),
            rim_z=float(calib['tote_rim_z']) + dz,
            depth=float(calib['tote_depth']),
            wall_thickness=float(calib['tote_wall_thickness']),
        )

    def _arm_joint_names(self, arm):
        return self._ARM_WIRING[arm]['joint_names'][:7]

    # --- Detection -> grasp ---
    def _process_single_detection(self, detection, camera_info, depth_image, depth_msg,
                                  camera_transform, fixed_z, log, index):
        center = detection.bbox.center.position
        if not all(math.isfinite(v) for v in (center.x, center.y, center.z)):
            return None
        projected = self._project_to_pixel(camera_info, center, log)
        if projected is None:
            return None
        u, v = projected
        transform_q, t = camera_transform
        o = detection.bbox.center.orientation
        rotation = quaternion_to_rotation(transform_q) @ quaternion_to_rotation(
            [o.x, o.y, o.z, o.w])
        s = detection.bbox.size
        size = np.array([s.x, s.y, s.z])
        real_point_cam = None
        source = self.position_source
        if source == 'depth_top':
            measured = self._depth_top(detection, camera_info, depth_image, depth_msg,
                                       camera_transform)
            if measured is None:
                if log:
                    self.get_logger().warn(
                        f'[{index}] depth_top: too few depth points on the object; skipped')
                return None
            center_base, size = measured['center'], measured['size']
        else:
            real_point_cam = self._real_camera_point(camera_info, u, v, depth_image,
                                                     depth_msg, log)
            if real_point_cam is None:
                return None
            center_base = self._rotate_vector(
                self._grasp_point_camera(detection, real_point_cam), transform_q) + t

        arm = self._select_arm(center_base[1])
        center_base = center_base + self.arm_cfg[arm].grasp_offset_xyz
        object_type, not_target = self._target_type(detection)
        obstacle = (center_base, size, rotation_to_quaternion(rotation))
        item = {'arm': arm, 'pixel_u': u, 'obstacle': obstacle, 'grasp': None,
                'center': center_base, 'rotation': rotation, 'size': size, 'reason': '',
                'object_type': object_type}
        if not_target:
            item['reason'] = not_target
            target = center_base
        else:
            settings = self._grasp_settings(object_type)
            settings.yaw_bias_deg = self.arm_cfg[arm].yaw_bias_deg
            item['gripper_closed'] = float(
                self.objects_calib[object_type]['gripper_closed_position'])
            item['lift_clearance'] = settings.lift_clearance
            item['tilts'] = self._grasp_tilts(object_type)
            try:
                grasp = compute_topdown_grasp(center_base, rotation, size, self.tote, settings)
                item['grasp'] = grasp
                target = grasp.position
            except GraspRejected as exc:
                item['reason'] = str(exc)
                target = center_base
        item['pose'] = pose_stamped(self.target_frame, target, yaw_quaternion(0.0))

        if log:
            if source == 'depth_top':
                self.get_logger().info(
                    f'[{index}] depth_top: top z={measured["top_z"]:.3f} '
                    f'(height {measured["height"]:.3f} above the tote floor) from '
                    f'{measured["points"]} points; cuboid snapped to the floor was at '
                    f'({measured["snapped_center"][0]:.3f}, {measured["snapped_center"][1]:.3f})')
            else:
                self._log_position_source(index, detection, camera_transform, real_point_cam)
            if item['grasp'] is None:
                self.get_logger().warn(f'[{index}] skip: {item["reason"]}')
            else:
                g = item['grasp']
                self.get_logger().info(
                    f'[{index}] {arm} arm: center=({center_base[0]:.3f}, {center_base[1]:.3f}, '
                    f'{center_base[2]:.3f}) h={g.height:.3f} w={g.width:.3f} '
                    f'tilt={g.tilt_deg:.0f}deg -> grasp z={g.position[2]:.3f} '
                    f'pregrasp z={g.pregrasp_z:.3f} lift z={g.lift_z:.3f} yaws(deg)='
                    f'{[round(math.degrees(y)) for y in g.yaw_candidates]}')
                if source != 'depth_top' and \
                        abs(g.bottom_z - self.tote.floor_z) > self.bottom_check_tolerance:
                    self.get_logger().warn(
                        f'[{index}] object bottom z={g.bottom_z:.3f} vs tote floor '
                        f'{self.tote.floor_z:.3f}: depth scale or tote_rim_z/tote_depth '
                        'may be off')
        return item

    def _target_type(self, detection):
        # (object type whose grasp settings to use, reason it is not a pick target or '').
        # CenterPose: every detection is object_type. YOPO: the detection's class; with a
        # fixed object_type, other classes stay in the scene as obstacles only.
        if self.pose_backend != 'yopo':
            return self.object_type, ''
        cls = self._detection_class(detection)
        if self.object_type != 'auto' and cls != self.object_type:
            return cls, f'{cls}: obstacle only (object_type={self.object_type})'
        if cls not in self.objects_calib:
            return cls, f'{cls}: no objects.{cls} grasp settings (obstacle only)'
        return cls, ''

    def _depth_top(self, detection, camera_info, depth_image, depth_msg, camera_transform):
        depth = np.asarray(depth_image, dtype=np.float64)
        if depth_msg.encoding == '16UC1':
            depth = depth * 0.001
        K = np.array(camera_info.k, dtype=np.float64).reshape(3, 3)
        if depth.shape[1] != camera_info.width:          # depth at another resolution
            K[:2] *= depth.shape[1] / float(camera_info.width)
        p = detection.bbox.center.position
        o = detection.bbox.center.orientation
        s = detection.bbox.size
        transform_q, t = camera_transform
        return estimate_top([p.x, p.y, p.z], [o.x, o.y, o.z, o.w], [s.x, s.y, s.z], K, depth,
                            transform_q, t, self.tote.floor_z)

    def _format_capture_line(self, item):
        p = item['center']
        kind = item.get('object_type') or ''
        if item['grasp'] is None:
            return f'SKIP {kind} ({p[0]:.3f}, {p[1]:.3f}): {item["reason"]}'
        g = item['grasp']
        return (f'{kind} {item["arm"]} arm ({p[0]:.3f}, {p[1]:.3f}) grasp z={g.position[2]:.3f} '
                f'h={g.height:.3f} w={g.width:.3f}')

    # --- Services ---
    def _plan_callback(self, _request, response):
        if not self.captured_queue:
            response.success = False
            response.message = 'call ~/capture while objects are detected first'
            return response
        if self.execution_lock.locked():
            response.success = False
            response.message = f'busy: {self.execution_step}'
            return response
        self.cancel_event.clear()
        queue = list(self.captured_queue)
        threading.Thread(target=self._run_queue, args=(queue, False), daemon=True).start()
        response.success = True
        response.message = ('planning (no motion); watch the log and RViz '
                            '(MotionPlanning > Planned Path)')
        return response

    def _virtual_item(self):
        # One object standing on the floor of the virtual tote (calibration virtual_test:).
        vt = self.virtual_test
        tote = self._tote_from(vt, self.tote.table)   # arm-frame table by default
        object_type = vt['object_type']
        sx, sy, height = (float(v) for v in vt['object_size'])
        size = np.array([sx, sy, height])
        yaw = math.radians(float(vt['object_yaw_deg']))
        rotation = np.array([[math.cos(yaw), -math.sin(yaw), 0.0],
                             [math.sin(yaw), math.cos(yaw), 0.0],
                             [0.0, 0.0, 1.0]])
        center = np.array([float(vt['object_xy'][0]), float(vt['object_xy'][1]),
                           tote.floor_z + height / 2])
        arm = self._select_arm(center[1])
        settings = self._grasp_settings(object_type)
        settings.yaw_bias_deg = self.arm_cfg[arm].yaw_bias_deg
        grasp = compute_topdown_grasp(center, rotation, size, tote, settings)
        item = {'arm': arm, 'pixel_u': 0.0, 'grasp': grasp, 'center': center,
                'rotation': rotation, 'size': size, 'reason': '',
                'obstacle': (center, size, rotation_to_quaternion(rotation)),
                'gripper_closed': float(
                    self.objects_calib[object_type]['gripper_closed_position']),
                'lift_clearance': settings.lift_clearance,
                'tilts': self._grasp_tilts(object_type),
                'pose': pose_stamped(self.target_frame, grasp.position, yaw_quaternion(0.0))}
        return item, tote

    def _test_virtual_callback(self, _request, response):
        if self.virtual_test is None:
            response.success = False
            response.message = 'no virtual_test: section in bin_pick_calibration.yaml'
            return response
        if self.execution_lock.locked():
            response.success = False
            response.message = f'busy: {self.execution_step}'
            return response
        try:
            item, tote = self._virtual_item()
        except (GraspRejected, KeyError, ValueError) as exc:
            response.success = False
            response.message = f'virtual object rejected: {exc}'
            return response
        g = item['grasp']
        self.cancel_event.clear()
        threading.Thread(target=self._run_queue,
                         args=([item], self.execute_motion, tote, True), daemon=True).start()
        response.success = True
        response.message = (
            f'{"EXECUTING" if self.execute_motion else "planning (no motion)"}: virtual '
            f'{self.virtual_test["object_type"]} at ({item["center"][0]:.2f}, '
            f'{item["center"][1]:.2f}) with the {item["arm"]} arm, grasp z={g.position[2]:.3f}, '
            f'virtual tote rim z={tote.rim_z:.3f}')
        return response

    def _recover_callback(self, _request, response):
        # After a stop mid-pick: open the gripper of any arm away from its ready pose, lift the
        # hand straight up 10 cm, go to the ready pose, then put the lift back to the initial
        # height. Every motion is planned collision-checked.
        if not self.execute_motion:
            response.success = False
            response.message = 'set execute_motion:=true to enable robot motion'
            return response
        if self.execution_lock.locked():
            response.success = False
            response.message = f'busy: {self.execution_step}; call ~/cancel first'
            return response
        self.cancel_event.clear()
        threading.Thread(target=self._recover, daemon=True).start()
        response.success = True
        response.message = 'recovering: open gripper -> up 10 cm -> ready -> lift home'
        return response

    def _recover(self):
        label = 'recover'
        with self.execution_lock:
            try:
                for arm in self.arms:
                    self.moveit.detach_all(self._eef(arm))
                if self._scene_ids:
                    self.moveit.set_world_boxes(remove_ids=sorted(self._scene_ids))
                    self._scene_ids.clear()
                for arm in self.arms:
                    names, values = self._current_arm_joints(arm)
                    ready = np.array(self.arm_cfg[arm].ready_joints)
                    if float(np.max(np.abs(np.array(values) - ready))) < 0.05:
                        continue
                    self.execution_step = f'{label}: {arm} arm'
                    self.get_logger().info(f'{label}: {arm} arm is away from ready')
                    if not self._move_gripper(self.gripper_open_position, arm=arm):
                        self.get_logger().error(f'{label}: gripper did not open')
                    link = self._eef(arm)
                    tf = self.tf_buffer.lookup_transform(self.target_frame, link,
                                                         rclpy.time.Time())
                    tr, q = tf.transform.translation, tf.transform.rotation
                    up = pose_stamped(self.target_frame, (tr.x, tr.y, tr.z + 0.10),
                                      (q.x, q.y, q.z, q.w))
                    try:
                        self.moveit.execute_trajectory(
                            self.moveit.plan_cartesian(
                                self._GROUPS[arm], link, up,
                                velocity_scaling=self.lin_velocity_scaling,
                                acceleration_scaling=self.lin_velocity_scaling),
                            self.cancel_event)
                    except MoveItError as exc:
                        self.get_logger().warn(f'{label}: straight up not possible ({exc})')
                    self.moveit.execute_trajectory(
                        self._move_joints(arm, self.arm_cfg[arm].ready_joints, None, label),
                        self.cancel_event)
                if abs(self._current_lift() - self.home_lift) > 0.01:
                    self.execution_step = f'{label}: lift'
                    self.moveit.execute_trajectory(
                        self._move_lift(self.home_lift, None, label)[0], self.cancel_event)
                self.get_logger().info(f'{label}: done')
            except (MoveItError, TransformException) as exc:
                self.get_logger().error(f'{label} stopped: {exc}')
            finally:
                self.execution_step = 'idle'

    def _execute_queue(self, queue):
        # Called by the base ~/execute service in a worker thread.
        self._run_queue(queue, True)

    # --- Sequence ---
    def _run_queue(self, queue, execute, tote=None, temporary_tote=False):
        mode = 'execute' if execute else 'plan only'
        tote = tote or self.tote
        tote_boxes = [(name, center, size, yaw_quaternion(yaw))
                      for name, center, size, yaw in tote.collision_boxes()]
        with self.execution_lock:
            obstacle_ids = []
            try:
                missing = self.moveit.wait_for_servers(timeout=3.0)
                if missing:
                    self.get_logger().error(f'move_group not reachable ({missing}); '
                                            'start bin_pick_moveit.launch.py')
                    return
                with self.joint_lock:
                    positions = dict(self.current_joint_positions)
                blocking, warnings = self.state_check.problems(positions)
                for w in warnings:
                    self.get_logger().warn(w)
                if blocking:
                    for b in blocking:
                        self.get_logger().error(f'robot state not trusted: {b}')
                    if execute:
                        self.get_logger().error('refusing to move')
                        return
                    self.get_logger().warn('planning anyway (plan only), but the plan starts '
                                           'from that state and is not meaningful')

                obstacles = [(f'object_{i}', *item['obstacle']) for i, item in enumerate(queue)]
                obstacle_ids = [o[0] for o in obstacles]
                self.moveit.set_world_boxes(add=tote_boxes + obstacles)
                self._scene_ids.update(obstacle_ids)

                targets = [i for i, item in enumerate(queue) if item['grasp'] is not None]
                if not targets:
                    self.get_logger().error('no graspable object in the captured queue')
                    return
                picked = 0
                for n, i in enumerate(targets):
                    if self.cancel_event.is_set():
                        return
                    item = queue[i]
                    label = f'object {n + 1}/{len(targets)} ({item["arm"]} arm, {mode})'
                    object_id = f'object_{i}'
                    # The target is handled through the gripper (attach), not as an obstacle.
                    self.moveit.set_world_boxes(remove_ids=[object_id])
                    self._set_cloud_exclusion([item])
                    # Lift the held object above everything still standing in the tote.
                    others = [queue[k] for k in range(len(queue))
                              if f'object_{k}' in obstacle_ids and k != i]
                    obstacle_top = max(
                        [tote.rim_z] + [o['center'][2] + o['size'].max() / 2 for o in others])
                    try:
                        self._lift_override = None
                        try:
                            self._pick_one(item, object_id, label, execute, obstacle_top,
                                           tote.floor_z)
                        except NotReachable as exc:
                            other = 'right' if item['arm'] == 'left' else 'left'
                            near_split = abs(item['center'][1] - self.arm_split_y) \
                                <= self.other_arm_band
                            if other not in self.arms or not near_split:
                                raise
                            self.get_logger().warn(f'{label}: {exc}; trying the {other} arm')
                            item['arm'] = other
                            label = f'object {n + 1}/{len(targets)} ({other} arm, {mode})'
                            self._lift_override = None
                            self._pick_one(item, object_id, label, execute, obstacle_top,
                                           tote.floor_z)
                        obstacle_ids.remove(object_id)
                        picked += 1
                    except MoveItError as exc:
                        self.get_logger().error(f'{label}: {exc}')
                        if self.cancel_event.is_set():
                            return
                        try:
                            if item.pop('attached', False):
                                self.moveit.detach_and_remove(object_id, self._eef(item['arm']))
                            self.moveit.set_world_boxes(add=[(object_id, *item['obstacle'])])
                        except MoveItError as cleanup_exc:
                            self.get_logger().warn(f'scene cleanup: {cleanup_exc}')
                    finally:
                        self._lift_override = None
                        self._set_cloud_exclusion([])
                self.get_logger().info(f'Finished ({mode}): {picked}/{len(targets)} object(s)')
            except MoveItError as exc:
                self.get_logger().error(f'{mode} stopped: {exc}')
            finally:
                # Plan-only runs must not leave detections in the scene; a virtual tote
                # must not stay either.
                remove = list(obstacle_ids) if not execute else []
                if temporary_tote:
                    remove += [name for name, *_ in tote_boxes]
                if remove:
                    try:
                        self.moveit.set_world_boxes(remove_ids=remove)
                    except MoveItError:
                        pass
                self.execution_step = 'idle'

    def _eef(self, arm):
        return self._ARM_WIRING[arm]['eef_link']

    def _current_arm_joints(self, arm):
        names = self._arm_joint_names(arm)
        with self.joint_lock:
            values = [self.current_joint_positions.get(n) for n in names]
        if any(v is None for v in values):
            raise MoveItError(f'no joint state for the {arm} arm')
        return names, values

    def _current_lift(self):
        with self.joint_lock:
            lift = self.current_joint_positions.get('lift_joint')
        if lift is None:
            raise MoveItError('no joint state for lift_joint')
        return lift

    def _ctx(self, start, arm):
        # Start state for planning. While planning ahead for a lift height that is not reached
        # yet, add that lift value to the (arm-only) start state.
        if self._lift_override is None:
            return start
        if start is None:
            start = self._current_arm_joints(arm)
        names, positions = start
        return list(names) + ['lift_joint'], list(positions) + [self._lift_override]

    def _move_lift(self, target, start, label):
        # Lift-only motion, collision-checked (arms in their current / given pose).
        kwargs = dict(start_joints=start, velocity_scaling=self.velocity_scaling,
                      acceleration_scaling=self.velocity_scaling)
        try:
            return self.moveit.plan_joints('lift', ['lift_joint'], [target],
                                           pipeline='pilz_industrial_motion_planner',
                                           planner='PTP', **kwargs)
        except MoveItError as exc:
            self.get_logger().info(f'{label}: lift PTP failed ({exc}); OMPL')
            return self.moveit.plan_joints('lift', ['lift_joint'], [target], **kwargs)

    def _move_free(self, arm, xyz, yaws, start, label, flip=True, tilt=0.0):
        # Free-space move of the eef to xyz pointing down, with the arm configuration CLOSEST to
        # the start (the arm has 7 joints, so many elbow positions reach the same hand pose and
        # OMPL alone picks one at random -> wide swings). yaw and yaw+180 deg are the same grasp
        # for a two-finger gripper but different wrist solutions, so both are tried.
        # Returns (trajectory, start_state, yaw). Pilz PTP (straight line in joint space) first,
        # OMPL to the same joint goal if that line is blocked.
        # tilt: lean about the finger closing axis (eef_rotation); xyz may then be a function of
        # the yaw, as the eef position of a tilted grasp depends on the wrist direction.
        group, link = self._GROUPS[arm], self._eef(arm)
        arm_names = self._arm_joint_names(arm)
        seed = start if start is not None else self._current_arm_joints(arm)
        seed_q = np.array(seed[1][:len(arm_names)])
        best = None
        for yaw in yaws:
            for candidate in ((yaw, yaw + math.pi) if flip else (yaw,)):
                where = xyz(candidate) if callable(xyz) else xyz
                pose = pose_stamped(self.target_frame, where, eef_quaternion(candidate, tilt))
                for _ in range(4):
                    solution = self.moveit.compute_ik(group, link, pose, self._ctx(seed, arm))
                    if solution is None:
                        continue
                    values = dict(zip(*solution))
                    solution = (arm_names, [values[n] for n in arm_names])
                    q = np.array(solution[1])
                    # Joint 7 often has more than 2*pi of range: compare the actual travel.
                    cost = float(np.abs(q - seed_q).sum())
                    if best is None or cost < best[0]:
                        best = (cost, solution, candidate)
        if best is None:
            where = xyz(yaws[0]) if callable(xyz) else xyz
            raise MoveItError(f'no IK solution at ({where[0]:.3f}, {where[1]:.3f}, '
                              f'{where[2]:.3f})')
        _, (names, goal), yaw = best
        kwargs = dict(start_joints=self._ctx(start, arm), velocity_scaling=self.velocity_scaling,
                      acceleration_scaling=self.velocity_scaling)
        try:
            trajectory, start_state = self.moveit.plan_joints(
                group, names, goal, pipeline='pilz_industrial_motion_planner', planner='PTP',
                **kwargs)
        except MoveItError as exc:
            self.get_logger().info(f'{label}: PTP blocked ({exc}); OMPL to the same joint goal')
            trajectory, start_state = self.moveit.plan_joints(group, names, goal, **kwargs)
        return trajectory, start_state, wrap_angle(yaw)

    def _move_joints(self, arm, goal, start, label):
        group = self._GROUPS[arm]
        names = self._arm_joint_names(arm)
        kwargs = dict(start_joints=self._ctx(start, arm), velocity_scaling=self.velocity_scaling,
                      acceleration_scaling=self.velocity_scaling)
        try:
            return self.moveit.plan_joints(group, names, goal,
                                           pipeline='pilz_industrial_motion_planner',
                                           planner='PTP', **kwargs)[0]
        except MoveItError as exc:
            self.get_logger().info(f'{label}: PTP blocked ({exc}); OMPL')
            return self.moveit.plan_joints(group, names, goal, **kwargs)[0]

    def _pick_one(self, item, object_id, label, execute, obstacle_top, floor_z):
        arm = item['arm']
        cfg = self.arm_cfg[arm]
        group = self._GROUPS[arm]
        link = self._eef(arm)
        g = item['grasp']
        x, y, z = g.position
        # The object rises with the eef: its bottom must clear the rim and the tallest neighbour.
        clearance = item.get('lift_clearance', self.grasp_settings.lift_clearance)
        lift_z = max(g.lift_z, z + obstacle_top + clearance - g.bottom_z)
        gripper_closed = item.get('gripper_closed', self.gripper_closed_position)
        frame = self.target_frame
        display = []

        def step(name):
            self.execution_step = f'{label}: {name}'
            self.get_logger().info(f'{label}: {name}')
            if self.cancel_event.is_set():
                raise MoveItError('cancelled')

        def lin(pose, start):
            # Straight line: MoveIt cartesian path first (IK every 5 mm from the previous
            # step), then Pilz LIN (one IK for the far end, then interpolation).
            try:
                return self.moveit.plan_cartesian(
                    group, link, pose, start_joints=self._ctx(start, arm),
                    velocity_scaling=self.lin_velocity_scaling,
                    acceleration_scaling=self.lin_velocity_scaling)
            except MoveItError:
                pass
            # Near a wrist singularity a straight line can exceed a joint's velocity /
            # acceleration limit at the default scaling: retry slower before giving up.
            scaling = self.lin_velocity_scaling
            for attempt in range(2):
                try:
                    return self.moveit.plan_pose(
                        group, link, pose, 'pilz_industrial_motion_planner', 'LIN',
                        start_joints=self._ctx(start, arm), velocity_scaling=scaling,
                        acceleration_scaling=scaling)[0]
                except MoveItError:
                    if attempt == 1:
                        raise
                    scaling /= 2.0

        def run(trajectory, replan):
            display.append(trajectory)
            if not execute:
                return trajectory
            try:
                self.moveit.execute_trajectory(trajectory, self.cancel_event)
            except MoveItError as exc:
                if self.cancel_event.is_set():
                    raise
                self.get_logger().warn(f'{label}: {exc}; re-planning from the current state')
                trajectory = replan()
                self.moveit.execute_trajectory(trajectory, self.cancel_event)
            return trajectory

        # 1) Approach: above the object (nearest arm configuration, PTP) + straight down (LIN)
        #    + straight up (LIN, checked now without the object, re-planned with it later).
        step('plan approach')
        pre_xyz = (x, y, g.pregrasp_z)

        def grasp_points(yaw_c, tilt_c):
            # (grasp, pregrasp) eef positions; vertical: straight above the grasp point.
            if not tilt_c:
                return (x, y, z), pre_xyz
            eef, pre = tilted_grasp(g, yaw_c, tilt_c)
            return tuple(eef), tuple(pre)

        def plan_approach(tilt):
            tries = [(yaw, True) for yaw in g.yaw_candidates]
            while tries:
                yaw_try, flip = tries.pop(0)
                try:
                    t_pre, start_state, yaw = self._move_free(
                        arm, lambda c: grasp_points(c, tilt)[1], [yaw_try], None, label,
                        flip=flip, tilt=tilt)
                    q = eef_quaternion(yaw, tilt)
                    grasp_xyz = grasp_points(yaw, tilt)[0]
                    # The object rises with the eef: same rise as the vertical grasp.
                    up_xyz = (grasp_xyz[0], grasp_xyz[1], grasp_xyz[2] + lift_z - z)
                    down = pose_stamped(frame, grasp_xyz, q)
                    up = pose_stamped(frame, up_xyz, q)
                    t_down = lin(down, last_joint_state(t_pre))
                    lin(up, last_joint_state(t_down))
                    return yaw, tilt, grasp_xyz, down, up, t_pre, t_down, start_state
                except MoveItError as exc:
                    self.get_logger().warn(
                        f'{label}: yaw {math.degrees(yaw_try):.0f} deg'
                        f'{f", tilt {math.degrees(tilt):.0f} deg" if tilt else ""}: {exc}')
                    if flip:
                        # Same grasp with the wrist turned 180 deg (other arm configuration).
                        tries.insert(0, (wrap_angle(yaw_try + math.pi), False))
            return None

        # Try at the current lift height first, then lower ones (the camera looks from the
        # initial height; far objects are only reachable with the lift lowered). A vertical
        # grasp at every lift height first; then the gripper leaned about its closing axis
        # (some box orientations / far spots have no vertical IK solution at all).
        home_lift = self._current_lift()
        chosen, pick_lift = None, home_lift
        others = sorted((v for v in self.lift_candidates if abs(v - home_lift) > 0.005),
                        key=lambda v: abs(v - home_lift))
        for tilt in [0.0] + list(item.get('tilts', [])):
            if tilt:
                self.get_logger().info(f'{label}: trying the grasp tilted '
                                       f'{math.degrees(tilt):.0f} deg')
            for lift in [home_lift] + others:
                self._lift_override = None if lift == home_lift else lift
                if lift != home_lift:
                    self.get_logger().info(f'{label}: trying with the lift at {lift:.3f}')
                chosen = plan_approach(tilt)
                if chosen is not None:
                    pick_lift = lift
                    break
            if chosen is not None:
                break
        if chosen is None:
            self._lift_override = None
            raise NotReachable('no reachable collision-free top-down grasp at any lift height')
        yaw, tilt, grasp_xyz, down, up, t_pre, t_down, start_state = chosen
        pre_xyz = grasp_points(yaw, tilt)[1]
        z_grasp = grasp_xyz[2]
        item['grasp_tilt'], item['grasp_xyz'] = tilt, grasp_xyz
        self.get_logger().info(
            f'{label}: grasp yaw {math.degrees(yaw):.0f} deg'
            f'{f", tilted {math.degrees(tilt):.0f} deg" if tilt else ""}, lift {pick_lift:.3f}')

        if pick_lift != home_lift:
            step(f'move the lift to {pick_lift:.3f}')
            t_lift, lift_start = self._move_lift(pick_lift, None, label)
            start_state = lift_start
            if execute:
                self._lift_override = None   # planning-ahead lift
                run(t_lift, lambda: self._move_lift(pick_lift, None, label)[0])
                # The approach was planned for this lift height from the current arm pose.
            else:
                display.append(t_lift)

        step('open gripper')
        if execute and not self._move_gripper(self.gripper_open_position, arm=arm):
            raise MoveItError('gripper open failed')
        step('move above object')
        t_pre = run(t_pre, lambda: self._move_free(arm, pre_xyz, [yaw], None, label,
                                                   flip=False, tilt=tilt)[0])
        step('descend')
        t_down = run(t_down, lambda: lin(down, None))

        step('close gripper')
        if execute and not self._move_gripper(gripper_closed, arm=arm):
            raise MoveItError('gripper close failed')
        self._attach_object(item, object_id, arm, yaw, floor_z)

        step('lift out of the tote')
        last = None if execute else last_joint_state(t_down)
        try:
            planned_up = lin(up, last)
            reattach = False
        except MoveItError as exc:
            # Never stay stuck in the tote holding the object: if its model blocks the straight
            # lift (model overlapping the tote / a neighbour), lift with the gripper alone
            # collision-checked and attach the model again once it is out.
            self.get_logger().warn(f'{label}: lift with the object model blocked ({exc}); '
                                   'lifting with the gripper only')
            self.moveit.detach_and_remove(object_id, link)
            item['attached'] = False
            planned_up = lin(up, last)
            reattach = True
        t_up = run(planned_up, lambda: lin(up, None))
        if reattach:
            self._attach_object(item, object_id, arm, yaw, floor_z)

        # 2) Place outside the tote: hover (nearest configuration) and check that the straight
        #    lowering works from there; otherwise use the wrist-turned configuration.
        step('move to place hover')
        # Never put the object down lower than the height it was picked at (eef z).
        lowered_xyz = list(cfg.place_hover_xyz)
        lowered_xyz[2] = max(lowered_xyz[2] - cfg.place_lower_distance, z_grasp)
        hover_xyz = list(cfg.place_hover_xyz)
        # Carry the object out at the lift height (it cleared the rim and the neighbours there)
        # and only go down at the place: a lower hover dipped it while crossing the wall.
        hover_xyz[2] = max(hover_xyz[2], lowered_xyz[2] + 0.03, lift_z)
        self.get_logger().info(f'{label}: place hover z={hover_xyz[2]:.3f}, release at '
                               f'z={lowered_xyz[2]:.3f} (picked at z={z_grasp:.3f})')
        start = None if execute else last_joint_state(t_up)
        place_tries = [(math.radians(cfg.place_yaw_deg), True)]
        planned = None
        while place_tries and planned is None:
            yaw_try, flip = place_tries.pop(0)
            try:
                # Same tilt as the grasp: the held object stays upright.
                planned, _, place_yaw = self._move_free(arm, hover_xyz, [yaw_try],
                                                        start, label, flip=flip, tilt=tilt)
                lin(pose_stamped(frame, lowered_xyz, eef_quaternion(place_yaw, tilt)),
                    last_joint_state(planned))
            except MoveItError as exc:
                planned = None
                self.get_logger().warn(f'{label}: place yaw {math.degrees(yaw_try):.0f}: {exc}')
                if flip:
                    place_tries.insert(0, (wrap_angle(yaw_try + math.pi), False))
        if planned is None:
            raise MoveItError('place pose not reachable with a straight lowering')
        t_hover = run(planned, lambda: self._move_free(arm, hover_xyz, [place_yaw],
                                                       None, label, flip=False, tilt=tilt)[0])
        place_q = eef_quaternion(place_yaw, tilt)
        hover = pose_stamped(frame, hover_xyz, place_q)
        lowered = pose_stamped(frame, lowered_xyz, place_q)
        step('lower to place')
        last = None if execute else last_joint_state(t_hover)
        t_lower = run(lin(lowered, last), lambda: lin(lowered, None))
        step('release')
        if execute and not self._move_gripper(self.gripper_open_position, arm=arm):
            raise MoveItError('gripper open failed')
        self.moveit.detach_and_remove(object_id, link)
        item['attached'] = False
        step('back to place hover')
        last = None if execute else last_joint_state(t_lower)
        t_back = run(lin(hover, last), lambda: lin(hover, None))

        step('return to ready')
        last = None if execute else last_joint_state(t_back)
        t_ready = run(self._move_joints(arm, cfg.ready_joints, last, label),
                      lambda: self._move_joints(arm, cfg.ready_joints, None, label))

        if pick_lift != home_lift and self.return_lift:
            step(f'raise the lift back to {home_lift:.3f}')
            start = None if execute else self._ctx(last_joint_state(t_ready), arm)
            self._lift_override = None
            run(self._move_lift(home_lift, start, label)[0],
                lambda: self._move_lift(home_lift, None, label)[0])
        self._lift_override = None

        msg = DisplayTrajectory()
        msg.trajectory_start = start_state
        msg.trajectory = display
        self.display_pub.publish(msg)
        self.get_logger().info(f'{label}: done ({len(display)} trajectories)')

    def _attach_object(self, item, object_id, arm, yaw, floor_z):
        # Attach the held object to the gripper as an UPRIGHT box (objects stand in the tote; the
        # 10-15 deg tilt CenterPose reports is noise and tilted corners poked into the tote
        # floor). The model is trimmed so it does not start in contact with the floor / walls /
        # neighbours (a touching start state makes every plan fail): bottom 1 cm above the
        # floor, 1 cm off each side.
        g = item['grasp']
        size = np.array(item['size'], dtype=float)
        rotation = np.asarray(item['rotation'], dtype=float)
        up = g.up_axis
        horizontal = [k for k in range(3) if k != up]
        axis = rotation[:2, horizontal[0]]
        obj_yaw = math.atan2(axis[1], axis[0]) if np.linalg.norm(axis) > 1e-6 else 0.0
        c, s = math.cos(obj_yaw), math.sin(obj_yaw)
        upright = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        bottom = max(g.bottom_z, floor_z + 0.01)
        top = g.top_z
        dims = np.array([max(0.01, size[horizontal[0]] - 0.01),
                         max(0.01, size[horizontal[1]] - 0.01),
                         max(0.01, top - bottom)])
        center = np.array(item['center'], dtype=float)
        center[2] = (top + bottom) / 2
        rel = object_in_eef(g, yaw, center, upright, item.get('grasp_tilt', 0.0),
                            item.get('grasp_xyz'))
        self.moveit.attach_box(object_id, self._eef(arm), rel[:3, 3], dims,
                               rotation_to_quaternion(rel[:3, :3]), self._GRIPPER_LINKS[arm])
        item['attached'] = True

    def _move_gripper(self, target, arm='left'):
        client = self.gripper_clients[arm]
        if not client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error(f'{client._action_name} not available')
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [self._ARM_WIRING[arm]['gripper_joint']]
        seconds = self.gripper_duration
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[float(target)],
            time_from_start=Duration(sec=int(seconds), nanosec=int(seconds % 1.0 * 1e9)))]
        self.get_logger().info(
            f'Gripper {goal.trajectory.joint_names[0]} -> {float(target):.3f}')
        try:
            handle = self.moveit._wait(client.send_goal_async(goal), 'gripper goal')
            if not handle.accepted:
                self.get_logger().error('gripper goal rejected')
                return False
            result = self.moveit._wait(handle.get_result_async(), 'gripper',
                                       timeout=seconds + 5.0, cancel_event=self.cancel_event)
        except MoveItError as exc:
            self.get_logger().error(str(exc))
            return False
        if result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error(f'gripper failed: {result.result.error_string}')
            return False
        return self._cancelable_sleep(self.gripper_settle_time)

    # --- Obstacle cloud for the octomap ---
    def _set_cloud_exclusion(self, items, padding=0.03):
        boxes = [(item['center'], item['rotation'], item['size'] / 2 + padding) for item in items]
        with self._exclude_lock:
            self._exclude_boxes = boxes

    def _cloud_callback(self, msg):
        now = time.monotonic()
        if now - self._last_cloud_time < self.cloud_period:
            return
        self._last_cloud_time = now
        try:
            tf = self.tf_buffer.lookup_transform(
                self.target_frame, msg.header.frame_id, rclpy.time.Time())
        except TransformException as exc:
            self.get_logger().warn(f'obstacle cloud TF: {exc}', throttle_duration_sec=5.0)
            return
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if pts.size == 0:
            return
        r = tf.transform.rotation
        tr = tf.transform.translation
        pts = pts.astype(np.float64) @ quaternion_to_rotation([r.x, r.y, r.z, r.w]).T
        pts += np.array([tr.x, tr.y, tr.z])
        with self._exclude_lock:
            boxes = list(self._exclude_boxes)
        keep = np.ones(len(pts), dtype=bool)
        for center, rotation, half in boxes:
            local = (pts - center) @ rotation
            keep &= ~np.all(np.abs(local) <= half, axis=1)
        header = msg.header
        header.frame_id = self.target_frame
        self.cloud_pub.publish(
            point_cloud2.create_cloud_xyz32(header, pts[keep].astype(np.float32)))


def main(args=None):
    rclpy.init(args=args)
    node = BinPickNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
