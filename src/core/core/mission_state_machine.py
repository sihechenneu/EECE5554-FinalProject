#!/usr/bin/env python3
"""Mission orchestration.

PickUp goals use a fixed point in ``px100/base_link`` (same defaults as
``scripts/standalone_pickup.py``). Vision/map data is only used to navigate and
align the robot; the arm IK target is not taken from vision.
"""
import rclpy
import rclpy.time
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration

import tf2_ros
from tf2_geometry_msgs import do_transform_point

from std_msgs.msg import Bool
from sensor_msgs.msg import BatteryState
from vision_msgs.msg import Detection3DArray
from geometry_msgs.msg import PoseStamped, Point, PointStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.msg import SpeedLimit
from irobot_create_msgs.action import Dock, Undock
from irobot_create_msgs.msg import DockStatus
from core_interfaces.action import PickUp
import random

from enum import Enum
import math
import numpy as np
import time

class MainState(Enum):
    UNDOCK = 0
    EXPLORE = 1
    NAV_APPROACH = 2
    VISUAL_SERVO = 3
    PICK_UP = 4
    DEPOSIT = 5
    DOCK = 6
    CHARGING = 7
    PATROL = 8

class DetectionFilter:
    def __init__(self, time_window=1.0, required_hits=5, max_variance=0.05):
        self.time_window = time_window
        self.required_hits = required_hits
        self.max_variance = max_variance
        self.detections = [] # list of (timestamp, x, y, z)

    def add_detection(self, current_time, x, y, z):
        self.detections.append((current_time, x, y, z))
        # Remove old ones
        self.detections = [d for d in self.detections if current_time - d[0] <= self.time_window]

    def get_stable_target(self):
        if len(self.detections) < self.required_hits:
            return None
            
        pts = np.array([[d[1], d[2], d[3]] for d in self.detections])
        var = np.var(pts, axis=0)
        if np.any(var > self.max_variance):
            return None
            
        # Return mean position
        mean_pt = np.mean(pts, axis=0)
        return mean_pt

class MissionStateMachine(Node):
    def __init__(self):
        super().__init__('mission_state_machine')
        
        self.state = MainState.UNDOCK
        
        self.declare_parameter('demo_mode', False)
        self.declare_parameter('demo_x_min', 0.5)
        self.declare_parameter('demo_x_max', 3.0)
        self.declare_parameter('demo_y_min', 0.0)
        self.declare_parameter('demo_y_max', 3.0)
        
        # Parameters
        self.declare_parameter('deposit_x', 0.0)
        self.declare_parameter('deposit_y', 0.0)
        self.declare_parameter('low_battery_threshold', 0.15)
        self.declare_parameter('recharge_threshold', 0.90)
        self.declare_parameter('approach_distance', 0.3) # 30cm away from target
        self.declare_parameter('approach_slow_distance', 0.50)
        self.declare_parameter('approach_slow_speed', 0.05)    # 10 cm/s when close
        self.declare_parameter('approach_goal_search_radius_m', 0.9)
        self.declare_parameter('approach_goal_clearance_cells', 1)
        self.declare_parameter('nav_approach_abort_limit', 2)
        # Pickup zone: bbox center must be in this region of the NN input
        # frame (320x320) to trigger pickup.  Lower-right = arm's reach zone.
        self.declare_parameter('pickup_bbox_x_min', 230.0)  # right side of 320-wide frame (~84%)
        self.declare_parameter('pickup_bbox_y_min', 270.0)  # lower part of 320-tall frame (~89%)
        self.declare_parameter('max_object_size', 0.15)     # max 3D bbox dimension (m) — PincherX 100 gripper limit
        # PickUp: fixed grasp target in arm base frame (matches standalone_pickup defaults).
        self.declare_parameter('pickup_target_frame', 'px100/base_link')
        self.declare_parameter('pickup_target_x', 0.18)
        self.declare_parameter('pickup_target_y', 0.07)
        self.declare_parameter('pickup_target_z', -0.11)
        self.declare_parameter('pickup_goal_response_timeout_sec', 8.0)
        self.declare_parameter('pickup_result_timeout_sec', 120.0)
        # Patrol / approach snaps: Nav2 global costmap includes depth (e.g. glass); SLAM /map does not.
        self.declare_parameter('patrol_use_nav2_costmap', True)
        self.declare_parameter('patrol_costmap_topic', '/global_costmap/costmap')
        self.declare_parameter('patrol_max_cost', 25)
        self.declare_parameter('patrol_erosion_iterations', 5)
        self.declare_parameter('nav_goal_snap_use_nav2_costmap', True)
        self.declare_parameter('nav_goal_snap_max_cost', 25)
        # Cancel NavigateToPose when the published global plan leaves the Nav2 global costmap grid.
        self.declare_parameter('cancel_nav_if_plan_leaves_costmap', True)
        self.declare_parameter('global_plan_topic', '/plan')
        self.declare_parameter('bad_plan_cancel_cooldown_sec', 1.0)
        self.declare_parameter('global_plan_check_max_poses', 200)
        # If the first segment of /plan goes into the rear half-plane (diff-drive "backward"),
        # cancel nav, Spin to face that segment, then resend the same NavigateToPose goal.
        # Default off: easy to spin forever if /plan keeps updating or goals are reissued with
        # jitter; use coarse goal signature + grace period when enabling.
        self.declare_parameter('spin_if_plan_goes_backward', False)
        self.declare_parameter('backward_path_lookahead_m', 0.35)
        self.declare_parameter('backward_path_dot_max', 0.0)
        self.declare_parameter('backward_path_spin_cooldown_sec', 3.0)
        self.declare_parameter('backward_path_max_spins', 2)
        self.declare_parameter('backward_path_grace_after_spin_sec', 8.0)
        # Throttled INFO on /plan: forward dot, costmap leave, spin flags (0 = off).
        self.declare_parameter('mission_plan_diag_period_sec', 2.0)

        # Filter
        self.filter = DetectionFilter(time_window=2.0, required_hits=8, max_variance=0.05)
        
        # Callbacks
        self.cb_group = MutuallyExclusiveCallbackGroup()
        
        # Dock status tracking
        self.is_docked = None  # None = unknown, True/False from /dock_status

        # Subscriptions
        self.create_subscription(DockStatus, '/dock_status', self.dock_status_cb, 10, callback_group=self.cb_group)
        self.create_subscription(Detection3DArray, '/oakd/nn/spatial_detections', self.yolo_cb, 10, callback_group=self.cb_group)
        self.create_subscription(BatteryState, '/battery_state', self.battery_cb, 10, callback_group=self.cb_group)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10, callback_group=self.cb_group)
        self._nav_costmap_msg = None
        self.create_subscription(
            OccupancyGrid,
            self.get_parameter('patrol_costmap_topic').value,
            self._nav_costmap_cb,
            10,
            callback_group=self.cb_group,
        )
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10, callback_group=self.cb_group)
        self._last_bad_plan_cancel_time = 0.0
        self._last_backward_path_spin_time = 0.0
        self._nav_spin_retry_count = 0
        self._nav_replan_context = None  # (NavigateToPose.Goal, MainState, MainState)
        self._nav_canceled_for_backward_spin = False
        self._pending_backward_spin_yaw = 0.0
        self._replan_spin_pending = False
        self._last_nav_goal_sig_for_spin = None
        self._backward_spin_grace_until = 0.0
        self._last_nav_plan_diag_time = 0.0
        self._pickup_goal_sent_at = 0.0
        self._pickup_goal_accepted_at = 0.0
        self._pickup_result_pending = False
        self.create_subscription(
            Path,
            self.get_parameter('global_plan_topic').value,
            self._global_plan_cb,
            10,
            callback_group=self.cb_group,
        )

        # Publishers
        self.explore_pub = self.create_publisher(Bool, '/explore/resume', 1)
        self.speed_limit_pub = self.create_publisher(SpeedLimit, '/speed_limit', 1)
        self.cmd_vel_pub = self.create_publisher(TwistStamped, '/cmd_vel', 1)
        
        # Action Clients
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb_group)
        self.pickup_client = ActionClient(self, PickUp, 'pickup_trash', callback_group=self.cb_group)
        self.undock_client = ActionClient(self, Undock, 'undock', callback_group=self.cb_group)
        self.dock_client = ActionClient(self, Dock, 'dock', callback_group=self.cb_group)
        self.spin_client = ActionClient(self, Spin, 'spin', callback_group=self.cb_group)

        # TF listener — used to guard nav goals until map->base_link is fresh
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # State variables
        self.target_position = None
        self.action_in_progress = False
        self.low_battery_triggered = False
        self._detection_count = 0    # total detections received (any state)
        self._explore_tick = 0       # ticks in EXPLORE state for heartbeat
        self._nav_goal_handle = None # active nav goal (for cancellation)
        self._approach_stale_count = 0  # consecutive approach ticks without progress
        self._approach_last_dist = None
        self._nav_approach_abort_count = 0
        
        self.map_data = None
        self.last_pose = None
        self.last_move_time = time.time()
        self._nav_reject_backoff_until = 0.0  # throttle retries on goal rejection
        self._servo_fail_count = 0  # consecutive VISUAL_SERVO timeouts without progress
        self._servo_fail_limit = 3  # after this many, give up on target

        # Timer loop for state machine management
        self.timer = self.create_timer(1.0, self.state_machine_loop)
        self.get_logger().info('Mission State Machine initialized. State: UNDOCK')
        self.get_logger().info('  Subscribed to /oakd/nn/spatial_detections for trash detection')
        self.get_logger().info('  Publishing /explore/resume to control frontier explorer')
        self.get_logger().info('  Using navigate_to_pose action for movement')
        
    def dock_status_cb(self, msg):
        self.is_docked = msg.is_docked

    def _transform_to_map(self, x, y, z, header):
        """Transform a point from detection frame to map frame via TF."""
        pt = PointStamped()
        pt.header = header
        pt.point.x = float(x)
        pt.point.y = float(y)
        pt.point.z = float(z)
        try:
            # Look up immediate transform with 0.0s timeout to prevent single-executor lockup
            tf = self.tf_buffer.lookup_transform(
                'map', header.frame_id, rclpy.time.Time(), Duration(seconds=0.0)
            )
            pt_map = do_transform_point(pt, tf)
            return pt_map.point.x, pt_map.point.y, pt_map.point.z
        except Exception as e:
            self.get_logger().warn(f'TF lookup failed ({header.frame_id}→map): {e}')
            return None

    def yolo_cb(self, msg):
        n = len(msg.detections)
        if n > 0:
            self._detection_count += n
            self.get_logger().debug(
                f'Received {n} detection(s) (total: {self._detection_count})'
            )

        if self.state == MainState.VISUAL_SERVO:
            best_det = None
            best_score = -1
            for det in msg.detections:
                if det.results and det.results[0].hypothesis.score > 0.5:
                    if det.results[0].hypothesis.score > best_score:
                        best_score = det.results[0].hypothesis.score
                        best_det = det
            
            if best_det is not None:
                self._last_servo_time = time.time()
                self._servo_fail_count = 0
                cx = best_det.bbox.center.position.x
                cy = best_det.bbox.center.position.y
                target_x = self.get_parameter('pickup_bbox_x_min').value + 10.0
                target_y = self.get_parameter('pickup_bbox_y_min').value + 10.0
                
                err_x = target_x - cx
                err_y = target_y - cy
                
                if cx >= target_x - 10 and cy >= target_y - 10:
                    self.get_logger().info('Object directly in target pickup zone! Stopping and picking up.')
                    stop_msg = TwistStamped()
                    stop_msg.header.stamp = self.get_clock().now().to_msg()
                    stop_msg.header.frame_id = 'base_link'
                    self.cmd_vel_pub.publish(stop_msg)
                    self.transition_to(MainState.PICK_UP)
                    return
                
                # Proportional logic for Twist
                kp_linear = 0.001
                kp_angular = 0.003
                v_lin = err_y * kp_linear
                v_ang = err_x * kp_angular
                
                v_lin = max(-0.01, min(0.04, v_lin)) # limit negative vel to prevent shaking
                v_ang = max(-0.1, min(0.1, v_ang))
                twist_msg = TwistStamped()
                twist_msg.header.stamp = self.get_clock().now().to_msg()
                twist_msg.header.frame_id = 'base_link'
                twist_msg.twist.linear.x = v_lin
                twist_msg.twist.angular.z = v_ang
                self.cmd_vel_pub.publish(twist_msg)
            else:
                # Blindly back up: if the camera lost the object because it got too close,
                # slowly reversing might bring it back into the bottom of the frame.
                twist_msg = TwistStamped()
                twist_msg.header.stamp = self.get_clock().now().to_msg()
                twist_msg.header.frame_id = 'base_link'
                twist_msg.twist.linear.x = -0.02
                self.cmd_vel_pub.publish(twist_msg)
            return

        if self.state not in (MainState.EXPLORE, MainState.PATROL):
            return

        for det in msg.detections:
            if det.results:
                score = det.results[0].hypothesis.score
                cls = det.results[0].hypothesis.class_id
                if score > 0.5:
                    cam_x = det.results[0].pose.pose.position.x
                    cam_y = det.results[0].pose.pose.position.y
                    cam_z = det.results[0].pose.pose.position.z

                    # Estimate real-world object size from pixel bbox + depth
                    # bbox.size is in pixels (NN input frame); convert via depth and FOV
                    # OAK-D HFOV ~69°, preview 640px → meters_per_pixel = 2*depth*tan(hfov/2)/width
                    if cam_z > 0.01:
                        m_per_px = 2.0 * cam_z * math.tan(math.radians(69.0 / 2.0)) / 640.0
                        real_w = det.bbox.size.x * m_per_px
                        real_h = det.bbox.size.y * m_per_px
                        max_allowed = self.get_parameter('max_object_size').value
                        if max(real_w, real_h) > max_allowed:
                            self.get_logger().info(
                                f'Skipping oversized object: class="{cls}" '
                                f'est_size=({real_w:.2f}, {real_h:.2f})m > limit={max_allowed:.2f}m'
                            )
                            continue

                    # Transform detection from camera frame to map frame
                    map_pt = self._transform_to_map(cam_x, cam_y, cam_z, msg.header)
                    if map_pt is None:
                        continue
                    mx, my, mz = map_pt

                    self.get_logger().info(
                        f'Detection: class="{cls}" score={score:.2f} '
                        f'cam=({cam_x:.2f}, {cam_y:.2f}, {cam_z:.2f}) '
                        f'map=({mx:.2f}, {my:.2f}, {mz:.2f})'
                    )
                    self.filter.add_detection(time.time(), mx, my, mz)
                    stable_pos = self.filter.get_stable_target()

                    if stable_pos is not None:
                        self.get_logger().info(
                            f'Target locked at map ({stable_pos[0]:.2f}, '
                            f'{stable_pos[1]:.2f}, {stable_pos[2]:.2f}) — '
                            f'switching to NAV_APPROACH'
                        )
                        self.target_position = stable_pos
                        self._servo_fail_count = 0
                        self.transition_to(MainState.NAV_APPROACH)
                        break
                        
    def battery_cb(self, msg):
        if msg.percentage <= 0.0:
            return
        low_threshold = self.get_parameter('low_battery_threshold').value
        recharge_threshold = self.get_parameter('recharge_threshold').value

        if msg.percentage < low_threshold and not self.low_battery_triggered:
            self.get_logger().warn(
                f'Low battery ({msg.percentage*100:.0f}%)! Initiating return to dock.'
            )
            self.low_battery_triggered = True
            self.transition_to(MainState.DOCK)

        elif self.state == MainState.CHARGING and msg.percentage >= recharge_threshold:
            self.get_logger().info(
                f'Battery recharged ({msg.percentage*100:.0f}%). Resuming mission.'
            )
            self.low_battery_triggered = False
            self.transition_to(MainState.UNDOCK)
            
    def map_cb(self, msg):
        self.map_data = msg

    def _nav_costmap_cb(self, msg):
        self._nav_costmap_msg = msg

    def _world_xy_to_costmap_cell(self, occ, wx, wy):
        """Map world coordinates to global costmap cell indices (matches nav2_costmap_2d::Costmap2D::worldToMap)."""
        info = occ.info
        res = info.resolution
        if res <= 0.0:
            return None
        ox = info.origin.position.x
        oy = info.origin.position.y
        mx = int((wx - ox) / res)
        my = int((wy - oy) / res)
        return mx, my

    def _path_leaves_nav_costmap(self, path_msg, occ):
        """True if any sampled pose maps outside the global costmap grid."""
        if not path_msg.poses:
            return False
        poses = path_msg.poses
        n = len(poses)
        max_check = int(self.get_parameter('global_plan_check_max_poses').value)
        if max_check <= 0:
            max_check = 200
        step = max(1, (n + max_check - 1) // max_check)
        indices = list(range(0, n, step))
        if indices[-1] != n - 1:
            indices.append(n - 1)

        src_frame = path_msg.header.frame_id
        dst_frame = occ.header.frame_id
        stamp = path_msg.header.stamp

        for i in indices:
            pose = poses[i]
            x = pose.pose.position.x
            y = pose.pose.position.y
            ph = pose.header.frame_id
            frame = ph if ph else src_frame
            if frame != dst_frame:
                pt = PointStamped()
                pt.header.frame_id = frame
                pt.header.stamp = stamp if stamp.sec or stamp.nanosec else self.get_clock().now().to_msg()
                pt.point.x = float(x)
                pt.point.y = float(y)
                pt.point.z = float(pose.pose.position.z)
                try:
                    tf = self.tf_buffer.lookup_transform(
                        dst_frame, frame, rclpy.time.Time(), Duration(seconds=0.0)
                    )
                    pt = do_transform_point(pt, tf)
                    x, y = pt.point.x, pt.point.y
                except Exception:
                    return False

            cell = self._world_xy_to_costmap_cell(occ, x, y)
            if cell is None:
                return False
            mx, my = cell
            if mx < 0 or my < 0 or mx >= occ.info.width or my >= occ.info.height:
                return True
        return False

    @staticmethod
    def _yaw_from_quat(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    @staticmethod
    def _wrap_angle_pi(a):
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    @staticmethod
    def _nav_goal_pose_signature(goal_msg):
        """Coarse map pose so per-tick NAV_APPROACH snap jitter does not reset spin limits."""
        p = goal_msg.pose.pose.position
        return (round(float(p.x), 1), round(float(p.y), 1))

    def _path_pose_xy_in_map(self, pose, path_header):
        """Return pose x,y in map frame."""
        src_frame = pose.header.frame_id if pose.header.frame_id else path_header.frame_id
        x = float(pose.pose.position.x)
        y = float(pose.pose.position.y)
        if src_frame == 'map':
            return x, y
        pt = PointStamped()
        pt.header.frame_id = src_frame
        st = path_header.stamp
        pt.header.stamp = st if st.sec or st.nanosec else self.get_clock().now().to_msg()
        pt.point.x = x
        pt.point.y = y
        pt.point.z = float(pose.pose.position.z)
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', src_frame, rclpy.time.Time(), Duration(seconds=0.0)
            )
            pt = do_transform_point(pt, tf)
            return pt.point.x, pt.point.y
        except Exception:
            return None

    def _plan_lookahead_metrics(self, path_msg):
        """(forward_dot, spin_delta_or_None, dist_to_lookahead_m_or_None). (None,None,None) if unavailable."""
        if len(path_msg.poses) < 1:
            return (None, None, None)
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(), Duration(seconds=0.0)
            )
        except Exception:
            return (None, None, None)
        rx = tf.transform.translation.x
        ry = tf.transform.translation.y
        ryaw = self._yaw_from_quat(tf.transform.rotation)

        lookahead = float(self.get_parameter('backward_path_lookahead_m').value)
        tx, ty = None, None
        last_xy = None
        for ps in path_msg.poses:
            xy = self._path_pose_xy_in_map(ps, path_msg.header)
            if xy is None:
                return (None, None, None)
            px, py = xy
            last_xy = (px, py)
            if math.hypot(px - rx, py - ry) >= lookahead:
                tx, ty = px, py
                break
        if tx is None and last_xy is not None:
            tx, ty = last_xy

        vx = tx - rx
        vy = ty - ry
        dist = math.hypot(vx, vy)
        if dist < 0.05:
            return (None, None, None)
        vx /= dist
        vy /= dist
        fx = math.cos(ryaw)
        fy = math.sin(ryaw)
        dot = vx * fx + vy * fy
        dot_max = float(self.get_parameter('backward_path_dot_max').value)
        if dot >= dot_max:
            return (dot, None, dist)

        path_bearing = math.atan2(vy, vx)
        delta = self._wrap_angle_pi(path_bearing - ryaw)
        return (dot, delta, dist)

    def _backward_path_spin_delta(self, path_msg):
        """If initial /plan segment lies in rear half-plane, return wrapped spin yaw (rad); else None."""
        _dot, delta, _dist = self._plan_lookahead_metrics(path_msg)
        return delta

    def _global_plan_cb(self, msg):
        occ = self._nav_costmap_msg
        diag_period = float(self.get_parameter('mission_plan_diag_period_sec').value)
        if diag_period > 0.0 and msg.poses:
            now = time.time()
            if now - self._last_nav_plan_diag_time >= diag_period:
                self._last_nav_plan_diag_time = now
                dot, dlt, dst = self._plan_lookahead_metrics(msg)
                leaves = None
                if occ is not None and self._nav_goal_handle is not None:
                    leaves = self._path_leaves_nav_costmap(msg, occ)
                dot_s = f'{dot:.3f}' if dot is not None else 'n/a'
                dst_s = f'{dst:.2f}' if dst is not None else 'n/a'
                dlt_s = f'{dlt:.3f}' if dlt is not None else 'n/a'
                self.get_logger().info(
                    f'[nav_plan] mission_nav_active={self._nav_goal_handle is not None} '
                    f'state={self.state.name} action_in_progress={self.action_in_progress} '
                    f'poses={len(msg.poses)} lookahead_dot={dot_s} dist_m={dst_s} '
                    f'spin_delta_rad={dlt_s} plan_leaves_costmap={leaves} '
                    f'spin_retries={self._nav_spin_retry_count} '
                    f'in_backward_grace={now < self._backward_spin_grace_until}'
                )

        if self._nav_goal_handle is None or not msg.poses:
            return

        if self.get_parameter('cancel_nav_if_plan_leaves_costmap').value:
            if occ is not None and self._path_leaves_nav_costmap(msg, occ):
                now = time.time()
                cooldown = float(self.get_parameter('bad_plan_cancel_cooldown_sec').value)
                if now - self._last_bad_plan_cancel_time >= cooldown:
                    self._last_bad_plan_cancel_time = now
                    self.get_logger().warn(
                        'Global plan leaves Nav2 global costmap grid — canceling NavigateToPose goal.'
                    )
                    self._nav_goal_handle.cancel_goal_async()
                    self._nav_goal_handle = None
                    self.action_in_progress = False
                return

        if not self.get_parameter('spin_if_plan_goes_backward').value:
            return
        if self._nav_replan_context is None:
            return
        now = time.time()
        if now < self._backward_spin_grace_until:
            return
        max_spins = max(1, int(self.get_parameter('backward_path_max_spins').value))
        if self._nav_spin_retry_count >= max_spins:
            return
        if now - self._last_backward_path_spin_time < float(
                self.get_parameter('backward_path_spin_cooldown_sec').value):
            return

        delta = self._backward_path_spin_delta(msg)
        if delta is None:
            return

        self._nav_spin_retry_count += 1
        self._last_backward_path_spin_time = now
        self._nav_canceled_for_backward_spin = True
        self._pending_backward_spin_yaw = delta
        self.get_logger().warn(
            f'Global plan initial segment is backward (dot vs heading) — canceling nav, '
            f'Spin {delta:.2f} rad, then replan.'
        )
        self._nav_goal_handle.cancel_goal_async()
        self._nav_goal_handle = None

    def odom_cb(self, msg):
        current_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.last_pose is None:
            self.last_pose = current_pose
            self.last_move_time = time.time()
            return
            
        dist = math.hypot(current_pose[0] - self.last_pose[0], current_pose[1] - self.last_pose[1])
        if dist > 0.2:
            self.last_pose = current_pose
            self.last_move_time = time.time()
            
    def transition_to(self, new_state):
        # Redirect EXPLORE to PATROL in demo mode
        if new_state == MainState.EXPLORE and self.get_parameter('demo_mode').value:
            self.get_logger().info('Demo mode: steering EXPLORE transition to PATROL instead.')
            new_state = MainState.PATROL
            
        old_state = self.state
        self.get_logger().info(f"Transitioning: {old_state.name} -> {new_state.name}")

        # Clear speed limit when leaving NAV_APPROACH
        if old_state == MainState.NAV_APPROACH and new_state != MainState.NAV_APPROACH:
            limit = SpeedLimit()
            limit.speed_limit = 0.0  # 0 = no limit
            limit.percentage = True
            self.speed_limit_pub.publish(limit)

        # Cancel mission nav goal before tearing state (uses old_state for logs).
        self._nav_canceled_for_backward_spin = False
        if self._nav_goal_handle is not None:
             self.get_logger().info(
                 f'Canceling NavigateToPose (state transition {old_state.name} -> {new_state.name}).'
             )
             self._nav_goal_handle.cancel_goal_async()
             self._nav_goal_handle = None

        self.state = new_state
        self.action_in_progress = False
        if new_state != MainState.NAV_APPROACH:
            self._nav_approach_abort_count = 0
        if new_state != MainState.PICK_UP:
            self._pickup_goal_sent_at = 0.0
            self._pickup_goal_accepted_at = 0.0
            self._pickup_result_pending = False
        
        # Initialize servo timeout to now so the watchdog immediately starts monitoring
        if new_state == MainState.VISUAL_SERVO:
            self._last_servo_time = time.time()

        if new_state not in (MainState.EXPLORE, MainState.UNDOCK, MainState.CHARGING):
            # Tell m-explore to pause permanently
            msg = Bool()
            msg.data = False
            self.explore_pub.publish(msg)

    def _begin_post_undock_180_spin(self, log_prefix: str) -> bool:
        """Queue Nav2 Spin by π rad so the robot faces away from the dock. Returns True if sent."""
        if not self.spin_client.wait_for_server(timeout_sec=0.1):
            return False
        self.get_logger().info(
            f'{log_prefix}: Nav2 Spin 180° '
            '(aborts if rotated footprint hits local costmap).'
        )
        self.action_in_progress = True
        goal = Spin.Goal()
        goal.target_yaw = math.pi
        future = self.spin_client.send_goal_async(goal)
        future.add_done_callback(self._spin_goal_response_callback)
        return True
            
    def state_machine_loop(self):
        if self.state == MainState.UNDOCK:
            if not self.action_in_progress:
                # If dock_status says already undocked (e.g. placed manually), spin 180°
                # to face outward. This does NOT apply after a normal Create3 Undock action
                # (which already rotates 180° in firmware).
                if self.is_docked is False:
                    if not self._begin_post_undock_180_spin('Already undocked (dock_status)'):
                        self.get_logger().warn('Spin server not ready — retrying next tick.')
                        self.action_in_progress = False
                    return
                if self.is_docked is None:
                    self.get_logger().warn('Waiting for /dock_status to determine dock state...')
                    return
                if not self.undock_client.wait_for_server(timeout_sec=0.1):
                    self.get_logger().warn('Undock server not ready yet — retrying next tick.')
                    return
                self.action_in_progress = True
                self.get_logger().info('Undocking from charging station...')
                future = self.undock_client.send_goal_async(Undock.Goal())
                future.add_done_callback(self._undock_goal_response_callback)

        elif self.state == MainState.EXPLORE:
            self._explore_tick += 1
            if not self.action_in_progress:
                self.action_in_progress = True
            # Re-publish resume every 5 s so that if explore_node
            # self-stops (no frontiers / all blacklisted) it restarts.
            if self._explore_tick % 5 == 0 or self._explore_tick == 1:
                msg = Bool()
                msg.data = True
                self.explore_pub.publish(msg)
            # Heartbeat every 10 s so the user can verify the node is alive
            if self._explore_tick % 10 == 0:
                self.get_logger().info(
                    f'[EXPLORE] Running — {self._explore_tick} s elapsed, '
                    f'{self._detection_count} detections so far'
                )
            
            # If frontier exploration is physically stuck or finished for 20 seconds, fallback to infinite random PATROL    
            if time.time() - self.last_move_time > 20.0 and self.map_data is not None:
                self.get_logger().warn("Frontier exploration seems exhausted. Taking over with random PATROL fallback!")
                self.transition_to(MainState.PATROL)
                
        elif self.state == MainState.PATROL:
            if time.time() < self._nav_reject_backoff_until:
                return
            if not self.action_in_progress:
                sample = self._patrol_sample_goal_xy()
                if sample is None:
                    return
                gx, gy = sample

                self.action_in_progress = True
                goal_msg = NavigateToPose.Goal()
                goal_msg.pose.header.frame_id = 'map'
                goal_msg.pose.pose.position.x = float(gx)
                goal_msg.pose.pose.position.y = float(gy)
                goal_msg.pose.pose.orientation.w = 1.0

                _src = (
                    'Nav2 global costmap'
                    if self.get_parameter('patrol_use_nav2_costmap').value
                    and self._nav_costmap_msg is not None
                    else 'SLAM /map'
                )
                self.get_logger().info(f'[PATROL] goal ({gx:.2f}, {gy:.2f}) from {_src}')
                if not self.nav_client.wait_for_server(timeout_sec=0.1):
                    self.get_logger().warn("Nav2 server not ready — retrying next tick.")
                    self.action_in_progress = False
                    return
                if not self._tf_map_ready():
                    self.get_logger().warn("TF map->base_link stale — retrying next tick.")
                    self.action_in_progress = False
                    return
                self._send_nav_goal(goal_msg, MainState.PATROL, MainState.PATROL)
                
        elif self.state == MainState.NAV_APPROACH:
            if self.target_position is not None:
                try:
                    tf = self.tf_buffer.lookup_transform(
                        'map', 'base_link', rclpy.time.Time(), Duration(seconds=0.0)
                    )
                    rx = tf.transform.translation.x
                    ry = tf.transform.translation.y
                    dist_to_target = math.hypot(
                        float(self.target_position[0]) - rx,
                        float(self.target_position[1]) - ry)
                    slow_dist = self.get_parameter('approach_slow_distance').value
                    if dist_to_target < slow_dist:
                        limit = SpeedLimit()
                        limit.speed_limit = self.get_parameter('approach_slow_speed').value
                        limit.percentage = False
                        self.speed_limit_pub.publish(limit)
                except Exception:
                    pass

            if time.time() < self._nav_reject_backoff_until:
                return
            if not self.action_in_progress and self.target_position is not None:
                self.action_in_progress = True

                tx, ty = float(self.target_position[0]), float(self.target_position[1])

                try:
                    tf = self.tf_buffer.lookup_transform(
                        'map', 'base_link', rclpy.time.Time(), Duration(seconds=0.0)
                    )
                    rx = tf.transform.translation.x
                    ry = tf.transform.translation.y
                except Exception:
                    self.get_logger().warn("TF map->base_link stale — retrying next tick.")
                    self.action_in_progress = False
                    return

                dx, dy = tx - rx, ty - ry
                dist = math.hypot(dx, dy)

                if self._approach_last_dist is not None:
                    if abs(dist - self._approach_last_dist) < 0.03:
                        self._approach_stale_count += 1
                    else:
                        self._approach_stale_count = 0
                self._approach_last_dist = dist

                if dist < 0.60 or self._approach_stale_count >= 3:
                    self.get_logger().info(f"Within {dist:.2f}m of target (stale={self._approach_stale_count}) — switching to VISUAL_SERVO")
                    self._approach_stale_count = 0
                    self._approach_last_dist = None
                    self.transition_to(MainState.VISUAL_SERVO)
                    return

                yaw = math.atan2(dy, dx)
                offset = 0.10
                gx = tx + offset * math.sin(yaw)
                gy = ty - offset * math.cos(yaw)
                snapped = self._snap_nav_approach_goal(gx, gy)
                if snapped is not None:
                    sx, sy = snapped
                    shift = math.hypot(sx - gx, sy - gy)
                    if shift > 0.03:
                        self.get_logger().info(
                            f'Adjusted NAV_APPROACH goal to safe map cell '
                            f'({gx:.2f}, {gy:.2f}) -> ({sx:.2f}, {sy:.2f})'
                        )
                    gx, gy = sx, sy
                else:
                    self.get_logger().warn(
                        'Could not find a nearby safe cell for NAV_APPROACH goal; using raw goal.'
                    )

                goal_msg = NavigateToPose.Goal()
                goal_msg.pose.header.frame_id = 'map'
                goal_msg.pose.pose.position.x = gx
                goal_msg.pose.pose.position.y = gy
                goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
                goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

                self.get_logger().info(f"Nav approaches target map ({tx:.2f}, {ty:.2f}), dist={dist:.2f}m")
                if not self.nav_client.wait_for_server(timeout_sec=0.1):
                    self.get_logger().warn("Nav2 server not ready — retrying next tick.")
                    self.action_in_progress = False
                    return
                self._send_nav_goal(goal_msg, MainState.NAV_APPROACH, MainState.NAV_APPROACH)

        elif self.state == MainState.VISUAL_SERVO:
            timeout = getattr(self, '_last_servo_time', 0)
            if timeout > 0 and time.time() - timeout > 4.0:
                stop_msg = TwistStamped()
                stop_msg.header.stamp = self.get_clock().now().to_msg()
                stop_msg.header.frame_id = 'base_link'
                self.cmd_vel_pub.publish(stop_msg)

                self._servo_fail_count += 1
                if self._servo_fail_count >= self._servo_fail_limit:
                    now = time.time()
                    recent = [d for d in self.filter.detections
                              if now - d[0] <= self.filter.time_window]
                    if recent:
                        self.get_logger().info(
                            f'Visual servo failed {self._servo_fail_count} times but '
                            f'{len(recent)} recent detection(s) — attempting PICK_UP anyway.'
                        )
                        self._servo_fail_count = 0
                        self.transition_to(MainState.PICK_UP)
                    else:
                        self.get_logger().warn(
                            f'Lost sight of object {self._servo_fail_count} consecutive times '
                            'with no recent detections — giving up, returning to EXPLORE.'
                        )
                        self.target_position = None
                        self.filter.detections.clear()
                        self._servo_fail_count = 0
                        self.transition_to(MainState.EXPLORE)
                else:
                    self.get_logger().warn(
                        f'Lost sight of object for 4s (attempt {self._servo_fail_count}/'
                        f'{self._servo_fail_limit})! Yielding VISUAL_SERVO back to NAV_APPROACH.'
                    )
                    self.transition_to(MainState.NAV_APPROACH)
                
        elif self.state == MainState.PICK_UP:
            if self.action_in_progress:
                now = time.time()
                resp_timeout = float(self.get_parameter('pickup_goal_response_timeout_sec').value)
                res_timeout = float(self.get_parameter('pickup_result_timeout_sec').value)
                if self._pickup_goal_sent_at > 0.0 and self._pickup_goal_accepted_at <= 0.0:
                    if now - self._pickup_goal_sent_at > resp_timeout:
                        self.get_logger().error(
                            f'PickUp action response timed out after {resp_timeout:.1f}s; '
                            'resetting to EXPLORE.'
                        )
                        self.transition_to(MainState.EXPLORE)
                        return
                elif self._pickup_goal_accepted_at > 0.0 and self._pickup_result_pending:
                    if now - self._pickup_goal_accepted_at > res_timeout:
                        self.get_logger().error(
                            f'PickUp action result timed out after {res_timeout:.1f}s; '
                            'resetting to EXPLORE.'
                        )
                        self.transition_to(MainState.EXPLORE)
                        return
            if not self.action_in_progress and self.target_position is not None:
                self.action_in_progress = True
                goal_msg = PickUp.Goal()
                goal_msg.target_position.x = float(
                    self.get_parameter('pickup_target_x').value)
                goal_msg.target_position.y = float(
                    self.get_parameter('pickup_target_y').value)
                goal_msg.target_position.z = float(
                    self.get_parameter('pickup_target_z').value)

                gframe = self.get_parameter('pickup_target_frame').value
                self.get_logger().info(
                    f'Sending PickUp goal (fixed, frame={gframe}): '
                    f'({goal_msg.target_position.x:.3f}, '
                    f'{goal_msg.target_position.y:.3f}, '
                    f'{goal_msg.target_position.z:.3f}) — same as standalone_pickup'
                )
                if not self.pickup_client.wait_for_server(timeout_sec=0.1):
                    self.get_logger().warn("PickUp server not ready — retrying next tick.")
                    self.action_in_progress = False
                    return
                self._send_pickup_goal(goal_msg)
                
        elif self.state == MainState.DEPOSIT:
            if not self.action_in_progress:
                self.action_in_progress = True
                goal_msg = NavigateToPose.Goal()
                goal_msg.pose.header.frame_id = 'map'
                goal_msg.pose.pose.position.x = self.get_parameter('deposit_x').value
                goal_msg.pose.pose.position.y = self.get_parameter('deposit_y').value
                goal_msg.pose.pose.orientation.w = 1.0
                
                self.get_logger().info("Navigating to designated trash deposit zone...")
                if not self.nav_client.wait_for_server(timeout_sec=0.1):
                    self.get_logger().warn("Nav2 server not ready — retrying next tick.")
                    self.action_in_progress = False
                    return
                if not self._tf_map_ready():
                    self.get_logger().warn("TF map->base_link stale — retrying next tick.")
                    self.action_in_progress = False
                    return
                self._send_nav_goal(goal_msg, MainState.EXPLORE, MainState.EXPLORE)
                
        elif self.state == MainState.DOCK:
            if not self.action_in_progress:
                self.action_in_progress = True
                self.get_logger().info('Requesting dock_robot action...')
                if not self.dock_client.wait_for_server(timeout_sec=0.1):
                    self.get_logger().warn('Dock server not ready — retrying next tick.')
                    self.action_in_progress = False
                    return
                future = self.dock_client.send_goal_async(Dock.Goal())
                future.add_done_callback(self._dock_goal_response_callback)
                
    def _dock_goal_response_callback(self, future):
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().error(f'Dock goal failed: {e} — retrying next tick.')
            self.action_in_progress = False
            return
        if not goal_handle.accepted:
            self.get_logger().error('Dock goal rejected — retrying next tick.')
            self.action_in_progress = False
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._dock_result_callback)

    def _dock_result_callback(self, future):
        from action_msgs.msg import GoalStatus
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Docking complete. Waiting for battery to recharge...')
            self.transition_to(MainState.CHARGING)
        else:
            self.get_logger().error(f'Dock goal failed with status {status}.')
            self.action_in_progress = False

    def _start_replan_spin(self, target_yaw_rad):
        if not self.spin_client.wait_for_server(timeout_sec=0.1):
            self.get_logger().warn(
                'Spin server not ready — cannot realign after backward plan.'
            )
            self.action_in_progress = False
            return
        goal = Spin.Goal()
        goal.target_yaw = float(target_yaw_rad)
        goal.time_allowance.sec = 0
        goal.time_allowance.nanosec = 0
        self._replan_spin_pending = True
        future = self.spin_client.send_goal_async(goal)
        future.add_done_callback(self._spin_goal_response_callback)

    def _finish_replan_spin_failed(self):
        self.action_in_progress = False

    def _spin_replan_result_callback(self, future):
        from action_msgs.msg import GoalStatus
        status = future.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(
                'Backward-path realignment spin failed or aborted '
                '(collision, timeout). Clearing nav action; retry next tick.'
            )
            self._finish_replan_spin_failed()
            return
        self.get_logger().info('Backward-path spin done — resending NavigateToPose.')
        ctx = self._nav_replan_context
        if ctx is None or not self.action_in_progress:
            self._finish_replan_spin_failed()
            return
        goal_msg, next_ok, next_fail = ctx
        grace = float(self.get_parameter('backward_path_grace_after_spin_sec').value)
        if grace > 0.0:
            self._backward_spin_grace_until = time.time() + grace
        self._send_nav_goal(goal_msg, next_ok, next_fail)

    def _spin_goal_response_callback(self, future):
        if self._replan_spin_pending:
            self._replan_spin_pending = False
            try:
                goal_handle = future.result()
            except Exception as e:
                self.get_logger().warn(f'Replan spin goal failed: {e}')
                self._finish_replan_spin_failed()
                return
            if not goal_handle.accepted:
                self.get_logger().warn('Replan spin rejected.')
                self._finish_replan_spin_failed()
                return
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self._spin_replan_result_callback)
            return

        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().warn(f'Spin goal failed: {e} — proceeding to EXPLORE anyway.')
            self.transition_to(MainState.EXPLORE)
            return
        if not goal_handle.accepted:
            self.get_logger().warn('Spin goal rejected — proceeding to EXPLORE anyway.')
            self.transition_to(MainState.EXPLORE)
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._spin_result_callback)

    def _spin_result_callback(self, future):
        from action_msgs.msg import GoalStatus
        if future.result().status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Post-undock spin complete. Starting exploration.')
        else:
            self.get_logger().warn(
                'Post-undock Nav2 spin failed or aborted. Common causes: '
                '"Collision Ahead" — Spin checks the swept footprint against the '
                'local costmap each cycle; walls, dock clutter, glass/depth marks, '
                'or inflation can block a full 180° turn. Continuing to EXPLORE.'
            )
        self.transition_to(MainState.EXPLORE)

    def _undock_goal_response_callback(self, future):
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().warn(f'Undock goal failed: {e} — assuming already undocked.')
            self.transition_to(MainState.EXPLORE)
            return
        if not goal_handle.accepted:
            self.get_logger().warn('Undock goal rejected — assuming already undocked.')
            self.transition_to(MainState.EXPLORE)
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._undock_result_callback)

    @staticmethod
    def _goal_status_label(status: int) -> str:
        from action_msgs.msg import GoalStatus
        return {
            GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
            GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
            GoalStatus.STATUS_EXECUTING: 'EXECUTING',
            GoalStatus.STATUS_CANCELING: 'CANCELING',
            GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
            GoalStatus.STATUS_CANCELED: 'CANCELED',
            GoalStatus.STATUS_ABORTED: 'ABORTED',
        }.get(int(status), f'code={int(status)}')

    def _undock_result_callback(self, future):
        """Handle Undock action result.

        TurtleBot / Create dock servers often return STATUS_ABORTED even when the robot has
        physically left the dock; rely on ``Undock.Result.is_docked == false`` for that case.
        """
        from action_msgs.msg import GoalStatus
        try:
            resp = future.result()
        except Exception as e:
            self.get_logger().error(f'Undock get_result future failed: {e}')
            self.transition_to(MainState.EXPLORE)
            return
        st = int(resp.status)
        still = bool(resp.result.is_docked)
        self.get_logger().info(
            f'Undock GetResult: action_status={st} ({self._goal_status_label(st)}) '
            f'result.is_docked={still}'
        )
        terminal = st in (
            GoalStatus.STATUS_SUCCEEDED,
            GoalStatus.STATUS_ABORTED,
            GoalStatus.STATUS_CANCELED,
        )
        physically_undocked = terminal and (not still)
        if physically_undocked:
            label = (
                'Undocking complete'
                if st == GoalStatus.STATUS_SUCCEEDED
                else f'Physical undock (action {self._goal_status_label(st)})'
            )
            self.get_logger().info(
                f'{label} — Create3 undock already rotates 180°; '
                'proceeding directly to EXPLORE.'
            )
        elif still:
            self.get_logger().warn(
                'Undock finished with result.is_docked=True — not turning in place; '
                'check dock driver / contacts.'
            )
        else:
            self.get_logger().warn(
                f'Undock finished with non-terminal status {st}; starting exploration anyway.'
            )
        self.transition_to(MainState.EXPLORE)

    def _tf_map_ready(self):
        """Return True only if a fresh map->base_link transform is available.
        Guards nav goals from being sent during the TF gap right after undocking."""
        try:
            self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(), Duration(seconds=0.0)
            )
            return True
        except Exception:
            return False

    def _patrol_sample_goal_xy(self) -> tuple[float, float] | None:
        """Random map pose in low-cost cells (prefer Nav2 global costmap = depth boundaries)."""
        if self.get_parameter('demo_mode').value:
            xmin = float(self.get_parameter('demo_x_min').value)
            xmax = float(self.get_parameter('demo_x_max').value)
            ymin = float(self.get_parameter('demo_y_min').value)
            ymax = float(self.get_parameter('demo_y_max').value)
            return (random.uniform(xmin, xmax), random.uniform(ymin, ymax))

        from scipy.ndimage import binary_erosion

        use_nav = self.get_parameter('patrol_use_nav2_costmap').value
        max_cost = int(self.get_parameter('patrol_max_cost').value)
        erosion_it = max(1, int(self.get_parameter('patrol_erosion_iterations').value))

        occ = None
        if use_nav and self._nav_costmap_msg is not None:
            occ = self._nav_costmap_msg
        elif self.map_data is not None:
            occ = self.map_data
        else:
            self.get_logger().warn('PATROL: need /map or Nav2 global costmap.')
            return None

        info = occ.info
        w, h = int(info.width), int(info.height)
        res = float(info.resolution)
        ox, oy = float(info.origin.position.x), float(info.origin.position.y)
        if w <= 0 or h <= 0 or res <= 0.0:
            return None

        grid = np.array(occ.data, dtype=np.int8).reshape(h, w)
        traversable = (grid >= 0) & (grid <= max_cost)
        if not np.any(traversable):
            self.get_logger().warn(
                'PATROL: no traversable cells (try increasing patrol_max_cost).'
            )
            return None

        safe = binary_erosion(traversable, iterations=erosion_it)
        idxs = np.flatnonzero(safe)
        if len(idxs) == 0:
            self.get_logger().warn(
                'PATROL: erosion removed all cells — lower patrol_erosion_iterations '
                'or raise patrol_max_cost.'
            )
            return None

        ti = int(random.choice(idxs))
        gx = (ti % w) * res + ox + 0.5 * res
        gy = (ti // w) * res + oy + 0.5 * res
        return (gx, gy)

    def _snap_nav_approach_goal(self, gx: float, gy: float) -> tuple[float, float] | None:
        """Nearest safe cell for approach goal: prefer Nav2 costmap (depth), else SLAM /map."""
        use_nav = self.get_parameter('nav_goal_snap_use_nav2_costmap').value
        max_nav = int(self.get_parameter('nav_goal_snap_max_cost').value)
        if use_nav and self._nav_costmap_msg is not None:
            out = self._nearest_safe_cell_in_occupancy(
                self._nav_costmap_msg, gx, gy, max_cost=max_nav)
            if out is not None:
                return out
        if self.map_data is not None:
            return self._nearest_safe_cell_in_occupancy(
                self.map_data, gx, gy, max_cost=0)
        return None

    def _nearest_safe_cell_in_occupancy(
            self, occ_msg, gx: float, gy: float, max_cost: int,
    ) -> tuple[float, float] | None:
        """Project (gx,gy) to nearest traversable cell with optional neighbour clearance."""
        info = occ_msg.info
        width = int(info.width)
        height = int(info.height)
        res = float(info.resolution)
        ox = float(info.origin.position.x)
        oy = float(info.origin.position.y)
        if width <= 0 or height <= 0 or res <= 0.0:
            return None

        grid = np.array(occ_msg.data, dtype=np.int8).reshape(height, width)
        free = (grid >= 0) & (grid <= max_cost)
        if not np.any(free):
            return None

        gcx = int((gx - ox) / res)
        gcy = int((gy - oy) / res)
        if gcx < 0 or gcx >= width or gcy < 0 or gcy >= height:
            return None

        clearance = max(0, int(self.get_parameter('approach_goal_clearance_cells').value))
        if clearance > 0:
            safe = free.copy()
            for dx in range(-clearance, clearance + 1):
                for dy in range(-clearance, clearance + 1):
                    if dx == 0 and dy == 0:
                        continue
                    src_x0 = max(0, -dx)
                    src_x1 = min(width, width - dx)
                    src_y0 = max(0, -dy)
                    src_y1 = min(height, height - dy)
                    dst_x0 = max(0, dx)
                    dst_x1 = min(width, width + dx)
                    dst_y0 = max(0, dy)
                    dst_y1 = min(height, height + dy)
                    shifted = np.zeros_like(free)
                    shifted[dst_y0:dst_y1, dst_x0:dst_x1] = free[src_y0:src_y1, src_x0:src_x1]
                    safe &= shifted
        else:
            safe = free

        max_r_cells = max(1, int(float(self.get_parameter('approach_goal_search_radius_m').value) / res))
        best = None
        best_d2 = None
        for r in range(0, max_r_cells + 1):
            x0 = max(0, gcx - r)
            x1 = min(width - 1, gcx + r)
            y0 = max(0, gcy - r)
            y1 = min(height - 1, gcy + r)
            for ix in range(x0, x1 + 1):
                for iy in (y0, y1):
                    if not safe[iy, ix]:
                        continue
                    d2 = (ix - gcx) ** 2 + (iy - gcy) ** 2
                    if best_d2 is None or d2 < best_d2:
                        best_d2 = d2
                        best = (ix, iy)
            for iy in range(y0 + 1, y1):
                for ix in (x0, x1):
                    if not safe[iy, ix]:
                        continue
                    d2 = (ix - gcx) ** 2 + (iy - gcy) ** 2
                    if best_d2 is None or d2 < best_d2:
                        best_d2 = d2
                        best = (ix, iy)
            if best is not None:
                bx, by = best
                return ox + (bx + 0.5) * res, oy + (by + 0.5) * res

        return None

    def _send_nav_goal(self, goal_msg, next_state_on_success, next_state_on_fail):
        if time.time() < self._nav_reject_backoff_until:
            self.action_in_progress = False
            return
        sig = self._nav_goal_pose_signature(goal_msg)
        if sig != self._last_nav_goal_sig_for_spin:
            self._nav_spin_retry_count = 0
            self._last_nav_goal_sig_for_spin = sig
        self._nav_replan_context = (goal_msg, next_state_on_success, next_state_on_fail)
        future = self.nav_client.send_goal_async(goal_msg)
        future.add_done_callback(
            lambda future_obj: self._nav_goal_response_callback(future_obj, next_state_on_success, next_state_on_fail)
        )

    def _nav_goal_response_callback(self, future, next_state_on_success, next_state_on_fail):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Nav goal rejected (bt_navigator may be inactive). Will retry in 5 s.')
            self._nav_reject_backoff_until = time.time() + 5.0
            self.action_in_progress = False
            return

        if not self.action_in_progress:
            # A state transition already happened (e.g. VISUAL_SERVO triggered). Cancel immediately.
            goal_handle.cancel_goal_async()
            return

        self._nav_goal_handle = goal_handle
        if self._nav_replan_context is not None:
            gm, ok_st, fail_st = self._nav_replan_context
            px = gm.pose.pose.position.x
            py = gm.pose.pose.position.y
            self.get_logger().info(
                f'NavigateToPose accepted map=({px:.2f},{py:.2f}) '
                f'on_success={ok_st.name} on_fail={fail_st.name}'
            )
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda future_obj: self._nav_goal_result_callback(future_obj, next_state_on_success, next_state_on_fail)
        )
        
    def _nav_goal_result_callback(self, future, next_state_on_success, next_state_on_fail):
        from action_msgs.msg import GoalStatus
        
        if not self.action_in_progress:
            self.get_logger().info('Nav goal result arrived, but action no longer in progress. Ignoring.')
            return
            
        self._nav_goal_handle = None
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            if self.state == MainState.NAV_APPROACH:
                self._nav_approach_abort_count = 0
            self.get_logger().info(f'Nav goal succeeded. Transitioning to {next_state_on_success.name}')
            self.transition_to(next_state_on_success)
        elif status == GoalStatus.STATUS_CANCELED:
            if self._nav_canceled_for_backward_spin:
                self._nav_canceled_for_backward_spin = False
                self.get_logger().info(
                    'Nav goal canceled — executing Spin to face path, then resending goal.'
                )
                self._start_replan_spin(self._pending_backward_spin_yaw)
                return
            # Could be an intentional cancellation (state transition already happened,
            # action_in_progress already False) or an external cancel (nav_path_guard).
            # Reset action_in_progress so the current state can issue a new goal.
            self.get_logger().info(
                f'Nav goal canceled (preempt/other). state={self.state.name} '
                f'action_in_progress={self.action_in_progress}'
            )
            self.action_in_progress = False
        else:
            status_name = {
                GoalStatus.STATUS_ABORTED: 'ABORTED',
            }.get(status, f'UNKNOWN({status})')
            if self.state == MainState.NAV_APPROACH and status == GoalStatus.STATUS_ABORTED:
                self._nav_approach_abort_count += 1
                limit = int(self.get_parameter('nav_approach_abort_limit').value)
                self.get_logger().warn(
                    f'NAV_APPROACH planner abort #{self._nav_approach_abort_count}/{limit}'
                )
                if self._nav_approach_abort_count >= limit:
                    self.get_logger().warn(
                        'Too many NAV_APPROACH planner aborts; switching to VISUAL_SERVO '
                        'to continue local alignment instead of repeating dead-end plans.'
                    )
                    self._nav_approach_abort_count = 0
                    self.transition_to(MainState.VISUAL_SERVO)
                    return
            self.get_logger().warn(f'Nav goal {status_name}. Transitioning to {next_state_on_fail.name}')
            self._nav_reject_backoff_until = time.time() + 5.0
            self.transition_to(next_state_on_fail)
        
    def _send_pickup_goal(self, goal_msg):
        self._pickup_goal_sent_at = time.time()
        self._pickup_goal_accepted_at = 0.0
        self._pickup_result_pending = False
        future = self.pickup_client.send_goal_async(goal_msg)
        future.add_done_callback(self._pickup_goal_response_callback)

    def _pickup_goal_response_callback(self, future):
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().error(f'Pickup goal response failed: {e}')
            self.transition_to(MainState.EXPLORE)
            return
        if not goal_handle.accepted:
            self.get_logger().info('Pickup goal rejected')
            self.transition_to(MainState.EXPLORE)
            return

        self._pickup_goal_accepted_at = time.time()
        self._pickup_result_pending = True
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._pickup_goal_result_callback)
        
    def _pickup_goal_result_callback(self, future):
        self._pickup_result_pending = False
        try:
            result = future.result().result
        except Exception as e:
            self.get_logger().error(f'Pickup result callback failed: {e}')
            self.transition_to(MainState.EXPLORE)
            return
        if result.success:
            self.get_logger().info('Pickup successful! Transitioning to DEPOSIT')
            self.transition_to(MainState.DEPOSIT)
        else:
            self.get_logger().info('Pickup failed. Returning to EXPLORE')
            self.transition_to(MainState.EXPLORE)

def main(args=None):
    rclpy.init(args=args)
    node = MissionStateMachine()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
