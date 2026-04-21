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
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

import tf2_ros
from tf2_geometry_msgs import do_transform_point

from std_msgs.msg import Bool
from sensor_msgs.msg import BatteryState
from vision_msgs.msg import Detection3DArray
from geometry_msgs.msg import PoseStamped, Point, PointStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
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
        self.declare_parameter('demo_patrol_enabled', False)
        self.declare_parameter('patrol_area_center_x', 0.0)
        self.declare_parameter('patrol_area_center_y', 0.0)
        self.declare_parameter('patrol_area_size_x', 3.0)
        self.declare_parameter('patrol_area_size_y', 3.0)
        # Pickup zone: bbox center must be in this region of the NN input
        # frame (320x320) to trigger pickup.  Lower-right = arm's reach zone.
        self.declare_parameter('pickup_bbox_x_min', 230.0)  # right side of 320-wide frame (~84%)
        self.declare_parameter('pickup_bbox_y_min', 275.0)  # lower part of 320-tall frame (~89%)
        self.declare_parameter('max_object_size', 0.15)     # max 3D bbox dimension (m) — PincherX 100 gripper limit
        # PickUp: fixed grasp target in arm base frame (matches standalone_pickup defaults).
        self.declare_parameter('pickup_target_frame', 'px100/base_link')
        self.declare_parameter('pickup_target_x', 0.18)
        self.declare_parameter('pickup_target_y', 0.07)
        self.declare_parameter('pickup_target_z', -0.11)

        # Filter
        self.filter = DetectionFilter(time_window=2.0, required_hits=8, max_variance=0.05)
        
        # Callbacks
        self.cb_group = MutuallyExclusiveCallbackGroup()
        
        # Dock status tracking
        self.is_docked = None  # None = unknown, True/False from /dock_status
        self._last_logged_dock_status = None
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Subscriptions
        self.create_subscription(DockStatus, '/dock_status', self.dock_status_cb, 10, callback_group=self.cb_group)
        self.create_subscription(Detection3DArray, '/oakd/nn/spatial_detections', self.yolo_cb, 10, callback_group=self.cb_group)
        self.create_subscription(BatteryState, '/battery_state', self.battery_cb, 10, callback_group=self.cb_group)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos, callback_group=self.cb_group)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10, callback_group=self.cb_group)
        
        # Publishers
        self.explore_pub = self.create_publisher(Bool, '/explore/resume', 1)
        self.speed_limit_pub = self.create_publisher(SpeedLimit, '/speed_limit', 1)
        self.cmd_vel_pub = self.create_publisher(TwistStamped, '/cmd_vel_nav', 1)
        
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
        self._pickup_goal_sent_time = 0.0
        self._pickup_goal_accepted = False
        self._approach_stale_count = 0  # consecutive approach ticks without progress
        self._approach_last_dist = None
        self._nav_approach_abort_count = 0
        
        self.map_data = None
        self.last_pose = None
        self.last_move_time = time.time()
        self._nav_reject_backoff_until = 0.0  # throttle retries on goal rejection
        self._undock_retry_backoff_until = 0.0
        self._last_waiting_for_map_log = 0.0

        # Timer loop for state machine management
        self.timer = self.create_timer(1.0, self.state_machine_loop)
        self.get_logger().info('Mission State Machine initialized. State: UNDOCK')
        self.get_logger().info('  Subscribed to /oakd/nn/spatial_detections for trash detection')
        self.get_logger().info('  Publishing /explore/resume to control frontier explorer')
        self.get_logger().info('  Using navigate_to_pose action for movement')
        if self._demo_patrol_enabled():
            cx, cy, sx, sy = self._patrol_bounds()
            self.get_logger().info(
                f'  Demo patrol enabled: random goals constrained to '
                f'x=[{cx - sx / 2.0:.2f}, {cx + sx / 2.0:.2f}], '
                f'y=[{cy - sy / 2.0:.2f}, {cy + sy / 2.0:.2f}]'
            )
        
    def dock_status_cb(self, msg):
        self.is_docked = msg.is_docked
        if self._last_logged_dock_status != self.is_docked:
            self.get_logger().info(f'/dock_status is_docked={self.is_docked}')
            self._last_logged_dock_status = self.is_docked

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
        self.get_logger().info(f"Transitioning: {self.state.name} -> {new_state.name}")

        # Clear speed limit when leaving NAV_APPROACH
        if self.state == MainState.NAV_APPROACH and new_state != MainState.NAV_APPROACH:
            limit = SpeedLimit()
            limit.speed_limit = 0.0  # 0 = no limit
            limit.percentage = True
            self.speed_limit_pub.publish(limit)

        self.state = new_state
        self.action_in_progress = False
        if new_state != MainState.NAV_APPROACH:
            self._nav_approach_abort_count = 0
        
        # Initialize servo timeout to now so the watchdog immediately starts monitoring
        if new_state == MainState.VISUAL_SERVO:
            self._last_servo_time = time.time()
        
        # Prevent action overlaps / state tearing by enforcing cleanup
        if self._nav_goal_handle is not None:
             self._nav_goal_handle.cancel_goal_async()
             self._nav_goal_handle = None

        if new_state not in (MainState.EXPLORE, MainState.UNDOCK, MainState.CHARGING):
            # Tell m-explore to pause permanently
            msg = Bool()
            msg.data = False
            self.explore_pub.publish(msg)

    def _demo_patrol_enabled(self) -> bool:
        return bool(self.get_parameter('demo_patrol_enabled').value)

    def _search_state(self) -> MainState:
        return MainState.PATROL if self._demo_patrol_enabled() else MainState.EXPLORE

    def _patrol_bounds(self) -> tuple[float, float, float, float]:
        cx = float(self.get_parameter('patrol_area_center_x').value)
        cy = float(self.get_parameter('patrol_area_center_y').value)
        sx = max(0.0, float(self.get_parameter('patrol_area_size_x').value))
        sy = max(0.0, float(self.get_parameter('patrol_area_size_y').value))
        return cx, cy, sx, sy

    def _patrol_bounds_mask(
        self,
        width: int,
        height: int,
        origin_x: float,
        origin_y: float,
        res: float,
    ):
        cx, cy, sx, sy = self._patrol_bounds()
        min_x = cx - sx / 2.0
        max_x = cx + sx / 2.0
        min_y = cy - sy / 2.0
        max_y = cy + sy / 2.0

        xs = origin_x + (np.arange(width) + 0.5) * res
        ys = origin_y + (np.arange(height) + 0.5) * res
        return (
            (xs[np.newaxis, :] >= min_x)
            & (xs[np.newaxis, :] <= max_x)
            & (ys[:, np.newaxis] >= min_y)
            & (ys[:, np.newaxis] <= max_y)
        )
            
    def state_machine_loop(self):
        if self.state == MainState.UNDOCK:
            if not self.action_in_progress:
                if time.time() < self._undock_retry_backoff_until:
                    return
                # If dock_status says already undocked, do a 180° spin (the auto-undock
                # only backs off the contacts without turning around) then start searching.
                if self.is_docked is False:
                    self.get_logger().info('Already undocked (dock_status). Spinning 180° to face away from dock...')
                    self.action_in_progress = True
                    if not self.spin_client.server_is_ready():
                        self.get_logger().warn('Spin server not ready — retrying next tick.')
                        self.action_in_progress = False
                        return
                    goal = Spin.Goal()
                    goal.target_yaw = math.pi  # 180° turn
                    future = self.spin_client.send_goal_async(goal)
                    future.add_done_callback(self._spin_goal_response_callback)
                    return
                if self.is_docked is None:
                    self.get_logger().warn('Waiting for /dock_status to determine dock state...')
                    return
                if not self.undock_client.server_is_ready():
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
            if not self.action_in_progress and self.map_data is None:
                now = time.time()
                if now - self._last_waiting_for_map_log > 5.0:
                    self.get_logger().warn(
                        'PATROL waiting for /map. Check map_server is active and /map QoS is transient local.'
                    )
                    self._last_waiting_for_map_log = now
                return
            if not self.action_in_progress and self.map_data is not None:
                width = self.map_data.info.width
                height = self.map_data.info.height
                origin_x = self.map_data.info.origin.position.x
                origin_y = self.map_data.info.origin.position.y
                res = self.map_data.info.resolution
                grid = np.array(self.map_data.data, dtype=np.int8).reshape(height, width)

                # Only pick cells where the cell AND all 8 neighbours are free (==0).
                # This avoids sending goals into walls or unknown space near frontiers.
                free_mask = (grid == 0)
                # Erode: a cell is safe only if every neighbour is also free
                from scipy.ndimage import binary_erosion
                safe_mask = binary_erosion(free_mask, iterations=3)  # ~3 cells = 0.18 m clearance
                if self._demo_patrol_enabled():
                    bounds_mask = self._patrol_bounds_mask(width, height, origin_x, origin_y, res)
                    safe_mask &= bounds_mask
                safe_indices = np.flatnonzero(safe_mask)

                if len(safe_indices) == 0:
                    if self._demo_patrol_enabled():
                        self.get_logger().warn(
                            "No safe patrol cells found inside the configured demo bounds — waiting for map."
                        )
                    else:
                        self.get_logger().warn("No safe patrol cells found — waiting for map.")
                    return

                target_idx = int(random.choice(safe_indices))
                gx = (target_idx % width) * res + origin_x
                gy = (target_idx // width) * res + origin_y
                
                self.action_in_progress = True
                goal_msg = NavigateToPose.Goal()
                goal_msg.pose.header.frame_id = 'map'
                goal_msg.pose.pose.position.x = float(gx)
                goal_msg.pose.pose.position.y = float(gy)
                goal_msg.pose.pose.orientation.w = 1.0
                
                if self._demo_patrol_enabled():
                    self.get_logger().info(
                        f"[PATROL] Sending bounded random navigation goal to ({gx:.2f}, {gy:.2f})..."
                    )
                else:
                    self.get_logger().info(f"[PATROL] Sending random navigation goal to ({gx:.2f}, {gy:.2f})...")
                if not self.nav_client.server_is_ready():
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
                snapped = self._snap_goal_to_safe_map_cell(gx, gy)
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
                if not self.nav_client.server_is_ready():
                    self.get_logger().warn("Nav2 server not ready — retrying next tick.")
                    self.action_in_progress = False
                    return
                self._send_nav_goal(goal_msg, MainState.NAV_APPROACH, MainState.NAV_APPROACH)

        elif self.state == MainState.VISUAL_SERVO:
            timeout = getattr(self, '_last_servo_time', 0)
            if timeout > 0 and time.time() - timeout > 4.0:
                self.get_logger().warn("Lost sight of object for 4s! Yielding VISUAL_SERVO back to NAV_APPROACH.")
                stop_msg = TwistStamped()
                stop_msg.header.stamp = self.get_clock().now().to_msg()
                stop_msg.header.frame_id = 'base_link'
                self.cmd_vel_pub.publish(stop_msg)
                self.transition_to(MainState.NAV_APPROACH)
                
        elif self.state == MainState.PICK_UP:
            if self.action_in_progress and self._pickup_goal_sent_time > 0.0:
                elapsed = time.time() - self._pickup_goal_sent_time
                if not self._pickup_goal_accepted and elapsed > 5.0:
                    self.get_logger().error(
                        'PickUp action server did not accept/respond within 5 s. '
                        'Resetting pickup state so the mission does not hang.'
                    )
                    self.action_in_progress = False
                    self._pickup_goal_sent_time = 0.0
                    self.transition_to(self._search_state())
                    return
                if self._pickup_goal_accepted and elapsed > 70.0:
                    self.get_logger().error(
                        'PickUp action exceeded 70 s. Returning to search instead of hanging.'
                    )
                    self.action_in_progress = False
                    self._pickup_goal_sent_time = 0.0
                    self.transition_to(self._search_state())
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
                if not self.pickup_client.server_is_ready():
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
                if not self.nav_client.server_is_ready():
                    self.get_logger().warn("Nav2 server not ready — retrying next tick.")
                    self.action_in_progress = False
                    return
                if not self._tf_map_ready():
                    self.get_logger().warn("TF map->base_link stale — retrying next tick.")
                    self.action_in_progress = False
                    return
                search_state = self._search_state()
                self._send_nav_goal(goal_msg, search_state, search_state)
                
        elif self.state == MainState.DOCK:
            if not self.action_in_progress:
                self.action_in_progress = True
                self.get_logger().info('Requesting dock_robot action...')
                if not self.dock_client.server_is_ready():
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

    def _spin_goal_response_callback(self, future):
        try:
            goal_handle = future.result()
        except Exception as e:
            search_state = self._search_state()
            self.get_logger().warn(f'Spin goal failed: {e} — proceeding to {search_state.name} anyway.')
            self.transition_to(search_state)
            return
        if not goal_handle.accepted:
            search_state = self._search_state()
            self.get_logger().warn(f'Spin goal rejected — proceeding to {search_state.name} anyway.')
            self.transition_to(search_state)
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._spin_result_callback)

    def _spin_result_callback(self, future):
        from action_msgs.msg import GoalStatus
        if future.result().status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'180° spin complete. Starting {self._search_state().name}.')
        else:
            self.get_logger().warn(f'180° spin failed. Starting {self._search_state().name} anyway.')
        self.transition_to(self._search_state())

    def _undock_goal_response_callback(self, future):
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().warn(f'Undock goal request failed: {e} — retrying in 5 s.')
            self.action_in_progress = False
            self._undock_retry_backoff_until = time.time() + 5.0
            return
        if not goal_handle.accepted:
            self.get_logger().warn('Undock goal rejected — retrying in 5 s.')
            self.action_in_progress = False
            self._undock_retry_backoff_until = time.time() + 5.0
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._undock_result_callback)

    def _undock_result_callback(self, future):
        from action_msgs.msg import GoalStatus
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'Undocking complete. Starting {self._search_state().name}.')
            self.transition_to(self._search_state())
        else:
            status_name = {
                GoalStatus.STATUS_ABORTED: 'ABORTED',
                GoalStatus.STATUS_CANCELED: 'CANCELED',
            }.get(status, f'UNKNOWN({status})')
            self.get_logger().warn(
                f'Undocking failed with status {status_name}; '
                f'/dock_status is_docked={self.is_docked}. Retrying in 5 s.'
            )
            self.action_in_progress = False
            self._undock_retry_backoff_until = time.time() + 5.0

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

    def _snap_goal_to_safe_map_cell(self, gx: float, gy: float) -> tuple[float, float] | None:
        """Project a goal to the nearest safe free map cell."""
        if self.map_data is None:
            return None

        info = self.map_data.info
        width = int(info.width)
        height = int(info.height)
        res = float(info.resolution)
        ox = float(info.origin.position.x)
        oy = float(info.origin.position.y)
        if width <= 0 or height <= 0 or res <= 0.0:
            return None

        grid = np.array(self.map_data.data, dtype=np.int16).reshape(height, width)
        free = (grid == 0)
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
            # Intentional cancellation (e.g. pickup zone reached) —
            # don't transition; the canceller already set the next state.
            self.get_logger().info('Nav goal canceled (intentional).')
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
        self._pickup_goal_sent_time = time.time()
        self._pickup_goal_accepted = False
        future = self.pickup_client.send_goal_async(goal_msg)
        future.add_done_callback(self._pickup_goal_response_callback)

    def _pickup_goal_response_callback(self, future):
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().error(f'Pickup goal request failed: {e}')
            self.action_in_progress = False
            self._pickup_goal_sent_time = 0.0
            self.transition_to(self._search_state())
            return
        if not goal_handle.accepted:
            self.get_logger().info('Pickup goal rejected')
            self._pickup_goal_sent_time = 0.0
            self.transition_to(self._search_state())
            return

        self._pickup_goal_accepted = True
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._pickup_goal_result_callback)
        
    def _pickup_goal_result_callback(self, future):
        result = future.result().result
        self._pickup_goal_sent_time = 0.0
        self._pickup_goal_accepted = False
        if result.success:
            self.get_logger().info('Pickup successful! Transitioning to DEPOSIT')
            self.transition_to(MainState.DEPOSIT)
        else:
            self.get_logger().info(f'Pickup failed. Returning to {self._search_state().name}')
            self.transition_to(self._search_state())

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
