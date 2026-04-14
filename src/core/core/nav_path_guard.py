#!/usr/bin/env python3
"""Global Nav2 path guard.

Cancels NavigateToPose goals when the initial plan direction points behind the
robot, runs a Spin to face the plan heading, then lets Nav2 replan.

Unlike mission-state-specific logic, this also covers goals issued by
explore_lite since it watches the shared Nav2 action status + /plan topic.
"""

import math
import time

import rclpy
import rclpy.time
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node

import tf2_ros
from tf2_geometry_msgs import do_transform_point

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PointStamped
from nav2_msgs.action import Spin
from nav_msgs.msg import Path


class NavPathGuard(Node):
    def __init__(self):
        super().__init__('nav_path_guard')

        self.declare_parameter('enabled', True)
        self.declare_parameter('plan_topic', '/plan')
        self.declare_parameter('navigate_action_name', 'navigate_to_pose')
        self.declare_parameter('spin_action_name', 'spin')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')

        self.declare_parameter('lookahead_m', 0.35)
        self.declare_parameter('backward_dot_threshold', 0.0)
        self.declare_parameter('min_vector_norm_m', 0.05)
        self.declare_parameter('trigger_cooldown_sec', 3.0)
        self.declare_parameter('grace_after_spin_sec', 8.0)
        self.declare_parameter('max_spins_per_goal', 2)
        # If Spin fails (e.g. "Collision Ahead"), back off to avoid cancel-spin loops.
        self.declare_parameter('failed_spin_backoff_sec', 20.0)
        self.declare_parameter('max_consecutive_failed_spins', 2)
        self.declare_parameter('disable_after_failures_sec', 120.0)
        self.declare_parameter('diag_period_sec', 2.0)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        nav_name = self.get_parameter('navigate_action_name').value
        status_topic = f'/{nav_name}/_action/status'
        cancel_srv = f'/{nav_name}/_action/cancel_goal'
        self.create_subscription(GoalStatusArray, status_topic, self._status_cb, 10)
        self.create_subscription(
            Path, self.get_parameter('plan_topic').value, self._plan_cb, 10
        )
        self.cancel_client = self.create_client(CancelGoal, cancel_srv)
        self.spin_client = ActionClient(
            self, Spin, self.get_parameter('spin_action_name').value
        )

        self._active_nav_goal_id = None
        self._active_nav_goal = False
        self._spin_retries_for_goal = 0
        self._waiting_cancel = False
        self._spin_in_progress = False
        self._pending_spin_delta = None
        self._consecutive_spin_failures = 0

        self._last_trigger_time = 0.0
        self._guard_grace_until = 0.0
        self._last_diag_time = 0.0

        self.get_logger().info(
            f'NavPathGuard enabled={self.get_parameter("enabled").value} '
            f'plan_topic={self.get_parameter("plan_topic").value} status_topic={status_topic}'
        )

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

    def _status_cb(self, msg: GoalStatusArray):
        active = []
        for s in msg.status_list:
            if s.status in (
                GoalStatus.STATUS_ACCEPTED,
                GoalStatus.STATUS_EXECUTING,
                GoalStatus.STATUS_CANCELING,
            ):
                active.append(s.goal_info.goal_id.uuid)

        if not active:
            self._active_nav_goal = False
            self._active_nav_goal_id = None
            self._spin_retries_for_goal = 0
            self._consecutive_spin_failures = 0
            return

        current = tuple(active[0])
        if current != self._active_nav_goal_id:
            self._active_nav_goal_id = current
            self._spin_retries_for_goal = 0
            self._consecutive_spin_failures = 0
        self._active_nav_goal = True

    def _path_pose_xy_global(self, pose, path_header):
        global_frame = self.get_parameter('global_frame').value
        src = pose.header.frame_id if pose.header.frame_id else path_header.frame_id
        x = float(pose.pose.position.x)
        y = float(pose.pose.position.y)
        if src == global_frame:
            return x, y

        pt = PointStamped()
        pt.header.frame_id = src
        st = path_header.stamp
        pt.header.stamp = st if st.sec or st.nanosec else self.get_clock().now().to_msg()
        pt.point.x = x
        pt.point.y = y
        pt.point.z = float(pose.pose.position.z)
        tf = self.tf_buffer.lookup_transform(
            global_frame, src, rclpy.time.Time(), Duration(seconds=0.0)
        )
        out = do_transform_point(pt, tf)
        return out.point.x, out.point.y

    def _plan_lookahead_metrics(self, path_msg):
        if not path_msg.poses:
            return (None, None, None)

        global_frame = self.get_parameter('global_frame').value
        base_frame = self.get_parameter('base_frame').value
        tf = self.tf_buffer.lookup_transform(
            global_frame, base_frame, rclpy.time.Time(), Duration(seconds=0.0)
        )
        rx = tf.transform.translation.x
        ry = tf.transform.translation.y
        ryaw = self._yaw_from_quat(tf.transform.rotation)

        lookahead = float(self.get_parameter('lookahead_m').value)
        tx, ty = None, None
        last_xy = None
        for ps in path_msg.poses:
            px, py = self._path_pose_xy_global(ps, path_msg.header)
            last_xy = (px, py)
            if math.hypot(px - rx, py - ry) >= lookahead:
                tx, ty = px, py
                break
        if tx is None and last_xy is not None:
            tx, ty = last_xy
        if tx is None:
            return (None, None, None)

        vx = tx - rx
        vy = ty - ry
        dist = math.hypot(vx, vy)
        if dist < float(self.get_parameter('min_vector_norm_m').value):
            return (None, None, None)
        vx /= dist
        vy /= dist
        fx = math.cos(ryaw)
        fy = math.sin(ryaw)
        dot = vx * fx + vy * fy
        delta = self._wrap_angle_pi(math.atan2(vy, vx) - ryaw)
        return (dot, delta, dist)

    def _plan_cb(self, msg: Path):
        if not self.get_parameter('enabled').value:
            return
        if not self._active_nav_goal or self._waiting_cancel or self._spin_in_progress:
            return

        now = time.time()
        dot = delta = dist = None
        try:
            dot, delta, dist = self._plan_lookahead_metrics(msg)
        except Exception:
            return

        diag_period = float(self.get_parameter('diag_period_sec').value)
        if diag_period > 0.0 and now - self._last_diag_time >= diag_period:
            self._last_diag_time = now
            dot_s = f'{dot:.3f}' if dot is not None else 'n/a'
            delta_s = f'{delta:.3f}' if delta is not None else 'n/a'
            dist_s = f'{dist:.2f}' if dist is not None else 'n/a'
            self.get_logger().info(
                f'[path_guard] active_goal={self._active_nav_goal} '
                f'lookahead_dot={dot_s} spin_delta={delta_s} dist={dist_s} '
                f'retries={self._spin_retries_for_goal} '
                f'failed_spins={self._consecutive_spin_failures} '
                f'in_grace={now < self._guard_grace_until}'
            )

        if dot is None or delta is None:
            return
        if now < self._guard_grace_until:
            return
        if now - self._last_trigger_time < float(
            self.get_parameter('trigger_cooldown_sec').value
        ):
            return
        if self._spin_retries_for_goal >= int(self.get_parameter('max_spins_per_goal').value):
            return
        if self._consecutive_spin_failures >= int(
                self.get_parameter('max_consecutive_failed_spins').value):
            return

        if dot >= float(self.get_parameter('backward_dot_threshold').value):
            return

        self._pending_spin_delta = float(delta)
        self._waiting_cancel = True
        self._last_trigger_time = now
        self._spin_retries_for_goal += 1
        self.get_logger().warn(
            f'[path_guard] backward path detected dot={dot:.3f}; '
            f'canceling navigate_to_pose then spinning {delta:.2f} rad'
        )

        if not self.cancel_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().warn('[path_guard] cancel service not ready; skipping trigger.')
            self._waiting_cancel = False
            return

        req = CancelGoal.Request()
        # Empty GoalInfo cancels all goals for the action server.
        future = self.cancel_client.call_async(req)
        future.add_done_callback(self._cancel_done_cb)

    def _cancel_done_cb(self, future):
        self._waiting_cancel = False
        try:
            resp = future.result()
        except Exception as e:
            self.get_logger().warn(f'[path_guard] cancel request failed: {e}')
            return

        self.get_logger().info(
            f'[path_guard] cancel response return_code={resp.return_code} '
            f'goals_canceling={len(resp.goals_canceling)}'
        )
        if self._pending_spin_delta is None:
            return
        if not self.spin_client.server_is_ready():
            self.get_logger().warn('[path_guard] spin action not ready.')
            return

        goal = Spin.Goal()
        goal.target_yaw = float(self._pending_spin_delta)
        self._spin_in_progress = True
        send_future = self.spin_client.send_goal_async(goal)
        send_future.add_done_callback(self._spin_goal_response_cb)

    def _spin_goal_response_cb(self, future):
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().warn(f'[path_guard] spin goal request failed: {e}')
            self._spin_in_progress = False
            return
        if not goal_handle.accepted:
            self.get_logger().warn('[path_guard] spin goal rejected.')
            self._spin_in_progress = False
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._spin_result_cb)

    def _spin_result_cb(self, future):
        self._spin_in_progress = False
        self._pending_spin_delta = None
        try:
            status = int(future.result().status)
        except Exception as e:
            self.get_logger().warn(f'[path_guard] spin result failed: {e}')
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            self._consecutive_spin_failures = 0
            grace = float(self.get_parameter('grace_after_spin_sec').value)
            self._guard_grace_until = time.time() + max(0.0, grace)
            self.get_logger().info(
                f'[path_guard] spin succeeded; grace for {grace:.1f}s before next trigger.'
            )
        else:
            self._consecutive_spin_failures += 1
            backoff = float(self.get_parameter('failed_spin_backoff_sec').value)
            self._guard_grace_until = time.time() + max(0.0, backoff)
            self.get_logger().warn(
                f'[path_guard] spin finished with status={status}; backing off '
                f'for {backoff:.1f}s (failed_spins={self._consecutive_spin_failures}).'
            )
            if self._consecutive_spin_failures >= int(
                    self.get_parameter('max_consecutive_failed_spins').value):
                disable_for = float(self.get_parameter('disable_after_failures_sec').value)
                self._guard_grace_until = time.time() + max(0.0, disable_for)
                self.get_logger().error(
                    '[path_guard] repeated spin failures (likely collision-constrained area). '
                    f'Temporarily disabling guard for {disable_for:.1f}s.'
                )


def main(args=None):
    rclpy.init(args=args)
    node = NavPathGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
