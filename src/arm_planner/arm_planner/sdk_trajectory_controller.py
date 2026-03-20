#!/usr/bin/env python3
"""FollowJointTrajectory bridge: MoveIt → Interbotix xs_sdk.

Provides the ``arm_controller/follow_joint_trajectory`` and
``gripper_controller/follow_joint_trajectory`` action servers that
MoveIt expects, and converts each trajectory into real-time
JointGroupCommand / JointSingleCommand messages for the xs_sdk.

Prerequisite — xs_sdk must already be running:
    ros2 launch interbotix_xsarm_control xsarm_control.launch.py \
        robot_model:=px100 use_rviz:=false

Run (in the same namespace as xs_sdk):
    ros2 run arm_planner sdk_trajectory_controller --ros-args -r __ns:=/px100
"""

from __future__ import annotations

import threading
import time
from typing import Dict, List

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from interbotix_xs_msgs.msg import JointGroupCommand, JointSingleCommand
from interbotix_xs_msgs.srv import RegisterValues

# ── Robot-specific constants ────────────────────────────────────────────────

ARM_GROUP = 'arm'
ARM_JOINTS = ['waist', 'shoulder', 'elbow', 'wrist_angle']
GRIPPER_JOINTS = ['left_finger', 'right_finger']

TRAJECTORY_RATE = 50.0          # Hz – interpolation rate
JOINT_STATE_RATE = 50.0         # Hz – publish rate


class SdkTrajectoryController(Node):
    """Bridges MoveIt FollowJointTrajectory actions to Interbotix xs_sdk."""

    def __init__(self) -> None:
        super().__init__('sdk_trajectory_controller')

        self._lock = threading.Lock()
        self._joint_positions: Dict[str, float] = {}

        # ── Callback groups ─────────────────────────────────────────────
        self._timer_group = MutuallyExclusiveCallbackGroup()
        self._action_group = ReentrantCallbackGroup()

        # ── xs_sdk publishers ───────────────────────────────────────────
        self._arm_pub = self.create_publisher(
            JointGroupCommand, 'commands/joint_group', 10)
        self._grip_pub = self.create_publisher(
            JointSingleCommand, 'commands/joint_single', 10)

        # ── Joint-state subscriber (from xs_sdk) ────────────────────────
        self._js_sub = self.create_subscription(
            JointState, 'joint_states', self._js_cb, 10)

        # ── Profile register client ────────────────────────────────────
        self._reg_cli = self.create_client(RegisterValues, 'set_motor_registers')

        # ── Action servers (names must match 4dof_controllers.yaml) ─────
        self._arm_server = ActionServer(
            self,
            FollowJointTrajectory,
            'arm_controller/follow_joint_trajectory',
            self._execute_arm,
            callback_group=self._action_group,
        )
        self._gripper_server = ActionServer(
            self,
            FollowJointTrajectory,
            'gripper_controller/follow_joint_trajectory',
            self._execute_gripper,
            callback_group=self._action_group,
        )

        self.get_logger().info('Waiting for xs_sdk services …')
        self._reg_cli.wait_for_service()
        self._wait_for_joint_states()
        self.get_logger().info('SDK trajectory controller ready (arm + gripper).')

    # ── Joint-state handling ────────────────────────────────────────────

    def _js_cb(self, msg: JointState) -> None:
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._joint_positions[name] = pos

    def _wait_for_joint_states(self) -> None:
        self.get_logger().info('Waiting for joint_states …')
        # At startup (before executor.spin()), rclpy.spin_once is safe.
        # Once the executor takes over, callbacks fill _joint_positions.
        while not all(j in self._joint_positions for j in ARM_JOINTS):
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info('Joint states received.')

    # ── xs_sdk helpers ──────────────────────────────────────────────────

    def _call_sync(self, client, request):
        """Call a service synchronously (safe inside MultiThreadedExecutor).

        Cannot use rclpy.spin_until_future_complete() here because this
        node is already owned by a MultiThreadedExecutor — doing so would
        deadlock.  Instead, let the executor process the response in
        another thread while we poll.
        """
        future = client.call_async(request)
        while not future.done():
            time.sleep(0.01)
        return future.result()

    def _set_profile(self, moving_time_ms: int, accel_time_ms: int) -> None:
        for reg, val in [('Profile_Velocity', moving_time_ms),
                         ('Profile_Acceleration', accel_time_ms)]:
            req = RegisterValues.Request()
            req.cmd_type = 'group'
            req.name = ARM_GROUP
            req.reg = reg
            req.value = val
            self._call_sync(self._reg_cli, req)

    def _send_arm_positions(self, positions: List[float]) -> None:
        msg = JointGroupCommand()
        msg.name = ARM_GROUP
        msg.cmd = [float(p) for p in positions]
        self._arm_pub.publish(msg)

    def _send_gripper_position(self, left_finger_pos: float) -> None:
        """Command gripper via PWM-approximation or position mode."""
        msg = JointSingleCommand()
        msg.name = 'gripper'
        msg.cmd = float(left_finger_pos)
        self._grip_pub.publish(msg)

    # ── Action execution ────────────────────────────────────────────────

    def _execute_arm(self, goal_handle) -> FollowJointTrajectory.Result:
        self.get_logger().info('[Arm] Trajectory received')
        return self._execute_trajectory(goal_handle, ARM_JOINTS, is_arm=True)

    def _execute_gripper(self, goal_handle) -> FollowJointTrajectory.Result:
        self.get_logger().info('[Gripper] Trajectory received')
        return self._execute_trajectory(goal_handle, GRIPPER_JOINTS, is_arm=False)

    def _execute_trajectory(
        self, goal_handle, joint_names: List[str], *, is_arm: bool,
    ) -> FollowJointTrajectory.Result:
        trajectory = goal_handle.request.trajectory
        result = FollowJointTrajectory.Result()

        if not trajectory.points:
            self.get_logger().warn('[Traj] Empty trajectory – succeeding immediately')
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            goal_handle.succeed()
            return result

        # Map controller joints to trajectory indices
        joint_to_idx: Dict[str, int] = {}
        for j in joint_names:
            try:
                joint_to_idx[j] = trajectory.joint_names.index(j)
            except ValueError:
                pass

        if not joint_to_idx:
            self.get_logger().error('[Traj] No controllable joints in trajectory')
            result.error_code = FollowJointTrajectory.Result.INVALID_JOINTS
            goal_handle.succeed()
            return result

        n_points = len(trajectory.points)
        self.get_logger().info(
            f'[Traj] Executing {n_points} waypoints for joints '
            f'{list(joint_to_idx.keys())}')

        if is_arm:
            # Set servo profile for smooth motion (use segment duration)
            total_dur = trajectory.points[-1].time_from_start
            total_ms = int(total_dur.sec * 1000 + total_dur.nanosec / 1e6)
            profile_ms = max(100, total_ms // max(1, n_points - 1))
            accel_ms = max(50, profile_ms // 4)
            self._set_profile(profile_ms, accel_ms)

        start_time = time.monotonic()
        t0 = 0.0  # trajectory time origin

        for i, point in enumerate(trajectory.points):
            if goal_handle.is_cancel_requested:
                self.get_logger().warn('[Traj] Cancelled')
                result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
                goal_handle.canceled()
                return result

            target_t = point.time_from_start.sec + 1e-9 * point.time_from_start.nanosec

            # Wait until it's time to send this waypoint
            while True:
                elapsed = time.monotonic() - start_time
                if elapsed >= target_t:
                    break
                time.sleep(1.0 / TRAJECTORY_RATE)

            # Extract target positions
            positions = {j: point.positions[idx]
                         for j, idx in joint_to_idx.items()
                         if idx < len(point.positions)}

            if is_arm:
                arm_cmd = [positions.get(j, self._joint_positions.get(j, 0.0))
                           for j in ARM_JOINTS]
                self._send_arm_positions(arm_cmd)
                self.get_logger().info(
                    f'[Arm] Waypoint {i + 1}/{n_points}: '
                    f'{[round(v, 4) for v in arm_cmd]}')
            else:
                lf = positions.get('left_finger', 0.0)
                self._send_gripper_position(lf)
                self.get_logger().info(
                    f'[Gripper] Waypoint {i + 1}/{n_points}: '
                    f'left_finger={lf:.4f}')

            # Publish feedback
            if i % 5 == 0:
                goal_handle.publish_feedback(FollowJointTrajectory.Feedback())

        # Wait a bit for the servos to settle on the last waypoint
        settle = 1.0 if is_arm else 0.5
        self.get_logger().info(
            f'[Traj] All waypoints sent – settling {settle:.1f}s …')
        time.sleep(settle)

        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        goal_handle.succeed()
        self.get_logger().info('[Traj] Trajectory SUCCEEDED')
        return result


def main(args=None):
    rclpy.init(args=args)
    node = SdkTrajectoryController()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
