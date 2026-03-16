#!/usr/bin/env python3
"""Point-to-point joint-space planner for PincherX-100.

Plans and executes from the current arm pose to two parameterized
joint-space targets (A then B) using MoveIt 2's move_group action.

Prerequisite — MoveIt must already be running:
    ros2 launch px100_planner px100_moveit.launch.py

Run:
    ros2 run arm_planner point_to_point \\
        --ros-args -r __ns:=/px100 \\
        -p joint_target_a:="[0.0, 0.0, 0.0, 0.0]" \\
        -p joint_target_b:="[0.5, -0.3, 0.4, -0.2]"

Joint order: [waist, shoulder, elbow, wrist_angle]  (radians)
"""

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    PlanningOptions,
)


ARM_JOINTS = ['waist', 'shoulder', 'elbow', 'wrist_angle']

# px100 named poses (radians)
HOME    = [0.0,  0.0,   0.0,    0.0]
SLEEP   = [0.0, -1.88,  1.5,    0.8]
UPRIGHT = [0.0,  0.0,  -1.5708, 0.0]


class PointToPoint(Node):
    """Move the arm from its current pose to target A, then to target B."""

    def __init__(self):
        super().__init__('point_to_point')

        self.declare_parameter('group_name',     'interbotix_arm')
        self.declare_parameter('velocity_scale', 0.3)
        self.declare_parameter('accel_scale',    0.3)
        # Joint targets as 4-element float arrays [waist, shoulder, elbow, wrist_angle]
        self.declare_parameter('joint_target_a', HOME)
        self.declare_parameter('joint_target_b', [0.5, -0.3, 0.4, -0.2])

        self._client = ActionClient(self, MoveGroup, 'move_action')
        self.get_logger().info('Waiting for move_group action server …')
        self._client.wait_for_server()
        self.get_logger().info('Connected to move_group.')

    # ── internals ─────────────────────────────────────────────────────────

    def _build_goal(self, positions: list[float]) -> MoveGroup.Goal:
        group = self.get_parameter('group_name').get_parameter_value().string_value
        vel   = self.get_parameter('velocity_scale').get_parameter_value().double_value
        acc   = self.get_parameter('accel_scale').get_parameter_value().double_value

        req = MotionPlanRequest()
        req.group_name                      = group
        req.num_planning_attempts           = 10
        req.allowed_planning_time           = 5.0
        req.max_velocity_scaling_factor     = vel
        req.max_acceleration_scaling_factor = acc

        c = Constraints()
        for name, pos in zip(ARM_JOINTS, positions):
            jc = JointConstraint()
            jc.joint_name      = name
            jc.position        = float(pos)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight          = 1.0
            c.joint_constraints.append(jc)
        req.goal_constraints.append(c)

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only       = False
        goal.planning_options.replan          = True
        goal.planning_options.replan_attempts = 3
        return goal

    # ── public API ────────────────────────────────────────────────────────

    def move_to(self, label: str, positions: list[float]) -> bool:
        """Plan and execute to joint positions; return True on success."""
        self.get_logger().info(f'Planning to {label}: {[round(v,4) for v in positions]}')
        goal = self._build_goal(positions)

        future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error(f'{label}: goal rejected by move_group')
            return False

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result

        if result.error_code.val == 1:  # MoveItErrorCodes.SUCCESS
            self.get_logger().info(
                f'{label}: SUCCESS  (plan time {result.planning_time:.3f}s)')
            return True

        self.get_logger().error(
            f'{label}: FAILED  (error_code={result.error_code.val})')
        return False

    def run(self):
        """Execute the A → B sequence."""
        a = list(self.get_parameter('joint_target_a').get_parameter_value().double_array_value)
        b = list(self.get_parameter('joint_target_b').get_parameter_value().double_array_value)

        self.get_logger().info('--- Starting point-to-point sequence ---')
        ok_a = self.move_to('A', a)
        if not ok_a:
            self.get_logger().error('Stopped: failed to reach A')
            return
        ok_b = self.move_to('B', b)
        if ok_b:
            self.get_logger().info('--- Sequence complete: A → B done ---')
        else:
            self.get_logger().error('Stopped: failed to reach B')


def main(args=None):
    rclpy.init(args=args)
    node = PointToPoint()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
