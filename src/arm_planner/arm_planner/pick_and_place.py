#!/usr/bin/env python3
"""Pick-and-place sequence for PincherX-100.

Steps: Home → Open → Reach → Lower → Grasp → Lift → Rotate → PlaceHigh → Release → Home

Prerequisite — MoveIt must already be running:
    ros2 launch px100_planner px100_moveit.launch.py

Run:
    ros2 run arm_planner pick_and_place --ros-args -r __ns:=/px100

Joint order: [waist, shoulder, elbow, wrist_angle]  (radians)
"""

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, PlanningOptions
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


ARM_JOINTS = ['waist', 'shoulder', 'elbow', 'wrist_angle']

# Arm waypoints  [waist, shoulder, elbow, wrist_angle]  rad
HOME       = [ 0.00,  0.00,  0.00,  0.00]   # resting
REACH      = [ 0.00, -0.50,  0.50,  0.50]   # arm extended toward object
LOWER      = [ 0.00, -1.00,  1.20,  0.80]   # gripper near ground
LIFT       = [ 0.00, -0.50,  0.50,  0.50]   # clear of ground with object
ROTATE     = [ 2.62, -0.50,  0.50,  0.50]   # ≈150° toward trash bag
PLACE_HIGH = [ 2.62, -0.30,  0.30,  0.30]   # over bag opening

OPEN  = 0.035   # left_finger open  (rad) — tune if needed
CLOSE = 0.000   # left_finger closed (rad)


class PickAndPlace(Node):

    def __init__(self):
        super().__init__('pick_and_place')
        self._arm     = ActionClient(self, MoveGroup, 'move_action')
        self._gripper = ActionClient(self, FollowJointTrajectory,
                                     'fake_gripper_controller/follow_joint_trajectory')
        self._arm.wait_for_server()
        self._gripper.wait_for_server()
        self.get_logger().info('Ready.')

    # ── goal builders ──────────────────────────────────────────────────

    def _arm_goal(self, positions, vel=0.4, acc=0.4):
        req = MotionPlanRequest()
        req.group_name                      = 'interbotix_arm'
        req.num_planning_attempts           = 10
        req.allowed_planning_time           = 5.0
        req.max_velocity_scaling_factor     = vel
        req.max_acceleration_scaling_factor = acc

        c = Constraints()
        for jname, pos in zip(ARM_JOINTS, positions):
            jc = JointConstraint()
            jc.joint_name = jname; jc.position = float(pos)
            jc.tolerance_above = jc.tolerance_below = 0.01
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        req.goal_constraints.append(c)

        g = MoveGroup.Goal()
        g.request = req
        g.planning_options = PlanningOptions()
        g.planning_options.plan_only       = False
        g.planning_options.replan          = True
        g.planning_options.replan_attempts = 3
        return g

    def _gripper_goal(self, position):
        traj = JointTrajectory()
        traj.joint_names = ['left_finger']
        pt = JointTrajectoryPoint()
        pt.positions       = [float(position)]
        pt.time_from_start = Duration(sec=1)
        traj.points.append(pt)
        return FollowJointTrajectory.Goal(trajectory=traj)

    # ── shared executor ───────────────────────────────────────────────

    def _exec(self, client, label, goal, ok_fn):
        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        h = fut.result()
        if not h.accepted:
            self.get_logger().error(f'{label}: rejected'); return False
        rclpy.spin_until_future_complete(self, (rf := h.get_result_async()))
        ok = ok_fn(rf.result().result)
        (self.get_logger().info if ok else self.get_logger().error)(
            f'{label}: {"OK" if ok else "FAILED"}')
        return ok

    def _arm_exec(self, label, positions, vel=0.4, acc=0.4):
        return self._exec(self._arm, label, self._arm_goal(positions, vel, acc),
                          lambda r: r.error_code.val == 1)

    def _grip_exec(self, label, position):
        return self._exec(self._gripper, label, self._gripper_goal(position),
                          lambda r: r.error_code == 0)

    # ── sequence ──────────────────────────────────────────────────────

    def run(self):
        self.get_logger().info('=== Pick-and-place START ===')

        ok = (
            self._arm_exec ('Home',      HOME,       vel=0.3)          and
            self._grip_exec('Open',      OPEN)                         and
            self._arm_exec ('Reach',     REACH)                        and
            self._arm_exec ('Lower',     LOWER,      vel=0.2, acc=0.2) and
            self._grip_exec('Close',     CLOSE)                        and
            self._arm_exec ('Lift',      LIFT)                         and
            self._arm_exec ('Rotate',    ROTATE,     vel=0.3)          and
            self._arm_exec ('PlaceHigh', PLACE_HIGH, vel=0.2, acc=0.2) and
            self._grip_exec('Release',   OPEN)                         and
            self._arm_exec ('Home',      HOME,       vel=0.3)
        )

        if not ok:
            self.get_logger().error('Sequence aborted.')
            return
        self.get_logger().info('=== Pick-and-place DONE ===')


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlace()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
