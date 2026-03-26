#!/usr/bin/env python3
"""Point-to-point joint-space controller for PincherX-100.

Drives the arm directly via the Interbotix XS SDK (no MoveIt required).

Prerequisite — xs_sdk must already be running:
    ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=px100

Run:
    ros2 run arm_planner point_to_point --ros-args -r __ns:=/px100 \
        -p joint_target_a:="[0.0, 0.0, 0.0, 0.0]" \
        -p joint_target_b:="[0.5, -0.3, 0.4, -0.2]"
        0.0, 0.95, 0.50, 0.10

Joint order: [waist, shoulder, elbow, wrist_angle]  (radians)
"""

import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from interbotix_xs_msgs.msg import JointGroupCommand
from interbotix_xs_msgs.srv import (
    RobotInfo,
    TorqueEnable,
    RegisterValues,
)

ARM_GROUP = 'arm'
ARM_JOINTS = ['waist', 'shoulder', 'elbow', 'wrist_angle']

# Named poses (radians)
HOME    = [0.0,  0.0,   0.0,    0.0]
SLEEP   = [0.0, -1.88,  1.5,    0.8]
UPRIGHT = [0.0,  0.0,  -1.5708, 0.0]

POSITION_TOLERANCE = 0.15   # rad
SETTLE_TIMEOUT     = 8.0    # seconds


class PointToPoint(Node):
    """Move the arm from its current pose to target A, then to target B."""

    def __init__(self):
        super().__init__('point_to_point')

        self.declare_parameter('joint_target_a', HOME)
        self.declare_parameter('joint_target_b', UPRIGHT)
        self.declare_parameter('moving_time', 2.0)
        self.declare_parameter('accel_time', 0.3)

        # Publisher for arm joint commands
        self._pub = self.create_publisher(
            JointGroupCommand, 'commands/joint_group', 10)

        # Joint-state subscriber
        self._joint_positions: dict[str, float] = {}
        self._js_sub = self.create_subscription(
            JointState, 'joint_states', self._js_cb, 10)

        # Service clients
        self._torque_cli = self.create_client(TorqueEnable, 'torque_enable')
        self._reg_cli    = self.create_client(RegisterValues, 'set_motor_registers')
        self._info_cli   = self.create_client(RobotInfo, 'get_robot_info')

        self.get_logger().info('Waiting for xs_sdk services …')
        self._torque_cli.wait_for_service()
        self._reg_cli.wait_for_service()
        self._info_cli.wait_for_service()
        self.get_logger().info('Connected to xs_sdk.')

        # Wait for first joint state
        self._wait_for_joint_states()

    # ── callbacks ────────────────────────────────────────────────────────

    def _js_cb(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            self._joint_positions[name] = pos

    def _wait_for_joint_states(self):
        self.get_logger().info('Waiting for joint_states …')
        while not all(j in self._joint_positions for j in ARM_JOINTS):
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info('Joint states received.')

    # ── service helpers ──────────────────────────────────────────────────

    def _call_sync(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def _set_profile(self, moving_time_ms: int, accel_time_ms: int):
        """Set Profile_Velocity and Profile_Acceleration on the arm group."""
        for reg, val in [('Profile_Velocity', moving_time_ms),
                         ('Profile_Acceleration', accel_time_ms)]:
            req = RegisterValues.Request()
            req.cmd_type = 'group'
            req.name = ARM_GROUP
            req.reg = reg
            req.value = val
            self._call_sync(self._reg_cli, req)

    def _torque_on(self):
        req = TorqueEnable.Request()
        req.cmd_type = 'group'
        req.name = ARM_GROUP
        req.enable = True
        self._call_sync(self._torque_cli, req)

    # ── motion ───────────────────────────────────────────────────────────

    def _at_target(self, target: list[float]) -> bool:
        return all(
            abs(self._joint_positions.get(j, float('inf')) - t) < POSITION_TOLERANCE
            for j, t in zip(ARM_JOINTS, target))

    def move_to(self, label: str, positions: list[float]) -> bool:
        """Command arm to joint positions; block until reached or timeout."""
        self.get_logger().info(
            f'Moving to {label}: {[round(v, 4) for v in positions]}')

        msg = JointGroupCommand()
        msg.name = ARM_GROUP
        msg.cmd = [float(p) for p in positions]
        self._pub.publish(msg)

        t0 = time.monotonic()
        while time.monotonic() - t0 < SETTLE_TIMEOUT:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._at_target(positions):
                self.get_logger().info(f'{label}: OK')
                return True

        self.get_logger().error(f'{label}: timed out')
        return False

    # ── sequence ─────────────────────────────────────────────────────────

    def run(self):
        moving_ms = int(self.get_parameter('moving_time').value * 1000)
        accel_ms  = int(self.get_parameter('accel_time').value * 1000)
        self._torque_on()
        self._set_profile(moving_ms, accel_ms)

        a = list(self.get_parameter('joint_target_a').value)
        b = list(self.get_parameter('joint_target_b').value)

        self.get_logger().info('--- Starting point-to-point sequence ---')
        if not self.move_to('A', a):
            self.get_logger().error('Stopped: failed to reach A')
            return
        if not self.move_to('B', b):
            self.get_logger().error('Stopped: failed to reach B')
            return
        self.get_logger().info('--- Sequence complete: A → B done ---')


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
