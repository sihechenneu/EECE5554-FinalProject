#!/usr/bin/env python3
"""PickUp action server for PincherX-100.

Wraps the arm_planner pick-and-place sequence (Interbotix XS SDK direct
joint control) behind a ROS 2 action so the mission state machine can
trigger it.

Prerequisite: xs_sdk must already be running (launched by pi.launch.py).
This node must be launched in the /px100 namespace so that the SDK topics
(commands/joint_group, commands/joint_single, joint_states) and services
(torque_enable, set_motor_registers, set_operating_modes) resolve correctly.
"""

import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from core_interfaces.action import PickUp
from sensor_msgs.msg import JointState
from interbotix_xs_msgs.msg import JointGroupCommand, JointSingleCommand
from interbotix_xs_msgs.srv import OperatingModes, TorqueEnable, RegisterValues

ARM_GROUP = 'arm'
ARM_JOINTS = ['waist', 'shoulder', 'elbow', 'wrist_angle']

# Arm waypoints [waist, shoulder, elbow, wrist_angle] (rad)
HOME       = [ 0.00,  0.00,  0.00,  0.00]
SLEEP      = [ 0.00, -1.88,  1.50,  0.80]
REACH      = [ 0.00,  0.45,  0.25,  0.05]
LOWER      = [ 0.00,  1.05,  0.40,  0.10]
LIFT       = [ 0.00, -0.50,  0.40,  0.10]
ROTATE     = [-2.92, -0.90,  0.25,  0.10]
PLACE_HIGH = [-3.62, -0.90,  0.20,  0.15]

GRIPPER_OPEN_PWM  =  380
GRIPPER_CLOSE_PWM = -380

POSITION_TOLERANCE = 0.35   # rad
SETTLE_TIMEOUT     = 8.0    # seconds
GRIPPER_DELAY      = 3.0    # seconds
GRIP_SETTLE_DELAY  = 1.5    # seconds


class PX100ArmController(Node):
    def __init__(self):
        super().__init__('px100_arm_controller')
        self.cb_group = ReentrantCallbackGroup()

        # ── Action server (advertised at /pickup_trash) ──────────────────
        self._action_server = ActionServer(
            self, PickUp, 'pickup_trash',
            self.execute_callback,
            callback_group=self.cb_group
        )

        # ── Arm SDK interface ────────────────────────────────────────────
        self._arm_pub = self.create_publisher(
            JointGroupCommand, 'commands/joint_group', 10)
        self._grip_pub = self.create_publisher(
            JointSingleCommand, 'commands/joint_single', 10)

        self._joint_positions: dict[str, float] = {}
        self.create_subscription(
            JointState, 'joint_states', self._js_cb, 10)

        self._torque_cli = self.create_client(TorqueEnable, 'torque_enable')
        self._reg_cli = self.create_client(RegisterValues, 'set_motor_registers')
        self._mode_cli = self.create_client(OperatingModes, 'set_operating_modes')

        self._sdk_ready = False
        self.get_logger().info('PX100 Arm Controller started. Waiting for xs_sdk...')

    # ── Joint state callback ─────────────────────────────────────────────

    def _js_cb(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            self._joint_positions[name] = pos

    # ── SDK helpers ──────────────────────────────────────────────────────

    def _ensure_sdk_ready(self) -> bool:
        if self._sdk_ready:
            return True

        if not self._torque_cli.service_is_ready():
            self.get_logger().warn('torque_enable service not ready')
            return False
        if not self._reg_cli.service_is_ready():
            self.get_logger().warn('set_motor_registers service not ready')
            return False
        if not self._mode_cli.service_is_ready():
            self.get_logger().warn('set_operating_modes service not ready')
            return False
        if not all(j in self._joint_positions for j in ARM_JOINTS):
            self.get_logger().warn('Joint states not received yet')
            return False

        # Set waist to extended position mode (multi-turn)
        req = OperatingModes.Request()
        req.cmd_type = 'single'
        req.name = 'waist'
        req.mode = 'ext_position'
        req.profile_type = 'time'
        req.profile_velocity = 2000
        req.profile_acceleration = 300
        self._call_sync(self._mode_cli, req)

        # Set gripper to PWM mode
        req = OperatingModes.Request()
        req.cmd_type = 'single'
        req.name = 'gripper'
        req.mode = 'pwm'
        req.profile_type = 'velocity'
        req.profile_velocity = 0
        req.profile_acceleration = 0
        self._call_sync(self._mode_cli, req)

        # Torque on
        for cmd_type, name in [('group', ARM_GROUP), ('single', 'gripper')]:
            req = TorqueEnable.Request()
            req.cmd_type = cmd_type
            req.name = name
            req.enable = True
            self._call_sync(self._torque_cli, req)

        self._sdk_ready = True
        self.get_logger().info('xs_sdk ready — arm initialised.')
        return True

    def _call_sync(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def _set_profile(self, moving_time_ms: int, accel_time_ms: int):
        for reg, val in [('Profile_Velocity', moving_time_ms),
                         ('Profile_Acceleration', accel_time_ms)]:
            req = RegisterValues.Request()
            req.cmd_type = 'group'
            req.name = ARM_GROUP
            req.reg = reg
            req.value = val
            self._call_sync(self._reg_cli, req)

    def _at_target(self, target: list[float]) -> bool:
        return all(
            abs(self._joint_positions.get(j, float('inf')) - t) < POSITION_TOLERANCE
            for j, t in zip(ARM_JOINTS, target))

    def _arm_move(self, label: str, positions: list[float],
                  moving_ms: int = 2000, accel_ms: int = 300) -> bool:
        self._set_profile(moving_ms, accel_ms)
        self.get_logger().info(f'{label}: {[round(v, 4) for v in positions]}')

        msg = JointGroupCommand()
        msg.name = ARM_GROUP
        msg.cmd = [float(p) for p in positions]
        self._arm_pub.publish(msg)

        t0 = time.monotonic()
        while time.monotonic() - t0 < SETTLE_TIMEOUT:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._at_target(positions):
                self.get_logger().info(f'{label}: OK')
                return True

        self.get_logger().error(f'{label}: timed out')
        return False

    def _grip(self, label: str, pwm: int) -> bool:
        self.get_logger().info(f'{label}: PWM={pwm}')
        msg = JointSingleCommand()
        msg.name = 'gripper'
        msg.cmd = float(pwm)
        self._grip_pub.publish(msg)
        time.sleep(GRIPPER_DELAY)
        self.get_logger().info(f'{label}: OK')
        return True

    # ── Action execution ─────────────────────────────────────────────────

    def execute_callback(self, goal_handle):
        tp = goal_handle.request.target_position
        self.get_logger().info(
            f'PickUp request: target=({tp.x:.2f}, {tp.y:.2f}, {tp.z:.2f})')

        feedback = PickUp.Feedback()
        result = PickUp.Result()

        if not self._ensure_sdk_ready():
            self.get_logger().error('xs_sdk not ready — aborting pickup')
            goal_handle.abort()
            result.success = False
            return result

        def fb(status):
            feedback.status = status
            goal_handle.publish_feedback(feedback)
            self.get_logger().info(f'  [{status}]')

        def fail(reason):
            self.get_logger().error(f'Pickup FAILED: {reason}')
            # Return arm home before reporting failure
            self._arm_move('Home (recovery)', HOME, moving_ms=2000, accel_ms=300)
            goal_handle.abort()
            result.success = False
            return result

        # Phase 1: Home + open gripper
        fb('Initialising — homing arm')
        if not self._arm_move('Home', HOME):
            return fail('Home failed')
        if not self._grip('Open', GRIPPER_OPEN_PWM):
            return fail('Gripper open failed')

        # Phase 2: Reach and lower to grasp
        fb('Reaching toward object')
        if not self._arm_move('Reach', REACH, moving_ms=1500, accel_ms=300):
            return fail('Reach failed')

        fb('Lowering to grasp')
        if not self._arm_move('Lower', LOWER, moving_ms=2500, accel_ms=500):
            return fail('Lower failed')
        time.sleep(GRIP_SETTLE_DELAY)

        fb('Grasping')
        if not self._grip('Close', GRIPPER_CLOSE_PWM):
            return fail('Grasp failed')

        # Phase 3: Lift and rotate to bin
        fb('Lifting')
        if not self._arm_move('Lift', LIFT, moving_ms=1500, accel_ms=300):
            return fail('Lift failed')

        fb('Rotating to deposit')
        if not self._arm_move('Rotate', ROTATE, moving_ms=2000, accel_ms=300):
            return fail('Rotate failed')
        time.sleep(2.0)

        # Phase 4: Place and release
        fb('Placing')
        if not self._arm_move('PlaceHigh', PLACE_HIGH, moving_ms=3000, accel_ms=500):
            return fail('Place failed')
        time.sleep(GRIP_SETTLE_DELAY)

        fb('Releasing')
        if not self._grip('Release', GRIPPER_OPEN_PWM):
            return fail('Release failed')

        # Phase 5: Return to sleep pose (compact, out of camera view)
        fb('Returning to sleep')
        if not self._arm_move('Sleep', SLEEP, moving_ms=2000, accel_ms=300):
            return fail('Return to sleep failed')

        self.get_logger().info('=== Pick-and-place DONE ===')
        goal_handle.succeed()
        result.success = True
        return result


def main(args=None):
    rclpy.init(args=args)
    node = PX100ArmController()
    executor = MultiThreadedExecutor()
    try:
        rclpy.spin(node, executor=executor)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
