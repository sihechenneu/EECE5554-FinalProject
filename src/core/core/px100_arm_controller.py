#!/usr/bin/env python3
"""PickUp action server for PincherX-100.

Uses the same 3D IK as scripts/standalone_pickup (``core.pickup_arm_config``).
  - ``target_position`` is expressed in ``target_frame`` (default ``px100/base_link``,
    i.e. arm base — same convention as standalone).
  - Transforms to ``arm_base_frame`` when ``target_frame`` differs; then optionally
    overrides z with ``pick_grasp_z`` when ``use_fixed_grasp_z`` is true.

Prerequisite: xs_sdk running under /px100 namespace.
"""

import math
import threading
import time

import rclpy
import rclpy.time
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration

import tf2_ros
from tf2_geometry_msgs import do_transform_point
from geometry_msgs.msg import PointStamped

from core.pickup_arm_config import (
    ARM_GROUP,
    ARM_JOINTS,
    GRIPPER_CLOSE_PWM,
    GRIPPER_HOLD_PWM,
    GRIPPER_OPEN_PWM,
    GRIPPER_STOP_PWM,
    GRIPPER_DELAY,
    GRIP_SETTLE_DELAY,
    HOME,
    LIFT,
    PITCH_MAX,
    PITCH_MIN,
    PLACE_HIGH,
    POSITION_TOLERANCE,
    REACH,
    ROTATE,
    SETTLE_TIMEOUT,
    SLEEP,
    solve_ik,
)
from core_interfaces.action import PickUp
from sensor_msgs.msg import JointState
from interbotix_xs_msgs.msg import JointGroupCommand, JointSingleCommand
from interbotix_xs_msgs.srv import OperatingModes, Reboot, TorqueEnable, RegisterValues

class PX100ArmController(Node):
    def __init__(self):
        super().__init__('px100_arm_controller')
        self.cb_group = ReentrantCallbackGroup()

        # Frame of PickUp.goal.target_position (mission default: px100/base_link, like standalone)
        self.declare_parameter('target_frame', 'px100/base_link')
        self.declare_parameter('arm_base_frame', 'px100/base_link')
        self.declare_parameter('use_fixed_grasp_z', True)
        self.declare_parameter('pick_grasp_z', -0.11)
        self.declare_parameter('pitch_max', PITCH_MAX)
        self.declare_parameter('pitch_min', PITCH_MIN)

        self._action_server = ActionServer(
            self, PickUp, 'pickup_trash',
            self.execute_callback,
            callback_group=self.cb_group
        )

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
        self._reboot_cli = self.create_client(Reboot, 'reboot_motors')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self._sdk_ready = False
        self._pickup_lock = threading.Lock()
        tf_ = self.get_parameter('target_frame').value
        af = self.get_parameter('arm_base_frame').value
        gz = self.get_parameter('pick_grasp_z').value
        uf = self.get_parameter('use_fixed_grasp_z').value
        self.get_logger().info(
            f'PX100 Arm Controller: IK pickup; goal "{tf_}" → "{af}" '
            f'(pick_grasp_z={gz}, use_fixed_grasp_z={uf})'
        )

    def _js_cb(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            self._joint_positions[name] = pos

    def _goal_point_to_arm_base(self, tp) -> tuple[float, float, float] | None:
        src = self.get_parameter('target_frame').value
        dst = self.get_parameter('arm_base_frame').value
        if src == dst:
            return float(tp.x), float(tp.y), float(tp.z)
        pt = PointStamped()
        pt.header.frame_id = src
        pt.header.stamp = self.get_clock().now().to_msg()
        pt.point.x = float(tp.x)
        pt.point.y = float(tp.y)
        pt.point.z = float(tp.z)
        try:
            tf = self.tf_buffer.lookup_transform(
                dst, src, rclpy.time.Time(), Duration(seconds=0.0))
            out = do_transform_point(pt, tf)
            return float(out.point.x), float(out.point.y), float(out.point.z)
        except Exception as e:
            self.get_logger().error(f'TF {src} → {dst} failed: {e}')
            return None

    def _plan_pick_poses(self, tx: float, ty: float, tz: float):
        p_max = float(self.get_parameter('pitch_max').value)
        p_min = float(self.get_parameter('pitch_min').value)

        self.get_logger().info(
            f'IK target (arm base): ({tx:.3f}, {ty:.3f}, {tz:.3f}) m'
        )

        lower_joints, solved_pitch, lower_ok = solve_ik(
            tx, ty, tz, pitch_max=p_max, pitch_min=p_min)
        if not lower_ok:
            self.get_logger().error(
                f'IK failed for LOWER at ({tx:.3f}, {ty:.3f}, {tz:.3f})')
            return None

        waist = math.atan2(ty, tx)
        reach_joints = [waist, REACH[1], REACH[2], REACH[3]]
        lift_joints = [waist, LIFT[1], LIFT[2], LIFT[3]]

        self.get_logger().info(f'REACH: {[round(v, 4) for v in reach_joints]}')
        self.get_logger().info(
            f'LOWER (IK): {[round(v, 4) for v in lower_joints]} '
            f'(pitch={solved_pitch:.2f} rad)')
        self.get_logger().info(f'LIFT: {[round(v, 4) for v in lift_joints]}')

        return reach_joints, lower_joints, lift_joints

    def _ensure_sdk_ready(self) -> bool:
        if self._sdk_ready:
            return True

        # Match scripts/standalone_pickup.py: wait for services, then joint_states
        if not self._torque_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('torque_enable service not ready')
            return False
        if not self._reg_cli.wait_for_service(timeout_sec=0.0):
            return False
        if not self._mode_cli.wait_for_service(timeout_sec=0.0):
            return False

        t0 = time.monotonic()
        while (
            time.monotonic() - t0 < 2.0
            and not all(j in self._joint_positions for j in ARM_JOINTS)
        ):
            time.sleep(0.05)

        if not all(j in self._joint_positions for j in ARM_JOINTS):
            self.get_logger().warn('Joint states not received yet (waiting...)')
            return False

        if not self._apply_joint_modes_and_torque():
            return False

        self._sdk_ready = True
        self.get_logger().info('xs_sdk ready — arm initialised.')
        return True

    def _apply_joint_modes_and_torque(self) -> bool:
        req = OperatingModes.Request()
        req.cmd_type = 'single'
        req.name = 'waist'
        req.mode = 'ext_position'
        req.profile_type = 'time'
        req.profile_velocity = 2000
        req.profile_acceleration = 300
        if self._call_sync(self._mode_cli, req) is None:
            return False

        req = OperatingModes.Request()
        req.cmd_type = 'single'
        req.name = 'gripper'
        req.mode = 'pwm'
        req.profile_type = 'velocity'
        req.profile_velocity = 0
        req.profile_acceleration = 0
        if self._call_sync(self._mode_cli, req) is None:
            return False

        for cmd_type, name in [('group', ARM_GROUP), ('single', 'gripper')]:
            req = TorqueEnable.Request()
            req.cmd_type = cmd_type
            req.name = name
            req.enable = True
            if self._call_sync(self._torque_cli, req) is None:
                return False

        return True

    def _pre_pickup_revive(self) -> bool:
        if self._reboot_cli.wait_for_service(timeout_sec=2.0):
            self._recover_gripper()
        else:
            self.get_logger().warn(
                'reboot_motors not ready — skipping gripper smart-reboot')

        if not self._apply_joint_modes_and_torque():
            self.get_logger().error('Failed to reapply arm/gripper modes and torque')
            return False
        time.sleep(0.1)
        self.get_logger().info('Pre-pickup revive complete.')
        return True

    def _call_sync(self, client, request, timeout_sec: float = 3.0):
        future = client.call_async(request)
        t0 = time.monotonic()
        while not future.done():
            if time.monotonic() - t0 > timeout_sec:
                srv_name = getattr(client, 'srv_name', getattr(client, 'service_name', 'unknown service'))
                self.get_logger().error(
                    f'Service call to {srv_name} timed out after {timeout_sec:.1f}s')
                return None
            time.sleep(0.01)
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
            time.sleep(0.05)
            if self._at_target(positions):
                self.get_logger().info(f'{label}: OK')
                return True

        self.get_logger().error(f'{label}: timed out')
        return False

    def _recover_gripper(self):
        req = Reboot.Request()
        req.cmd_type = 'single'
        req.name = 'gripper'
        req.enable = True
        req.smart_reboot = True
        self._call_sync(self._reboot_cli, req)

        req2 = OperatingModes.Request()
        req2.cmd_type = 'single'
        req2.name = 'gripper'
        req2.mode = 'pwm'
        req2.profile_type = 'velocity'
        req2.profile_velocity = 0
        req2.profile_acceleration = 0
        self._call_sync(self._mode_cli, req2)

    def _publish_gripper_pwm(self, pwm: int) -> None:
        msg = JointSingleCommand()
        msg.name = 'gripper'
        msg.cmd = float(pwm)
        self._grip_pub.publish(msg)

    def _grip(self, label: str, pwm: int, post_pwm: int = GRIPPER_STOP_PWM) -> bool:
        self.get_logger().info(f'{label}: PWM={pwm}')
        self._publish_gripper_pwm(pwm)
        time.sleep(GRIPPER_DELAY)
        if post_pwm != pwm:
            self._publish_gripper_pwm(post_pwm)
            self.get_logger().info(f'{label}: post PWM={post_pwm}')
        self.get_logger().info(f'{label}: OK')
        return True

    def execute_callback(self, goal_handle):
        if not self._pickup_lock.acquire(blocking=False):
            self.get_logger().warn('PickUp request rejected: pickup already in progress')
            goal_handle.abort()
            result = PickUp.Result()
            result.success = False
            return result

        tp = goal_handle.request.target_position
        feedback = PickUp.Feedback()
        result = PickUp.Result()

        try:
            tf_name = self.get_parameter('target_frame').value
            self.get_logger().info(
                f'PickUp request ({tf_name}): ({tp.x:.3f}, {tp.y:.3f}, {tp.z:.3f})')

            if not self._ensure_sdk_ready():
                self.get_logger().error('xs_sdk not ready — aborting pickup')
                goal_handle.abort()
                result.success = False
                return result

            arm_pt = self._goal_point_to_arm_base(tp)
            if arm_pt is None:
                goal_handle.abort()
                result.success = False
                return result

            ax, ay, az = arm_pt
            if self.get_parameter('use_fixed_grasp_z').value:
                az = float(self.get_parameter('pick_grasp_z').value)
                self.get_logger().info(
                    f'Arm frame after TF (x,y use transformed): ({ax:.3f}, {ay:.3f}), '
                    f'z fixed for IK: {az:.3f}'
                )

            plan = self._plan_pick_poses(ax, ay, az)
            if plan is None:
                self._arm_move('Home (recovery)', HOME, moving_ms=2000, accel_ms=300)
                goal_handle.abort()
                result.success = False
                return result
            reach_joints, lower_joints, lift_joints = plan

            if not self._pre_pickup_revive():
                goal_handle.abort()
                result.success = False
                return result

            def fb(status):
                feedback.status = status
                goal_handle.publish_feedback(feedback)
                self.get_logger().info(f'  [{status}]')

            def fail(reason):
                self.get_logger().error(f'Pickup FAILED: {reason}')
                self._publish_gripper_pwm(GRIPPER_STOP_PWM)
                self._arm_move('Home (recovery)', HOME, moving_ms=2000, accel_ms=300)
                goal_handle.abort()
                result.success = False
                return result

            fb('Initialising — homing arm')
            if not self._arm_move('Home', HOME):
                return fail('Home failed')
            if not self._grip('Open', GRIPPER_OPEN_PWM):
                return fail('Gripper open failed')

            fb('Reaching toward object (IK reach)')
            if not self._arm_move('Reach', reach_joints, moving_ms=1500, accel_ms=300):
                return fail('Reach failed')

            fb('Lowering to grasp (IK)')
            if not self._arm_move('Lower', lower_joints, moving_ms=2500, accel_ms=500):
                return fail('Lower failed')
            time.sleep(GRIP_SETTLE_DELAY)

            fb('Grasping')
            if not self._grip('Close', GRIPPER_CLOSE_PWM, post_pwm=GRIPPER_HOLD_PWM):
                return fail('Grasp failed')

            fb('Lifting')
            if not self._arm_move('Lift', lift_joints, moving_ms=1500, accel_ms=300):
                return fail('Lift failed')

            fb('Rotating to deposit')
            if not self._arm_move('Rotate', ROTATE, moving_ms=2000, accel_ms=300):
                return fail('Rotate failed')
            time.sleep(2.0)

            fb('Placing')
            if not self._arm_move('PlaceHigh', PLACE_HIGH, moving_ms=3000, accel_ms=500):
                return fail('Place failed')
            time.sleep(GRIP_SETTLE_DELAY)

            fb('Releasing')
            if not self._grip('Release', GRIPPER_OPEN_PWM):
                return fail('Release failed')

            fb('Returning home')
            if not self._arm_move('Home', HOME, moving_ms=2000, accel_ms=300):
                return fail('Return to home failed')

            fb('Returning to sleep')
            if not self._arm_move('Sleep', SLEEP, moving_ms=2000, accel_ms=300):
                return fail('Return to sleep failed')

            self.get_logger().info('=== Pick-and-place DONE ===')
            goal_handle.succeed()
            result.success = True
            return result
        finally:
            self._pickup_lock.release()


def main(args=None):
    rclpy.init(args=args)
    node = PX100ArmController()
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        rclpy.spin(node, executor=executor)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
