#!/usr/bin/env python3
"""Place sequence for PincherX-100 (second half of pick-and-place).

Assumes the arm is already holding an object at the current position
(e.g. after manual Pre-Grep via the UI).

Steps: Lift → Rotate → PlaceHigh → Release → Sleep (gripper stays open)

Prerequisite — xs_sdk must already be running:
    ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=px100

Run:
    ros2 run arm_planner pregrep_place --ros-args -r __ns:=/px100

Joint order: [waist, shoulder, elbow, wrist_angle]  (radians)
"""

import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from interbotix_xs_msgs.msg import JointGroupCommand, JointSingleCommand
from interbotix_xs_msgs.srv import OperatingModes, TorqueEnable, RegisterValues

ARM_GROUP = 'arm'
ARM_JOINTS = ['waist', 'shoulder', 'elbow', 'wrist_angle']

# Arm waypoints  [waist, shoulder, elbow, wrist_angle]  rad
# ── Conservative test values (small angles, slow moves) ──
# HOME       = [ 0.00,  0.00,  0.00,  0.00]   # resting
# REACH      = [ 0.00, -0.50,  0.50,  0.50]   # arm extended toward object
# LOWER      = [ 0.00, -1.00,  1.20,  0.80]   # gripper near ground
# LIFT       = [ 0.00, -0.50,  0.50,  0.50]   # clear of ground with object
# ROTATE     = [ 2.62, -0.50,  0.50,  0.50]   # ≈150° toward trash bag
# PLACE_HIGH = [ 2.62, -0.30,  0.30,  0.30]   # over bag opening

# Matches UI preset Sleep (arm joints only): [waist, shoulder, elbow, wrist_angle]
SLEEP      = [ 0.00, -1.88,  1.50,  0.80]
LIFT       = [ 0.00, -0.50,  0.40,  0.10]   # raise arm above mount board
ROTATE     = [ -2.92, -0.90,  0.25,  0.10]   # rotated, still raised high
PLACE_HIGH = [ -3.62, -0.90,  0.20,  0.15]   # gripper raised above home level

# Gripper commands (PWM effort)
GRIPPER_OPEN_PWM  =  380

POSITION_TOLERANCE = 0.35   # rad
SETTLE_TIMEOUT     = 8.0    # seconds
GRIPPER_DELAY      = 3.0    # seconds to let gripper finish
GRIP_SETTLE_DELAY  = 1.5    # seconds to pause before grip/release


class PickAndPlace(Node):

    def __init__(self):
        super().__init__('pick_and_place')

        # Arm joint-group publisher
        self._arm_pub = self.create_publisher(
            JointGroupCommand, 'commands/joint_group', 10)
        # Gripper single-joint publisher
        self._grip_pub = self.create_publisher(
            JointSingleCommand, 'commands/joint_single', 10)

        # Joint-state subscriber
        self._joint_positions: dict[str, float] = {}
        self._js_sub = self.create_subscription(
            JointState, 'joint_states', self._js_cb, 10)

        # Service clients
        self._torque_cli = self.create_client(TorqueEnable, 'torque_enable')
        self._reg_cli    = self.create_client(RegisterValues, 'set_motor_registers')

        self.get_logger().info('Waiting for xs_sdk services …')
        self._torque_cli.wait_for_service()
        self._reg_cli.wait_for_service()
        self.get_logger().info('Connected to xs_sdk.')

        self._wait_for_joint_states()
        self.get_logger().info('Ready.')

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

        req2 = TorqueEnable.Request()
        req2.cmd_type = 'single'
        req2.name = 'gripper'
        req2.enable = True
        self._call_sync(self._torque_cli, req2)

    # ── motion ───────────────────────────────────────────────────────────

    def _at_target(self, target: list[float]) -> bool:
        return all(
            abs(self._joint_positions.get(j, float('inf')) - t) < POSITION_TOLERANCE
            for j, t in zip(ARM_JOINTS, target))

    def _arm_move(self, label: str, positions: list[float],
                  moving_ms: int = 2000, accel_ms: int = 300) -> bool:
        self._set_profile(moving_ms, accel_ms)

        self.get_logger().info(
            f'{label}: {[round(v, 4) for v in positions]}')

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
        # Give the gripper time to actuate (no position feedback for PWM mode)
        time.sleep(GRIPPER_DELAY)
        self.get_logger().info(f'{label}: OK')
        return True

    def _abort(self):
        self.get_logger().error('!!! Sequence ABORTED !!!')

    # ── sequence ─────────────────────────────────────────────────────────

    def run(self):
        mode_cli = self.create_client(OperatingModes, 'set_operating_modes')
        mode_cli.wait_for_service(timeout_sec=5.0)

        # Set waist to extended position mode (multi-turn, allows beyond ±π)
        req = OperatingModes.Request()
        req.cmd_type = 'single'
        req.name = 'waist'
        req.mode = 'ext_position'
        req.profile_type = 'time'
        req.profile_velocity = 2000
        req.profile_acceleration = 300
        self._call_sync(mode_cli, req)

        # Set gripper to PWM mode for effort-based grasping
        req = OperatingModes.Request()
        req.cmd_type = 'single'
        req.name = 'gripper'
        req.mode = 'pwm'
        req.profile_type = 'velocity'
        req.profile_velocity = 0
        req.profile_acceleration = 0
        self._call_sync(mode_cli, req)

        self._torque_on()

        log = self.get_logger().info
        log('=== Place sequence START ===')

        # Phase 1: Lift and rotate to bin
        log('>>> PHASE 1: Lift and rotate to bin')
        ok = (
            self._arm_move('Lift',      LIFT,       moving_ms=1500, accel_ms=300)  and
            self._arm_move('Rotate',    ROTATE,     moving_ms=2000, accel_ms=300)
        )
        if not ok: return self._abort()
        time.sleep(2.0)  # let arm fully settle after rotation

        # Phase 2: Place and release
        log('>>> PHASE 2: Place and release')
        ok = self._arm_move('PlaceHigh', PLACE_HIGH, moving_ms=3000, accel_ms=500)
        if not ok: return self._abort()
        time.sleep(GRIP_SETTLE_DELAY)
        ok = self._grip('Release', GRIPPER_OPEN_PWM)
        if not ok: return self._abort()

        # Phase 3: Return to Sleep (folded rest pose, same as UI Sleep preset)
        log('>>> PHASE 3: Return Sleep')
        ok = self._arm_move('Sleep',     SLEEP,      moving_ms=2000, accel_ms=300)

        if not ok:
            return self._abort()
        self.get_logger().info('=== Place sequence DONE ===')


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
