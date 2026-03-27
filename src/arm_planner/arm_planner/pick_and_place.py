#!/usr/bin/env python3
"""Pick-and-place sequence for PincherX-100 with IK-based grasp targeting.

Drives the arm directly via the Interbotix XS SDK (no MoveIt required).
Accepts a 3D target coordinate via ROS 2 parameters and uses Modern Robotics
IK to solve REACH (hover) and LOWER (grasp) joint poses with vertical gripper
orientation (pitch defaults to ~70°, tunable).  All other waypoints remain fixed.

Steps: Home → Open → Reach(IK) → Lower(IK, vertical) → Grasp
       → Lift → Rotate → PlaceHigh → Release → Home

Prerequisite — xs_sdk must already be running:
    ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=px100

Run with mock target (default 0.15, 0.0, 0.02):
    ros2 run arm_planner pick_and_place --ros-args -r __ns:=/px100

Run with custom target:
    ros2 run arm_planner pick_and_place --ros-args -r __ns:=/px100 \
        -p target_x:=0.12 -p target_y:=0.05 -p target_z:=0.03

Joint order: [waist, shoulder, elbow, wrist_angle]  (radians)
"""

import math
import time

import numpy as np
import modern_robotics as mr
import interbotix_xs_modules.mr_descriptions as mrd
import interbotix_common_modules.angle_manipulation as ang

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from interbotix_xs_msgs.msg import JointGroupCommand, JointSingleCommand
from interbotix_xs_msgs.srv import OperatingModes, Reboot, TorqueEnable, RegisterValues

ARM_GROUP = 'arm'
ARM_JOINTS = ['waist', 'shoulder', 'elbow', 'wrist_angle']

# Fixed waypoints  [waist, shoulder, elbow, wrist_angle]  rad
# waist is overridden by IK target direction for REACH and LIFT
HOME       = [ 0.00,  0.00,  0.00,  0.00]   # resting
REACH      = [ 0.00,  0.45,  0.25,  0.05]   # arm extended toward object (pre-lower)
LIFT       = [ 0.00, -0.70,  0.40,  0.10]   # raise arm above mount board
ROTATE     = [-3.45, -1.00,  0.30,  0.10]   # rotated, still raised high
PLACE      = [-3.45, -0.70,  0.35,  0.15]   # lowered into bag from ROTATE

# Gripper commands (PWM effort)
GRIPPER_OPEN_PWM  =  380
GRIPPER_CLOSE_PWM = -380

POSITION_TOLERANCE = 0.30   # rad
SETTLE_TIMEOUT     = 8.0    # seconds
GRIPPER_DELAY      = 3.0    # seconds to let gripper finish
GRIP_SETTLE_DELAY  = 1.5    # seconds to pause before grip/release

# IK defaults — pitch is clamped to [PITCH_MIN, PITCH_MAX]
# Solver sweeps from steepest (most vertical) to shallowest
PITCH_MAX    = 1.4            # ~80°, steepest (preferred)
PITCH_MIN    = 0.9            # ~52°, shallowest (fallback)
PITCH_STEP   = 0.1            # sweep resolution (rad)


# ── IK solver ────────────────────────────────────────────────────────────

_ROBOT_DES = mrd.px100
_REV = 2.0 * math.pi
_IK_GUESSES = [
    [0.0, 0.0, 0.0, 0.0],
    [0.0, math.radians(-120), 0.0, 0.0],
    [0.0, math.radians(120), 0.0, 0.0],
]


def solve_ik(x: float, y: float, z: float,
             pitch_max: float = PITCH_MAX,
             pitch_min: float = PITCH_MIN,
             pitch_step: float = PITCH_STEP,
             ) -> tuple[list[float], float, bool]:
    """Analytical IK for PX100 via Modern Robotics Product-of-Exponentials.

    Sweeps pitch from *pitch_max* (steepest, preferred) down to *pitch_min*
    and returns the first valid solution.

    For the 4-DOF arm, yaw is derived from atan2(y, x).
    Returns (joint_positions, solved_pitch, success).
    """
    yaw = math.atan2(y, x)

    # sweep from steepest to shallowest
    n_steps = max(1, int(round((pitch_max - pitch_min) / pitch_step)) + 1)
    for pitch in np.linspace(pitch_max, pitch_min, n_steps):
        T_sd = np.identity(4)
        T_sd[:3, :3] = ang.eulerAnglesToRotationMatrix([0.0, float(pitch), yaw])
        T_sd[:3, 3] = [x, y, z]

        for guess in _IK_GUESSES:
            theta_list, success = mr.IKinSpace(
                _ROBOT_DES.Slist, _ROBOT_DES.M, T_sd, guess, 0.001, 0.001)
            if not success:
                continue
            # wrap angles into single-revolution range
            for i in range(len(theta_list)):
                if theta_list[i] <= -_REV:
                    theta_list[i] %= -_REV
                elif theta_list[i] >= _REV:
                    theta_list[i] %= _REV
            return list(theta_list), float(pitch), True

    return [], 0.0, False


# ── Node ──────────────────────────────────────────────────────────────────

class PickAndPlace(Node):

    def __init__(self):
        super().__init__('pick_and_place')

        # ROS 2 parameters — target coordinate (metres, in base_link frame)
        self.declare_parameter('target_x', 0.15)
        self.declare_parameter('target_y', 0.0)
        self.declare_parameter('target_z', 0.02)
        self.declare_parameter('pitch_max', PITCH_MAX)
        self.declare_parameter('pitch_min', PITCH_MIN)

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
        self._torque_cli  = self.create_client(TorqueEnable, 'torque_enable')
        self._reg_cli     = self.create_client(RegisterValues, 'set_motor_registers')
        self._reboot_cli  = self.create_client(Reboot, 'reboot_motors')

        self.get_logger().info('Waiting for xs_sdk services …')
        self._torque_cli.wait_for_service()
        self._reg_cli.wait_for_service()
        self._reboot_cli.wait_for_service()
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

    def _recover_gripper(self):
        """Smart-reboot the gripper if it entered a hardware error state."""
        req = Reboot.Request()
        req.cmd_type = 'single'
        req.name = 'gripper'
        req.enable = True          # re-torque after reboot
        req.smart_reboot = True    # only reboot if actually in error
        self._call_sync(self._reboot_cli, req)

        # Restore PWM mode (RAM registers are lost after reboot)
        mode_cli = self.create_client(OperatingModes, 'set_operating_modes')
        if mode_cli.wait_for_service(timeout_sec=2.0):
            req2 = OperatingModes.Request()
            req2.cmd_type = 'single'
            req2.name = 'gripper'
            req2.mode = 'pwm'
            req2.profile_type = 'velocity'
            req2.profile_velocity = 0
            req2.profile_acceleration = 0
            self._call_sync(mode_cli, req2)

    def _grip(self, label: str, pwm: int) -> bool:
        self._recover_gripper()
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

    # ── IK planning ──────────────────────────────────────────────────────

    def _plan_pick_poses(self) -> tuple[list[float], list[float], list[float]] | None:
        """Plan REACH, LOWER, and LIFT for the target coordinate.

        Only LOWER is solved via IK.  REACH and LIFT use fixed
        shoulder/elbow/wrist poses with waist aimed at the target.

        Returns (reach_joints, lower_joints, lift_joints) or None on failure.
        """
        tx = self.get_parameter('target_x').value
        ty = self.get_parameter('target_y').value
        tz = self.get_parameter('target_z').value
        p_max = self.get_parameter('pitch_max').value
        p_min = self.get_parameter('pitch_min').value

        self.get_logger().info(
            f'IK target: ({tx:.3f}, {ty:.3f}, {tz:.3f}), '
            f'pitch range: [{p_min:.2f}, {p_max:.2f}] rad '
            f'([{math.degrees(p_min):.0f}°, {math.degrees(p_max):.0f}°])')

        # LOWER — IK solved, sweep pitch from steepest to shallowest
        lower_joints, solved_pitch, lower_ok = solve_ik(
            tx, ty, tz, pitch_max=p_max, pitch_min=p_min)
        if not lower_ok:
            self.get_logger().error(
                f'IK failed for LOWER at ({tx:.3f}, {ty:.3f}, {tz:.3f}) '
                f'across full pitch range')
            return None

        # Waist angle toward target — shared by REACH and LIFT
        waist = math.atan2(ty, tx)

        # REACH — fixed pose, waist aimed at target
        reach_joints = [waist, REACH[1], REACH[2], REACH[3]]

        # LIFT — fixed pose, waist aimed at target
        lift_joints = [waist, LIFT[1], LIFT[2], LIFT[3]]

        self.get_logger().info(
            f'REACH : {[round(v, 4) for v in reach_joints]}')
        self.get_logger().info(
            f'IK LOWER : {[round(v, 4) for v in lower_joints]} '
            f'(pitch={solved_pitch:.2f} rad, {math.degrees(solved_pitch):.0f}°)')
        self.get_logger().info(
            f'LIFT  : {[round(v, 4) for v in lift_joints]}')

        return reach_joints, lower_joints, lift_joints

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

        # ── Plan pick poses via IK ──
        plan = self._plan_pick_poses()
        if plan is None:
            return self._abort()
        reach_joints, lower_joints, lift_joints = plan

        log = self.get_logger().info
        log('=== Pick-and-place START ===')

        # Phase 1: Initialize
        log('>>> PHASE 1: Go Home & prepare gripper')
        ok = (
            self._arm_move('Home',      HOME,       moving_ms=1500, accel_ms=300)  and
            self._grip    ('Open',      GRIPPER_OPEN_PWM)
        )
        if not ok: return self._abort()

        # Phase 2: Pick — IK-solved poses (vertical gripper at LOWER)
        log('>>> PHASE 2: Reach, lower, and grasp object')
        ok = (
            self._arm_move('Reach',     reach_joints, moving_ms=1500, accel_ms=300)  and
            self._arm_move('Lower',     lower_joints, moving_ms=2500, accel_ms=500)
        )
        if not ok: return self._abort()
        time.sleep(GRIP_SETTLE_DELAY)
        ok = self._grip('Close', GRIPPER_CLOSE_PWM)
        if not ok: return self._abort()

        # Phase 3: Transport
        log('>>> PHASE 3: Lift and rotate to bin')
        ok = (
            self._arm_move('Lift',      lift_joints, moving_ms=1500, accel_ms=300)  and
            self._arm_move('Rotate',    ROTATE,      moving_ms=3000, accel_ms=400)
        )
        if not ok: return self._abort()
        time.sleep(1.5)  # let arm fully settle after rotation

        # Phase 4: Place — dip into bag, release, raise back above bar
        log('>>> PHASE 4: Place and release')
        ok = self._arm_move('Place',    PLACE,   moving_ms=2500, accel_ms=400)
        if not ok: return self._abort()
        time.sleep(GRIP_SETTLE_DELAY)
        ok = self._grip('Release', GRIPPER_OPEN_PWM)
        if not ok: return self._abort()

        # Must raise above bar before going home — never skip this
        log('>>> PHASE 5: Retract above bar')
        self._arm_move('Retract',  ROTATE,  moving_ms=1500, accel_ms=300)
        time.sleep(1.0)  # ensure arm fully clears bar

        # Phase 6: Return
        log('>>> PHASE 6: Return Home')
        ok = self._arm_move('Home',      HOME,       moving_ms=1500, accel_ms=300)

        if not ok:
            return self._abort()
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
