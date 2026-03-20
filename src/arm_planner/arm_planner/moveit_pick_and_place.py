#!/usr/bin/env python3
"""MoveIt-based pick-and-place for PincherX-100.

Plans and executes Cartesian-aware pick-and-place using MoveIt 2.
The target garbage position is supplied as a 3-D coordinate (from the
calibration module, mocked for now).

Prerequisite — MoveIt + xs_sdk must be running:
    ros2 launch px100_planner px100_moveit.launch.py use_actual:=true use_fake:=false

Run:
    ros2 run arm_planner moveit_pick_and_place

Joint order: [waist, shoulder, elbow, wrist_angle]  (radians)
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup

from geometry_msgs.msg import Pose, Point, Quaternion, PoseStamped
from moveit_msgs.msg import (
    Constraints,
    MoveItErrorCodes,
    MotionPlanRequest,
    PlanningOptions,
    RobotState,
)
from moveit_msgs.action import MoveGroup
from moveit_msgs.srv import GetPlanningScene
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from interbotix_xs_msgs.msg import JointGroupCommand, JointSingleCommand
from interbotix_xs_msgs.srv import RegisterValues, TorqueEnable

# ── Robot-specific constants ────────────────────────────────────────────────

ROBOT_NAME = 'px100'
ARM_GROUP = 'interbotix_arm'
GRIPPER_GROUP = 'interbotix_gripper'
EE_LINK = f'{ROBOT_NAME}/ee_gripper_link'
BASE_FRAME = f'{ROBOT_NAME}/base_link'

ARM_JOINTS = ['waist', 'shoulder', 'elbow', 'wrist_angle']
GRIPPER_JOINTS = ['left_finger', 'right_finger']

# Gripper joint positions (metres – prismatic joints)
GRIPPER_OPEN = [0.037, -0.037]
GRIPPER_CLOSED = [0.015, -0.015]

# Planning parameters
PLANNING_TIME = 5.0            # seconds
NUM_PLANNING_ATTEMPTS = 10
GOAL_POSITION_TOL = 0.01       # metres
GOAL_ORIENTATION_TOL = 0.1     # radians  (relaxed – 4-DOF limits orientation)
GOAL_JOINT_TOL = 0.01          # radians

# Vertical clearances (metres)
PRE_GRASP_Z_OFFSET = 0.06      # hover above object before lowering
LIFT_HEIGHT = 0.08              # lift after grasping

# ── Mock target ─────────────────────────────────────────────────────────────
# Will be replaced by the calibration module later.
MOCK_TARGET = Point(x=0.15, y=0.0, z=0.02)   # in base_link frame
MOCK_PLACE  = Point(x=-0.10, y=0.12, z=0.10) # drop location


@dataclass
class GraspTarget:
    """Describes where to pick an object and where to place it."""

    pick_position: Point
    place_position: Point


# ── Helpers ─────────────────────────────────────────────────────────────────

def _error_code_name(code: int) -> str:
    """Return the human-readable name for a MoveItErrorCodes value."""
    for attr in dir(MoveItErrorCodes):
        if attr.startswith('_'):
            continue
        if getattr(MoveItErrorCodes, attr) == code:
            return attr
    return 'UNKNOWN'


def _gripper_down_orientation() -> Quaternion:
    """Quaternion for a top-down gripper approach (fingers pointing down).

    For a 4-DOF arm the reachable orientations are limited; a pitch-down
    pose works best for table-top grasping.
    """
    # 180° rotation about the Y axis → EE pointing straight down
    return Quaternion(x=0.0, y=1.0, z=0.0, w=0.0)


def _make_pose(position: Point, orientation: Quaternion | None = None) -> Pose:
    pose = Pose()
    pose.position = position
    pose.orientation = orientation or _gripper_down_orientation()
    return pose


def _offset_z(pt: Point, dz: float) -> Point:
    """Return a copy of *pt* shifted along Z."""
    return Point(x=pt.x, y=pt.y, z=pt.z + dz)


# ═══════════════════════════════════════════════════════════════════════════
# Main Node
# ═══════════════════════════════════════════════════════════════════════════

class MoveItPickAndPlace(Node):
    """Orchestrates a MoveIt-based pick-and-place sequence."""

    def __init__(self) -> None:
        super().__init__('moveit_pick_and_place')

        self._cb_group = ReentrantCallbackGroup()

        # ── ROS parameters (overridable at launch) ──────────────────────
        self.declare_parameter('target_x', MOCK_TARGET.x)
        self.declare_parameter('target_y', MOCK_TARGET.y)
        self.declare_parameter('target_z', MOCK_TARGET.z)
        self.declare_parameter('place_x', MOCK_PLACE.x)
        self.declare_parameter('place_y', MOCK_PLACE.y)
        self.declare_parameter('place_z', MOCK_PLACE.z)
        self.declare_parameter('planning_time', PLANNING_TIME)

        # ── MoveGroup action client ────────────────────────────────────
        self._move_action = ActionClient(
            self, MoveGroup, 'move_action',
            callback_group=self._cb_group,
        )

        # ── Joint-state cache (for start-state awareness) ──────────────
        self._joint_positions: dict[str, float] = {}
        self._js_sub = self.create_subscription(
            JointState, 'joint_states', self._js_cb, 10,
        )

        # ── Scene client (reserved for future collision objects) ────────
        self._scene_cli = self.create_client(
            GetPlanningScene, 'get_planning_scene',
            callback_group=self._cb_group,
        )

        # ── Direct SDK interface (homing + gripper) ────────────────────
        self._arm_pub = self.create_publisher(
            JointGroupCommand, 'commands/joint_group', 10)
        self._grip_pub = self.create_publisher(
            JointSingleCommand, 'commands/joint_single', 10)
        self._torque_cli = self.create_client(TorqueEnable, 'torque_enable')
        self._reg_cli = self.create_client(RegisterValues, 'set_motor_registers')

        self.get_logger().info('Waiting for MoveGroup action server …')
        self._move_action.wait_for_server()
        self.get_logger().info('MoveGroup action server connected.')

        self._wait_for_joint_states()

    # ── callbacks ───────────────────────────────────────────────────────

    def _js_cb(self, msg: JointState) -> None:
        for name, pos in zip(msg.name, msg.position):
            self._joint_positions[name] = pos

    def _wait_for_joint_states(self) -> None:
        self.get_logger().info('Waiting for joint_states …')
        while not all(j in self._joint_positions for j in ARM_JOINTS):
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info('Joint states received.')

    # ── Direct SDK helpers (pre-MoveIt safe homing) ─────────────────────

    def _call_sync(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def _sdk_set_profile(self, moving_ms: int, accel_ms: int) -> None:
        for reg, val in [('Profile_Velocity', moving_ms),
                         ('Profile_Acceleration', accel_ms)]:
            req = RegisterValues.Request()
            req.cmd_type = 'group'
            req.name = 'arm'
            req.reg = reg
            req.value = val
            self._call_sync(self._reg_cli, req)

    def _sdk_torque_on(self) -> None:
        req = TorqueEnable.Request()
        req.cmd_type = 'group'
        req.name = 'arm'
        req.enable = True
        self._call_sync(self._torque_cli, req)

    def sdk_go_home(self) -> bool:
        """Move to Home via direct SDK commands (bypasses MoveIt).

        Use this to escape poses that MoveIt considers in-collision
        (e.g. Sleep) before handing control to MoveIt.
        """
        POSITION_TOLERANCE = 0.10
        SETTLE_TIMEOUT = 8.0
        home = [0.0, 0.0, 0.0, 0.0]

        self.get_logger().info('[SDK] Torque on + moving to Home …')
        self._sdk_torque_on()
        self._sdk_set_profile(2000, 300)

        msg = JointGroupCommand()
        msg.name = 'arm'
        msg.cmd = [float(p) for p in home]
        self._arm_pub.publish(msg)

        import time
        t0 = time.monotonic()
        while time.monotonic() - t0 < SETTLE_TIMEOUT:
            rclpy.spin_once(self, timeout_sec=0.05)
            if all(
                abs(self._joint_positions.get(j, float('inf')) - t)
                < POSITION_TOLERANCE
                for j, t in zip(ARM_JOINTS, home)
            ):
                self.get_logger().info('[SDK] Home reached.')
                return True

        self.get_logger().error('[SDK] Failed to reach Home (timeout).')
        return False

    # ── Scene helpers (stub for future collision avoidance) ─────────────

    def add_collision_object(
        self,
        object_id: str,
        primitive: SolidPrimitive,
        pose: Pose,
        frame_id: str = BASE_FRAME,
    ) -> None:
        """Add a collision object to the planning scene.

        This is a no-op placeholder.  When collision avoidance is enabled
        the implementation will publish to ``/planning_scene`` and attach /
        detach objects as needed.
        """
        self.get_logger().info(
            f'[CollisionScene] placeholder – would add "{object_id}"')

    def clear_collision_objects(self) -> None:
        """Remove all user-added collision objects from the scene."""
        self.get_logger().info(
            '[CollisionScene] placeholder – would clear objects')

    # ── MoveGroup planning + execution ──────────────────────────────────

    def _build_motion_request(
        self,
        *,
        pose_target: Pose | None = None,
        joint_target: dict[str, float] | None = None,
        named_target: str | None = None,
    ) -> MotionPlanRequest:
        """Build a ``MotionPlanRequest`` for either a Cartesian pose or a
        joint-space / named target."""
        req = MotionPlanRequest()
        req.group_name = ARM_GROUP
        req.num_planning_attempts = NUM_PLANNING_ATTEMPTS
        req.allowed_planning_time = self.get_parameter(
            'planning_time').value
        req.max_velocity_scaling_factor = 0.3
        req.max_acceleration_scaling_factor = 0.3

        # Leave start_state empty so MoveIt uses its own monitored
        # joint_states (avoids START_STATE_INVALID from mismatched joints).
        req.start_state = RobotState()
        req.start_state.is_diff = True

        if pose_target is not None:
            from moveit_msgs.msg import (
                Constraints,
                PositionConstraint,
                BoundingVolume,
            )
            # Position-only constraint (4-DOF arm cannot independently
            # control orientation — let the IK solver choose the best
            # orientation that satisfies the position goal).
            pos_con = PositionConstraint()
            pos_con.header.frame_id = BASE_FRAME
            pos_con.link_name = EE_LINK
            pos_con.target_point_offset.x = 0.0
            pos_con.target_point_offset.y = 0.0
            pos_con.target_point_offset.z = 0.0

            bv = BoundingVolume()
            sphere = SolidPrimitive()
            sphere.type = SolidPrimitive.SPHERE
            sphere.dimensions = [GOAL_POSITION_TOL]
            bv.primitives.append(sphere)
            sphere_pose = Pose()
            sphere_pose.position = pose_target.position
            sphere_pose.orientation.w = 1.0
            bv.primitive_poses.append(sphere_pose)
            pos_con.constraint_region = bv
            pos_con.weight = 1.0

            goal = Constraints()
            goal.position_constraints.append(pos_con)
            req.goal_constraints.append(goal)

        elif joint_target is not None:
            from moveit_msgs.msg import Constraints, JointConstraint
            goal = Constraints()
            for jname, jval in joint_target.items():
                jc = JointConstraint()
                jc.joint_name = jname
                jc.position = jval
                jc.tolerance_above = GOAL_JOINT_TOL
                jc.tolerance_below = GOAL_JOINT_TOL
                jc.weight = 1.0
                goal.joint_constraints.append(jc)
            req.goal_constraints.append(goal)

        elif named_target is not None:
            # Named targets (Home, Sleep, …) are resolved via joint values
            # defined in the SRDF.  We map them here for convenience.
            named_poses: dict[str, dict[str, float]] = {
                'Home': dict(zip(ARM_JOINTS, [0.0, 0.0, 0.0, 0.0])),
                'Sleep': dict(zip(ARM_JOINTS, [0.0, -1.88, 1.5, 0.8])),
            }
            if named_target not in named_poses:
                raise ValueError(f'Unknown named target: {named_target}')
            return self._build_motion_request(
                joint_target=named_poses[named_target])

        return req

    def _plan_and_execute(
        self, label: str, request: MotionPlanRequest,
    ) -> bool:
        """Send a MoveGroup goal and block until completion."""
        goal = MoveGroup.Goal()
        goal.request = request
        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3

        self.get_logger().info(f'[{label}] Sending MoveGroup goal …')
        future = self._move_action.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error(f'[{label}] Goal rejected by MoveGroup.')
            return False

        self.get_logger().info(f'[{label}] Goal accepted – executing …')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result

        code = result.error_code.val
        if code == MoveItErrorCodes.SUCCESS:
            self.get_logger().info(f'[{label}] Succeeded.')
            # Update cached joint state after motion
            self._refresh_joint_state()
            return True
        else:
            code_name = _error_code_name(code)
            self.get_logger().error(
                f'[{label}] Failed: {code_name} (code {code})')
            return False

    def _refresh_joint_state(self) -> None:
        """Spin briefly to let the joint_states subscriber catch up."""
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.05)

    # ── Gripper control via SDK (PWM mode) ─────────────────────────────

    GRIPPER_OPEN_PWM = 350
    GRIPPER_CLOSE_PWM = -350
    GRIPPER_DELAY = 2.0  # seconds to let gripper finish actuating

    def _sdk_grip(self, label: str, pwm: int) -> bool:
        """Command gripper via xs_sdk PWM."""
        self.get_logger().info(f'[{label}] PWM={pwm}')
        msg = JointSingleCommand()
        msg.name = 'gripper'
        msg.cmd = float(pwm)
        self._grip_pub.publish(msg)
        import time
        time.sleep(self.GRIPPER_DELAY)
        self.get_logger().info(f'[{label}] Done.')
        return True

    def open_gripper(self) -> bool:
        return self._sdk_grip('OpenGripper', self.GRIPPER_OPEN_PWM)

    def close_gripper(self) -> bool:
        return self._sdk_grip('CloseGripper', self.GRIPPER_CLOSE_PWM)

    # ── High-level motion primitives ────────────────────────────────────

    def move_to_pose(self, label: str, pose: Pose) -> bool:
        """Plan and execute to a Cartesian pose goal."""
        req = self._build_motion_request(pose_target=pose)
        return self._plan_and_execute(label, req)

    def move_to_named(self, label: str, name: str) -> bool:
        """Plan and execute to a named joint configuration (e.g. Home)."""
        req = self._build_motion_request(named_target=name)
        return self._plan_and_execute(label, req)

    def move_to_joints(
        self, label: str, joint_values: dict[str, float],
    ) -> bool:
        """Plan and execute to explicit joint values."""
        req = self._build_motion_request(joint_target=joint_values)
        return self._plan_and_execute(label, req)

    # ── Pick-and-place sequence ─────────────────────────────────────────

    def pick_and_place(self, target: GraspTarget) -> bool:
        """Execute the full pick-and-place sequence for *target*.

        Phases:
            1. Home + open gripper
            2. Approach (pre-grasp above object)
            3. Lower to grasp pose
            4. Close gripper
            5. Lift
            6. Transport to place position
            7. Release
            8. Return home
        """
        log = self.get_logger().info
        pick = target.pick_position
        place = target.place_position

        log('=== MoveIt Pick-and-Place START ===')

        # Phase 1 – Home & prepare
        log('>>> PHASE 0: SDK direct-move to Home (escape collision poses)')
        if not self.sdk_go_home():
            return self._abort()

        log('>>> PHASE 1: MoveIt Home & ensure gripper open')
        if not self.move_to_named('Home', 'Home'):
            return self._abort()
        # Ensure gripper is open before approaching the object
        self.open_gripper()  # best-effort; already open is fine

        # Phase 2 – Pre-grasp (above the object)
        pre_grasp_pt = _offset_z(pick, PRE_GRASP_Z_OFFSET)
        log('>>> PHASE 2: Move to pre-grasp pose')
        if not self.move_to_pose('PreGrasp', _make_pose(pre_grasp_pt)):
            return self._abort()

        # Phase 3 – Lower to grasp
        log('>>> PHASE 3: Lower to grasp')
        if not self.move_to_pose('Grasp', _make_pose(pick)):
            return self._abort()

        # Phase 4 – Grasp
        log('>>> PHASE 4: Close gripper')
        if not self.close_gripper():
            return self._abort()

        # Phase 5 – Lift
        lift_pt = _offset_z(pick, LIFT_HEIGHT)
        log('>>> PHASE 5: Lift object')
        if not self.move_to_pose('Lift', _make_pose(lift_pt)):
            return self._abort()

        # Phase 6 – Transport to place
        log('>>> PHASE 6: Move to place position')
        if not self.move_to_pose('Place', _make_pose(place)):
            return self._abort()

        # Phase 7 – Release
        log('>>> PHASE 7: Open gripper')
        if not self.open_gripper():
            return self._abort()

        # Phase 8 – Return home
        log('>>> PHASE 8: Return Home')
        if not self.move_to_named('ReturnHome', 'Home'):
            return self._abort()

        self.get_logger().info('=== MoveIt Pick-and-Place DONE ===')
        return True

    def _abort(self) -> bool:
        self.get_logger().error('!!! Sequence ABORTED !!!')
        return False


# ═══════════════════════════════════════════════════════════════════════════
# Entry point
# ═══════════════════════════════════════════════════════════════════════════

def main(args=None):
    rclpy.init(args=args)
    node = MoveItPickAndPlace()

    # Build target from parameters (calibration module will supply these)
    pick_pos = Point(
        x=node.get_parameter('target_x').value,
        y=node.get_parameter('target_y').value,
        z=node.get_parameter('target_z').value,
    )
    place_pos = Point(
        x=node.get_parameter('place_x').value,
        y=node.get_parameter('place_y').value,
        z=node.get_parameter('place_z').value,
    )
    target = GraspTarget(pick_position=pick_pos, place_position=place_pos)

    try:
        node.pick_and_place(target)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
