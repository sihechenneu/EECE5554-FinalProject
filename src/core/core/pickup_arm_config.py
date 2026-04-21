"""Shared PX100 pick-and-place constants and IK (used by standalone_pickup.py and px100_arm_controller).

Keep this file as the single source of truth so mission-driven PickUp matches manual runs.
"""

from __future__ import annotations

import math

import numpy as np
import modern_robotics as mr
import interbotix_xs_modules.mr_descriptions as mrd
import interbotix_common_modules.angle_manipulation as ang

ARM_GROUP = 'arm'
ARM_JOINTS = ['waist', 'shoulder', 'elbow', 'wrist_angle']

HOME = [0.00, 0.00, 0.00, 0.00]
SLEEP = [0.00, -1.88, 1.50, 0.80]
REACH = [0.00, 0.45, 0.25, 0.05]
LIFT = [0.00, -0.70, 0.40, 0.10]
ROTATE = [-2.92, -0.90, 0.25, 0.10]
PLACE_HIGH = [-3.14, -0.90, 0.15, 0.15]

GRIPPER_OPEN_PWM = 380
GRIPPER_CLOSE_PWM = -380
GRIPPER_HOLD_PWM = -90
GRIPPER_STOP_PWM = 0

POSITION_TOLERANCE = 0.35
SETTLE_TIMEOUT = 8.0
GRIPPER_DELAY = 3.0
GRIP_SETTLE_DELAY = 1.5

PITCH_MAX = 1.4
PITCH_MIN = 0.9
PITCH_STEP = 0.1

_ROBOT_DES = mrd.px100
_REV = 2.0 * math.pi
_IK_GUESSES = [
    [0.0, 0.0, 0.0, 0.0],
    [0.0, math.radians(-120), 0.0, 0.0],
    [0.0, math.radians(120), 0.0, 0.0],
]


def solve_ik(
    x: float,
    y: float,
    z: float,
    pitch_max: float = PITCH_MAX,
    pitch_min: float = PITCH_MIN,
    pitch_step: float = PITCH_STEP,
) -> tuple[list[float], float, bool]:
    yaw = math.atan2(y, x)
    n_steps = max(1, int(round((pitch_max - pitch_min) / pitch_step)) + 1)
    for pitch in np.linspace(pitch_max, pitch_min, n_steps):
        T_sd = np.identity(4)
        T_sd[:3, :3] = ang.eulerAnglesToRotationMatrix([0.0, float(pitch), yaw])
        T_sd[:3, 3] = [x, y, z]
        for guess in _IK_GUESSES:
            theta_list, success = mr.IKinSpace(
                _ROBOT_DES.Slist, _ROBOT_DES.M, T_sd, guess, 0.001, 0.001
            )
            if not success:
                continue
            for i in range(len(theta_list)):
                if theta_list[i] <= -_REV:
                    theta_list[i] %= -_REV
                elif theta_list[i] >= _REV:
                    theta_list[i] %= _REV
            return list(theta_list), float(pitch), True
    return [], 0.0, False
