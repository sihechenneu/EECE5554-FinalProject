# arm_planner

ROS 2 Python package for direct joint control of the PincherX-100 (px100) arm via the Interbotix XS SDK.

## Prerequisites

### 1. Install system dependencies

```bash
sudo apt-get install -y ros-jazzy-dynamixel-sdk
```

### 2. Install Python dependencies

The `pick_and_place` node uses Modern Robotics IK. Install the required packages:

**In a Docker container (or any externally-managed Python environment):**

```bash
pip3 install --break-system-packages modern_robotics scipy
sudo apt-get install -y ros-jazzy-tf-transformations
```

**On a native Ubuntu install:**

```bash
pip3 install modern_robotics scipy
sudo apt-get install -y ros-jazzy-tf-transformations
```

### 3. Build the Interbotix SDK (first time only)

```bash
cd /proj_ws
colcon build --packages-up-to interbotix_xsarm_control --symlink-install --merge-install
source install/setup.bash
```

### 4. Launch the XS SDK driver

The driver must be running before any node in this package is launched:

```bash
source install/setup.bash
ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=px100 robot_port:=/dev/ttyUSB0 use_rviz:=false
```

This starts the `xs_sdk` node which connects to the physical arm over USB and exposes:
- `commands/joint_group` — publish joint positions for a group of motors
- `commands/joint_single` — publish a single joint command (e.g. gripper)
- `joint_states` — current motor positions, velocities, and efforts
- `torque_enable`, `set_operating_modes`, `set_motor_registers` — configuration services

## Build

```bash
cd /proj_ws
colcon build --packages-select arm_planner --symlink-install --merge-install
source install/setup.bash
```

## Nodes

### `point_to_point`

Moves the arm through a joint-space A → B sequence by publishing directly to the XS SDK.

**Joint order:** `[waist, shoulder, elbow, wrist_angle]` (radians)

**Named reference poses (radians):**

| Name    | waist | shoulder | elbow   | wrist_angle |
|---------|-------|----------|---------|-------------|
| HOME    | 0.0   | 0.0      | 0.0     | 0.0         |
| SLEEP   | 0.0   | −1.88    | 1.5     | 0.8         |
| UPRIGHT | 0.0   | 0.0      | −1.5708 | 0.0         |

**Parameters:**

| Parameter        | Type         | Default                    | Description                          |
|------------------|--------------|----------------------------|--------------------------------------|
| `joint_target_a` | double array | `[0.0, 0.0, 0.0, 0.0]`    | Target A joint positions (rad)       |
| `joint_target_b` | double array | `[0.5, -0.3, 0.4, -0.2]`  | Target B joint positions (rad)       |
| `moving_time`    | double       | `2.0`                      | Movement duration per step (seconds) |
| `accel_time`     | double       | `0.3`                      | Acceleration ramp time (seconds)     |

**Run:**

```bash
source install/setup.bash
ros2 run arm_planner point_to_point --ros-args -r __ns:=/px100 \
    -p joint_target_a:="[0.0, 0.0, 0.0, 0.0]" \
    -p joint_target_b:="[0.5, -0.3, 0.4, -0.2]"
```

**Expected output:**

```
[INFO] Waiting for xs_sdk services …
[INFO] Connected to xs_sdk.
[INFO] Joint states received.
[INFO] --- Starting point-to-point sequence ---
[INFO] Moving to A: [0.0, 0.0, 0.0, 0.0]
[INFO] A: OK
[INFO] Moving to B: [0.5, -0.3, 0.4, -0.2]
[INFO] B: OK
[INFO] --- Sequence complete: A → B done ---
```

---

### `pick_and_place`

Pick-and-place with IK-based grasp targeting. Accepts a 3D coordinate (in `base_link` frame), solves IK for the LOWER (grasp) pose with a near-vertical gripper, then executes the full pick-transport-place sequence via pure joint control.

**Run:**

```bash
# Default mock target (x=0.15, y=0.0, z=0.02):
ros2 run arm_planner pick_and_place --ros-args -r __ns:=/px100

# Custom target:
ros2 run arm_planner pick_and_place --ros-args -r __ns:=/px100 \
    -p target_x:=0.12 -p target_y:=0.05 -p target_z:=-0.10
```

**Parameters:**

| Parameter | Default | Description |
|-----------|---------|-------------|
| `target_x/y/z` | `0.15 / 0.0 / 0.02` | Pick position in base_link frame (m). Z=0 is at base; negative = below mount. |
| `pitch_max` | `1.4` (~80°) | Steepest gripper approach angle (preferred) |
| `pitch_min` | `0.9` (~52°) | Shallowest fallback — IK sweeps from max to min |

**Sequence:**

| Phase | Steps | Notes |
|-------|-------|-------|
| 1. Init | Home → Open gripper | |
| 2. Pick | Reach → Lower(IK) → Close gripper | LOWER solved via IK; REACH is fixed with waist aimed at target |
| 3. Transport | Lift → Rotate | LIFT/ROTATE are fixed waypoints; waist matched to target |
| 4. Place | Place → Release → Retract(ROTATE) | Dips into bag, releases, raises above bar before returning |
| 5. Return | Home | |

**Key details:**
- IK uses Modern Robotics `IKinSpace` with PX100 kinematics — no MoveIt needed
- Gripper auto-recovers from hardware errors via `smart_reboot` before each command
- Fixed waypoints (REACH, LIFT, ROTATE, PLACE) are tuned in constants at the top of `pick_and_place.py`
- Only LOWER is IK-solved; all motion is pure joint-position control

---

### `moveit_pick_and_place`

MoveIt-based pick-and-place that accepts a 3D Cartesian target instead of hardcoded joint waypoints. MoveIt solves IK and plans collision-free trajectories automatically.

**Requires 3 terminals:**

```bash
# T1: xs_sdk (hardware driver)
ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=px100 use_rviz:=false

# T2: MoveIt + trajectory bridge
ros2 launch px100_planner px100_moveit.launch.py \
    use_actual:=true use_fake:=false use_fake_controller:=false use_moveit_rviz:=false

# T3: pick-and-place node
ros2 run arm_planner moveit_pick_and_place --ros-args -r __ns:=/px100
```

**Parameters (override target coordinates):**

| Parameter | Default | Description |
|-----------|---------|-------------|
| `target_x/y/z` | `0.15 / 0.0 / 0.02` | Pick position in base_link frame (m) |
| `place_x/y/z` | `-0.10 / 0.12 / 0.10` | Place position (m) |
| `planning_time` | `5.0` | Max planning time per move (s) |

```bash
ros2 run arm_planner moveit_pick_and_place --ros-args -r __ns:=/px100 \
    -p target_x:=0.12 -p target_y:=0.05 -p target_z:=0.03
```

**Sequence:** SDK Home (escape collision poses) → MoveIt Home → Open gripper → Pre-grasp → Grasp → Close → Lift → Place → Release → Home

**Key design notes:**
- Position-only IK (4-DOF arm cannot control full 6-DOF orientation)
- Gripper controlled via SDK PWM commands (not MoveIt) since the gripper runs in PWM mode
- `sdk_trajectory_controller` bridges MoveIt's `FollowJointTrajectory` actions to xs_sdk topics
- Collision scene stubs are in place for future obstacle avoidance

---

## Architecture

```
Direct SDK path (point_to_point, pick_and_place):

    node ──► commands/joint_group   (arm)
         ──► commands/joint_single  (gripper PWM)
         ◄── joint_states           (feedback)

MoveIt path (moveit_pick_and_place):

              moveit_pick_and_place ──► MoveGroup action ──► move_group (planning)
                                                                   │
                              sdk_trajectory_controller ◄── FollowJointTrajectory
                                  │
                                  ├──► commands/joint_group   (arm)
                                  └──► set_motor_registers    (profile tuning)

    Gripper: moveit_pick_and_place ──► commands/joint_single  (PWM, bypasses MoveIt)
```

---

## Troubleshooting

**xs_sdk not found / services not available:**
- Ensure the arm is plugged in via USB and the port is correct:
  `ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=px100 robot_port:=/dev/ttyUSB0`
- Check `ls /dev/ttyUSB*` or `ls /dev/ttyDXL` to find the right port

**Arm not moving / timed out:**
- Verify joint states are publishing: `ros2 topic echo /px100/joint_states`
- Check that torque is enabled: motors should hold position when powered
- The PX100 servos settle with ~0.04–0.07 rad error under gravity.
  If moves time out at rest, increase `POSITION_TOLERANCE` (default 0.10 rad) in `pick_and_place.py`
- Increase `SETTLE_TIMEOUT` in source if the arm is moving slowly

**`install` directory layout error during build:**
- Add `--merge-install` flag: `colcon build --packages-select arm_planner --symlink-install --merge-install`
