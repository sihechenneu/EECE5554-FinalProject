# arm_planner

ROS 2 Python package for motion planning scripts targeting the PincherX-100 (px100) arm via MoveIt 2.

## Prerequisites

MoveIt 2 must be running before any node in this package is launched:

```bash
source install/setup.bash
ros2 launch px100_planner px100_moveit.launch.py
```

This starts:
- `move_group` (motion planner + trajectory executor)
- `robot_state_publisher` (URDF → TF)
- `fake_trajectory_controller` (FollowJointTrajectory action servers + 50 Hz joint_states publisher for RViz animation)
- RViz2 with the MoveIt plugin

## Build

```bash
cd /proj_ws
colcon build --packages-select arm_planner --symlink-install --merge-install
source install/setup.bash
```

## Nodes

### `point_to_point`

Plans and executes a joint-space A → B sequence using MoveIt's `move_group` action server.

**Joint order:** `[waist, shoulder, elbow, wrist_angle]` (radians)

**Named reference poses (radians):**

| Name    | waist | shoulder | elbow   | wrist_angle |
|---------|-------|----------|---------|-------------|
| HOME    | 0.0   | 0.0      | 0.0     | 0.0         |
| SLEEP   | 0.0   | −1.88    | 1.5     | 0.8         |
| UPRIGHT | 0.0   | 0.0      | −1.5708 | 0.0         |

**Parameters:**

| Parameter        | Type         | Default                    | Description                        |
|------------------|--------------|----------------------------|------------------------------------|
| `group_name`     | string       | `interbotix_arm`           | MoveIt planning group              |
| `velocity_scale` | double       | `0.3`                      | Max velocity scaling factor (0–1)  |
| `accel_scale`    | double       | `0.3`                      | Max acceleration scaling factor    |
| `joint_target_a` | double array | `[0.0, 0.0, 0.0, 0.0]`    | Target A joint positions (rad)     |
| `joint_target_b` | double array | `[0.5, -0.3, 0.4, -0.2]`  | Target B joint positions (rad)     |

**Run:**

```bash
source install/setup.bash
ros2 run arm_planner point_to_point \
    --ros-args -r __ns:=/px100 \
    -p joint_target_a:="[0.0, 0.0, 0.0, 0.0]" \
    -p joint_target_b:="[0.5, -0.3, 0.4, -0.2]"
```

**Expected output:**

```
[INFO] Waiting for move_group action server …
[INFO] Connected to move_group.
[INFO] --- Starting point-to-point sequence ---
[INFO] Planning to A: [0.0, 0.0, 0.0, 0.0]
[INFO] A: SUCCESS  (plan time 0.000s)
[INFO] Planning to B: [0.5, -0.3, 0.4, -0.2]
[INFO] B: SUCCESS  (plan time 0.271s)
[INFO] --- Sequence complete: A → B done ---
```

RViz shows the arm animating through both moves. If A is the same as the arm's current pose, no visible motion occurs for that leg (expected).

---

### `pick_and_place`

Autonomous pick-and-place sequence simulating garbage retrieval and bin deposit.
The arm starts from Home, reaches down to grasp an object near the ground, lifts it,
rotates ≈150° to face a trash bag, deposits at bag-opening height, then returns Home.

**Run:**

```bash
ros2 run arm_planner pick_and_place --ros-args -r __ns:=/px100
```

**Sequence:**

| Step      | Action                              | vel / acc |
|-----------|-------------------------------------|-----------|
| Home      | Move to resting pose `[0,0,0,0]`    | 0.3       |
| Open      | Open gripper                        | —         |
| Reach     | Extend arm toward object            | 0.4       |
| Lower     | Descend to near-ground grasp height | 0.2 / 0.2 |
| Close     | Close gripper (grasp)               | —         |
| Lift      | Rise with object                    | 0.4       |
| Rotate    | Waist ≈ 150° toward trash bag       | 0.3       |
| PlaceHigh | Align over bag opening              | 0.2 / 0.2 |
| Release   | Open gripper (drop)                 | —         |
| Home      | Return to resting pose              | 0.3       |

The sequence aborts at the first failure; each step logs `OK` or `FAILED`.

**Tuning waypoints** — edit the constants at the top of `pick_and_place.py`:

```python
REACH      = [ 0.00, -0.50,  0.50,  0.50]   # arm extended toward object
LOWER      = [ 0.00, -1.00,  1.20,  0.80]   # gripper near ground
ROTATE     = [ 2.62, -0.50,  0.50,  0.50]   # ≈150° waist rotation
PLACE_HIGH = [ 2.62, -0.30,  0.30,  0.30]   # over bag opening
OPEN  = 0.035   # left_finger open  (rad)
CLOSE = 0.000   # left_finger closed (rad)
```

---

## Architecture

```
arm_planner nodes
    │
    ├─ MoveGroup action        ──►  /px100/move_action
    │    (arm motion, OMPL/RRTConnect, collision-aware)
    │
    └─ FollowJointTrajectory   ──►  /px100/fake_gripper_controller/follow_joint_trajectory
         (gripper open/close, direct — no planning needed for 1-DOF)
```

---

## Troubleshooting

**No animation in RViz:**
- Verify `fake_trajectory_controller` is running: `ros2 node list | grep fake`
- Check joint states are updating: `ros2 topic echo /px100/joint_states`
- In RViz Displays, add a **RobotModel** display: Description Source = Topic,
  Description Topic = `/px100/robot_description`, Durability = Transient Local

**Goal rejected / CONTROL_FAILED:**
- Ensure MoveIt was launched with `px100_moveit.launch.py` (not the raw `xsarm_moveit.launch.py`)
- Check the `move_group` terminal for error details

**`install` directory layout error during build:**
- Add `--merge-install` flag: `colcon build --packages-select arm_planner --symlink-install --merge-install`
