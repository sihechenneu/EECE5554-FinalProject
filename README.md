# EECE5554-FinalProject: Autonomous Trash Collection System (ATCS)

An end-to-end autonomous mobile manipulation system designed to detect, localize, and collect indoor trash items (cans, bottles, paper balls, etc.) using a **TurtleBot 4** platform.

## Project Overview

This project integrates real-time computer vision, SLAM, and robotic manipulation to maintain cleanliness in indoor environments. Developed as part of the **Northeastern University CS5180/EECE5554** curriculum.

### Key Features

* **On-Device Perception:** 7-class YOLOv8n (TACO fine-tune) running natively on the OAK-D VPU at 320×320 for zero-latency RGB-Depth synchronization.
* **3D Localization:** `spatial_calculator` fuses 2D bounding boxes with stereo depth and camera intrinsics to emit metric 3D object poses in the `map` frame.
* **Autonomous Navigation:** LiDAR-based SLAM (`slam_toolbox`) + Nav2 behavior trees, with a **bounded-patrol demo mode** for fixed-map runs and `explore_lite` for frontier exploration.
* **Dexterous Manipulation:** Custom `PickUp` action server drives the 4-DOF PincherX 100 arm through pre-grasp → grasp → lift, with PWM-based gripper closure tuned for the PX100 hardware.
* **Robust State Machine:** `EXPLORE → APPROACH → PICK_UP → DEPOSIT → DOCK`, with temporal stability filtering (3 detections in a 2 s window) and a battery-triggered return-to-dock.
* **Hybrid Compute Split:** `pi.launch.py` runs sensors/drivers on the Raspberry Pi 4, `laptop.launch.py` runs SLAM/Nav2/mission on a laptop — staged with topic-based gates so each stage waits for its prerequisites.

---

## Hardware Stack

* **Mobile Base:** iRobot Create 3 (TurtleBot 4)
* **Manipulator:** Trossen Robotics PincherX 100 (PX100)
* **Primary Sensor:** Luxonis OAK-D Stereo Camera
* **Lidar:** RPLiDAR A1
* **Compute:** Raspberry Pi 4 (sensors + on-device YOLO inference) **+** Laptop (SLAM, Nav2, mission state machine) — connected over Wi-Fi via FastDDS discovery.
* **Custom Parts:** 3D-printed upper deck, camera mounts, and gripper extensions.

---

## Software Architecture

The system is built on **ROS 2 Jazzy**. See [`architecture.png`](architecture.png) for the full data-flow diagram.

### Component Breakdown

1. **`oakd_bringup`** *(Pi)* — OAK-D driver; runs YOLOv8n on the VPU (`.blob`) and publishes RGB, stereo depth, and 2D spatial detections.
2. **`ground_projection`** *(Pi)* — Projects stereo depth onto the ground plane to emit a supplementary `/scan` for Nav2.
3. **`spatial_calculator`** *(Laptop)* — Lifts 2D detections + stereo depth → `vision_msgs/Detection3DArray` on `/yolo/spatial_detections`.
4. **`slam_toolbox`** *(Laptop)* — Graph-based SLAM; tuned for Pi-scale data (0.08 m resolution, 2.0 s map update).
5. **Nav2** *(Laptop)* — MPPI controller and 2D costmaps tuned for edge compute (10 Hz control, batch 500).
6. **`mission_state_machine`** *(Laptop)* — Orchestrates `EXPLORE → APPROACH → PICK_UP → DEPOSIT → DOCK`; calls `NavigateToPose` and the custom `PickUp` action.
7. **`px100_arm_controller`** *(Laptop)* — `PickUp` action server driving the PincherX 100 through pre-grasp → grasp → lift. It shares the same pickup/IK/gripper constants as `scripts/standalone_pickup.py`, including the gripper PWM closure sequence.

The `explore_lite` package in `src/m-explore-ros2/explore/` is the ROS 2 port of ROS 1 `m-explore`, and the PX100 control stack in `robot_arm_sdk` comes from the Interbotix X-Series ROS 1 line (`interbotix_ros_manipulators` / `interbotix_ros_toolboxes`, documented on the Noetic-era stack). I adapted both to ROS 2 Jazzy with Cursor as the coding agent.

---

## Performance Targets

| Metric | Goal |
| --- | --- |
| **Detection Accuracy** | $\geq 70\%$ mAP50 (Level 2) / $\geq 90\%$ (Level 3) |
| **3D Localization Error** | $\pm 3$ cm within manipulation range |
| **Grasp Success Rate** | $\geq 60\%$ (overall) |
| **Navigation Accuracy** | $< 10$ cm translational error |
| **Cycle Time** | 10–20 minutes per room |

---

## Repository Structure

```text
├── src/                        # ROS 2 packages (colcon workspace)
│   ├── core/                   # Mission state machine + PX100 arm controller
│   ├── core_interfaces/        # Custom PickUp.action definition
│   ├── arm_planner/            # Arm motion planning package
│   ├── visual/
│   │   ├── oakd_bringup/       # OAK-D driver with on-device YOLO .blob
│   │   ├── spatial_calculator/ # 2D detections + depth → 3D poses
│   │   └── ground_projection/  # Depth → supplementary LaserScan
│   ├── m-explore-ros2/         # Frontier exploration (explore_lite)
│   └── robot_arm_sdk/          # Interbotix PincherX 100 control library
├── launch/                     # pi.launch.py, laptop.launch.py, system.launch.py, …
├── config/                     # nav2.yaml, slam.yaml, robot.yaml, camera_extrinsics.yaml
├── maps/                       # blank_map.pgm/.yaml for demo-patrol mode
├── tools/                      # Off-robot utilities (not part of the colcon build)
│   ├── training/               # YOLOv8 training pipeline (yolo_trash, yolo_msgs)
│   ├── obj_detection/          # Training helpers: dataset, eval, hard-negatives, ONNX export
│   ├── cpu_yolo_node/          # CPU-side YOLO fallback node (no VPU)
│   └── calibrate_*.py, visualize_*.py, …  # Calibration & bag-inspection scripts
├── scripts/                    # Standalone ROS 2 nodes & experiments (MiDaS, FastDepth, DA2, pickup tests)
├── data/                       # ROS 2 bag files for offline replay
├── docs/                       # Proposal, final report, slides, pipeline figures
└── tests/                      # Perception / localization / planning / control tests
```

---

## Installation & Setup

1. **Clone and build:**
   ```bash
   git clone https://github.com/sihechenneu/EECE5554-FinalProject.git
   cd EECE5554-FinalProject
   colcon build --symlink-install
   source install/setup.bash
   ```

2. **Install dependencies:**
   ```bash
   # Ensure ROS 2 Jazzy is installed
   sudo apt install ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-depthai-ros
   pip install -r requirements.txt
   ```

3. **Permissions:** ensure access to the OAK-D and Dynamixel serial ports:
   ```bash
   sudo usermod -a -G dialout $USER
   ```

## Running the System

The system is typically deployed across **two machines**:

```bash
# On the Raspberry Pi 4 (sensors + drivers)
ros2 launch $(pwd)/launch/pi.launch.py

# On the laptop (SLAM, Nav2, mission)
ros2 launch $(pwd)/launch/laptop.launch.py
```

Each stage waits for its upstream topics (`/odom`, `/scan`, `/map`, `/oakd/nn/spatial_detections`) before starting the next, so launch order between the two machines does not matter.

**Demo-patrol mode** (default on `laptop.launch.py`) uses a fixed `maps/blank_map.yaml` and bounded random patrol instead of SLAM + frontier exploration — useful for reproducible indoor demos. Disable with `demo_patrol:=false` to fall back to SLAM + `explore_lite`.

For a single-machine fallback, `launch/system.launch.py` still runs the full pipeline on one host.

## Manipulator Notes

* The PX100 gripper is controlled in PWM mode, so a successful close depends on the arm driver being in the correct operating mode and torque state before the close command is sent.
* The mission-side pickup path and the standalone pickup script both use `src/core/core/pickup_arm_config.py` for the shared grasp pose and gripper PWM values.
* If you change `src/core/core/px100_arm_controller.py`, `src/core/core/pickup_arm_config.py`, or `scripts/standalone_pickup.py`, rebuild the relevant package before retesting the arm behavior.

---

## Team

* **Yanyue Wang** - Northeastern University
* **Wenyuan Sheng** - Northeastern University
* **Sihe Chen** - Northeastern University

---

## License

This project is licensed under the MIT License. See the [LICENSE](LICENSE) file for details.
