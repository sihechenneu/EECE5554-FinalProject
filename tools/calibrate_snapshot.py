#!/usr/bin/env python3
"""
Self-contained camera extrinsics calibration snapshot tool.

1. Launches the OAK-D camera with a minimal config (high-res RGB only)
2. Waits for one image + camera_info
3. Detects the chessboard and runs solvePnP
4. Writes cam_x/y/z/roll/pitch/yaw to config/camera_extrinsics.yaml
5. Saves a confirmation image
6. Kills the camera and exits

Usage:
    ./tools/calibrate_snapshot.py
"""

import os
import sys
import signal
import subprocess
import time
import yaml

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import numpy as np
from scipy.spatial.transform import Rotation as R


# ======================== CONFIGURATION ========================
CHESSBOARD_SIZE = (9, 6)
SQUARE_SIZE     = 0.019       # metres per square

# Distance from base_link origin to chessboard origin corner (red dot).
BASE_TO_BOARD_X = 0.741
BASE_TO_BOARD_Y = 0.155
BASE_TO_BOARD_Z = 0.0

# Board orientation: 180° around Y (board face-down on floor)
BOARD_ROTATION = R.from_euler('y', 180.0, degrees=True).as_matrix()

# Fixed rotation: optical_frame -> bracket
R_OPTICAL_BRACKET = np.array([
    [ 0., -1.,  0.],
    [ 0.,  0., -1.],
    [ 1.,  0.,  0.],
])

# URDF: base_link -> shell_link is a pure Z translation (no rotation).
#   shell_z_offset     = 0.03   m   (from turtlebot4_description)
#   base_link_z_offset = 0.0642 m   (from irobot_create_description)
BASE_TO_SHELL_Z = 0.03 + 0.0642  # 0.0942 m

# Output file path (relative to project root)
SCRIPT_DIR  = os.path.dirname(os.path.realpath(__file__))
PROJECT_DIR = os.path.join(SCRIPT_DIR, '..')
OUTPUT_YAML = os.path.join(PROJECT_DIR, 'config', 'camera_extrinsics.yaml')
OUTPUT_IMG  = os.path.join(PROJECT_DIR, 'config', 'calibration_snapshot.jpg')
CALIB_YAML  = os.path.join(PROJECT_DIR, 'config', 'oakd_calibration.yaml')
# ===============================================================


def build_transforms():
    """Pre-build the static parts of the transform chain."""
    T_base_board = np.eye(4)
    T_base_board[:3, :3] = BOARD_ROTATION
    T_base_board[:3, 3]  = [BASE_TO_BOARD_X, BASE_TO_BOARD_Y, BASE_TO_BOARD_Z]

    T_optical_bracket = np.eye(4)
    T_optical_bracket[:3, :3] = R_OPTICAL_BRACKET

    # Inverse of base_link -> shell_link (pure Z translation)
    T_base_shell = np.eye(4)
    T_base_shell[2, 3] = BASE_TO_SHELL_Z
    T_shell_base = np.linalg.inv(T_base_shell)

    objp = np.zeros((CHESSBOARD_SIZE[0] * CHESSBOARD_SIZE[1], 3), np.float32)
    objp[:, :2] = (
        np.mgrid[0:CHESSBOARD_SIZE[0], 0:CHESSBOARD_SIZE[1]]
        .T.reshape(-1, 2) * SQUARE_SIZE
    )
    # Shift origin to diagonal corner
    objp[:, 0] -= (CHESSBOARD_SIZE[0] - 1) * SQUARE_SIZE
    objp[:, 1] -= (CHESSBOARD_SIZE[1] - 1) * SQUARE_SIZE

    return T_base_board, T_optical_bracket, T_shell_base, objp


def compute_extrinsics(cv_image, camera_matrix, dist_coeffs, T_base_board, T_optical_bracket, T_shell_base, objp):
    """Detect chessboard and compute shell_link -> bracket transform. Returns None on failure."""
    gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(gray, CHESSBOARD_SIZE, None)

    if not found:
        return None

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)

    # Stabilise corner ordering
    if corners[0][0][1] > corners[-1][0][1]:
        corners = corners[::-1]

    ok, rvec, tvec = cv2.solvePnP(objp, corners, camera_matrix, dist_coeffs)
    if not ok:
        return None

    # Draw confirmation image
    cv2.drawChessboardCorners(cv_image, CHESSBOARD_SIZE, corners, found)
    origin = tuple(int(v) for v in corners[-1][0])
    cv2.circle(cv_image, origin, 12, (0, 0, 255), -1)
    cv2.drawFrameAxes(cv_image, camera_matrix, dist_coeffs, rvec, tvec, 0.05)

    # Transform chain
    Rmat, _ = cv2.Rodrigues(rvec)
    T_cam_board = np.eye(4)
    T_cam_board[:3, :3] = Rmat
    T_cam_board[:3, 3]  = tvec.ravel()

    T_board_cam    = np.linalg.inv(T_cam_board)
    T_base_optical = T_base_board @ T_board_cam
    T_base_bracket = T_base_optical @ T_optical_bracket
    T_shell_bracket = T_shell_base @ T_base_bracket

    xyz = T_shell_bracket[:3, 3]
    rot = R.from_matrix(T_shell_bracket[:3, :3])
    rpy = rot.as_euler('xyz')  # radians

    return {
        'cam_x': round(float(xyz[0]), 4),
        'cam_y': round(float(xyz[1]), 4),
        'cam_z': round(float(xyz[2]), 4),
        'cam_roll': round(float(rpy[0]), 4),
        'cam_pitch': round(float(rpy[1]), 4),
        'cam_yaw': round(float(rpy[2]), 4),
    }, cv_image


class SnapshotNode(Node):
    """Waits for exactly one image + camera_info, then signals completion."""

    def __init__(self):
        super().__init__('calibration_snapshot_node')
        self.bridge = CvBridge()
        self.camera_matrix = None
        self.dist_coeffs   = None
        self.result         = None  # set when calibration succeeds
        self.cv_image       = None

        self.create_subscription(CameraInfo, '/oakd/rgb/camera_info', self._on_info, 10)
        self.create_subscription(Image,      '/oakd/rgb/image_raw',   self._on_image, 10)

        self.get_logger().info("Waiting for high-res image from OAK-D …")

    def _on_info(self, msg):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs   = np.array(msg.d)
            self.get_logger().info(f"Camera intrinsics received ({msg.width}×{msg.height}).")

    def _on_image(self, msg):
        if self.camera_matrix is None or self.result is not None:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(str(e))
            return

        self.get_logger().info(f"Received image ({cv_image.shape[1]}×{cv_image.shape[0]}). Processing…")

        T_base_board, T_optical_bracket, T_shell_base, objp = build_transforms()
        out = compute_extrinsics(cv_image, self.camera_matrix, self.dist_coeffs,
                                 T_base_board, T_optical_bracket, T_shell_base, objp)

        if out is None:
            self.get_logger().warn("No chessboard detected in this frame. Waiting for next…")
            return

        self.result, self.cv_image = out
        self.get_logger().info("✅  Chessboard detected and extrinsics computed!")


def launch_camera():
    """Start the OAK-D camera as a subprocess using our custom oakd_bringup launch."""
    from ament_index_python.packages import get_package_share_directory
    pkg = get_package_share_directory('oakd_bringup')
    launch_file = os.path.join(pkg, 'launch', 'camera.launch.py')

    cmd = [
        'ros2', 'launch', launch_file,
        f'params_file:={os.path.abspath(CALIB_YAML)}',
    ]
    print(f"[calibrate_snapshot] Launching camera: {' '.join(cmd)}")
    proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            preexec_fn=os.setsid)
    return proc


def main():
    # 1. Launch camera
    cam_proc = launch_camera()

    try:
        # 2. Init ROS and create snapshot node
        rclpy.init()
        node = SnapshotNode()

        # 3. Spin until we get a result (with timeout)
        timeout = 30.0  # seconds
        start = time.time()
        while rclpy.ok() and node.result is None:
            rclpy.spin_once(node, timeout_sec=0.5)
            if time.time() - start > timeout:
                node.get_logger().error(f"Timed out after {timeout}s. No chessboard detected.")
                break

        if node.result is not None:
            # 4. Write YAML
            os.makedirs(os.path.dirname(OUTPUT_YAML), exist_ok=True)
            with open(OUTPUT_YAML, 'w') as f:
                yaml.dump(node.result, f, default_flow_style=False)
            print(f"\n{'='*60}")
            print(f"  ✅  Calibration saved to:")
            print(f"      {OUTPUT_YAML}")
            print(f"{'='*60}")
            for k, v in node.result.items():
                print(f"  {k}: {v}")
            print(f"{'='*60}\n")

            # 5. Save confirmation image
            if node.cv_image is not None:
                cv2.imwrite(OUTPUT_IMG, node.cv_image)
                print(f"  Snapshot saved to: {OUTPUT_IMG}")
        else:
            print("\n❌  Calibration failed. No chessboard was detected.")
            sys.exit(1)

        node.destroy_node()
        rclpy.shutdown()

    finally:
        # 6. Kill camera subprocess
        print("[calibrate_snapshot] Shutting down camera…")
        os.killpg(os.getpgid(cam_proc.pid), signal.SIGTERM)
        cam_proc.wait(timeout=10)
        print("[calibrate_snapshot] Done.")


if __name__ == '__main__':
    main()
