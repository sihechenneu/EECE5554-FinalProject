#!/usr/bin/env python3
"""
Camera extrinsics calibration tool with multi-frame averaging.

Improvements over the original single-shot approach:
  1. Captures multiple frames and averages the extrinsics, reducing
     corner-detection noise (~0.5px per frame → negligible after 20+).
  2. Rejects frames with high reprojection error (>1px RMS).
  3. Shows live feedback: reprojection error, frame count, running average.

Workflow:
  1. Launches the OAK-D camera with a minimal config (high-res RGB only)
  2. Collects N good frames with chessboard detected + low reproj error
  3. Averages the extrinsics over all accepted frames
  4. Writes cam_x/y/z/roll/pitch/yaw to config/camera_extrinsics.yaml
  5. Saves a confirmation image
  6. Kills the camera and exits

Usage:
    ./tools/calibrate_snapshot.py                    # default 30 frames
    ./tools/calibrate_snapshot.py --num-frames 50    # custom frame count
    ./tools/calibrate_snapshot.py --max-reproj 0.8   # stricter rejection
"""

import argparse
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
BASE_TO_BOARD_X = 0.519
BASE_TO_BOARD_Y = 0.050
BASE_TO_BOARD_Z = -0.035

# Board orientation: 180° around Y (board face-down on floor)
BOARD_ROTATION = R.from_euler('y', 180.0, degrees=True).as_matrix()

# Fixed rotation: optical_frame -> bracket
R_OPTICAL_BRACKET = np.array([
    [ 0., -1.,  0.],
    [ 0.,  0., -1.],
    [ 1.,  0.,  0.],
])

# URDF: base_link -> shell_link is a pure Z translation (no rotation).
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

    T_base_shell = np.eye(4)
    T_base_shell[2, 3] = BASE_TO_SHELL_Z
    T_shell_base = np.linalg.inv(T_base_shell)

    objp = np.zeros((CHESSBOARD_SIZE[0] * CHESSBOARD_SIZE[1], 3), np.float32)
    objp[:, :2] = (
        np.mgrid[0:CHESSBOARD_SIZE[0], 0:CHESSBOARD_SIZE[1]]
        .T.reshape(-1, 2) * SQUARE_SIZE
    )
    objp[:, 0] -= (CHESSBOARD_SIZE[0] - 1) * SQUARE_SIZE
    objp[:, 1] -= (CHESSBOARD_SIZE[1] - 1) * SQUARE_SIZE

    return T_base_board, T_optical_bracket, T_shell_base, objp


def compute_extrinsics(cv_image, camera_matrix, dist_coeffs,
                       T_base_board, T_optical_bracket, T_shell_base, objp,
                       max_reproj_error=1.0):
    """Detect chessboard and compute shell_link -> bracket transform.

    Returns (result_dict, reproj_error, annotated_image) or (None, None, None)
    if detection fails or reprojection error exceeds threshold.
    """
    gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(gray, CHESSBOARD_SIZE, None)

    if not found:
        return None, None, None

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)

    # Stabilise corner ordering
    if corners[0][0][1] > corners[-1][0][1]:
        corners = corners[::-1]

    ok, rvec, tvec = cv2.solvePnP(objp, corners, camera_matrix, dist_coeffs)
    if not ok:
        return None, None, None

    # Compute reprojection error
    projected, _ = cv2.projectPoints(objp, rvec, tvec, camera_matrix, dist_coeffs)
    reproj_error = float(np.sqrt(np.mean((corners - projected) ** 2)))

    if reproj_error > max_reproj_error:
        return None, reproj_error, None

    # Draw confirmation image
    vis = cv_image.copy()
    cv2.drawChessboardCorners(vis, CHESSBOARD_SIZE, corners, found)
    origin = tuple(int(v) for v in corners[-1][0])
    cv2.circle(vis, origin, 12, (0, 0, 255), -1)
    cv2.drawFrameAxes(vis, camera_matrix, dist_coeffs, rvec, tvec, 0.05)
    cv2.putText(vis, f'reproj err: {reproj_error:.3f}px',
                (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

    # Transform chain
    Rmat, _ = cv2.Rodrigues(rvec)
    T_cam_board = np.eye(4)
    T_cam_board[:3, :3] = Rmat
    T_cam_board[:3, 3]  = tvec.ravel()

    T_board_cam     = np.linalg.inv(T_cam_board)
    T_base_optical  = T_base_board @ T_board_cam
    T_base_bracket  = T_base_optical @ T_optical_bracket
    T_shell_bracket = T_shell_base @ T_base_bracket

    xyz = T_shell_bracket[:3, 3]
    rot = R.from_matrix(T_shell_bracket[:3, :3])
    rpy = rot.as_euler('xyz')

    result = {
        'cam_x': float(xyz[0]),
        'cam_y': float(xyz[1]),
        'cam_z': float(xyz[2]),
        'cam_roll': float(rpy[0]),
        'cam_pitch': float(rpy[1]),
        'cam_yaw': float(rpy[2]),
    }

    return result, reproj_error, vis


class MultiFrameCalibrator(Node):
    """Collects multiple frames, computes extrinsics per frame, averages."""

    def __init__(self, num_frames, max_reproj_error):
        super().__init__('calibration_multiframe_node')
        self.bridge = CvBridge()
        self.camera_matrix = None
        self.dist_coeffs = None

        self.num_frames = num_frames
        self.max_reproj_error = max_reproj_error
        self.samples = []       # list of result dicts
        self.reproj_errors = [] # corresponding errors
        self.last_vis = None    # last annotated image
        self.done = False
        self._rejected = 0

        self._static = build_transforms()

        self.create_subscription(CameraInfo, '/oakd/rgb/camera_info', self._on_info, 10)
        self.create_subscription(Image, '/oakd/rgb/image_raw', self._on_image, 10)

        self.get_logger().info(
            f"Multi-frame calibrator: collecting {num_frames} frames "
            f"(max reproj error: {max_reproj_error}px)")

    def _on_info(self, msg):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d)
            self.get_logger().info(f"Intrinsics received ({msg.width}x{msg.height}).")

    def _on_image(self, msg):
        if self.camera_matrix is None or self.done:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(str(e))
            return

        T_base_board, T_optical_bracket, T_shell_base, objp = self._static

        result, reproj_err, vis = compute_extrinsics(
            cv_image, self.camera_matrix, self.dist_coeffs,
            T_base_board, T_optical_bracket, T_shell_base, objp,
            self.max_reproj_error)

        if result is None and reproj_err is not None:
            self._rejected += 1
            self.get_logger().warn(
                f"  Frame rejected: reproj error {reproj_err:.3f}px > {self.max_reproj_error}px "
                f"(rejected: {self._rejected})")
            return
        elif result is None:
            return

        self.samples.append(result)
        self.reproj_errors.append(reproj_err)
        self.last_vis = vis

        n = len(self.samples)
        self.get_logger().info(
            f"  [{n}/{self.num_frames}] reproj={reproj_err:.3f}px  "
            f"pitch={np.degrees(result['cam_pitch']):.2f}deg  "
            f"z={result['cam_z']:.4f}m")

        if n >= self.num_frames:
            self.done = True

    def get_averaged_result(self):
        """Average all accepted samples. Uses circular mean for angles."""
        if not self.samples:
            return None

        n = len(self.samples)
        keys_linear = ['cam_x', 'cam_y', 'cam_z']
        keys_angular = ['cam_roll', 'cam_pitch', 'cam_yaw']

        result = {}

        # Linear average for positions
        for k in keys_linear:
            vals = [s[k] for s in self.samples]
            result[k] = round(float(np.mean(vals)), 4)

        # Circular mean for angles (handles wrapping correctly)
        for k in keys_angular:
            vals = np.array([s[k] for s in self.samples])
            mean_sin = np.mean(np.sin(vals))
            mean_cos = np.mean(np.cos(vals))
            result[k] = round(float(np.arctan2(mean_sin, mean_cos)), 4)

        # Compute statistics
        reproj_mean = float(np.mean(self.reproj_errors))
        reproj_max = float(np.max(self.reproj_errors))

        stats = {
            'num_frames': n,
            'rejected_frames': self._rejected,
            'reproj_error_mean': round(reproj_mean, 4),
            'reproj_error_max': round(reproj_max, 4),
        }

        # Per-parameter std dev
        for k in keys_linear + keys_angular:
            vals = [s[k] for s in self.samples]
            stats[f'{k}_std'] = round(float(np.std(vals)), 6)

        return result, stats


def launch_camera():
    """Start the OAK-D camera as a subprocess."""
    from ament_index_python.packages import get_package_share_directory
    pkg = get_package_share_directory('oakd_bringup')
    launch_file = os.path.join(pkg, 'launch', 'camera.launch.py')

    cmd = [
        'ros2', 'launch', launch_file,
        f'params_file:={os.path.abspath(CALIB_YAML)}',
    ]
    print(f"[calibrate] Launching camera: {' '.join(cmd)}")
    proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            preexec_fn=os.setsid)
    return proc


def main():
    parser = argparse.ArgumentParser(description='Multi-frame camera extrinsics calibration')
    parser.add_argument('--num-frames', type=int, default=30,
                        help='Number of good frames to collect (default: 30)')
    parser.add_argument('--max-reproj', type=float, default=1.0,
                        help='Max reprojection error in pixels to accept a frame (default: 1.0)')
    parser.add_argument('--timeout', type=float, default=60.0,
                        help='Timeout in seconds (default: 60)')
    args = parser.parse_args()

    # 1. Launch camera
    cam_proc = launch_camera()

    try:
        # 2. Init ROS and create multi-frame calibrator
        rclpy.init()
        node = MultiFrameCalibrator(args.num_frames, args.max_reproj)

        # 3. Spin until we have enough frames
        start = time.time()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
            if time.time() - start > args.timeout:
                node.get_logger().warn(
                    f"Timeout after {args.timeout}s. "
                    f"Collected {len(node.samples)}/{args.num_frames} frames.")
                break

        if not node.samples:
            print("\n  Calibration failed. No chessboard was detected.")
            sys.exit(1)

        # 4. Average and write results
        result, stats = node.get_averaged_result()

        os.makedirs(os.path.dirname(OUTPUT_YAML), exist_ok=True)
        with open(OUTPUT_YAML, 'w') as f:
            yaml.dump(result, f, default_flow_style=False)

        print(f"\n{'='*60}")
        print(f"  Calibration saved to: {OUTPUT_YAML}")
        print(f"  Averaged over {stats['num_frames']} frames "
              f"({stats['rejected_frames']} rejected)")
        print(f"  Mean reproj error: {stats['reproj_error_mean']:.4f}px")
        print(f"  Max  reproj error: {stats['reproj_error_max']:.4f}px")
        print(f"{'='*60}")
        for k, v in result.items():
            std_key = f'{k}_std'
            std_val = stats.get(std_key, 0)
            deg_str = ''
            if 'roll' in k or 'pitch' in k or 'yaw' in k:
                deg_str = f'  ({np.degrees(v):+.2f} deg, std={np.degrees(std_val):.3f} deg)'
            else:
                deg_str = f'  (std={std_val:.5f} m)'
            print(f"  {k}: {v}{deg_str}")
        print(f"{'='*60}\n")

        # 5. Save confirmation image
        if node.last_vis is not None:
            cv2.imwrite(OUTPUT_IMG, node.last_vis)
            print(f"  Snapshot saved to: {OUTPUT_IMG}")

        node.destroy_node()
        rclpy.shutdown()

    finally:
        # 6. Kill camera subprocess
        print("[calibrate] Shutting down camera...")
        os.killpg(os.getpgid(cam_proc.pid), signal.SIGTERM)
        cam_proc.wait(timeout=10)
        print("[calibrate] Done.")


if __name__ == '__main__':
    main()
