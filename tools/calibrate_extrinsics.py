#!/usr/bin/env python3
"""
Camera extrinsics calibration tool.

Detects a chessboard on the floor, uses solvePnP to find the camera pose,
and outputs x, y, z, roll, pitch, yaw ready for camera_tf_override.launch.py.

The launch file publishes:  shell_link -> oakd_camera_bracket
So that is exactly what this script computes.

Transform chain:
  base_link  --(measured)-->  chessboard  --(solvePnP)-->  optical_frame  --(fixed rotation)-->  bracket
  shell_link --(URDF inv)-->  base_link   (chained at the end)

The "fixed rotation" from optical_frame to bracket is the standard
ROS optical convention (Z-forward, X-right, Y-down) undone back to
a normal ROS frame (X-forward, Y-left, Z-up).  This is a pure rotation
with no translation (bracket and optical frame share the same origin).
"""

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

# --- base_link → chessboard origin corner (red dot), metres (REP-103: X fwd, Y left, Z up)
#
# CRITICAL: measure from **base_link** (wheel-axis / TF origin), NOT from the front bumper.
# If you only have “front of robot → corner” = D_front along the floor:
#   BASE_TO_BOARD_X = D_front + delta_x(base_link → front bumper along +X)
# On TurtleBot4 + Create 3, base_link is typically ~0.14–0.18 m *behind* the front face;
# e.g. D_front = 0.33 m → BASE_TO_BOARD_X ≈ 0.33 + 0.16 = 0.49 m (measure your delta).
#
# Y: +0.05 = origin corner 5 cm LEFT of the base_link sagittal plane; use **-0.05** if RIGHT.
#
# Z: board on floor → slightly negative (ground below wheel axis); tune if ground projects wrong.
BASE_TO_BOARD_X = 0.57
BASE_TO_BOARD_Y = 0.05
BASE_TO_BOARD_Z = -0.035  # board is on the ground, ~3.5cm below base_link (wheel axis)

# How is the board oriented on the floor relative to the robot?
# Origin corner is front-left, long edge runs forward-backward:
#   Board X = robot backward  (-base X)
#   Board Y = robot left      (+base Y)
#   Board Z = into the floor  (-base Z)
# This is a 180° rotation around the Y axis.
BOARD_ROTATION = R.from_euler('y', 180.0, degrees=True).as_matrix()

# Fixed rotation: optical_frame -> bracket.
# optical convention: X-right, Y-down, Z-forward
# bracket convention: X-forward, Y-left, Z-up
#
# Columns of R are the bracket axes expressed in optical coords:
#   Bracket X (forward)  = Optical  Z  -> col 0 = [ 0,  0, 1]
#   Bracket Y (left)     = Optical -X  -> col 1 = [-1,  0, 0]
#   Bracket Z (up)       = Optical -Y  -> col 2 = [ 0, -1, 0]
R_OPTICAL_BRACKET = np.array([
    [ 0., -1.,  0.],
    [ 0.,  0., -1.],
    [ 1.,  0.,  0.],
])

# URDF: base_link -> shell_link is a pure Z translation (no rotation).
#   shell_z_offset  = 0.03  m   (from turtlebot4_description)
#   base_link_z_offset = 0.0642 m   (from irobot_create_description)
BASE_TO_SHELL_Z = 0.03 + 0.0642  # 0.0942 m
# ===============================================================


class CameraCalibrationNode(Node):
    def __init__(self):
        super().__init__('camera_calibration_node')

        # Build T_base_board (4×4)
        self.T_base_board = np.eye(4)
        self.T_base_board[:3, :3] = BOARD_ROTATION
        self.T_base_board[:3, 3]  = [BASE_TO_BOARD_X, BASE_TO_BOARD_Y, BASE_TO_BOARD_Z]

        # Build T_optical_bracket (4×4, pure rotation, no translation)
        self.T_optical_bracket = np.eye(4)
        self.T_optical_bracket[:3, :3] = R_OPTICAL_BRACKET

        # Build T_shell_base = inverse of T_base_shell (pure Z translation)
        T_base_shell = np.eye(4)
        T_base_shell[2, 3] = BASE_TO_SHELL_Z
        self.T_shell_base = np.linalg.inv(T_base_shell)

        # State
        self.camera_matrix = None
        self.dist_coeffs   = None
        self.bridge        = CvBridge()
        self.print_counter = 0

        # Object points
        self.objp = np.zeros((CHESSBOARD_SIZE[0] * CHESSBOARD_SIZE[1], 3), np.float32)
        self.objp[:, :2] = (
            np.mgrid[0:CHESSBOARD_SIZE[0], 0:CHESSBOARD_SIZE[1]]
            .T.reshape(-1, 2) * SQUARE_SIZE
        )
        # Shift origin to the diagonal corner (last point becomes (0,0,0))
        self.objp[:, 0] -= (CHESSBOARD_SIZE[0] - 1) * SQUARE_SIZE
        self.objp[:, 1] -= (CHESSBOARD_SIZE[1] - 1) * SQUARE_SIZE

        # Display
        cv2.namedWindow('Chessboard Detection', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('Chessboard Detection', 1024, 768)

        # Subscriptions
        self.create_subscription(CameraInfo, '/oakd/rgb/camera_info', self._on_info, 10)
        self.create_subscription(Image, '/oakd/rgb/image_raw', self._on_image, 10)

        self.get_logger().info(
            f"Calibration node started.  Looking for {CHESSBOARD_SIZE[0]}×{CHESSBOARD_SIZE[1]} "
            f"board ({SQUARE_SIZE*100:.1f} cm squares).  Waiting for camera…"
        )

    # ── callbacks ──────────────────────────────────────────────

    def _on_info(self, msg):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs   = np.array(msg.d)
            self.get_logger().info(f"Camera intrinsics received:\n{self.camera_matrix}")

    def _on_image(self, msg):
        if self.camera_matrix is None:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(str(e))
            return

        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(gray, CHESSBOARD_SIZE, None)

        if found:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)

            # Stabilise corner ordering (origin at top-left in image)
            if corners[0][0][1] > corners[-1][0][1]:
                corners = corners[::-1]

            cv2.drawChessboardCorners(cv_image, CHESSBOARD_SIZE, corners, found)

            ok, rvec, tvec = cv2.solvePnP(
                self.objp, corners, self.camera_matrix, self.dist_coeffs
            )

            if ok:
                # ── Annotate image ────────────────────────────
                # Origin is now the diagonal corner (last in the array)
                origin = tuple(int(v) for v in corners[-1][0])
                cv2.circle(cv_image, origin, 8, (0, 0, 255), -1)
                cv2.putText(cv_image, "Origin (measure from base_link here)",
                            (origin[0]+15, origin[1]),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
                cv2.drawFrameAxes(cv_image, self.camera_matrix, self.dist_coeffs,
                                  rvec, tvec, 0.05)

                # ── Transform chain ──────────────────────────
                # Step 1: T_cam_board from solvePnP  (board expressed in optical frame)
                Rmat, _ = cv2.Rodrigues(rvec)
                T_cam_board = np.eye(4)
                T_cam_board[:3, :3] = Rmat
                T_cam_board[:3, 3]  = tvec.ravel()

                # Step 2: invert → T_board_cam  (optical frame expressed in board)
                T_board_cam = np.linalg.inv(T_cam_board)

                # Step 3: chain  base -> board -> cam(optical)
                T_base_optical = self.T_base_board @ T_board_cam

                # Step 4: chain  base -> optical -> bracket  (pure rotation, same origin)
                T_base_bracket = T_base_optical @ self.T_optical_bracket

                # Step 5: convert to shell_link frame
                T_shell_bracket = self.T_shell_base @ T_base_bracket

                # ── Extract x y z roll pitch yaw ─────────────
                xyz   = T_shell_bracket[:3, 3]
                rot   = R.from_matrix(T_shell_bracket[:3, :3])
                rpy   = rot.as_euler('xyz')           # radians
                quat  = rot.as_quat()                 # [x y z w]

                # ── Overlay on image ─────────────────────────
                cam_in_board = T_board_cam[:3, 3]
                cv2.putText(cv_image,
                    f"Cam in board: [{cam_in_board[0]:.3f}, {cam_in_board[1]:.3f}, {cam_in_board[2]:.3f}]",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,0), 2)
                cv2.putText(cv_image,
                    f"Bracket in base: x={xyz[0]:.3f} y={xyz[1]:.3f} z={xyz[2]:.3f}",
                    (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,0), 2)
                cv2.putText(cv_image,
                    f"RPY(rad): {rpy[0]:.3f} {rpy[1]:.3f} {rpy[2]:.3f}",
                    (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,0), 2)

                # ── Terminal output (every 30 frames) ────────
                self.print_counter += 1
                if self.print_counter % 30 == 0:
                    lg = self.get_logger()
                    lg.info("=" * 60)
                    lg.info("  EXTRINSICS  —  shell_link -> oakd_camera_bracket")
                    lg.info("=" * 60)

                    # Debug: intermediate transforms
                    cam_euler = R.from_matrix(T_board_cam[:3,:3]).as_euler('xyz', degrees=True)
                    lg.info(f"  [debug] board -> optical   pos : {cam_in_board}")
                    lg.info(f"  [debug] board -> optical euler : {cam_euler} deg")
                    lg.info(f"  [debug] base  -> board     pos : {self.T_base_board[:3,3]}")
                    lg.info("")

                    # Final result — copy-paste into camera_tf_override.launch.py
                    lg.info("  ┌─── COPY TO camera_tf_override.launch.py ───┐")
                    lg.info(f"  │  cam_x     = '{xyz[0]:.4f}'")
                    lg.info(f"  │  cam_y     = '{xyz[1]:.4f}'")
                    lg.info(f"  │  cam_z     = '{xyz[2]:.4f}'")
                    lg.info(f"  │  cam_roll  = '{rpy[0]:.4f}'")
                    lg.info(f"  │  cam_pitch = '{rpy[1]:.4f}'")
                    lg.info(f"  │  cam_yaw   = '{rpy[2]:.4f}'")
                    lg.info("  └─────────────────────────────────────────────┘")
                    lg.info("")
                    lg.info(f"  quaternion (xyzw): [{quat[0]:.5f}, {quat[1]:.5f}, {quat[2]:.5f}, {quat[3]:.5f}]")
                    lg.info("=" * 60)

        cv2.imshow('Chessboard Detection', cv_image)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = CameraCalibrationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
