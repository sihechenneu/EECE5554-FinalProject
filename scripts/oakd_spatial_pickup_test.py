#!/usr/bin/env python3
"""End-to-end test: OAK-D spatial detections → TF → PickUp (no navigation).

Subscribes to ``spatial_topic`` (default on-device NN path; ``vision_msgs/Detection3DArray``), picks
the best detection by score, transforms the 3D point from the message frame (camera
optical, from the detector header) into ``px100/base_link``, and sends a ``PickUp``
goal to ``pickup_trash``.

Prerequisites (typical):
  - YOLO + spatial_calculator publishing spatial detections
  - ``xs_sdk``; by default this script spawns ``px100_arm_controller`` if no PickUp
    server exists (``spawn_controller:=false`` to disable)
  - TF tree linking camera frame → robot so ``px100/base_link`` can be reached from
    the detection frame (including your measured ``base_link`` ↔ arm base if you
    publish it as static TF or URDF)

**3D vs fixed grasp height:** ``px100_arm_controller`` defaults to ``use_fixed_grasp_z``
so only x,y from the goal use the transformed detection; z is replaced by
``pick_grasp_z``. For a true z from depth, launch the controller with
``use_fixed_grasp_z:=false``.

If ``check_reach`` is true (default), the script runs the same IK probe as the arm
before ``PickUp``; unreachable goals are skipped with a log so you can move the
object closer (no arm motion).

Transforms use a **two-step** chain for debugging: camera (or
``detection_point_frame``) → ``intermediate_frame`` (default ``base_link``) →
``goal_frame`` (``px100/base_link``). Each step is logged.

**Wrong arm goal / bad camera→arm transform?** The 3D point is expressed in
``header.frame_id`` from ``/yolo/spatial_detections``. That must be the **same
optical frame** depth and ``camera_info`` used in ``spatial_calculator``. If the
driver publishes a different name than your URDF, set ``detection_point_frame``.
Verify with ``ros2 topic echo /oakd/stereo/camera_info --once`` (``frame_id``) and
``ros2 topic echo /yolo/spatial_detections --once``. Tune ``config/camera_extrinsics.yaml``
and ``config/px100_mount_extrinsics.yaml``; use ``tf2_echo`` / ``view_frames``.

**Stuck on "waiting for spatial detections"?** (1) RViz may show a different topic
than ``spatial_topic`` — confirm ``ros2 topic echo <topic>``. (2) QoS: vision
publishers are often **best-effort**; this script uses ``spatial_qos_best_effort``
(default true) so the subscription matches. (3) Messages with empty
``detections`` or scores below ``min_score`` never advance — logs explain every
few seconds.

By default ``class_filter`` is empty: the script picks **any** class with the
highest score above ``min_score``. To restrict one class, set e.g.
``class_filter:=bottle``. Sentinels ``*``, ``all``, or ``any`` also mean no filter.

Example (any class):
  source install/setup.bash
  python3 scripts/oakd_spatial_pickup_test.py --ros-args -p min_score:=0.35
"""

from __future__ import annotations

import os
import shutil
import signal
import subprocess
import sys
import threading
import time

import numpy as np

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)

import tf2_ros
from tf2_geometry_msgs import do_transform_point
from geometry_msgs.msg import Point, PointStamped
from vision_msgs.msg import Detection3DArray

from core_interfaces.action import PickUp
from core.pickup_arm_config import PITCH_MAX, PITCH_MIN, solve_ik


def _detection_point(det) -> tuple[float, float, float] | None:
    """VPU spatial coords (fallback when depth recomputation unavailable)."""
    if not det.results:
        return None
    p = det.results[0].pose.pose.position
    return float(p.x), float(p.y), float(p.z)


def _detection_score(det) -> float:
    if not det.results:
        return 0.0
    return float(det.results[0].hypothesis.score)


def _class_id(det) -> str:
    if not det.results:
        return ''
    return str(det.results[0].hypothesis.class_id)


class OakdSpatialPickupTest(Node):
    def __init__(self):
        super().__init__('oakd_spatial_pickup_test')

        self.declare_parameter('spatial_topic', '/yolo/spatial_detections')
        self.declare_parameter('goal_frame', 'px100/base_link')
        # If set: 3D point is in this frame (overrides message header.frame_id).
        self.declare_parameter('detection_point_frame', '')
        # Two-step TF: camera → intermediate_frame → goal_frame (prints each step).
        self.declare_parameter('intermediate_frame', 'base_link')
        self.declare_parameter('pickup_action', '')
        self.declare_parameter('min_score', 0.25)
        # Empty, *, all, or any = no class restriction (best score wins).
        self.declare_parameter('class_filter', '')
        self.declare_parameter('wait_tf_sec', 3.0)
        self.declare_parameter('wait_detection_sec', 60.0)
        self.declare_parameter('dry_run', False)
        self.declare_parameter('spawn_controller', True)
        self.declare_parameter('action_server_wait_sec', 60.0)
        self.declare_parameter('check_reach', True)
        self.declare_parameter('reach_check_use_fixed_z', True)
        self.declare_parameter('reach_check_pick_grasp_z', -0.11)
        self.declare_parameter('reach_check_pitch_max', float(PITCH_MAX))
        self.declare_parameter('reach_check_pitch_min', float(PITCH_MIN))
        self.declare_parameter('spatial_qos_best_effort', True)
        self.declare_parameter('depth_topic', '/oakd/stereo/image_raw')
        self.declare_parameter('camera_info_topic', '/oakd/stereo/camera_info')
        self.declare_parameter('nn_size', 320)

        self._controller_proc: subprocess.Popen | None = None
        self._lock = threading.Lock()
        self._latest: Detection3DArray | None = None

        topic = self.get_parameter('spatial_topic').get_parameter_value().string_value
        _sq = self.get_parameter('spatial_qos_best_effort').value
        use_be = _sq if isinstance(_sq, bool) else str(_sq).lower() in ('true', '1', 'yes')
        if use_be:
            spatial_qos = qos_profile_sensor_data
            self.get_logger().info(
                'Spatial detections subscription QoS: sensor (BEST_EFFORT) — '
                'matches typical vision publishers.'
            )
        else:
            spatial_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=20,
            )
            self.get_logger().info('Spatial detections subscription QoS: RELIABLE keep_last 20.')
        self.create_subscription(Detection3DArray, topic, self._spatial_cb, spatial_qos)

        self._action_client: ActionClient | None = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Depth + CameraInfo for 3D recomputation (bypasses VPU spatial)
        self._depth_image = None
        self._camera_info = None
        from sensor_msgs.msg import Image, CameraInfo
        depth_topic = self.get_parameter('depth_topic').get_parameter_value().string_value
        caminfo_topic = self.get_parameter('camera_info_topic').get_parameter_value().string_value
        self.create_subscription(Image, depth_topic, self._depth_cb, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, caminfo_topic, self._caminfo_cb, 10)
        self._nn_size = self.get_parameter('nn_size').get_parameter_value().integer_value

        self.get_logger().info(
            f'Depth recomputation enabled: {depth_topic}, {caminfo_topic}, nn_size={self._nn_size}'
        )

        self.get_logger().info(
            f'Listening on {topic}; will transform detections → '
            f'{self.get_parameter("goal_frame").value} and call PickUp.'
        )
        self._log_class_filter_mode()

    def _depth_cb(self, msg):
        h, w = msg.height, msg.width
        enc = msg.encoding.upper().replace(' ', '')
        if enc in ('16UC1', '16U_C1', 'MONO16', 'TYPE_16UC1'):
            self._depth_image = np.frombuffer(
                msg.data, dtype=np.uint16).reshape(h, w).copy()
        elif enc in ('32FC1', 'TYPE_32FC1'):
            self._depth_image = np.frombuffer(
                msg.data, dtype=np.float32).reshape(h, w).copy()

    def _caminfo_cb(self, msg):
        self._camera_info = msg

    def _reproject_detection(self, det) -> tuple[float, float, float] | None:
        """Recompute 3D from aligned depth image + camera intrinsics.

        Uses the same math as ``depth_to_scan_node``:
          1. Map NN-space bbox → depth pixels (letterbox correction)
          2. Sample median depth from the ROI
          3. Back-project bbox center using pinhole model

        Returns ``(x, y, z)`` in the camera optical frame (metres) or ``None``.
        """
        depth = self._depth_image
        info = self._camera_info
        if depth is None or info is None:
            return _detection_point(det)  # fallback to VPU spatial

        fx = info.k[0]
        fy = info.k[4]
        cx_cam = info.k[2]
        cy_cam = info.k[5]
        depth_h, depth_w = depth.shape[:2]
        nn_size = self._nn_size

        # --- bbox in NN pixel space ---
        bcx = det.bbox.center.position.x
        bcy = det.bbox.center.position.y
        bsx = det.bbox.size.x if hasattr(det.bbox, 'size') else det.bbox.size_x
        bsy = det.bbox.size.y if hasattr(det.bbox, 'size') else det.bbox.size_y
        x1_nn = bcx - bsx / 2
        y1_nn = bcy - bsy / 2
        x2_nn = bcx + bsx / 2
        y2_nn = bcy + bsy / 2

        # --- letterbox correction: NN square → rectangular depth image ---
        pad_x = (nn_size - depth_w) / 2.0
        pad_y = (nn_size - depth_h) / 2.0
        x1 = int(max(0, min(depth_w - 1, x1_nn - pad_x)))
        y1 = int(max(0, min(depth_h - 1, y1_nn - pad_y)))
        x2 = int(max(0, min(depth_w - 1, x2_nn - pad_x)))
        y2 = int(max(0, min(depth_h - 1, y2_nn - pad_y)))
        if x2 <= x1 or y2 <= y1:
            self.get_logger().warn('Depth reproject: empty ROI — falling back to VPU spatial.')
            return _detection_point(det)

        roi = depth[y1:y2, x1:x2]
        valid = roi[roi > 0]
        if len(valid) == 0:
            self.get_logger().warn('Depth reproject: no valid depth — falling back to VPU spatial.')
            return _detection_point(det)

        median_depth = float(np.median(valid))
        if depth.dtype == np.uint16:
            z_m = median_depth / 1000.0
        else:
            z_m = median_depth

        if z_m < 0.01:
            return _detection_point(det)

        # --- pinhole back-projection at bbox center (in depth pixel space) ---
        img_cx = (x1 + x2) / 2.0
        img_cy = (y1 + y2) / 2.0
        x_m = (img_cx - cx_cam) * z_m / fx
        y_m = (img_cy - cy_cam) * z_m / fy

        return (x_m, y_m, z_m)

    def _effective_class_filter(self) -> str:
        raw = self.get_parameter('class_filter').get_parameter_value().string_value.strip()
        if not raw or raw.lower() in ('*', 'all', 'any', '-'):
            return ''
        return raw

    def _log_class_filter_mode(self) -> None:
        cf = self._effective_class_filter()
        if cf:
            self.get_logger().info(f'Detection filter: class_id must equal {cf!r}')
        else:
            self.get_logger().info(
                'Detection filter: any class (highest score above min_score wins).'
            )

    def _pickup_server_already_up(self) -> bool:
        for name in ('/px100/pickup_trash', '/pickup_trash'):
            cli = ActionClient(self, PickUp, name)
            for _ in range(40):
                rclpy.spin_once(self, timeout_sec=0.05)
                if cli.server_is_ready():
                    return True
        return False

    def _ros2_executable(self) -> str | None:
        w = shutil.which('ros2')
        if w:
            return w
        for p in (
            '/opt/ros/jazzy/bin/ros2',
            '/opt/ros/iron/bin/ros2',
            '/opt/ros/humble/bin/ros2',
        ):
            if os.path.isfile(p):
                return p
        return None

    def _spawn_controller_bool(self) -> bool:
        v = self.get_parameter('spawn_controller').value
        if isinstance(v, bool):
            return v
        if isinstance(v, str):
            return v.lower() in ('true', '1', 'yes')
        return bool(v)

    def _maybe_spawn_controller(self) -> None:
        if not self._spawn_controller_bool():
            self.get_logger().info('spawn_controller is false — not spawning px100_arm_controller.')
            return
        if self._pickup_server_already_up():
            self.get_logger().info(
                'PickUp server already up — not spawning px100_arm_controller.'
            )
            return
        ros2 = self._ros2_executable()
        if ros2 is None:
            self.get_logger().error(
                'spawn_controller: ros2 not found. Source /opt/ros/<distro>/setup.bash '
                'and install/setup.bash, or start px100_arm_controller manually.'
            )
            return
        self.get_logger().info(
            f'Spawning px100_arm_controller via {ros2} — xs_sdk must already be running.'
        )
        cmd = [
            ros2, 'run', 'core', 'px100_arm_controller',
            '--ros-args', '-r', '__ns:=/px100',
        ]
        self._controller_proc = subprocess.Popen(
            cmd,
            env=os.environ.copy(),
            start_new_session=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
        )
        time.sleep(0.6)
        if self._controller_proc.poll() is not None:
            err = b''
            if self._controller_proc.stderr:
                err = self._controller_proc.stderr.read()
            msg = err.decode('utf-8', errors='replace').strip()
            self.get_logger().error(
                f'px100_arm_controller exited immediately (code {self._controller_proc.returncode}). '
                f'Source install/setup.bash so package "core" is available. Stderr: {msg[:1500]}'
            )
            self._controller_proc = None

    def terminate_spawned_controller(self) -> None:
        if self._controller_proc is None:
            return
        p = self._controller_proc
        self._controller_proc = None
        self.get_logger().info('Terminating spawned px100_arm_controller subprocess…')
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGTERM)
        except (ProcessLookupError, PermissionError, OSError):
            p.terminate()
        try:
            p.wait(timeout=8.0)
        except subprocess.TimeoutExpired:
            p.kill()

    def _resolve_pickup_client(self) -> ActionClient | None:
        explicit = self.get_parameter('pickup_action').get_parameter_value().string_value.strip()
        candidates = [explicit] if explicit else ['/px100/pickup_trash', '/pickup_trash']
        per_wait = float(self.get_parameter('action_server_wait_sec').value)
        if self._controller_proc is not None:
            self.get_logger().info(
                f'Waiting up to {per_wait:.0f}s for PickUp after spawn.'
            )
        for name in candidates:
            if not name:
                continue
            cli = ActionClient(self, PickUp, name)
            self.get_logger().info(f'Looking for PickUp action server: {name} ...')
            t0 = time.monotonic()
            while time.monotonic() - t0 < per_wait:
                rclpy.spin_once(self, timeout_sec=0.05)
                if cli.server_is_ready():
                    self.get_logger().info(f'Using PickUp server: {name}')
                    return cli
        self.get_logger().error(
            'PickUp action not found. Ensure xs_sdk is running; source install/setup.bash '
            'and run: ros2 run core px100_arm_controller --ros-args -r __ns:=/px100'
        )
        return None

    def _bool_param(self, name: str) -> bool:
        v = self.get_parameter(name).value
        if isinstance(v, bool):
            return v
        if isinstance(v, str):
            return v.lower() in ('true', '1', 'yes')
        return bool(v)

    def _grasp_pose_reachable(self, x: float, y: float, z: float) -> bool:
        """Same IK probe as px100_arm_controller (fixed z optional)."""
        use_fixed = self._bool_param('reach_check_use_fixed_z')
        az = (
            float(self.get_parameter('reach_check_pick_grasp_z').value)
            if use_fixed
            else float(z)
        )
        p_max = float(self.get_parameter('reach_check_pitch_max').value)
        p_min = float(self.get_parameter('reach_check_pitch_min').value)
        _, _, ok = solve_ik(float(x), float(y), float(az), pitch_max=p_max, pitch_min=p_min)
        return ok

    def _spatial_cb(self, msg: Detection3DArray):
        with self._lock:
            self._latest = msg

    def _pick_best(self, msg: Detection3DArray) -> tuple[Detection3DArray, int] | None:
        min_score = float(self.get_parameter('min_score').value)
        cf = self._effective_class_filter()
        best_i = -1
        best_score = -1.0
        for i, det in enumerate(msg.detections):
            if cf and _class_id(det) != cf:
                continue
            sc = _detection_score(det)
            if sc < min_score:
                continue
            pt = _detection_point(det)
            if pt is None:
                continue
            if sc > best_score:
                best_score = sc
                best_i = i
        if best_i < 0:
            return None
        return msg, best_i

    def _wait_status_detail(self, msg: Detection3DArray | None) -> str:
        """Why ``_pick_best`` might not advance (for periodic logs while waiting)."""
        if msg is None:
            return (
                'no messages on this subscriber — check ``spatial_topic``, '
                '``spatial_qos_best_effort``, and ROS_DOMAIN_ID vs your viz tool'
            )
        if not msg.detections:
            return (
                'messages received but ``detections`` is empty '
                '(spatial node often publishes empty when depth ROI has no valid pixels)'
            )
        min_sc = float(self.get_parameter('min_score').value)
        cf = self._effective_class_filter()
        best = -1.0
        for d in msg.detections:
            if not d.results:
                continue
            if _detection_point(d) is None:
                continue
            if cf and _class_id(d) != cf:
                continue
            best = max(best, _detection_score(d))
        if best < 0.0:
            return (
                f'{len(msg.detections)} detection(s) but none pass class_filter={cf!r} '
                'or lack ``results`` / 3D point'
            )
        if best < min_sc:
            return (
                f'best qualifying score {best:.3f} < min_score={min_sc} — '
                'lower ``min_score`` or wait for a higher-confidence detection'
            )
        return 'unexpected: filters satisfied but pick failed (please report)'

    def _transform_to_goal(self, header, pt: tuple[float, float, float]) -> Point | None:
        goal_frame = self.get_parameter('goal_frame').get_parameter_value().string_value
        intermediate = (
            self.get_parameter('intermediate_frame')
            .get_parameter_value()
            .string_value.strip()
        ) or 'base_link'
        override = self.get_parameter('detection_point_frame').get_parameter_value().string_value.strip()
        src = override if override else header.frame_id
        if not src:
            self.get_logger().error(
                'Empty detection frame_id and detection_point_frame — cannot transform.'
            )
            return None

        if override and override != header.frame_id:
            self.get_logger().info(
                f'Point frame overridden: message header {header.frame_id!r} → using {src!r}'
            )

        ps_cam = PointStamped()
        ps_cam.header.stamp = header.stamp
        ps_cam.header.frame_id = src
        ps_cam.point.x, ps_cam.point.y, ps_cam.point.z = pt

        times: list[rclpy.time.Time] = []
        if header.stamp.sec or header.stamp.nanosec:
            times.append(rclpy.time.Time.from_msg(header.stamp))
        times.append(rclpy.time.Time())

        last_err: Exception | None = None
        for i, t in enumerate(times):
            try:
                # Step 1: camera (src) → base_link (intermediate)
                if src == intermediate:
                    ps_base = PointStamped()
                    ps_base.header.stamp = header.stamp
                    ps_base.header.frame_id = intermediate
                    ps_base.point = ps_cam.point
                else:
                    tf_cam_to_base = self.tf_buffer.lookup_transform(
                        intermediate,
                        src,
                        t,
                        timeout=Duration(seconds=5.0),
                    )
                    ps_base = do_transform_point(ps_cam, tf_cam_to_base)
                ps_base.header.frame_id = intermediate
                ps_base.header.stamp = header.stamp

                self.get_logger().info(
                    f'Step 1 ({src} → {intermediate}): '
                    f'({ps_base.point.x:.4f}, {ps_base.point.y:.4f}, {ps_base.point.z:.4f}) m'
                )

                # Step 2: base_link → arm (goal_frame)
                if intermediate == goal_frame:
                    ps_goal = ps_base
                else:
                    tf_base_to_arm = self.tf_buffer.lookup_transform(
                        goal_frame,
                        intermediate,
                        t,
                        timeout=Duration(seconds=5.0),
                    )
                    ps_goal = do_transform_point(ps_base, tf_base_to_arm)

                self.get_logger().info(
                    f'Step 2 ({intermediate} → {goal_frame}): '
                    f'({ps_goal.point.x:.4f}, {ps_goal.point.y:.4f}, {ps_goal.point.z:.4f}) m'
                )

                if i == 1 and len(times) == 2:
                    self.get_logger().warn(
                        'TF at detection stamp failed — used latest transform for both steps. '
                        'If the base moved, enlarge TF buffer or fix clock sync.'
                    )

                out = Point()
                out.x = float(ps_goal.point.x)
                out.y = float(ps_goal.point.y)
                out.z = float(ps_goal.point.z)
                return out

            except (
                tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException,
            ) as e:
                last_err = e
                continue

        self.get_logger().error(
            f'Two-step TF failed (last error: {last_err}). '
            f'Chains tried: {src}→{intermediate}→{goal_frame}. '
            'Check URDF / px100_mount_extrinsics / camera_extrinsics and frame names.'
        )
        return None

    def run(self) -> int:
        wait_tf = float(self.get_parameter('wait_tf_sec').value)
        wait_det = float(self.get_parameter('wait_detection_sec').value)
        goal_frame = self.get_parameter('goal_frame').get_parameter_value().string_value
        dry = self.get_parameter('dry_run').get_parameter_value().bool_value

        # Let /tf populate so the first lookup_transform is more likely to succeed.
        t0 = self.get_clock().now()
        while (self.get_clock().now() - t0).nanoseconds / 1e9 < wait_tf:
            rclpy.spin_once(self, timeout_sec=0.1)

        if not dry:
            self._maybe_spawn_controller()
            self._action_client = self._resolve_pickup_client()
            if self._action_client is None:
                return 1

        self.get_logger().info('Place object in view; waiting for spatial detections...')
        t1 = self.get_clock().now()
        picked = None
        last_diag = time.monotonic()
        while (self.get_clock().now() - t1).nanoseconds / 1e9 < wait_det:
            with self._lock:
                msg = self._latest
            if msg is not None and msg.detections:
                picked = self._pick_best(msg)
                if picked is not None:
                    break
            rclpy.spin_once(self, timeout_sec=0.1)
            now_m = time.monotonic()
            if now_m - last_diag >= 5.0:
                last_diag = now_m
                with self._lock:
                    m = self._latest
                self.get_logger().info(f'Still waiting: {self._wait_status_detail(m)}')

        if picked is None:
            with self._lock:
                final = self._latest
            self.get_logger().error(
                'No detection matched after timeout. Last state: '
                f'{self._wait_status_detail(final)}'
            )
            return 1

        msg, idx = picked
        det = msg.detections[idx]
        raw = self._reproject_detection(det)
        assert raw is not None

        # Use camera_info frame_id for TF source (matches aligned depth)
        import copy
        hdr = copy.deepcopy(msg.header)
        if self._camera_info is not None and self._camera_info.header.frame_id:
            hdr.frame_id = self._camera_info.header.frame_id

        vpu_raw = _detection_point(det)
        if vpu_raw is not None:
            self.get_logger().info(
                f'VPU spatial (BYPASSED): ({vpu_raw[0]:.3f}, {vpu_raw[1]:.3f}, {vpu_raw[2]:.3f}) m'
            )
        self.get_logger().info(
            f'Best detection #{idx} class={_class_id(det)!r} score={_detection_score(det):.3f} '
            f'in {hdr.frame_id}: ({raw[0]:.3f}, {raw[1]:.3f}, {raw[2]:.3f}) m'
        )

        goal_pt = self._transform_to_goal(hdr, raw)
        if goal_pt is None:
            return 1

        self.get_logger().info(
            f'Goal in {goal_frame}: ({goal_pt.x:.3f}, {goal_pt.y:.3f}, {goal_pt.z:.3f}) m'
        )

        if self._bool_param('check_reach') and not self._grasp_pose_reachable(
            goal_pt.x, goal_pt.y, goal_pt.z
        ):
            self.get_logger().warn(
                f'Grasp pose is out of reach for PX100 IK in {goal_frame} '
                f'({goal_pt.x:.3f}, {goal_pt.y:.3f}, {goal_pt.z:.3f}) m — '
                'move the object closer. Not sending PickUp.'
            )
            return 0

        if dry:
            self.get_logger().info('dry_run:=true — not sending PickUp.')
            return 0

        goal = PickUp.Goal()
        goal.target_position = goal_pt

        def _fb_cb(fb_msg):
            st = fb_msg.feedback.status
            self.get_logger().info(f'PickUp feedback: {st}')

        self.get_logger().info('Sending PickUp goal...')
        send_future = self._action_client.send_goal_async(goal, feedback_callback=_fb_cb)
        rclpy.spin_until_future_complete(self, send_future)
        gh = send_future.result()
        if gh is None or not gh.accepted:
            self.get_logger().error('PickUp goal rejected.')
            return 1

        result_future = gh.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        res = result_future.result()
        if res is None:
            self.get_logger().error('No result from PickUp.')
            return 1
        ok = res.result.success
        self.get_logger().info(f'PickUp finished: success={ok}')
        return 0 if ok else 2


def main(args=None):
    rclpy.init(args=args)
    node = OakdSpatialPickupTest()
    try:
        rc = node.run()
    except KeyboardInterrupt:
        rc = 130
    finally:
        node.terminate_spawned_controller()
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
