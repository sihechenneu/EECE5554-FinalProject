#!/usr/bin/env python3
"""End-to-end test: OAK-D spatial detections → TF → PickUp (no navigation).

Subscribes to ``/yolo/spatial_detections`` (``vision_msgs/Detection3DArray``), picks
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

Example:
  source install/setup.bash
  python3 scripts/oakd_spatial_pickup_test.py --ros-args \\
    -p min_score:=0.4 \\
    -p class_filter:=bottle
"""

from __future__ import annotations

import os
import shutil
import signal
import subprocess
import sys
import threading

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node

import tf2_ros
from tf2_geometry_msgs import do_transform_point
from geometry_msgs.msg import Point, PointStamped
from vision_msgs.msg import Detection3DArray

from core_interfaces.action import PickUp


def _detection_point(det) -> tuple[float, float, float] | None:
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
        self.declare_parameter('pickup_action', '')
        self.declare_parameter('min_score', 0.25)
        self.declare_parameter('class_filter', '')
        self.declare_parameter('wait_tf_sec', 3.0)
        self.declare_parameter('wait_detection_sec', 60.0)
        self.declare_parameter('dry_run', False)
        self.declare_parameter('spawn_controller', True)

        self._controller_proc: subprocess.Popen | None = None
        self._lock = threading.Lock()
        self._latest: Detection3DArray | None = None

        topic = self.get_parameter('spatial_topic').get_parameter_value().string_value
        self.create_subscription(Detection3DArray, topic, self._spatial_cb, 10)

        self._action_client: ActionClient | None = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.get_logger().info(
            f'Listening on {topic}; will transform detections → '
            f'{self.get_parameter("goal_frame").value} and call PickUp.'
        )

    def _pickup_server_already_up(self) -> bool:
        for name in ('/px100/pickup_trash', '/pickup_trash'):
            cli = ActionClient(self, PickUp, name)
            for _ in range(40):
                rclpy.spin_once(self, timeout_sec=0.05)
                if cli.server_is_ready():
                    return True
        return False

    def _maybe_spawn_controller(self) -> None:
        if not self.get_parameter('spawn_controller').get_parameter_value().bool_value:
            return
        if self._pickup_server_already_up():
            self.get_logger().info(
                'PickUp server already up — not spawning px100_arm_controller.'
            )
            return
        if shutil.which('ros2') is None:
            self.get_logger().warn(
                'spawn_controller: no ros2 in PATH; start the controller manually.'
            )
            return
        self.get_logger().info(
            'Spawning px100_arm_controller (ros2 run …) — xs_sdk must already be running.'
        )
        cmd = [
            'ros2', 'run', 'core', 'px100_arm_controller',
            '--ros-args', '-r', '__ns:=/px100',
        ]
        self._controller_proc = subprocess.Popen(
            cmd,
            env=os.environ.copy(),
            start_new_session=True,
        )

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
        for name in candidates:
            if not name:
                continue
            cli = ActionClient(self, PickUp, name)
            self.get_logger().info(f'Looking for PickUp action server: {name} ...')
            if cli.wait_for_server(timeout_sec=5.0):
                self.get_logger().info(f'Using PickUp server: {name}')
                return cli
        self.get_logger().error(
            'PickUp action not found. Start px100_arm_controller (namespace px100), e.g.:\n'
            '  ros2 run core px100_arm_controller --ros-args -r __ns:=/px100'
        )
        return None

    def _spatial_cb(self, msg: Detection3DArray):
        with self._lock:
            self._latest = msg

    def _pick_best(self, msg: Detection3DArray) -> tuple[Detection3DArray, int] | None:
        min_score = float(self.get_parameter('min_score').value)
        cf = self.get_parameter('class_filter').get_parameter_value().string_value.strip()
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

    def _transform_to_goal(self, header, pt: tuple[float, float, float]) -> Point | None:
        goal_frame = self.get_parameter('goal_frame').get_parameter_value().string_value
        src = header.frame_id
        ps = PointStamped()
        ps.header = header
        ps.point.x, ps.point.y, ps.point.z = pt

        try:
            tf = self.tf_buffer.lookup_transform(
                goal_frame,
                src,
                rclpy.time.Time(),
                timeout=Duration(seconds=5.0),
            )
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ) as e:
            self.get_logger().error(f'TF {src} → {goal_frame}: {e}')
            return None

        out = do_transform_point(ps, tf)
        p = Point()
        p.x, p.y, p.z = out.point.x, out.point.y, out.point.z
        return p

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
        while (self.get_clock().now() - t1).nanoseconds / 1e9 < wait_det:
            with self._lock:
                msg = self._latest
            if msg is not None and msg.detections:
                picked = self._pick_best(msg)
                if picked is not None:
                    break
            rclpy.spin_once(self, timeout_sec=0.1)

        if picked is None:
            self.get_logger().error(
                'No detection matched (check min_score, class_filter, and detector).'
            )
            return 1

        msg, idx = picked
        det = msg.detections[idx]
        raw = _detection_point(det)
        assert raw is not None
        self.get_logger().info(
            f'Best detection #{idx} class={_class_id(det)!r} score={_detection_score(det):.3f} '
            f'in {msg.header.frame_id}: ({raw[0]:.3f}, {raw[1]:.3f}, {raw[2]:.3f}) m'
        )

        goal_pt = self._transform_to_goal(msg.header, raw)
        if goal_pt is None:
            return 1

        self.get_logger().info(
            f'Goal in {goal_frame}: ({goal_pt.x:.3f}, {goal_pt.y:.3f}, {goal_pt.z:.3f}) m'
        )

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
