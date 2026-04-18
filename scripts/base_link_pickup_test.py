#!/usr/bin/env python3
"""End-to-end PickUp test with a hardcoded point in ``base_link``.

``px100_arm_controller`` expects ``target_position`` in ``target_frame`` (default
``px100/base_link``). After you publish ``base_link`` → ``px100/base_link`` (mount
TF), this script converts a point from ``base_link`` into that frame and sends
``PickUp`` — same transform step the OAK-D pipeline will use later.

Prerequisites: ``xs_sdk`` (Interbotix) running; TF ``base_link`` →
``px100/base_link`` available. By default this script **spawns**
``px100_arm_controller`` in a subprocess if no PickUp server is seen (set
``spawn_controller:=false`` if you already start it elsewhere).

The PickUp action is ``/px100/pickup_trash`` when the controller runs in
namespace ``px100``. ``laptop.launch.py`` remaps that to ``/pickup_trash``.
This script **auto**-selects between those names.

Example (metres, ``base_link``: x forward, y left, z up):

  source install/setup.bash
  python3 scripts/base_link_pickup_test.py --ros-args \\
    -p target_x:=0.28 -p target_y:=0.0 -p target_z:=0.02

Adjust ``target_*`` so the point is where the object sits in front of the arm.

If ``px100_arm_controller`` uses ``use_fixed_grasp_z:=true`` (default), IK uses
your transformed x,y but replaces z with ``pick_grasp_z`` — enough to validate
reach; set ``use_fixed_grasp_z:=false`` to test full 3D z from ``base_link``.
"""

from __future__ import annotations

import math
import os
import shutil
import signal
import subprocess
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node

import tf2_ros
from tf2_geometry_msgs import do_transform_point
from geometry_msgs.msg import Point, PointStamped

from core_interfaces.action import PickUp


class BaseLinkPickupTest(Node):
    def __init__(self):
        super().__init__('base_link_pickup_test')

        self.declare_parameter('source_frame', 'base_link')
        self.declare_parameter('goal_frame', 'px100/base_link')
        # Empty = try /px100/pickup_trash then /pickup_trash (see module docstring).
        self.declare_parameter('pickup_action', '')
        self.declare_parameter('target_x', 0.25)
        self.declare_parameter('target_y', 0.0)
        self.declare_parameter('target_z', 0.05)
        self.declare_parameter('wait_tf_sec', 5.0)
        self.declare_parameter('spawn_controller', True)

        self._controller_proc: subprocess.Popen | None = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        goal_frame = self.get_parameter('goal_frame').get_parameter_value().string_value
        self._action_client: ActionClient | None = None

        self.get_logger().info(
            f'Will transform base_link point → {goal_frame} and call PickUp.'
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
        if explicit:
            candidates = [explicit]
        else:
            candidates = ['/px100/pickup_trash', '/pickup_trash']

        for name in candidates:
            cli = ActionClient(self, PickUp, name)
            self.get_logger().info(f'Looking for PickUp action server: {name} ...')
            if cli.wait_for_server(timeout_sec=5.0):
                self.get_logger().info(f'Using PickUp server: {name}')
                return cli
        self.get_logger().error(
            'PickUp action not found. Start px100_arm_controller in namespace px100, e.g.:\n'
            '  ros2 run core px100_arm_controller --ros-args -r __ns:=/px100\n'
            'Or use the full laptop stack (remaps to /pickup_trash). '
            'xsarm_control alone does not provide PickUp — only the xs_sdk driver.'
        )
        return None

    def _point_base_link_to_goal(self) -> Point | None:
        src = self.get_parameter('source_frame').get_parameter_value().string_value
        dst = self.get_parameter('goal_frame').get_parameter_value().string_value
        tx = float(self.get_parameter('target_x').value)
        ty = float(self.get_parameter('target_y').value)
        tz = float(self.get_parameter('target_z').value)

        ps = PointStamped()
        ps.header.frame_id = src
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.point.x, ps.point.y, ps.point.z = tx, ty, tz

        self.get_logger().info(f'Grasp point in {src}: ({tx:.3f}, {ty:.3f}, {tz:.3f}) m')

        try:
            tf = self.tf_buffer.lookup_transform(
                dst,
                src,
                rclpy.time.Time(),
                timeout=Duration(seconds=5.0),
            )
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ) as e:
            self.get_logger().error(f'TF {src} → {dst} failed: {e}')
            return None

        out = do_transform_point(ps, tf)
        p = Point()
        p.x, p.y, p.z = out.point.x, out.point.y, out.point.z
        self.get_logger().info(
            f'PickUp goal in {dst}: ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) m'
        )
        gn = math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z)
        if gn > 1.2:
            self.get_logger().warn(
                f'Goal norm is {gn:.2f} m (expected sub-metre for a tabletop grasp). '
                'If mount extrinsics in config/px100_mount_extrinsics.yaml look like '
                '9.6, 7, 21 they are probably centimetres — use metres (0.096, 0.07, 0.21).'
            )
        return p

    def run(self) -> int:
        wait_tf = float(self.get_parameter('wait_tf_sec').value)
        t0 = self.get_clock().now()
        while (self.get_clock().now() - t0).nanoseconds / 1e9 < wait_tf:
            rclpy.spin_once(self, timeout_sec=0.1)

        self._maybe_spawn_controller()
        self._action_client = self._resolve_pickup_client()
        if self._action_client is None:
            return 1

        goal_pt = self._point_base_link_to_goal()
        if goal_pt is None:
            return 1

        goal = PickUp.Goal()
        goal.target_position = goal_pt

        def _fb(fb_msg):
            self.get_logger().info(f'PickUp feedback: {fb_msg.feedback.status}')

        self.get_logger().info('Sending PickUp goal...')
        send_future = self._action_client.send_goal_async(goal, feedback_callback=_fb)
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
    node = BaseLinkPickupTest()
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
