#!/usr/bin/env python3
"""Merge two LaserScan topics into one by taking the minimum range per bin.

Primary use: combine RPLiDAR (/scan) with depth-derived persistent scans
(/projected_depth_scan/persistent) so that slam_toolbox sees glass walls
as solid obstacles and bakes them into the SLAM map permanently.

The LiDAR scan is the timing master.  When a depth scan is available within
``sync_tolerance_sec`` of the LiDAR stamp, the two are merged bin-by-bin.
When no depth scan is available the LiDAR scan is forwarded as-is so SLAM
can always start without waiting for the camera pipeline.

Both scans must share the same ``frame_id`` (default ``base_link``).
If their angular grids differ the depth scan is resampled onto the LiDAR
grid via nearest-neighbour lookup.
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class ScanMerger(Node):
    def __init__(self):
        super().__init__('scan_merger')

        self.declare_parameter('scan_topic_primary', '/scan')
        self.declare_parameter('scan_topic_secondary', '/projected_depth_scan/persistent')
        self.declare_parameter('merged_topic', '/scan_merged')
        self.declare_parameter('sync_tolerance_sec', 0.3)

        primary = self.get_parameter('scan_topic_primary').value
        secondary = self.get_parameter('scan_topic_secondary').value
        merged = self.get_parameter('merged_topic').value

        self._sync_tol = float(self.get_parameter('sync_tolerance_sec').value)
        self._last_secondary: LaserScan | None = None

        self.create_subscription(LaserScan, primary, self._primary_cb, 10)
        self.create_subscription(LaserScan, secondary, self._secondary_cb, 10)
        self._pub = self.create_publisher(LaserScan, merged, 10)

        self.get_logger().info(
            f'ScanMerger: {primary} + {secondary} -> {merged} '
            f'(sync_tol={self._sync_tol:.2f}s)'
        )

    def _secondary_cb(self, msg: LaserScan):
        self._last_secondary = msg

    def _stamp_sec(self, msg: LaserScan) -> float:
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _primary_cb(self, msg: LaserScan):
        sec = self._last_secondary
        if sec is None or abs(self._stamp_sec(msg) - self._stamp_sec(sec)) > self._sync_tol:
            self._pub.publish(msg)
            return

        n_pri = len(msg.ranges)
        pri = np.array(msg.ranges, dtype=np.float32)

        if (
            len(sec.ranges) == n_pri
            and abs(sec.angle_min - msg.angle_min) < 1e-4
            and abs(sec.angle_increment - msg.angle_increment) < 1e-4
        ):
            sec_ranges = np.array(sec.ranges, dtype=np.float32)
        else:
            sec_ranges = self._resample(sec, msg.angle_min, msg.angle_increment, n_pri)

        merged = np.minimum(pri, sec_ranges)

        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = merged.tolist()
        self._pub.publish(out)

    @staticmethod
    def _resample(src: LaserScan, dst_angle_min: float,
                  dst_angle_inc: float, dst_n: int) -> np.ndarray:
        """Resample ``src`` scan onto a different angular grid."""
        src_ranges = np.array(src.ranges, dtype=np.float32)
        out = np.full(dst_n, float('inf'), dtype=np.float32)

        for i in range(dst_n):
            angle = dst_angle_min + i * dst_angle_inc
            j = round((angle - src.angle_min) / src.angle_increment)
            if 0 <= j < len(src_ranges):
                out[i] = src_ranges[j]
        return out


def main(args=None):
    rclpy.init(args=args)
    node = ScanMerger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
