#!/usr/bin/env python3
"""Merge two LaserScan topics into a single unified scan.

Subscribes to /scan (RPLidar) and /camera_scan (pointcloud_to_laserscan),
projects both into base_link, and publishes a merged /merged_scan.
"""
import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import LaserScan
import tf2_ros


class ScanMerger(Node):
    def __init__(self):
        super().__init__('scan_merger')

        self.declare_parameter('destination_frame', 'base_link')
        self.declare_parameter('scan_topics', ['/scan', '/camera_scan'])
        self.declare_parameter('output_topic', '/merged_scan')
        self.declare_parameter('angle_min', -math.pi)
        self.declare_parameter('angle_max', math.pi)
        self.declare_parameter('angle_increment', 0.0058)  # ~0.33° matches RPLidar
        self.declare_parameter('range_min', 0.1)
        self.declare_parameter('range_max', 12.0)
        self.declare_parameter('scan_time', 0.1)

        self.dest_frame = self.get_parameter('destination_frame').value
        topics = self.get_parameter('scan_topics').value
        output = self.get_parameter('output_topic').value
        self.angle_min = self.get_parameter('angle_min').value
        self.angle_max = self.get_parameter('angle_max').value
        self.angle_inc = self.get_parameter('angle_increment').value
        self.range_min = self.get_parameter('range_min').value
        self.range_max = self.get_parameter('range_max').value
        self.scan_time = self.get_parameter('scan_time').value

        # Number of bins in the merged scan
        self.num_bins = int(math.ceil((self.angle_max - self.angle_min) / self.angle_inc))

        # Store latest scan from each source
        self.latest_scans = {}

        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Subscribe to all input topics
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic in topics:
            self.latest_scans[topic] = None
            self.create_subscription(
                LaserScan, topic,
                lambda msg, t=topic: self._scan_cb(t, msg),
                qos
            )
            self.get_logger().info(f'Subscribed to {topic}')

        # Publisher
        self.pub = self.create_publisher(LaserScan, output, 10)

        # Merge timer — runs at output rate
        period = max(self.scan_time, 0.05)
        self.create_timer(period, self._merge_and_publish)

        self.get_logger().info(
            f'ScanMerger: merging {topics} → {output} in frame "{self.dest_frame}"'
        )

    def _scan_cb(self, topic, msg):
        self.latest_scans[topic] = msg

    def _merge_and_publish(self):
        # Collect all available scans
        scans = [s for s in self.latest_scans.values() if s is not None]
        if not scans:
            return

        # Initialize output ranges to infinity (no obstacle)
        merged_ranges = np.full(self.num_bins, float('inf'))

        for scan in scans:
            try:
                # Get transform from scan frame to destination frame
                tf = self.tf_buffer.lookup_transform(
                    self.dest_frame, scan.header.frame_id,
                    rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=0.1)
                )
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException) as e:
                self.get_logger().debug(f'TF lookup failed for {scan.header.frame_id}: {e}')
                continue

            # Extract translation and yaw from transform
            tx = tf.transform.translation.x
            ty = tf.transform.translation.y
            q = tf.transform.rotation
            # Yaw from quaternion
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)

            # Project each ray into the destination frame
            for i, r in enumerate(scan.ranges):
                if r < scan.range_min or r > scan.range_max or math.isinf(r) or math.isnan(r):
                    continue

                # Angle of this ray in the scan's frame
                angle_scan = scan.angle_min + i * scan.angle_increment

                # Point in scan frame
                px = r * math.cos(angle_scan)
                py = r * math.sin(angle_scan)

                # Transform to destination frame
                dx = px * math.cos(yaw) - py * math.sin(yaw) + tx
                dy = px * math.sin(yaw) + py * math.cos(yaw) + ty

                # Compute angle and range in destination frame
                angle_dest = math.atan2(dy, dx)
                range_dest = math.sqrt(dx * dx + dy * dy)

                if range_dest < self.range_min or range_dest > self.range_max:
                    continue

                # Map to bin index
                bin_idx = int((angle_dest - self.angle_min) / self.angle_inc)
                if 0 <= bin_idx < self.num_bins:
                    # Keep the closest reading
                    if range_dest < merged_ranges[bin_idx]:
                        merged_ranges[bin_idx] = range_dest

        # Build output message
        out = LaserScan()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.dest_frame
        out.angle_min = self.angle_min
        out.angle_max = self.angle_max
        out.angle_increment = self.angle_inc
        out.time_increment = 0.0
        out.scan_time = self.scan_time
        out.range_min = self.range_min
        out.range_max = self.range_max
        out.ranges = merged_ranges.tolist()

        self.pub.publish(out)


def main(args=None):
    pass
    # rclpy.init(args=args)
    # node = ScanMerger()
    # try:
    #     rclpy.spin(node)
    # except KeyboardInterrupt:
    #     pass
    # node.destroy_node()
    # rclpy.shutdown()


if __name__ == '__main__':
    main()
