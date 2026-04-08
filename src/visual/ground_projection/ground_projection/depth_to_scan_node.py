import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, LaserScan
from vision_msgs.msg import Detection3DArray
from cv_bridge import CvBridge
import numpy as np
import math
import tf2_ros
from tf2_ros import Buffer, TransformListener


class DepthToScanNode(Node):
    def __init__(self):
        super().__init__('depth_to_scan_node')

        self.declare_parameter('depth_topic', '/oakd/stereo/image_raw')
        self.declare_parameter('camera_info_topic', '/oakd/stereo/camera_info')
        self.declare_parameter('detection_topic', '/oakd/nn/spatial_detections')
        self.declare_parameter('scan_topic', '/projected_depth_scan')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('max_height', 0.40)
        self.declare_parameter('min_height', 0.05)
        self.declare_parameter('scan_time', 0.1)
        self.declare_parameter('range_min', 0.1)
        self.declare_parameter('range_max', 1.0)
        self.declare_parameter('downsample_step', 3)
        self.declare_parameter('min_points_per_bin', 3)
        self.declare_parameter('crop_right_ratio', 0.33)
        # Padding (pixels) added around each YOLO bbox to account for
        # bbox inaccuracy and ensure the full object is masked.
        self.declare_parameter('detection_mask_padding', 15)
        # Height margin above the estimated ground plane for obstacle detection.
        # Points with z_b > ground_z + ground_margin are considered obstacles.
        self.declare_parameter('ground_margin', 0.03)
        # Cluster filtering: consecutive scan bins are grouped into clusters.
        # Only clusters with >= min_cluster_bins adjacent bins are kept.
        # Small scattered clusters (ground noise) are rejected.
        # Large clusters (glass wall frames) are additionally published
        # on the persistent topic for the global costmap.
        self.declare_parameter('min_cluster_bins', 5)
        self.declare_parameter('persistent_min_cluster_bins', 10)

        # 1 degree increments (360 bins)
        self.angle_increment = math.radians(1.0)
        self.num_bins = int(2 * math.pi / self.angle_increment)

        self.bridge = CvBridge()
        self.camera_info = None
        self._detections = []  # latest YOLO bboxes as (x1, y1, x2, y2) in depth pixels

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Pre-computed lookup tables (built once when camera_info + TF are available)
        self._lut_ready = False
        self._ray_x = None
        self._ray_y = None
        self._ray_z = None
        self._t = None
        self._bin_lut = None
        self._pixel_mask = None
        self._lut_shape = None

        self.create_subscription(
            CameraInfo,
            self.get_parameter('camera_info_topic').get_parameter_value().string_value,
            self._info_cb, 10)

        self.create_subscription(
            Detection3DArray,
            self.get_parameter('detection_topic').get_parameter_value().string_value,
            self._detection_cb, 10)

        self.create_subscription(
            Image,
            self.get_parameter('depth_topic').get_parameter_value().string_value,
            self._depth_cb, 10)

        self.pub_scan = self.create_publisher(
            LaserScan,
            self.get_parameter('scan_topic').get_parameter_value().string_value,
            10)

        self.pub_persistent = self.create_publisher(
            LaserScan,
            self.get_parameter('scan_topic').get_parameter_value().string_value + '/persistent',
            10)

        self.get_logger().info('DepthToScanNode initialized')

    def _info_cb(self, msg):
        self.camera_info = msg

    def _nn_to_depth_pixel(self, x_nn, y_nn):
        """Map an NN-space pixel to depth image pixel.

        The NN input is 320x320 (square).  The preview is i_preview_width x
        i_preview_height (e.g. 320x240), center-cropped from the RGB video
        and resized, then stretched to 320x320 for the NN.

        When depth and preview share the same resolution and alignment
        (both derived from the same RGB frame), their pixel spaces match
        after un-stretching the NN's square input back to the preview
        aspect ratio.

        For mismatched resolutions, we use the visualize_image_bag.py
        un-stretch approach: nn_scale = max(dw, dh), then scale per axis.
        """
        dw = self.camera_info.width
        dh = self.camera_info.height

        nn_scale = max(dw, dh)
        depth_x = (x_nn / nn_scale) * dw
        depth_y = (y_nn / nn_scale) * dh
        return depth_x, depth_y

    def _detection_cb(self, msg):
        """Cache latest YOLO bounding boxes as pixel coordinates in the
        depth image space.

        The depthai-ros driver denormalises the NN's 0-1 bbox coords by
        multiplying by the NN input size (320x320), so the published
        bbox.center.position.x/y are in NN pixel space.  We convert
        through the full-frame geometry to depth pixels.

        Evidence: depthai-ros SpatialDetectionConverter sets
        _normalized=false → xMin = detection.xmin * _width (NN size).
        """
        if self.camera_info is None:
            return

        boxes = []
        for det in msg.detections:
            cx = det.bbox.center.position.x
            cy = det.bbox.center.position.y
            sx = det.bbox.size.x
            sy = det.bbox.size.y

            x1 = cx - sx / 2
            y1 = cy - sy / 2
            x2 = cx + sx / 2
            y2 = cy + sy / 2

            dx1, dy1 = self._nn_to_depth_pixel(x1, y1)
            dx2, dy2 = self._nn_to_depth_pixel(x2, y2)
            boxes.append((dx1, dy1, dx2, dy2))
        self._detections = boxes

    def _build_lut(self, frame_id, h_ds, w_ds):
        """Pre-compute per-pixel ray directions and angle bins (one-time cost)."""
        base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        try:
            trans = self.tf_buffer.lookup_transform(base_frame, frame_id, rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f'LUT build: TF not ready: {e}')
            return False

        step = self.get_parameter('downsample_step').get_parameter_value().integer_value
        fx = self.camera_info.k[0] / step
        cx = self.camera_info.k[2] / step
        fy = self.camera_info.k[4] / step
        cy = self.camera_info.k[5] / step

        t = trans.transform.translation
        r = trans.transform.rotation
        qx, qy, qz, qw = r.x, r.y, r.z, r.w
        R = np.array([
            [1 - 2*qy**2 - 2*qz**2,     2*qx*qy - 2*qz*qw,     2*qx*qz + 2*qy*qw],
            [    2*qx*qy + 2*qz*qw, 1 - 2*qx**2 - 2*qz**2,     2*qy*qz - 2*qx*qw],
            [    2*qx*qz - 2*qy*qw,     2*qy*qz + 2*qx*qw, 1 - 2*qx**2 - 2*qy**2],
        ], dtype=np.float32)
        self._t = np.array([t.x, t.y, t.z], dtype=np.float32)

        # Ray direction in camera optical frame per pixel
        u = np.arange(w_ds, dtype=np.float32)
        v = np.arange(h_ds, dtype=np.float32)
        ug, vg = np.meshgrid(u, v)
        dx = (ug - cx) / fx
        dy = (vg - cy) / fy

        # Transform ray directions to base frame
        ray_x = R[0, 0] * dx + R[0, 1] * dy + R[0, 2]
        ray_y = R[1, 0] * dx + R[1, 1] * dy + R[1, 2]
        ray_z = R[2, 0] * dx + R[2, 1] * dy + R[2, 2]

        # Mask out the arm on the right side of the stereo image.
        crop_ratio = self.get_parameter('crop_right_ratio').get_parameter_value().double_value
        crop_cols = int(w_ds * crop_ratio)

        pixel_ok = np.ones((h_ds, w_ds), dtype=bool)
        if crop_cols > 0:
            pixel_ok[:, (w_ds - crop_cols):] = False
            self.get_logger().info(
                f'Arm mask: cropping rightmost {crop_cols}/{w_ds} columns '
                f'({crop_ratio*100:.0f}% of frame)')

        # Pre-compute angle bins from ray direction
        angles = np.arctan2(ray_y, ray_x)
        bin_lut = np.clip(
            np.floor((angles - (-math.pi)) / self.angle_increment).astype(np.int32),
            0, self.num_bins - 1
        )

        # Flatten LUTs, keeping only pixels that pass the static arm crop.
        # Detection bbox masking happens on the raw depth image (before
        # downsampling), so the LUT only needs the static mask.
        ok_flat = pixel_ok.ravel()
        self._pixel_mask = ok_flat
        self._ray_x = ray_x.ravel()[ok_flat]
        self._ray_y = ray_y.ravel()[ok_flat]
        self._ray_z = ray_z.ravel()[ok_flat]
        self._bin_lut = bin_lut.ravel()[ok_flat]

        self._lut_shape = (h_ds, w_ds)
        self._lut_ready = True
        self.get_logger().info(
            f'LUT built: {w_ds}x{h_ds} pixels, '
            f'TF {frame_id} -> {base_frame}')
        return True

    def _depth_cb(self, msg):
        if self.camera_info is None:
            self.get_logger().warn('No camera info received yet', throttle_duration_sec=5.0)
            return

        step = self.get_parameter('downsample_step').get_parameter_value().integer_value

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            return

        depth_array = np.asarray(cv_image, dtype=np.float32)
        if cv_image.dtype == np.uint16:
            depth_array *= 0.001

        # ── Zero out YOLO detection regions before downsampling ──────────
        # Bbox coords are already in depth image pixel space.
        pad = self.get_parameter('detection_mask_padding').get_parameter_value().integer_value
        dh, dw = depth_array.shape
        for (px1, py1, px2, py2) in self._detections:
            r1 = max(0, int(py1) - pad)
            r2 = min(dh, int(py2) + pad)
            c1 = max(0, int(px1) - pad)
            c2 = min(dw, int(px2) + pad)
            depth_array[r1:r2, c1:c2] = 0.0

        ds = depth_array[::step, ::step]
        h_ds, w_ds = ds.shape

        # Build LUT on first valid frame (or if resolution changed)
        if not self._lut_ready or self._lut_shape != (h_ds, w_ds):
            if not self._build_lut(msg.header.frame_id, h_ds, w_ds):
                return

        range_min = self.get_parameter('range_min').get_parameter_value().double_value
        range_max = self.get_parameter('range_max').get_parameter_value().double_value
        min_height = self.get_parameter('min_height').get_parameter_value().double_value
        max_height = self.get_parameter('max_height').get_parameter_value().double_value
        min_points_req = self.get_parameter('min_points_per_bin').get_parameter_value().integer_value

        # ── Flatten, apply static mask (arm crop), filter invalid depth ──
        ds_flat = ds.ravel()
        depth_masked = ds_flat[self._pixel_mask]
        valid = (depth_masked > 0.0) & (depth_masked <= (range_max + 0.5))
        depth = depth_masked[valid]

        # ── Height filter with dynamic ground plane estimation ────────
        z_b = depth * self._ray_z[valid] + self._t[2]
        # The ground plane's z_b should be near 0 but drifts with
        # calibration error.  Use the median as a robust estimator.
        ground_z = float(np.median(z_b))
        ground_margin = self.get_parameter('ground_margin').get_parameter_value().double_value
        adaptive_min = max(min_height, ground_z + ground_margin)
        height_ok = (z_b >= adaptive_min) & (z_b <= max_height)
        depth_h = depth[height_ok]

        if len(depth_h) == 0:
            self._publish_empty_scan(msg, range_min, range_max)
            return

        # ── Range filter (only on height-filtered points) ────────────────
        valid_idx = np.where(valid)[0][height_ok]
        x_b = depth_h * self._ray_x[valid_idx] + self._t[0]
        y_b = depth_h * self._ray_y[valid_idx] + self._t[1]
        ranges = np.sqrt(x_b * x_b + y_b * y_b)

        z_b_filtered = z_b[height_ok]  # z_b for height-filtered points
        range_ok = (ranges >= range_min) & (ranges <= range_max)
        ranges = ranges[range_ok]
        bins = self._bin_lut[valid_idx[range_ok]]
        z_b_final = z_b_filtered[range_ok]  # z_b for final points

        if len(ranges) == 0:
            self._publish_empty_scan(msg, range_min, range_max)
            return

        # ── Bin aggregation: min range per bin + outlier rejection ────────
        bin_counts = np.bincount(bins, minlength=self.num_bins)
        bin_mins = np.full(self.num_bins, float('inf'), dtype=np.float32)
        np.minimum.at(bin_mins, bins, ranges)

        candidate = np.where(bin_counts >= min_points_req, bin_mins, float('inf'))

        # Per-bin average height (for cluster logging)
        bin_z_sum = np.zeros(self.num_bins, dtype=np.float32)
        np.add.at(bin_z_sum, bins, z_b_final)
        bin_z_avg = np.where(bin_counts > 0, bin_z_sum / bin_counts, 0.0)

        # ── Cluster filtering ────────────────────────────────────────────
        min_cluster = self.get_parameter('min_cluster_bins').get_parameter_value().integer_value
        persistent_min = self.get_parameter('persistent_min_cluster_bins').get_parameter_value().integer_value

        has_point = np.isfinite(candidate)
        final_ranges = np.full(self.num_bins, float('inf'), dtype=np.float32)
        persistent_ranges = np.full(self.num_bins, float('inf'), dtype=np.float32)

        # Find runs of consecutive bins with valid ranges
        i = 0
        while i < self.num_bins:
            if not has_point[i]:
                i += 1
                continue
            j = i
            while j < self.num_bins and has_point[j]:
                j += 1
            cluster_size = j - i
            cluster_points = int(bin_counts[i:j].sum())
            cluster_avg_z = float(np.mean(bin_z_avg[i:j]))
            cluster_avg_range = float(np.mean(candidate[i:j][np.isfinite(candidate[i:j])]))

            if cluster_size >= persistent_min:
                label = 'PERSISTENT'
                final_ranges[i:j] = candidate[i:j]
                persistent_ranges[i:j] = candidate[i:j]
            elif cluster_size >= min_cluster:
                label = 'local'
                final_ranges[i:j] = candidate[i:j]
            else:
                label = 'NOISE'

            self.get_logger().debug(
                f'  cluster [{label}] bins={cluster_size} points={cluster_points} '
                f'avg_height={cluster_avg_z:.3f}m avg_range={cluster_avg_range:.2f}m '
                f'angle=[{i-180}°..{j-180}°]')
            i = j

        # ── Publish local scan ───────────────────────────────────────────
        now = self.get_clock().now().to_msg()
        base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        scan_time = self.get_parameter('scan_time').get_parameter_value().double_value

        scan = LaserScan()
        scan.header.stamp = now
        scan.header.frame_id = base_frame
        scan.angle_min = -math.pi
        scan.angle_max = math.pi - self.angle_increment
        scan.angle_increment = self.angle_increment
        scan.time_increment = 0.0
        scan.scan_time = scan_time
        scan.range_min = range_min
        scan.range_max = range_max
        scan.ranges = final_ranges.tolist()
        self.pub_scan.publish(scan)

        # ── Publish persistent scan (large clusters only → global costmap)
        if np.any(np.isfinite(persistent_ranges)):
            pscan = LaserScan()
            pscan.header.stamp = now
            pscan.header.frame_id = base_frame
            pscan.angle_min = -math.pi
            pscan.angle_max = math.pi - self.angle_increment
            pscan.angle_increment = self.angle_increment
            pscan.time_increment = 0.0
            pscan.scan_time = scan_time
            pscan.range_min = range_min
            pscan.range_max = range_max
            pscan.ranges = persistent_ranges.tolist()
            self.pub_persistent.publish(pscan)

    def _publish_empty_scan(self, msg, range_min, range_max):
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = self.get_parameter('base_frame').get_parameter_value().string_value
        scan.angle_min = -math.pi
        scan.angle_max = math.pi - self.angle_increment
        scan.angle_increment = self.angle_increment
        scan.time_increment = 0.0
        scan.scan_time = self.get_parameter('scan_time').get_parameter_value().double_value
        scan.range_min = range_min
        scan.range_max = range_max
        scan.ranges = [float('inf')] * self.num_bins
        self.pub_scan.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = DepthToScanNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
