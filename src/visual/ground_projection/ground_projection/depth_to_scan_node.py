import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, LaserScan
from cv_bridge import CvBridge
import numpy as np
import math
import tf2_ros
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs

class DepthToScanNode(Node):
    def __init__(self):
        super().__init__('depth_to_scan_node')
        
        self.declare_parameter('depth_topic', '/oakd/stereo/image_raw')
        self.declare_parameter('camera_info_topic', '/oakd/stereo/camera_info')
        self.declare_parameter('scan_topic', '/projected_depth_scan')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('max_height', 0.40)
        self.declare_parameter('min_height', 0.05)
        self.declare_parameter('scan_time', 0.1)
        self.declare_parameter('range_min', 0.1)
        self.declare_parameter('range_max', 1.0)
        self.declare_parameter('downsample_step', 3)  # Take every 3rd pixel (9x speedup)
        self.declare_parameter('min_points_per_bin', 3) # Outlier removal: need N points to register obstacle
        
        # 1 degree increments (360 bins)
        self.angle_increment = math.radians(1.0)
        self.num_bins = int(2 * math.pi / self.angle_increment)
        
        self.bridge = CvBridge()
        self.camera_info = None
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.sub_info = self.create_subscription(
            CameraInfo,
            self.get_parameter('camera_info_topic').get_parameter_value().string_value,
            self.info_callback,
            10
        )
        
        self.sub_depth = self.create_subscription(
            Image,
            self.get_parameter('depth_topic').get_parameter_value().string_value,
            self.depth_callback,
            10
        )
        
        self.pub_scan = self.create_publisher(
            LaserScan,
            self.get_parameter('scan_topic').get_parameter_value().string_value,
            10
        )
        
        self.get_logger().info('DepthToScanNode initialized')

    def info_callback(self, msg):
        self.camera_info = msg
        
    def depth_callback(self, msg):
        if self.camera_info is None:
            self.get_logger().warn('No camera info received yet')
            return
            
        try:
            base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
            trans = self.tf_buffer.lookup_transform(base_frame, msg.header.frame_id, rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f'Could not get TF: {e}')
            return
            
        fx = self.camera_info.k[0]
        cx = self.camera_info.k[2]
        fy = self.camera_info.k[4]
        cy = self.camera_info.k[5]
        
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            return
            
        depth_array = np.array(cv_image, dtype=np.float32)
        
        step = self.get_parameter('downsample_step').get_parameter_value().integer_value
        # Spatial decimation: scale image and intrinsics
        depth_array = depth_array[::step, ::step]
        fx /= step
        cy /= step
        cx /= step
        fy /= step
        
        if cv_image.dtype == np.uint16:
            depth_array = depth_array / 1000.0
        # 3. Create grid of pixel coordinates
        h, w = depth_array.shape
        if not hasattr(self, 'u') or not hasattr(self, 'v') or self.u.shape != (h, w):
            self.u, self.v = np.meshgrid(np.arange(w), np.arange(h))
        u = self.u
        v = self.v
        
        # Fetch range parameters early for optimization
        range_min = self.get_parameter('range_min').get_parameter_value().double_value
        range_max = self.get_parameter('range_max').get_parameter_value().double_value
        
        # Early rejection of distant points (Z_c is roughly radial distance) saves huge matrix compute
        valid_mask = (depth_array > 0.0) & (depth_array <= (range_max + 0.5))
        z_c = depth_array[valid_mask]
        u_c = u[valid_mask]
        v_c = v[valid_mask]
        
        x_c = (u_c - cx) * z_c / fx
        y_c = (v_c - cy) * z_c / fy
        
        pts_cam = np.stack((x_c, y_c, z_c, np.ones_like(z_c)))
        
        t = trans.transform.translation
        r = trans.transform.rotation
        
        qx, qy, qz, qw = r.x, r.y, r.z, r.w
        rot_mat = np.array([
            [1 - 2*qy**2 - 2*qz**2,     2*qx*qy - 2*qz*qw,     2*qx*qz + 2*qy*qw, t.x],
            [    2*qx*qy + 2*qz*qw, 1 - 2*qx**2 - 2*qz**2,     2*qy*qz - 2*qx*qw, t.y],
            [    2*qx*qz - 2*qy*qw,     2*qy*qz + 2*qx*qw, 1 - 2*qx**2 - 2*qy**2, t.z],
            [                    0,                     0,                     0,   1]
        ])
        
        pts_base = rot_mat @ pts_cam
        
        x_b = pts_base[0, :]
        y_b = pts_base[1, :]
        z_b = pts_base[2, :]
        
        max_height = self.get_parameter('max_height').get_parameter_value().double_value
        min_height = self.get_parameter('min_height').get_parameter_value().double_value
        
        height_mask = (z_b >= min_height) & (z_b <= max_height)
        
        x_b_filtered = x_b[height_mask]
        y_b_filtered = y_b[height_mask]
        
        ranges = np.sqrt(x_b_filtered**2 + y_b_filtered**2)
        angles = np.arctan2(y_b_filtered, x_b_filtered)
        
        range_mask = (ranges >= range_min) & (ranges <= range_max)
        
        ranges = ranges[range_mask]
        angles = angles[range_mask]
        
        scan = LaserScan()
        # Overwrite the hardware timestamp with the host system time!
        # The OAK-D internal hardware clock is drifting by 0.8 seconds relative to the Pi, 
        # causing Nav2 to request TF transforms from the future and indefinitely hang!
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = base_frame
        scan.angle_min = -math.pi
        scan.angle_max = math.pi - self.angle_increment
        scan.angle_increment = self.angle_increment
        scan.time_increment = 0.0
        scan.scan_time = self.get_parameter('scan_time').get_parameter_value().double_value
        scan.range_min = range_min
        scan.range_max = range_max
        
        scan.ranges = [float('inf')] * self.num_bins
        
        min_points_req = self.get_parameter('min_points_per_bin').get_parameter_value().integer_value
        
        # OPTIMIZED VECTORIZED APPROACH TO FIX 1.2 SECOND BACKLOG
        bin_indices = np.floor((angles - scan.angle_min) / scan.angle_increment).astype(np.int32)
        valid_bins = (bin_indices >= 0) & (bin_indices < self.num_bins)
        
        valid_ranges = ranges[valid_bins]
        valid_bin_indices = bin_indices[valid_bins]
        
        # Count points in each polar bin instantly
        bin_counts = np.bincount(valid_bin_indices, minlength=self.num_bins)
        
        # Find the shortest distance per bin instantly by sorting!
        sort_idx = np.argsort(valid_ranges)
        sorted_bins = valid_bin_indices[sort_idx]
        sorted_ranges = valid_ranges[sort_idx]
        
        # np.unique gets the first occurrence of each bin index (the minimum distance!)
        unique_bins, unique_idx = np.unique(sorted_bins, return_index=True)
        
        bin_mins = np.full(self.num_bins, float('inf'))
        bin_mins[unique_bins] = sorted_ranges[unique_idx]
        
        # Reject stray noise pixels
        valid_final_bins = bin_counts >= min_points_req
        
        final_ranges = np.full(self.num_bins, float('inf'))
        final_ranges[valid_final_bins] = bin_mins[valid_final_bins]
        
        scan.ranges = final_ranges.tolist()
                
        self.pub_scan.publish(scan)

def main(args=None):
    rclpy.init(args=args)
    node = DepthToScanNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
