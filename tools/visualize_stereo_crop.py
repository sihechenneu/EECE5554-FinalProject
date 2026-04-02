#!/usr/bin/env python3
"""Quick visualization: overlay the crop mask on the stereo depth image.

Red tint = cropped (arm region), normal = kept.
Subscribes to /oakd/stereo/image_raw only. No TF needed.

Usage:
    # Live
    python3 tools/visualize_stereo_crop.py

    # With bag
    ros2 bag play data/bag/20260326_e2e_2 &
    python3 tools/visualize_stereo_crop.py

    # Custom crop ratio
    python3 tools/visualize_stereo_crop.py --ros-args -p crop_right_ratio:=0.33
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class CropViz(Node):
    def __init__(self):
        super().__init__('stereo_crop_viz')
        self.declare_parameter('crop_right_ratio', 0.33)
        self.declare_parameter('depth_topic', '/oakd/stereo/image_raw')
        self.bridge = CvBridge()

        topic = self.get_parameter('depth_topic').get_parameter_value().string_value
        self.create_subscription(Image, topic, self._cb, 5)
        self.get_logger().info(f'Waiting for {topic} ...')

    def _cb(self, msg):
        try:
            cv_d = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(str(e))
            return

        depth = np.asarray(cv_d, dtype=np.float32)
        if cv_d.dtype == np.uint16:
            depth *= 0.001

        h, w = depth.shape
        ratio = self.get_parameter('crop_right_ratio').get_parameter_value().double_value
        crop_cols = int(w * ratio)

        # Normalise depth to greyscale
        d_clip = np.clip(depth, 0, 3.0)
        grey = (d_clip / 3.0 * 255).astype(np.uint8)
        vis = cv2.cvtColor(grey, cv2.COLOR_GRAY2BGR)

        # Red tint on cropped region
        if crop_cols > 0:
            vis[:, (w - crop_cols):, 2] = np.minimum(
                vis[:, (w - crop_cols):, 2].astype(np.uint16) + 120, 255
            ).astype(np.uint8)
            vis[:, (w - crop_cols):, 0] //= 2
            vis[:, (w - crop_cols):, 1] //= 2
            # Draw boundary line
            cv2.line(vis, (w - crop_cols, 0), (w - crop_cols, h - 1), (0, 0, 255), 2)

        # Stats
        kept = w - crop_cols
        txt = f'kept: {kept}/{w} ({100*kept/w:.0f}%)  cropped: {crop_cols} ({ratio*100:.0f}%)'
        cv2.putText(vis, txt, (8, h - 10), cv2.FONT_HERSHEY_PLAIN, 1.0, (220, 220, 220), 1)

        cv2.imshow('Stereo Crop Preview', vis)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            raise SystemExit


def main():
    rclpy.init()
    node = CropViz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
