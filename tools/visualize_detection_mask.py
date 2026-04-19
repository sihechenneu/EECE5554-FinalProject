#!/usr/bin/env python3
"""Visualize the YOLO detection mask applied to the stereo depth image.

Shows the depth image with detection bounding boxes drawn and masked
regions highlighted, so you can verify the mask aligns correctly.

Green rectangles  = detection bbox (from the detection topic)
Dark/zeroed region = masked pixels (what depth_to_scan_node would blank)

Usage:
    # Live
    python3 tools/visualize_detection_mask.py

    # With bag
    ros2 bag play data/bag/20260326_e2e_2 &
    python3 tools/visualize_detection_mask.py

    # Custom topics / padding
    python3 tools/visualize_detection_mask.py --ros-args \
        -p depth_topic:=/oakd/stereo/image_raw \
        -p detection_topic:=/oakd/nn/spatial_detections \
        -p detection_mask_padding:=15
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from vision_msgs.msg import Detection3DArray
from cv_bridge import CvBridge


class DetectionMaskViz(Node):
    def __init__(self):
        super().__init__('detection_mask_viz')
        self.declare_parameter('depth_topic', '/oakd/stereo/image_raw')
        self.declare_parameter('detection_topic', '/oakd/nn/spatial_detections')
        self.declare_parameter('camera_info_topic', '/oakd/stereo/camera_info')
        self.declare_parameter('detection_mask_padding', 15)

        self.bridge = CvBridge()
        self._detections_raw = []
        self._camera_info = None

        info_topic = self.get_parameter('camera_info_topic').get_parameter_value().string_value
        det_topic = self.get_parameter('detection_topic').get_parameter_value().string_value
        depth_topic = self.get_parameter('depth_topic').get_parameter_value().string_value

        self.create_subscription(CameraInfo, info_topic, self._info_cb, 10)
        self.create_subscription(Detection3DArray, det_topic, self._det_cb, 10)
        self.create_subscription(Image, depth_topic, self._depth_cb, 5)

        self.get_logger().info(
            f'Waiting for {depth_topic} + {det_topic} ...  Press Q to quit.')

    def _info_cb(self, msg):
        self._camera_info = msg

    def _det_cb(self, msg):
        self._detections_raw = list(msg.detections)

    def _nn_to_depth_pixel(self, x_nn, y_nn, dw, dh):
        """Map NN-space pixel to depth image pixel.

        Letterbox correction: the NN input is square (e.g. 320x320) but
        the image is rectangular (e.g. 320x240).  The image is centered
        in the NN square with padding; subtract the padding to recover
        image-space coordinates."""
        nn_size = max(dw, dh)
        pad_x = (nn_size - dw) / 2.0
        pad_y = (nn_size - dh) / 2.0
        return x_nn - pad_x, y_nn - pad_y

    def _bbox_to_pixels(self, det, w_img, h_img):
        """Convert a Detection3D bbox to depth image pixel coords."""
        if self._camera_info is None:
            return None

        cx = det.bbox.center.position.x
        cy = det.bbox.center.position.y
        sx = det.bbox.size.x
        sy = det.bbox.size.y

        x1 = cx - sx / 2
        y1 = cy - sy / 2
        x2 = cx + sx / 2
        y2 = cy + sy / 2

        dx1, dy1 = self._nn_to_depth_pixel(x1, y1, w_img, h_img)
        dx2, dy2 = self._nn_to_depth_pixel(x2, y2, w_img, h_img)

        return int(dx1), int(dy1), int(dx2), int(dy2)

    def _depth_cb(self, msg):
        try:
            cv_d = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(str(e))
            return

        depth = np.asarray(cv_d, dtype=np.float32)
        if cv_d.dtype == np.uint16:
            depth *= 0.001
        dh, dw = depth.shape

        pad = self.get_parameter('detection_mask_padding').get_parameter_value().integer_value

        # Build visualisation: JET colormap of depth
        d_clip = np.clip(depth, 0, 3.0)
        d_8u = (d_clip / 3.0 * 255).astype(np.uint8)
        vis = cv2.applyColorMap(d_8u, cv2.COLORMAP_JET)

        # Create mask overlay (red tint where depth would be zeroed)
        mask_overlay = np.zeros((dh, dw), dtype=np.uint8)

        for det in self._detections_raw:
            result = self._bbox_to_pixels(det, dw, dh)
            if result is None:
                continue
            x1, y1, x2, y2 = result

            # Padded mask region (what depth_to_scan_node zeros)
            r1 = max(0, y1 - pad)
            r2 = min(dh, y2 + pad)
            c1 = max(0, x1 - pad)
            c2 = min(dw, x2 + pad)
            mask_overlay[r1:r2, c1:c2] = 1

            # Draw detection bbox (green) and padded mask bbox (red)
            cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.rectangle(vis, (c1, r1), (c2, r2), (0, 0, 255), 1)

            # Label
            class_id = ''
            if det.results:
                class_id = getattr(det.results[0].hypothesis, 'class_id', '')
            cv2.putText(vis, class_id, (x1, max(15, y1 - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        # Red tint on masked pixels
        masked = mask_overlay > 0
        vis[masked, 2] = np.minimum(vis[masked, 2].astype(np.uint16) + 100, 255).astype(np.uint8)
        vis[masked, 0] //= 2
        vis[masked, 1] //= 2

        # Stats
        n_det = len(self._detections_raw)
        n_masked = int(masked.sum())
        txt = f'detections: {n_det}  masked_px: {n_masked}  pad: {pad}'
        cv2.putText(vis, txt, (8, dh - 10),
                    cv2.FONT_HERSHEY_PLAIN, 1.0, (220, 220, 220), 1)

        cv2.imshow('Detection Mask on Depth', vis)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            raise SystemExit


def main():
    rclpy.init()
    node = DetectionMaskViz()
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
