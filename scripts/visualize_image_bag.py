#!/usr/bin/env python3
"""
ROS2 node to visualize multiple image topics at once (RGB, grayscale, and stereo/depth). Use while playing a bag:
  ros2 bag play <path>   # in another terminal
  python visualize_rgb_topics.py --topics /oakd/left/image_raw /oakd/right/image_raw /oakd/rgb/image_raw /oakd/stereo/image_raw

Stereo topic (/oakd/stereo/image_raw): 16-bit depth is shown as JET colormap (clipped 0--stereo-max-depth mm);
8-bit is shown as grayscale. Same method as oakd_visualizer.py.

Displays all topics in a single window (grid). Press [Q] to quit.

With ``--yolo-topic`` set to a ``vision_msgs/Detection3DArray`` (e.g. spatial
detections), 3D points are transformed to ``base_link`` via ``tf2`` (same as
live robot: URDF / camera extrinsics must be published). Coordinates are printed
to stdout and overlaid when TF is available.

Requirements: rclpy, sensor_msgs, numpy, opencv-python, tf2_ros, tf2_geometry_msgs
"""

import argparse
import sys

import numpy as np
import cv2


def compute_detection_base_link_coords(
    tf_buffer, msg, base_frame: str = "base_link",
    depth_image=None, camera_info=None, nn_size: int = 320,
):
    """Transform each detection's 3D pose from ``msg.header.frame_id`` to ``base_frame``.

    When *depth_image* and *camera_info* are provided, we reproject from
    the aligned depth instead of trusting the VPU's ``spatialCoordinates``.
    The VPU's on-device spatial calculator uses a letterbox-misaligned ROI
    that produces ~10 cm depth bias.  The published aligned depth image
    (same data ``depth_to_scan_node`` uses accurately) gives correct results.

    Returns a list parallel to ``msg.detections``: ``(x, y, z)`` in metres or ``None``
    if TF failed or no pose.
    """
    try:
        import rclpy.time
        from rclpy.duration import Duration
        from tf2_geometry_msgs import do_transform_point
        from geometry_msgs.msg import PointStamped
        import tf2_ros
    except ImportError:
        return []

    if not hasattr(msg, "detections"):
        return []

    src = msg.header.frame_id
    if not src:
        return [None] * len(msg.detections)

    # If we have depth + intrinsics, override the VPU's frame_id with
    # the depth camera's frame_id (they match when i_align_depth: true).
    if camera_info is not None and camera_info.header.frame_id:
        src = camera_info.header.frame_id

    times = []
    if msg.header.stamp.sec or msg.header.stamp.nanosec:
        times.append(rclpy.time.Time.from_msg(msg.header.stamp))
    times.append(rclpy.time.Time())

    out = []
    for det in msg.detections:
        if not det.results or not hasattr(det.results[0], "pose"):
            out.append(None)
            continue

        # --- 3D position: prefer depth recomputation over VPU spatial ---
        pt = _reproject_from_depth(det, depth_image, camera_info, nn_size)
        if pt is not None:
            px, py, pz = pt
        else:
            pos = det.results[0].pose.pose.position
            px, py, pz = float(pos.x), float(pos.y), float(pos.z)

        ps = PointStamped()
        ps.header = msg.header
        ps.header.frame_id = src
        ps.point.x = px
        ps.point.y = py
        ps.point.z = pz

        ok = None
        for t in times:
            try:
                tf = tf_buffer.lookup_transform(
                    base_frame, src, t, timeout=Duration(seconds=0.5)
                )
                p = do_transform_point(ps, tf)
                ok = (float(p.point.x), float(p.point.y), float(p.point.z))
                break
            except (
                tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException,
            ):
                continue
        out.append(ok)
    return out


def _reproject_from_depth(det, depth_image, camera_info, nn_size: int = 320):
    """Recompute 3D position from aligned depth image + camera intrinsics.

    Uses the same math as ``depth_to_scan_node``:
      1. Map NN-space bbox → depth pixels (letterbox correction)
      2. Sample median depth from the ROI
      3. Back-project bbox center using pinhole model

    Returns ``(x, y, z)`` in the camera optical frame (metres) or ``None``.
    """
    if depth_image is None or camera_info is None:
        return None

    fx = camera_info.k[0]
    fy = camera_info.k[4]
    cx_cam = camera_info.k[2]
    cy_cam = camera_info.k[5]
    depth_h, depth_w = depth_image.shape[:2]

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
        return None

    roi = depth_image[y1:y2, x1:x2]
    valid = roi[roi > 0]
    if len(valid) == 0:
        return None

    median_depth = float(np.median(valid))
    # Convert to metres if 16-bit mm encoding
    if depth_image.dtype == np.uint16:
        z_m = median_depth / 1000.0
    else:
        z_m = median_depth  # already in metres (32FC1)

    if z_m < 0.01:
        return None

    # --- pinhole back-projection at bbox center (in depth pixel space) ---
    img_cx = (x1 + x2) / 2.0
    img_cy = (y1 + y2) / 2.0
    x_m = (img_cx - cx_cam) * z_m / fx
    y_m = (img_cy - cy_cam) * z_m / fy

    return (x_m, y_m, z_m)


def maybe_print_base_link_coords(msg, coords, base_frame: str, state: dict) -> None:
    """Print once per new message stamp (avoids flooding the console)."""
    sk = (msg.header.stamp.sec, msg.header.stamp.nanosec)
    if state.get("last_stamp") == sk:
        return
    state["last_stamp"] = sk

    if not coords or all(c is None for c in coords):
        if not state.get("warned_tf"):
            state["warned_tf"] = True
            print(
                f"[{base_frame}] TF: could not transform (need /tf with "
                f"{msg.header.frame_id!r} → {base_frame}; play robot URDF or static TF?)"
            )
        return

    print(f"[{base_frame}] frame_id={msg.header.frame_id!r} stamp={sk[0]}.{sk[1]:09d}")
    for i, c in enumerate(coords):
        if c is None:
            continue
        cid = ""
        if i < len(msg.detections) and msg.detections[i].results:
            cid = getattr(
                msg.detections[i].results[0].hypothesis, "class_id", str(i)
            )
        print(
            f"  det {i} {cid!r}: ({c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f}) m"
        )


def image_msg_to_bgr(msg, topic: str = "", rgb_topic_as_rgb: bool = False, stereo_max_depth_mm: float = 2000.0):
    """Convert sensor_msgs/Image to BGR numpy array for display. Returns None if unsupported.
    - Grayscale (left/right): MONO8 -> BGR grayscale.
    - RGB topic: by default treated as BGR; use rgb_topic_as_rgb=True if red/blue swapped.
    - Stereo topic (name contains 'stereo'): 16-bit depth -> clip to stereo_max_depth_mm, scale, JET colormap;
      8-bit -> grayscale. Same as oakd_visualizer.py.
    """
    try:
        from sensor_msgs.msg import Image
    except ImportError:
        print("Source ROS2: source /opt/ros/jazzy/setup.bash", file=sys.stderr)
        sys.exit(1)
    if not isinstance(msg, Image):
        return None
    h, w = msg.height, msg.width
    enc = msg.encoding.upper().replace(" ", "")
    is_stereo_topic = "stereo" in topic.lower()

    if enc in ("8UC1", "8U_C1", "MONO8"):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w)
        return cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)

    if enc in ("16UC1", "16U_C1"):
        arr = np.frombuffer(msg.data, dtype=np.uint16).reshape(h, w)
        arr = np.clip(arr, 0, int(stereo_max_depth_mm))
        arr_8u = np.uint8((arr.astype(np.float32) / float(stereo_max_depth_mm)) * 255.0)
        return cv2.applyColorMap(arr_8u, cv2.COLORMAP_JET)

    if enc in ("32FC1", "TYPE_32FC1"):
        # Dynamic normalization for floating point depth (like DepthAnythingV2)
        arr = np.frombuffer(msg.data, dtype=np.float32).reshape(h, w)
        valid = arr[arr > 0]
        if len(valid) > 0:
            min_val = np.min(valid)
            max_val = np.max(valid)
            if max_val > min_val:
                arr_8u = np.uint8(255.0 * (arr - min_val) / (max_val - min_val))
            else:
                arr_8u = np.zeros_like(arr, dtype=np.uint8)
        else:
            arr_8u = np.zeros_like(arr, dtype=np.uint8)
        return cv2.applyColorMap(arr_8u, cv2.COLORMAP_JET)

    if enc in ("8UC3", "8U_C3", "RGB8", "BGR8"):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 3)
        is_rgb_topic = "rgb" in topic.lower()
        if is_rgb_topic:
            if rgb_topic_as_rgb:
                arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        elif "BGR" not in msg.encoding:
            arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        return arr
    return None


def short_name(topic: str, max_len: int = 28) -> str:
    """Shorten topic for overlay label (e.g. /oakd/left/image_raw -> left/image_raw)."""
    if len(topic) <= max_len:
        return topic
    parts = topic.rsplit("/", 2)
    if len(parts) >= 2:
        return parts[-2] + "/" + parts[-1]
    return topic[-max_len:]


def main():
    parser = argparse.ArgumentParser(description="Visualize multiple RGB image topics at once (e.g. while playing a bag).")
    parser.add_argument("--topics", "-t", type=str, nargs="+", required=True,
                        help="Image topics, e.g. /oakd/left/image_raw /oakd/right/image_raw /oakd/rgb/image_raw")
    parser.add_argument("--max-size", type=int, default=400, help="Max width/height per cell (default 400)")
    parser.add_argument("--rgb-as-rgb", action="store_true",
                        help="Treat the rgb topic as RGB (convert to BGR for display). Use if rgb still has red/blue swapped.")
    parser.add_argument("--stereo-max-depth", type=float, default=2000.0,
                        help="For stereo topic: max depth in mm for colormap (default 2000). Clipped above this.")
    parser.add_argument("--yolo-topic", type=str, default="",
                        help="Optional. Topic name for yolov8_msgs/Yolov8Inference to draw bounding boxes.")
    parser.add_argument("--nn-size", type=int, default=320,
                        help="Square NN input resolution in pixels (default 320). Used for letterbox correction.")
    parser.add_argument("--max-object-size", type=float, default=0.15,
                        help="Max 3D bbox dimension in meters. Oversized objects drawn in red (default 0.15).")
    parser.add_argument(
        "--base-frame",
        type=str,
        default="base_link",
        help="TF target frame for 3D pose print/overlay (default base_link).",
    )
    parser.add_argument(
        "--depth-topic",
        type=str,
        default="/oakd/stereo/image_raw",
        help="Depth image topic for 3D recomputation (default /oakd/stereo/image_raw).",
    )
    parser.add_argument(
        "--camera-info-topic",
        type=str,
        default="/oakd/stereo/camera_info",
        help="CameraInfo topic for intrinsics (default /oakd/stereo/camera_info).",
    )
    parser.add_argument(
        "--no-print-base-link",
        action="store_true",
        help="Do not print object coordinates in base_frame to stdout.",
    )
    args = parser.parse_args()

    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import Image
    except ImportError:
        print("rclpy not found. Source ROS2: source /opt/ros/jazzy/setup.bash", file=sys.stderr)
        sys.exit(1)

    topics = [t.strip() for t in args.topics if t.strip()]
    if not topics:
        print("Provide at least one topic via --topics.", file=sys.stderr)
        sys.exit(1)

    # latest[topic] = (bgr_array, timestamp_ns)
    latest = {t: None for t in topics}
    latest_yolo = None
    rgb_as_rgb = getattr(args, "rgb_as_rgb", False)
    stereo_max_depth_mm = getattr(args, "stereo_max_depth", 2000.0)
    yolo_topic = getattr(args, "yolo_topic", "")
    
    YoloMsgClass = None
    if yolo_topic:
        try:
            from yolov8_msgs.msg import Yolov8Inference
            YoloMsgClass = Yolov8Inference
        except ImportError:
            pass

        try:
            from vision_msgs.msg import Detection3DArray
            YoloMsgClass3D = Detection3DArray
            if YoloMsgClass is None or "spatial" in yolo_topic.lower() or "vision" in yolo_topic.lower():
                YoloMsgClass = YoloMsgClass3D
        except ImportError:
            pass

        if YoloMsgClass is None:
            print("Message types for yolo_topic not found. Make sure vision_msgs is installed.", file=sys.stderr)
            sys.exit(1)

    class MultiImageSubscriber(Node):
        def __init__(self):
            super().__init__("visualize_rgb_topics_node")
            try:
                import tf2_ros

                self.tf_buffer = tf2_ros.Buffer()
                self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            except ImportError:
                self.tf_buffer = None
                self.tf_listener = None

            for topic in topics:
                self.create_subscription(Image, topic, lambda msg, t=topic: self.callback(msg, t), 1)
            
            if yolo_topic:
                self.create_subscription(YoloMsgClass, yolo_topic, self.yolo_callback, 1)

            # Depth + CameraInfo for 3D recomputation (bypasses VPU spatial)
            self._depth_image = None
            self._camera_info = None
            from sensor_msgs.msg import CameraInfo
            self.create_subscription(
                Image, args.depth_topic, self._depth_cb, 1)
            self.create_subscription(
                CameraInfo, args.camera_info_topic, self._caminfo_cb, 1)

        def _depth_cb(self, msg):
            h, w = msg.height, msg.width
            enc = msg.encoding.upper().replace(' ', '')
            if enc in ('16UC1', '16U_C1', 'MONO16', 'TYPE_16UC1'):
                self._depth_image = np.frombuffer(
                    msg.data, dtype=np.uint16).reshape(h, w)
            elif enc in ('32FC1', 'TYPE_32FC1'):
                self._depth_image = np.frombuffer(
                    msg.data, dtype=np.float32).reshape(h, w)

        def _caminfo_cb(self, msg):
            self._camera_info = msg

        def yolo_callback(self, msg):
            nonlocal latest_yolo
            latest_yolo = msg

        def callback(self, msg, topic):
            bgr = image_msg_to_bgr(msg, topic, rgb_topic_as_rgb=rgb_as_rgb, stereo_max_depth_mm=stereo_max_depth_mm)
            if bgr is not None:
                stamp = getattr(msg.header, "stamp", None)
                ns = 0
                if stamp is not None:
                    ns = getattr(stamp, "sec", 0) * 10**9 + getattr(stamp, "nanosec", 0)
                latest[topic] = (bgr, ns)

    rclpy.init()
    node = MultiImageSubscriber()
    print(f"Subscribed to {len(topics)} topic(s). Play the bag: ros2 bag play <path>")
    print("Press [Q] to quit.")

    max_side = args.max_size
    win_name = "RGB topics [Q] quit"
    print_base_link = not args.no_print_base_link
    base_link_state: dict = {}

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.03)
            ready = [t for t in topics if latest[t] is not None]
            if not ready:
                key = cv2.waitKey(50)
                if key != -1 and (key & 0xFF) == ord("q"):
                    break
                continue

            cell_size = max_side
            cells = []

            bl_coords: list = []
            if (
                yolo_topic
                and latest_yolo is not None
                and hasattr(latest_yolo, "detections")
                and node.tf_buffer is not None
            ):
                bl_coords = compute_detection_base_link_coords(
                    node.tf_buffer, latest_yolo, args.base_frame,
                    depth_image=node._depth_image,
                    camera_info=node._camera_info,
                    nn_size=args.nn_size,
                )
                if print_base_link:
                    maybe_print_base_link_coords(
                        latest_yolo, bl_coords, args.base_frame, base_link_state
                    )

            for topic in topics:
                if latest[topic] is None:
                    cells.append(np.zeros((cell_size, cell_size, 3), dtype=np.uint8))
                    continue
                bgr_orig, _ = latest[topic]
                # Add bottom margin so bbox annotations are never clipped
                bgr = cv2.copyMakeBorder(bgr_orig.copy(), 0, 55, 0, 0,
                                         cv2.BORDER_CONSTANT, value=(0, 0, 0))

                # Draw YOLO bounding boxes on the original resolution before resize
                if yolo_topic and latest_yolo is not None:
                    if hasattr(latest_yolo, 'yolov8_inference'):
                        for det in latest_yolo.yolov8_inference:
                            x1, y1, x2, y2 = map(int, det.coordinates)
                            cv2.rectangle(bgr, (x1, y1), (x2, y2), (0, 0, 255), 2)
                            cv2.putText(bgr, det.class_name, (x1, max(15, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                    elif hasattr(latest_yolo, 'detections'):
                        max_obj_size = args.max_object_size
                        for di, det in enumerate(latest_yolo.detections):
                            class_id = ""
                            if len(det.results) > 0:
                                class_id = getattr(det.results[0].hypothesis, 'class_id', "")
                                if not class_id and hasattr(det.results[0], 'id'):
                                    class_id = str(det.results[0].id)

                            # Estimate real-world size from pixel bbox + depth
                            # bbox.size is in pixels; convert via depth and OAK-D HFOV (~69°, 640px)
                            oversized = False
                            real_w = real_h = max_dim = 0.0
                            depth_z = 0.0
                            if len(det.results) > 0 and hasattr(det.results[0], 'pose'):
                                depth_z = abs(det.results[0].pose.pose.position.z)
                            if depth_z > 0.01 and max_obj_size > 0:
                                import math
                                m_per_px = 2.0 * depth_z * math.tan(math.radians(69.0 / 2.0)) / 640.0
                                real_w = det.bbox.size.x * m_per_px
                                real_h = det.bbox.size.y * m_per_px
                                max_dim = max(real_w, real_h)
                                if max_dim > max_obj_size:
                                    oversized = True
                            box_color = (0, 0, 255) if oversized else (0, 255, 255)

                            cx = det.bbox.center.position.x
                            cy = det.bbox.center.position.y
                            sx = det.bbox.size.x if hasattr(det.bbox, 'size') else det.bbox.size_x
                            sy = det.bbox.size.y if hasattr(det.bbox, 'size') else det.bbox.size_y
                            
                            x1 = cx - sx / 2
                            y1 = cy - sy / 2
                            x2 = cx + sx / 2
                            y2 = cy + sy / 2
                            
                            # Use original image dims (before annotation padding)
                            h_orig, w_orig = bgr_orig.shape[:2]
                            if sx <= 1.05 and sy <= 1.05 and cx <= 1.05 and cy <= 1.05:
                                x1 *= w_orig
                                y1 *= h_orig
                                x2 *= w_orig
                                y2 *= h_orig
                            else:
                                # Letterbox correction:
                                # The VPU publishes boxes in the square NN space
                                # (e.g. 320x320). The preview is rectangular
                                # (e.g. 320x240) and was letterboxed (padded) into
                                # the square.  Subtract the padding to recover
                                # image-space coordinates.
                                nn_sz = args.nn_size
                                pad_x = (nn_sz - w_orig) / 2.0
                                pad_y = (nn_sz - h_orig) / 2.0
                                x1 = x1 - pad_x
                                y1 = y1 - pad_y
                                x2 = x2 - pad_x
                                y2 = y2 - pad_y
                            
                            x1, y1, x2, y2 = map(int, [x1, y1, x2, y2])
                            bcx_nn = int(det.bbox.center.position.x)
                            bcy_nn = int(det.bbox.center.position.y)

                            cv2.rectangle(bgr, (x1, y1), (x2, y2), box_color, 2)

                            if oversized:
                                cv2.putText(bgr, "OVERSIZED", (x1, y1 - 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
                                sz_str = f"{real_w:.2f}x{real_h:.2f}m > {max_obj_size:.2f}m"
                                cv2.putText(bgr, sz_str, (x1, y1 - 8), cv2.FONT_HERSHEY_PLAIN, 0.9, (0, 0, 255), 1)

                            if len(det.results) > 0 and hasattr(det.results[0], 'pose'):
                                pos = det.results[0].pose.pose.position
                                score = getattr(det.results[0].hypothesis, 'score', 0.0)

                                # Attempt to parse debug info from depth_anything_v2 script
                                parts = class_id.split('|')
                                display_name = parts[0]

                                if abs(pos.z) > 0.001:
                                    dist_str = f"{display_name} {score:.0%} [{pos.z:.2f}m]"
                                    cv2.putText(bgr, dist_str, (x1, max(15, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, box_color, 2)

                                    if len(parts) >= 4:
                                        ai, st, scale = parts[1], parts[2], parts[3]
                                        debug_str = f"DA2:{ai} ST:{st} S:{scale}"
                                        cv2.putText(bgr, debug_str, (x1, y2 + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 100, 100), 2)
                                    if len(parts) == 5:
                                        bad_pct = parts[4]
                                        bad_color = (0, 0, 255) if int(bad_pct) > 30 else (0, 255, 0)
                                        cv2.putText(bgr, f"Bad ST: {bad_pct}%", (x1, y2 + 35), cv2.FONT_HERSHEY_SIMPLEX, 0.45, bad_color, 2)
                                else:
                                    cv2.putText(bgr, f"{display_name} {score:.0%}", (x1, max(15, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, box_color, 2)
                            else:
                                cv2.putText(bgr, class_id, (x1, max(15, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, box_color, 2)

                            # Show NN-space pixel coordinates (for tuning pickup_bbox thresholds)
                            cv2.putText(bgr, f"nn:({bcx_nn},{bcy_nn})", (x1, y2 + 10), cv2.FONT_HERSHEY_PLAIN, 0.8, box_color, 1)
                            cv2.putText(bgr, f"px:({x1},{y1})-({x2},{y2})", (x1, y2 + 22), cv2.FONT_HERSHEY_PLAIN, 0.8, box_color, 1)
                            if di < len(bl_coords) and bl_coords[di] is not None:
                                bx, by, bz = bl_coords[di]
                                cv2.putText(
                                    bgr,
                                    f"{args.base_frame}:({bx:.2f},{by:.2f},{bz:.2f})",
                                    (x1, y2 + 38),
                                    cv2.FONT_HERSHEY_PLAIN,
                                    0.75,
                                    (200, 255, 200),
                                    1,
                                )
                        
                h, w = bgr.shape[:2]
                if max(h, w) > cell_size:
                    scale = cell_size / max(h, w)
                    bgr = cv2.resize(bgr, (int(w * scale), int(h * scale)), interpolation=cv2.INTER_AREA)
                    h, w = bgr.shape[:2]
                # Pad to cell_size x cell_size (center)
                pad_h = (cell_size - h) // 2
                pad_w = (cell_size - w) // 2
                padded = np.zeros((cell_size, cell_size, 3), dtype=np.uint8)
                padded[pad_h : pad_h + h, pad_w : pad_w + w] = bgr
                label = short_name(topic)
                cv2.putText(padded, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                cells.append(padded)

            row = np.hstack(cells)
            cv2.imshow(win_name, row)
            key = cv2.waitKey(1)
            if key != -1 and (key & 0xFF) == ord("q"):
                break
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()
    print("Done.")


if __name__ == "__main__":
    main()
