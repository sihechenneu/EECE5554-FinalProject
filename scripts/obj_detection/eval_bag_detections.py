#!/usr/bin/env python3
"""
Evaluate YOLO detections on a ROS2 bag (MCAP format). Produces TWO bbox streams
for side-by-side comparison:
  - bbox_yolo/  — host-side YOLO .pt inference on each RGB frame
  - bbox_vpu/   — on-device VPU detections from /oakd/nn/spatial_detections

Also saves raw/ frames and a detections CSV for human FP labeling.

No ROS2 installation required — uses the pure-Python mcap library.

Dependencies:
  pip install mcap mcap-ros2-support ultralytics opencv-python numpy

Usage:
  python scripts/eval_bag_detections.py \
    --bag data/0404/20260404_classroom \
    --weights src/visual/yolo_trash/yolo_trash/best.pt \
    --conf 0.20 \
    --output-dir data/0404/eval_output
"""

import argparse
import csv
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np

# Add project root so we can import the detector
_SCRIPT_DIR = Path(__file__).resolve().parent
_WORKSPACE_ROOT = _SCRIPT_DIR.parent
sys.path.insert(0, str(_WORKSPACE_ROOT / "src" / "visual" / "yolo_trash"))

from yolo_trash.detector import run_detection


def _find_mcap_file(bag_path: str) -> str:
    """Find the .mcap file inside a bag directory, or return path if it's a file."""
    p = Path(bag_path)
    if p.is_file() and p.suffix == ".mcap":
        return str(p)
    if p.is_dir():
        mcaps = list(p.glob("*.mcap"))
        if mcaps:
            return str(mcaps[0])
    raise FileNotFoundError(f"No .mcap file found in: {bag_path}")


def read_bag_messages(bag_path: str, image_topic: str, det_topic: str):
    """Yield all messages from the bag for the given topics, in timestamp order.

    Yields: (topic_name, log_time_ns, decoded_msg)
    """
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory

    mcap_path = _find_mcap_file(bag_path)

    topics = [image_topic]
    if det_topic:
        topics.append(det_topic)

    with open(mcap_path, "rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        for schema, channel, message, decoded_msg in reader.iter_decoded_messages(
            topics=topics,
        ):
            yield channel.topic, message.log_time, decoded_msg


def decode_image(msg):
    """Convert a sensor_msgs/Image message to BGR numpy array. Returns None if unsupported."""
    h, w = msg.height, msg.width
    enc = msg.encoding.upper().replace(" ", "")

    if enc in ("8UC3", "8U_C3", "RGB8", "BGR8"):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 3)
        if enc == "RGB8":
            arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        return arr
    elif enc in ("8UC1", "8U_C1", "MONO8"):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w)
        return cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)
    return None


def vpu_detections_to_list(det3d_msg, img_w: int, img_h: int):
    """Convert a Detection3DArray message to a list of detection dicts.

    Handles the VPU's NN-space → image-space coordinate mapping
    (same logic as visualize_image_bag.py).
    """
    detections = []
    for det in det3d_msg.detections:
        class_id = ""
        score = 0.0
        if len(det.results) > 0:
            class_id = getattr(det.results[0].hypothesis, "class_id", "")
            score = float(getattr(det.results[0].hypothesis, "score", 0.0))
            if not class_id and hasattr(det.results[0], "id"):
                class_id = str(det.results[0].id)

        cx = det.bbox.center.position.x
        cy = det.bbox.center.position.y
        sx = det.bbox.size.x if hasattr(det.bbox, "size") else det.bbox.size_x
        sy = det.bbox.size.y if hasattr(det.bbox, "size") else det.bbox.size_y

        x1 = cx - sx / 2
        y1 = cy - sy / 2
        x2 = cx + sx / 2
        y2 = cy + sy / 2

        # Coordinate space mapping
        if sx <= 1.05 and sy <= 1.05 and cx <= 1.05 and cy <= 1.05:
            # Normalized [0,1] coordinates
            x1 *= img_w
            y1 *= img_h
            x2 *= img_w
            y2 *= img_h
        else:
            # Letterbox correction: VPU publishes in square NN space
            # (e.g. 320x320). The preview was letterboxed (padded) into
            # the square.  Subtract the padding to recover image-space
            # coordinates.
            nn_size = max(img_w, img_h)
            pad_x = (nn_size - img_w) / 2.0
            pad_y = (nn_size - img_h) / 2.0
            x1 = x1 - pad_x
            x2 = x2 - pad_x
            y1 = y1 - pad_y
            y2 = y2 - pad_y

        # Strip debug info from class_id (depth_anything_v2 encodes extra data with '|')
        display_name = class_id.split("|")[0] if class_id else "unknown"

        detections.append({
            "class_name": display_name,
            "confidence": score,
            "bbox_xyxy": [x1, y1, x2, y2],
        })
    return detections


def draw_detections(image, detections, prefix=""):
    """Draw bounding boxes on image. Returns annotated copy."""
    vis = image.copy()
    colors = [
        (0, 0, 255), (0, 255, 0), (255, 0, 0),
        (0, 255, 255), (255, 0, 255), (255, 255, 0), (128, 128, 255),
    ]
    for i, det in enumerate(detections):
        x1, y1, x2, y2 = map(int, det["bbox_xyxy"])
        color = colors[i % len(colors)]
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 1)
        label = f"{prefix}[{i}] {det['class_name']} {det['confidence']:.2f}"
        cv2.putText(vis, label, (x1, max(12, y1 - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, color, 1)
    return vis


def main():
    parser = argparse.ArgumentParser(description="Evaluate YOLO detections on a ROS2 bag.")
    parser.add_argument("--bag", required=True, help="Path to ROS2 bag directory")
    parser.add_argument("--weights", default=None, help="Path to YOLO .pt weights (default: best.pt)")
    parser.add_argument("--conf", type=float, default=0.40, help="Confidence threshold (default: 0.40)")
    parser.add_argument("--iou", type=float, default=0.45, help="NMS IOU threshold (default: 0.45)")
    parser.add_argument("--image-topic", default="/oakd/rgb/preview/image_raw",
                        help="Image topic to read from bag")
    parser.add_argument("--det-topic", default="/oakd/nn/spatial_detections",
                        help="VPU detection topic (Detection3DArray) from bag")
    parser.add_argument("--output-dir", required=True, help="Output directory for results")
    args = parser.parse_args()

    output_dir = Path(args.output_dir)

    # Clean old output
    if output_dir.exists():
        print(f"Cleaning old output: {output_dir}")
        shutil.rmtree(output_dir)

    raw_dir = output_dir / "raw"
    bbox_yolo_dir = output_dir / "bbox_yolo"
    bbox_vpu_dir = output_dir / "bbox_vpu"
    raw_dir.mkdir(parents=True)
    bbox_yolo_dir.mkdir(parents=True)
    bbox_vpu_dir.mkdir(parents=True)

    csv_path = output_dir / "detections.csv"
    csv_file = open(csv_path, "w", newline="")
    writer = csv.writer(csv_file)
    writer.writerow(["frame_idx", "timestamp_ns", "source", "det_idx", "class_name",
                      "confidence", "x1", "y1", "x2", "y2", "label"])

    model = None
    total_frames = 0
    frames_with_dets = 0
    total_yolo_dets = 0
    total_vpu_dets = 0

    print(f"Reading bag: {args.bag}")
    print(f"Image topic: {args.image_topic}")
    print(f"VPU det topic: {args.det_topic}")
    print(f"YOLO conf threshold: {args.conf}")
    print(f"Output: {output_dir}")
    print()

    # Collect all messages, then pair images with nearest VPU detections
    # Strategy: iterate in timestamp order, keep latest VPU detection,
    # process each image frame with both YOLO and the latest VPU result.

    latest_vpu_msg = None
    frame_idx = 0

    for topic, log_time_ns, decoded_msg in read_bag_messages(
        args.bag, args.image_topic, args.det_topic,
    ):
        if topic == args.det_topic:
            latest_vpu_msg = decoded_msg
            continue

        # It's an image message
        bgr = decode_image(decoded_msg)
        if bgr is None:
            continue

        total_frames += 1
        img_h, img_w = bgr.shape[:2]

        # --- Host YOLO detections ---
        yolo_dets, model = run_detection(
            bgr, weights=args.weights, conf=args.conf, iou=args.iou, model=model,
        )

        # --- VPU detections (from bag) ---
        vpu_dets = []
        if latest_vpu_msg is not None:
            vpu_dets = vpu_detections_to_list(latest_vpu_msg, img_w, img_h)

        has_any = bool(yolo_dets) or bool(vpu_dets)
        if not has_any:
            frame_idx += 1
            continue

        frames_with_dets += 1
        total_yolo_dets += len(yolo_dets)
        total_vpu_dets += len(vpu_dets)

        fname = f"frame_{frame_idx:05d}.png"

        # Save raw frame
        cv2.imwrite(str(raw_dir / fname), bgr)

        # Save YOLO annotated frame
        if yolo_dets:
            vis_yolo = draw_detections(bgr, yolo_dets)
        else:
            vis_yolo = bgr.copy()
            cv2.putText(vis_yolo, "YOLO: no detections", (10, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (128, 128, 128), 1)
        cv2.imwrite(str(bbox_yolo_dir / fname), vis_yolo)

        # Save VPU annotated frame
        if vpu_dets:
            vis_vpu = draw_detections(bgr, vpu_dets)
        else:
            vis_vpu = bgr.copy()
            cv2.putText(vis_vpu, "VPU: no detections", (10, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (128, 128, 128), 1)
        cv2.imwrite(str(bbox_vpu_dir / fname), vis_vpu)

        # Write CSV rows — YOLO detections
        for det_idx, det in enumerate(yolo_dets):
            x1, y1, x2, y2 = det["bbox_xyxy"]
            writer.writerow([
                frame_idx, log_time_ns, "yolo", det_idx, det["class_name"],
                f"{det['confidence']:.4f}",
                f"{x1:.1f}", f"{y1:.1f}", f"{x2:.1f}", f"{y2:.1f}",
                "",  # label column — human fills this
            ])

        # Write CSV rows — VPU detections
        for det_idx, det in enumerate(vpu_dets):
            x1, y1, x2, y2 = det["bbox_xyxy"]
            writer.writerow([
                frame_idx, log_time_ns, "vpu", det_idx, det["class_name"],
                f"{det['confidence']:.4f}",
                f"{x1:.1f}", f"{y1:.1f}", f"{x2:.1f}", f"{y2:.1f}",
                "",
            ])

        frame_idx += 1

        if total_frames % 100 == 0:
            print(f"  Processed {total_frames} frames, {frames_with_dets} with detections...")

    csv_file.close()

    print()
    print(f"Done. {total_frames} frames processed.")
    print(f"  Frames with detections: {frames_with_dets}")
    print(f"  YOLO detections: {total_yolo_dets}")
    print(f"  VPU detections:  {total_vpu_dets}")
    print(f"  Raw frames:   {raw_dir}")
    print(f"  YOLO bboxes:  {bbox_yolo_dir}")
    print(f"  VPU bboxes:   {bbox_vpu_dir}")
    print(f"  CSV:          {csv_path}")
    print()
    print("Next: open the CSV, compare bbox_yolo/ vs bbox_vpu/ images,")
    print("      and fill the 'label' column (tp/fp) for rows you want to use.")


if __name__ == "__main__":
    main()
