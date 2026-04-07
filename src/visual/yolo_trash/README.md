# yolo_trash — 2D trash detection

YOLO-based trash detection for images, video, and ROS 2. The package builds as **`trash_detection_2d`**.

## Fine-tuning with real-world data

Collect rosbag → extract & compare detections → annotate → retrain → export to VPU.

```bash
# 1. Extract detections from a rosbag (no ROS 2 needed, pure-Python mcap)
python scripts/eval_bag_detections.py \
  --bag data/0404/20260404_classroom \
  --weights yolo_trash/best.pt --conf 0.20 \
  --output-dir data/0404/eval_output

# 2. Annotate (T=true positive, F=false positive, P=pass, D=per-detection mode, B=back, Q=quit)
python scripts/annotate_detections.py --eval-dir data/0404/eval_output

# 3. Build hard-negative dataset from annotations
python scripts/build_hard_negatives.py \
  --csv data/0404/eval_output/detections.csv \
  --raw-dir data/0404/eval_output/raw \
  --output-dir data/lab_hard_negatives

# 4. Train — merges hard negatives into TACO automatically
python train.py --extra-data data/lab_hard_negatives --epochs 60

# 5. Export to ONNX
python export_onnx.py --input runs/detect/taco_yolov8/weights/best.pt --simplify

# 6. Convert ONNX → .blob for OAK-D VPU at blobconverter.luxonis.com
```

---

## ROS 2 usage

**Workspace (ROS 2 Jazzy):** Build with `--merge-install` from workspace root, then source in every terminal:

```bash
colcon build --packages-select yolov8_msgs trash_detection_2d --merge-install
source install/setup.bash
```

### CLI inference

```bash
python -m yolo_trash.inference --source /path/to/image_or_video
python -m yolo_trash.inference --source 0 --show   # webcam
```

### Detection node

Subscribes to RGB image topic, publishes `yolov8_msgs/Yolov8Inference`.

```bash
ros2 launch trash_detection_2d detection_node.launch.py
```

| Argument           | Default                         | Description                    |
|--------------------|---------------------------------|--------------------------------|
| `image_topic`      | `/camera/color/image_raw`       | Input `sensor_msgs/Image`      |
| `inference_topic`  | `/yolo_trash/inference`         | Output `Yolov8Inference`       |
| `weights`          | `""` (uses detector default)    | Path to `.pt` model            |
| `conf`             | `0.35`                          | Confidence threshold           |
| `iou`              | `0.45`                          | NMS IoU threshold              |
| `imgsz`            | `640`                           | Input size                     |
| `frame_id`         | `camera_color_optical_frame`    | Header frame_id if missing     |

### Bag replay publisher

Publishes images from a ROS 2 bag so the detection node can run offline.

```bash
ros2 run trash_detection_2d yolo_trash_publisher --ros-args \
  -p bag_path:=/path/to/bag -p image_topic_in_bag:=/camera/color/image_raw \
  -p image_topic_out:=/camera/color/image_raw -p rate:=10.0
```

---

## Training details

- **`train.py`** — Trains YOLOv8 (base: `yolov8n.pt`) on TACO + optional hard negatives via `--extra-data`.  
  Output: `runs/detect/taco_yolov8/weights/best.pt`.
- **`dataset.py`** — Builds `datasets/taco_yolo` from TACO. Converts COCO annotations to YOLO format.
- **`export_onnx.py`** — Exports `.pt` → `.onnx` for VPU deployment.