#!/usr/bin/env python3
"""
Convert human-annotated detection CSV into YOLO-format training data (hard negatives).

- Frames with only FP detections → background images (empty label files)
- Frames with TP detections → label files with only the TP bounding boxes

Usage:
  python scripts/build_hard_negatives.py \
    --csv data/0404/eval_output/detections.csv \
    --raw-dir data/0404/eval_output/raw \
    --output-dir datasets/hard_negatives
"""

import argparse
import csv
import shutil
from collections import defaultdict
from pathlib import Path

import cv2


# Class name → class ID mapping (must match dataset.py / model.names order)
# This is derived from dataset.py: build_class_map() produces this order.
DEFAULT_CLASS_MAP = {
    "Bottle": 0,
    "Can": 1,
    "Cup": 2,
    "Lid": 3,
    "Plastic bag": 4,
    "Paper": 5,
    "Other": 6,
}


def load_annotations(csv_path: str):
    """Load the human-annotated CSV. Returns {frame_filename: [det_dicts]}.

    Only uses 'yolo' source rows (host .pt detections match training bbox format).
    Skips unlabeled/passed rows — only tp/fp are used.
    """
    frames = defaultdict(list)
    with open(csv_path, "r") as f:
        reader = csv.DictReader(f)
        for row in reader:
            label = row.get("label", "").strip().lower()
            if label not in ("tp", "fp"):
                continue  # skip unlabeled, passed (ps), etc.
            if row.get("source", "yolo") != "yolo":
                continue  # skip VPU rows — only use host YOLO bboxes
            fname = f"frame_{int(row['frame_idx']):05d}.png"
            frames[fname].append({
                "class_name": row["class_name"],
                "confidence": float(row["confidence"]),
                "x1": float(row["x1"]),
                "y1": float(row["y1"]),
                "x2": float(row["x2"]),
                "y2": float(row["y2"]),
                "label": label,
            })
    return frames


def bbox_to_yolo(x1, y1, x2, y2, img_w, img_h):
    """Convert pixel bbox to YOLO normalized format: cx cy w h."""
    cx = ((x1 + x2) / 2.0) / img_w
    cy = ((y1 + y2) / 2.0) / img_h
    w = (x2 - x1) / img_w
    h = (y2 - y1) / img_h
    # Clamp to [0, 1]
    cx = max(0.0, min(1.0, cx))
    cy = max(0.0, min(1.0, cy))
    w = max(0.0, min(1.0, w))
    h = max(0.0, min(1.0, h))
    return cx, cy, w, h


def main():
    parser = argparse.ArgumentParser(description="Build hard negative training data from annotated CSV.")
    parser.add_argument("--csv", required=True, help="Path to annotated detections.csv")
    parser.add_argument("--raw-dir", required=True, help="Path to raw frame images directory")
    parser.add_argument("--output-dir", default="datasets/hard_negatives",
                        help="Output directory for YOLO dataset (default: datasets/hard_negatives)")
    parser.add_argument("--class-map", default=None,
                        help="Optional JSON file mapping class_name→class_id. Uses default 7-class map if not provided.")
    args = parser.parse_args()

    raw_dir = Path(args.raw_dir)
    output_dir = Path(args.output_dir)
    class_map = DEFAULT_CLASS_MAP

    if args.class_map:
        import json
        with open(args.class_map) as f:
            class_map = json.load(f)

    # Clean old output
    if output_dir.exists():
        print(f"Cleaning old output: {output_dir}")
        shutil.rmtree(output_dir)

    img_dir = output_dir / "images"
    lbl_dir = output_dir / "labels"
    img_dir.mkdir(parents=True)
    lbl_dir.mkdir(parents=True)

    frames = load_annotations(args.csv)
    if not frames:
        print("No labeled rows found in CSV. Label the 'label' column with 'tp' or 'fp' first.")
        return

    bg_count = 0
    tp_count = 0
    skipped = 0

    for fname, dets in sorted(frames.items()):
        src_img = raw_dir / fname
        if not src_img.exists():
            skipped += 1
            continue

        has_tp = any(d["label"] == "tp" for d in dets)
        has_fp = any(d["label"] == "fp" for d in dets)

        if not has_fp and not has_tp:
            skipped += 1
            continue

        # Copy image
        stem = src_img.stem
        shutil.copy2(src_img, img_dir / fname)

        if has_tp:
            # Write label file with only TP bounding boxes
            img = cv2.imread(str(src_img))
            if img is None:
                skipped += 1
                continue
            img_h, img_w = img.shape[:2]

            lines = []
            for d in dets:
                if d["label"] != "tp":
                    continue
                cls_id = class_map.get(d["class_name"])
                if cls_id is None:
                    print(f"  Warning: unknown class '{d['class_name']}' in {fname}, skipping detection")
                    continue
                cx, cy, w, h = bbox_to_yolo(d["x1"], d["y1"], d["x2"], d["y2"], img_w, img_h)
                lines.append(f"{cls_id} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}")

            with open(lbl_dir / f"{stem}.txt", "w") as f:
                f.write("\n".join(lines) + "\n" if lines else "")
            tp_count += 1
        else:
            # All FP frame → empty label file (background)
            with open(lbl_dir / f"{stem}.txt", "w") as f:
                pass  # empty file
            bg_count += 1

    print(f"Done. Output: {output_dir}")
    print(f"  Background images (all-FP frames): {bg_count}")
    print(f"  TP-labeled images: {tp_count}")
    print(f"  Skipped (missing image or no labels): {skipped}")
    print(f"  Total images: {bg_count + tp_count}")


if __name__ == "__main__":
    main()
