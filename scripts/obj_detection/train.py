import argparse
import glob
import shutil
from pathlib import Path
from ultralytics import YOLO
from ultralytics.data.utils import check_det_dataset
workspace_root = Path(__file__).resolve().parents[2]

def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--model",  default="yolov8n.pt") # YOLO-nano (3.2M), for Raspberry Pi
    p.add_argument("--data",   default=str(workspace_root / "data" / "taco_7supercategories" / "data.yaml"))
    p.add_argument("--epochs", type=int, default=60)
    p.add_argument("--batch",  type=int, default=8)
    p.add_argument("--imgsz",  type=int, default=640)
    p.add_argument("--device", default="")
    p.add_argument("--project", default=str(workspace_root / "runs/detect"))
    p.add_argument("--name",   default="taco_yolov8")
    p.add_argument("--extra-data", action="append", default=[],
                   help="Path to extra training data dir (images/ + labels/ subfolders). "
                        "Can be passed multiple times. Files are copied with hn_ prefix.")
    return p.parse_args()


def merge_extra_data(data_yaml_path: str, extra_dirs: list[str]):
    """Copy hard-negative images+labels into the training set with hn_ prefix.
    Cleans old hn_* files first so each run is fresh."""
    import yaml
    with open(data_yaml_path) as f:
        data_cfg = yaml.safe_load(f)

    base_path = Path(data_cfg.get("path", Path(data_yaml_path).parent))
    train_img_dir = base_path / data_cfg.get("train", "images/train")
    train_lbl_dir = base_path / "labels" / "train"

    # Clean old hard-negative files
    for pattern in ["hn_*"]:
        for old_file in train_img_dir.glob(pattern):
            old_file.unlink()
        for old_file in train_lbl_dir.glob(pattern):
            old_file.unlink()

    copied = 0
    for extra_dir in extra_dirs:
        extra_path = Path(extra_dir)
        extra_img = extra_path / "images"
        extra_lbl = extra_path / "labels"

        if not extra_img.exists():
            print(f"Warning: {extra_img} not found, skipping.")
            continue

        for img_file in sorted(extra_img.iterdir()):
            if img_file.suffix.lower() not in (".png", ".jpg", ".jpeg"):
                continue
            dst_name = f"hn_{img_file.name}"
            shutil.copy2(img_file, train_img_dir / dst_name)

            # Copy matching label file (may be empty for backgrounds)
            lbl_file = extra_lbl / f"{img_file.stem}.txt"
            if lbl_file.exists():
                shutil.copy2(lbl_file, train_lbl_dir / f"hn_{img_file.stem}.txt")
            else:
                # No label = background image, create empty label
                (train_lbl_dir / f"hn_{img_file.stem}.txt").touch()

            copied += 1

    print(f"Merged {copied} hard-negative images into training set.")
    return copied


def check_albumentations():
    """Check if albumentations is available and print its transforms."""
    try:
        import albumentations as A
        print(f"[OK] albumentations {A.__version__} found — blur/noise augmentations active")
    except ImportError:
        print("[WARN] albumentations not installed — no blur/noise augmentation")
        print("       Install with: pip install albumentations")


def main():
    args = parse_args()
    check_albumentations()
    model = YOLO(args.model)
    check_det_dataset(args.data)

    if args.extra_data:
        merge_extra_data(args.data, args.extra_data)

    model.train(
        data=args.data, epochs=args.epochs, batch=args.batch,
        imgsz=args.imgsz, device=args.device or None, name=args.name,
        patience=15, save=True, pretrained=True, augment=True,
        cls=1.0,
        hsv_h=0.015, hsv_s=0.7, hsv_v=0.4,
        degrees=7.0, translate=0.1, scale=0.5, fliplr=0.5,
        copy_paste=0.1, mosaic=1.0, mixup=0.0,
    )

    metrics = model.val()
    print(f"mAP50: {metrics.box.map50:.4f}  mAP50-95: {metrics.box.map:.4f}")
    model.export(format="ncnn") # for Raspberry Pi

if __name__ == "__main__":
    main()