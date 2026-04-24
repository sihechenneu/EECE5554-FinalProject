import argparse
import shutil
from pathlib import Path
from ultralytics import YOLO


def parse_args():
    p = argparse.ArgumentParser(description="Export a YOLO .pt model to ONNX format.")
    p.add_argument("--input", required=True, help="Path to the .pt weights file")
    p.add_argument("--output", default=None, help="Output .onnx file path (default: same dir/name as input)")
    p.add_argument("--imgsz", type=int, default=640, help="Input image size")
    p.add_argument("--opset", type=int, default=12, help="ONNX opset version")
    p.add_argument("--simplify", action="store_true", help="Run onnx-simplifier on the exported model")
    p.add_argument("--half", action="store_true", help="Export with FP16 half precision")
    return p.parse_args()


def main():
    args = parse_args()
    model = YOLO(args.input)
    exported = model.export(
        format="onnx",
        imgsz=args.imgsz,
        opset=args.opset,
        simplify=args.simplify,
        half=args.half,
    )
    print(f"Exported: {exported}")

    if args.output:
        dst = Path(args.output)
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(exported, dst)
        print(f"Moved to: {dst}")


if __name__ == "__main__":
    main()
