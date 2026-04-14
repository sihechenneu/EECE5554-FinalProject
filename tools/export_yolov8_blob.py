#!/usr/bin/env python3
"""
Export a YOLOv8 PyTorch model (.pt) to a DepthAI-compatible .blob file.

Steps:
  1. Export .pt → ONNX (with the decode head baked in)
  2. Convert ONNX → OpenVINO IR
  3. Compile IR → .blob via blobconverter

Requirements:
  pip install ultralytics onnx onnxsim blobconverter openvino-dev

Usage:
  python tools/export_yolov8_blob.py --model path/to/best.pt --imgsz 640 --shaves 6
  python tools/export_yolov8_blob.py --model best_0404.pt --out src/visual/oakd_bringup/config/best_0404.blob
"""

import argparse
import shutil
import sys
from pathlib import Path


def export_to_onnx(model_path: Path, imgsz: int) -> Path:
    """Export YOLOv8 .pt to ONNX via ultralytics (includes decode head)."""
    from ultralytics import YOLO

    model = YOLO(str(model_path))
    onnx_path = model.export(format="openvino", imgsz=imgsz, half=True)
    print(f"OpenVINO IR exported to: {onnx_path}")
    return Path(onnx_path)


def compile_blob(ir_dir: Path, imgsz: int, shaves: int) -> Path:
    """Compile OpenVINO IR (.xml/.bin) to DepthAI .blob via blobconverter."""
    import blobconverter

    xml_files = list(ir_dir.glob("*.xml"))
    if not xml_files:
        sys.exit(f"No .xml file found in {ir_dir}")
    xml_path = xml_files[0]
    bin_path = xml_path.with_suffix(".bin")
    if not bin_path.exists():
        sys.exit(f"Missing weights file: {bin_path}")

    print(f"Compiling blob from {xml_path.name} with {shaves} shaves ...")
    blob_path = blobconverter.from_openvino(
        xml=str(xml_path),
        bin=str(bin_path),
        data_type="FP16",
        shaves=shaves,
        version="2022.1",
    )
    print(f"Blob compiled: {blob_path}")
    return Path(blob_path)


def main():
    parser = argparse.ArgumentParser(description="Export YOLOv8 .pt → DepthAI .blob")
    parser.add_argument("--model", type=Path, required=True, help="Path to YOLOv8 .pt file")
    parser.add_argument("--imgsz", type=int, default=640, help="Input image size (default: 640)")
    parser.add_argument("--shaves", type=int, default=6, help="Number of MyriadX SHAVE cores (default: 6)")
    parser.add_argument("--out", type=Path, default=None, help="Output .blob path (default: same dir as .pt)")
    args = parser.parse_args()

    if not args.model.exists():
        sys.exit(f"Model not found: {args.model}")

    # Step 1: Export to OpenVINO IR
    ir_dir = export_to_onnx(args.model, args.imgsz)

    # Step 2: Compile to blob
    blob_path = compile_blob(Path(ir_dir), args.imgsz, args.shaves)

    # Step 3: Copy to output location
    if args.out is None:
        args.out = args.model.with_suffix(".blob")
    shutil.copy2(blob_path, args.out)
    print(f"\nDone! Blob saved to: {args.out}")


if __name__ == "__main__":
    main()
