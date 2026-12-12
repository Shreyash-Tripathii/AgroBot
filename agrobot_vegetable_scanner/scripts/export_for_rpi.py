#!/usr/bin/env python3
"""Export a YOLO / YOLOE model to a lightweight ONNX file ready for Raspberry Pi 4B."""

from __future__ import annotations

import argparse
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser(description="Export YOLO/YOLOE model to RPi 4B ONNX.")
    parser.add_argument(
        "--model",
        default="yoloe-11s-seg.pt",
        help="Path to trained .pt model (or yoloe-11s-seg.pt / yolo11n-seg.pt).",
    )
    parser.add_argument("--imgsz", type=int, default=320, help="Square ONNX input size (320 or 416 for RPi 4B).")
    parser.add_argument(
        "--prompts",
        nargs="+",
        default=["capsicum", "bell pepper", "sweet pepper"],
        help="Class prompts baked into YOLOE before ONNX export (ignored for standard YOLO).",
    )
    parser.add_argument("--simplify", action="store_true", help="Run onnxsim/onnxslim graph simplification.")
    args = parser.parse_args()

    model_path = str(args.model)
    if "yoloe" in model_path.lower():
        from ultralytics import YOLOE

        model = YOLOE(model_path)
        model.set_classes(args.prompts)
    else:
        from ultralytics import YOLO

        model = YOLO(model_path)

    exported = model.export(
        format="onnx",
        imgsz=args.imgsz,
        simplify=args.simplify,
        dynamic=False,
        opset=12,
    )
    print(f"Exported RPi 4B ONNX model -> {Path(str(exported)).resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
