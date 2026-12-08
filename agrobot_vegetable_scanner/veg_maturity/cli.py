"""Command-line interface for vegetable detection, maturity analysis, training, and export."""

from __future__ import annotations

import argparse
import json
import logging
from pathlib import Path
from typing import Sequence

import cv2

from veg_maturity.config import load_vegetable_config
from veg_maturity.pipeline import VegetableMaturityPipeline
from veg_maturity.visualize import annotate_frame

IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".webp", ".tif", ".tiff"}
VIDEO_EXTS = {".mp4", ".avi", ".mov", ".mkv", ".webm", ".m4v"}


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="veg-maturity",
        description="Vegetable detection and color-based maturity estimation (Capsicum & more).",
    )
    parser.add_argument("--verbose", action="store_true", help="Enable debug logging.")
    sub = parser.add_subparsers(dest="command", required=True)

    # --- predict ---
    p_pred = sub.add_parser("predict", help="Run detection + maturity estimation on images, video, or camera.")
    p_pred.add_argument(
        "--source",
        required=True,
        help="Image path, folder, video file, webcam index (e.g. 0), or 'picam' for RPi Camera.",
    )
    p_pred.add_argument("--vegetable", nargs="+", default=None, help="Target vegetable profile(s), e.g. capsicum.")
    p_pred.add_argument("--config", default=None, help="Path to custom vegetables.yaml.")
    p_pred.add_argument(
        "--backend",
        default="auto",
        choices=["auto", "yoloe", "yoloworld", "yolo", "onnx", "opencv"],
        help="Detection backend (default: auto; use 'onnx' or 'opencv' on Raspberry Pi 4B).",
    )
    p_pred.add_argument("--model", default=None, help="Path or name of model weights (.pt / .onnx / _ncnn_model).")
    p_pred.add_argument("--conf", type=float, default=0.25, help="Detection confidence threshold.")
    p_pred.add_argument("--iou", type=float, default=0.45, help="NMS IoU threshold.")
    p_pred.add_argument("--imgsz", type=int, default=640, help="Inference input size (320 or 416 recommended on RPi 4B).")
    p_pred.add_argument("--device", default="auto", help="Inference device (auto, cpu, cuda:0).")
    p_pred.add_argument("--no-grabcut", action="store_true", help="Disable GrabCut foreground refinement.")
    p_pred.add_argument("--skip-frames", type=int, default=1, help="Process every Nth frame on video/camera streams.")
    p_pred.add_argument("--max-frames", type=int, default=0, help="Stop after N processed frames (0 = unlimited).")
    p_pred.add_argument("--cam-width", type=int, default=1280, help="USB camera capture width (default: 1280 for 720p).")
    p_pred.add_argument("--cam-height", type=int, default=720, help="USB camera capture height (default: 720 for 720p).")
    p_pred.add_argument("--cam-fourcc", default="MJPG", help="USB camera pixel format (e.g. MJPG, YUYV, or '' for default).")
    p_pred.add_argument("--output", default="outputs", help="Output file or directory for annotated media.")
    p_pred.add_argument("--json-out", default=None, help="Optional path to save structured JSON results.")
    p_pred.add_argument("--show", action="store_true", help="Display annotated results in a window.")

    # --- train ---
    p_train = sub.add_parser("train", help="Fine-tune a YOLO detection or segmentation model.")
    p_train.add_argument("--data", required=True, help="Path to YOLO data.yaml.")
    p_train.add_argument("--model", default="yolo11n-seg.pt", help="Base YOLO checkpoint.")
    p_train.add_argument("--epochs", type=int, default=50, help="Training epochs.")
    p_train.add_argument("--imgsz", type=int, default=640, help="Input image size.")
    p_train.add_argument("--batch", type=int, default=16, help="Batch size.")
    p_train.add_argument("--device", default="auto", help="Training device (auto, cpu, 0).")
    p_train.add_argument("--project", default="runs/veg_maturity", help="Output project directory.")
    p_train.add_argument("--name", default="capsicum", help="Run name.")

    # --- export ---
    p_exp = sub.add_parser("export", help="Export trained YOLO weights to ONNX, TorchScript, or TFLite.")
    p_exp.add_argument("--model", required=True, help="Path to trained .pt weights.")
    p_exp.add_argument("--format", default="onnx", help="Export format (onnx, torchscript, tflite, engine).")
    p_exp.add_argument("--imgsz", type=int, default=640, help="Export input image size.")

    # --- profiles ---
    p_prof = sub.add_parser("profiles", help="List configured vegetable profiles and maturity bands.")
    p_prof.add_argument("--config", default=None, help="Path to custom vegetables.yaml.")

    return parser


def _run_predict(args: argparse.Namespace) -> int:
    pipeline = VegetableMaturityPipeline(
        vegetables=args.vegetable,
        config_path=args.config,
        backend=args.backend,
        model_path=args.model,
        conf=args.conf,
        iou=args.iou,
        imgsz=args.imgsz,
        device=args.device,
        use_grabcut=not args.no_grabcut,
    )

    source_str = str(args.source)
    all_records: list[dict] = []

    json_path = Path(args.json_out) if args.json_out else None

    if source_str.lower() == "picam":
        _process_picam(pipeline, args.show, args.skip_frames, args.max_frames, all_records, json_path=json_path)
    elif source_str.isdigit():
        _process_video(
            int(source_str),
            pipeline,
            Path(args.output),
            args.show,
            all_records,
            skip_frames=args.skip_frames,
            max_frames=args.max_frames,
            cam_width=args.cam_width,
            cam_height=args.cam_height,
            cam_fourcc=args.cam_fourcc,
            json_path=json_path,
        )
    else:
        src_path = Path(source_str)
        if not src_path.exists():
            raise FileNotFoundError(f"Source not found: {src_path}")

        if src_path.is_dir():
            out_dir = Path(args.output)
            out_dir.mkdir(parents=True, exist_ok=True)
            images = sorted(p for p in src_path.iterdir() if p.suffix.lower() in IMAGE_EXTS)
            if not images:
                raise ValueError(f"No supported images found in {src_path}")
            for img_path in images:
                _process_single_image(img_path, pipeline, out_dir / img_path.name, args.show, all_records)
        elif src_path.suffix.lower() in VIDEO_EXTS:
            out_path = Path(args.output)
            if out_path.suffix == "":
                out_path.mkdir(parents=True, exist_ok=True)
                out_path = out_path / f"{src_path.stem}_annotated.mp4"
            else:
                out_path.parent.mkdir(parents=True, exist_ok=True)
            _process_video(
                str(src_path),
                pipeline,
                out_path,
                args.show,
                all_records,
                skip_frames=args.skip_frames,
                max_frames=args.max_frames,
            )
        elif src_path.suffix.lower() in IMAGE_EXTS:
            out_path = Path(args.output)
            if out_path.suffix == "":
                out_path.mkdir(parents=True, exist_ok=True)
                out_path = out_path / src_path.name
            else:
                out_path.parent.mkdir(parents=True, exist_ok=True)
            _process_single_image(src_path, pipeline, out_path, args.show, all_records)
        else:
            raise ValueError(f"Unsupported source type: {src_path}")

    if json_path is not None and not (source_str.isdigit() or source_str.lower() == "picam"):
        _write_json_atomic(json_path, all_records)
        print(f"Saved JSON report to {json_path}")

    return 0


def _process_single_image(
    img_path: Path,
    pipeline: VegetableMaturityPipeline,
    out_path: Path,
    show: bool,
    records: list[dict],
) -> None:
    image_bgr, analysis = pipeline.analyze_path(img_path)
    annotated = annotate_frame(image_bgr, analysis, config=pipeline.config)
    cv2.imwrite(str(out_path), annotated)

    payload = analysis.to_dict()
    records.append(payload)

    print(f"[{img_path.name}] backend={analysis.backend} detections={len(analysis.items)} -> {out_path}")
    for i, item in enumerate(analysis.items, start=1):
        m = item.maturity
        dist_str = ", ".join(f"{k}:{v*100:.0f}%" for k, v in m.color_distribution.items() if v > 0.01)
        blemish_tag = f" [BLEMISHED {m.blemish_ratio*100:.0f}%]" if m.is_blemished else ""
        print(
            f"  #{i} {m.vegetable} (conf={item.detection.confidence:.2f}) | "
            f"stage={m.maturity_stage} ({m.maturity_score*100:.1f}%){blemish_tag} | "
            f"dominant={m.dominant_color} [{dist_str}]"
        )

    if show:
        cv2.imshow("Vegetable Maturity Detector", annotated)
        cv2.waitKey(0)
        cv2.destroyAllWindows()


def _write_json_atomic(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = path.with_name(f".{path.name}.tmp")
    with tmp_path.open("w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)
    tmp_path.replace(path)


def _configure_usb_camera(cap: cv2.VideoCapture, width: int, height: int, fourcc: str) -> None:
    if fourcc and len(fourcc) == 4:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc.upper()))
    if width > 0:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    if height > 0:
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)


def _process_video(
    video_source: str | int,
    pipeline: VegetableMaturityPipeline,
    out_path: Path,
    show: bool,
    records: list[dict],
    skip_frames: int = 1,
    max_frames: int = 0,
    cam_width: int = 1280,
    cam_height: int = 720,
    cam_fourcc: str = "MJPG",
    json_path: Path | None = None,
) -> None:
    if isinstance(video_source, int):
        cap = cv2.VideoCapture(video_source, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap = cv2.VideoCapture(video_source)
        if cap.isOpened():
            _configure_usb_camera(cap, cam_width, cam_height, cam_fourcc)
    else:
        cap = cv2.VideoCapture(video_source)

    if not cap.isOpened():
        raise RuntimeError(f"Unable to open video source: {video_source}")

    writer = None
    if isinstance(video_source, str):
        fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
        w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        out_path.parent.mkdir(parents=True, exist_ok=True)
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(str(out_path), fourcc, fps, (w, h))

    frame_idx = 0
    processed = 0
    step = max(1, int(skip_frames))
    try:
        while True:
            if isinstance(video_source, int) and step > 1:
                # Drain skipped frames via grab() to avoid decoding overhead & USB buffer lag
                for _ in range(step - 1):
                    if not cap.grab():
                        break
                    frame_idx += 1
            ok, frame = cap.read()
            if not ok:
                break
            if not isinstance(video_source, int) and (frame_idx % step != 0):
                frame_idx += 1
                continue

            analysis = pipeline.analyze_image(frame, source=f"{video_source}#frame={frame_idx}")
            payload = analysis.to_dict()
            if isinstance(video_source, int):
                records[:] = [payload]
                if json_path is not None:
                    _write_json_atomic(json_path, payload)
                if analysis.items:
                    summary = "; ".join(
                        f"{it.maturity.vegetable}:{it.maturity.maturity_stage}({it.maturity.maturity_score*100:.0f}%)"
                        + (f"[blemish:{it.maturity.blemish_ratio*100:.0f}%]" if it.maturity.is_blemished else "")
                        for it in analysis.items
                    )
                    print(f"[frame={frame_idx}] {summary}", flush=True)
            elif processed % 10 == 0:
                records.append(payload)

            if writer is not None or show:
                annotated = annotate_frame(frame, analysis, config=pipeline.config)
                if writer is not None:
                    writer.write(annotated)
                if show:
                    cv2.imshow("Vegetable Maturity Detector", annotated)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break

            processed += 1
            frame_idx += 1
            if max_frames > 0 and processed >= max_frames:
                break
    finally:
        cap.release()
        if writer is not None:
            writer.release()
        if show:
            cv2.destroyAllWindows()

    if isinstance(video_source, str):
        print(f"Processed {processed} frames -> {out_path}")


def _process_picam(
    pipeline: VegetableMaturityPipeline,
    show: bool,
    skip_frames: int,
    max_frames: int,
    records: list[dict],
    json_path: Path | None = None,
) -> None:
    try:
        from picamera2 import Picamera2
    except ImportError as exc:
        raise RuntimeError(
            "picamera2 is required for '--source picam'. Install with: sudo apt install python3-picamera2"
        ) from exc

    picam = Picamera2()
    config = picam.create_preview_configuration(main={"format": "BGR888", "size": (1280, 720)})
    picam.configure(config)
    picam.start()
    frame_idx = 0
    processed = 0
    step = max(1, int(skip_frames))
    try:
        while True:
            frame = picam.capture_array()
            if frame_idx % step != 0:
                frame_idx += 1
                continue
            analysis = pipeline.analyze_image(frame, source=f"picam#frame={frame_idx}")
            payload = analysis.to_dict()
            records[:] = [payload]
            if json_path is not None:
                _write_json_atomic(json_path, payload)
            if show:
                annotated = annotate_frame(frame, analysis, config=pipeline.config)
                cv2.imshow("Vegetable Maturity Detector", annotated)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            processed += 1
            frame_idx += 1
            if max_frames > 0 and processed >= max_frames:
                break
    finally:
        picam.stop()
        if show:
            cv2.destroyAllWindows()


def _run_train(args: argparse.Namespace) -> int:
    from ultralytics import YOLO

    model = YOLO(args.model)
    train_kwargs = {
        "data": args.data,
        "epochs": args.epochs,
        "imgsz": args.imgsz,
        "batch": args.batch,
        "project": args.project,
        "name": args.name,
    }
    if args.device != "auto":
        train_kwargs["device"] = args.device
    model.train(**train_kwargs)
    return 0


def _run_export(args: argparse.Namespace) -> int:
    from ultralytics import YOLO

    model = YOLO(args.model)
    exported = model.export(format=args.format, imgsz=args.imgsz)
    print(f"Exported model to: {exported}")
    return 0


def _run_profiles(args: argparse.Namespace) -> int:
    cfg = load_vegetable_config(args.config)
    print(f"Default vegetable: {cfg.default_vegetable}")
    for name, prof in cfg.profiles.items():
        bands = ", ".join(f"{b.name} (w={b.maturity_weight:.2f})" for b in prof.color_bands)
        print(f"- {name}: {prof.display_name}")
        print(f"  prompts: {', '.join(prof.prompts)}")
        print(f"  bands:   {bands}")
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(levelname)s %(name)s: %(message)s",
    )

    if args.command == "predict":
        return _run_predict(args)
    if args.command == "train":
        return _run_train(args)
    if args.command == "export":
        return _run_export(args)
    if args.command == "profiles":
        return _run_profiles(args)
    parser.print_help()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
