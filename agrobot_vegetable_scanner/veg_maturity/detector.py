"""Vegetable detection backends: YOLOE, YOLO-World, custom YOLO, pure ONNX Runtime, and OpenCV."""

from __future__ import annotations

import ast
import os
import importlib.util
import logging
from dataclasses import dataclass
from typing import Any, Sequence

import cv2
import numpy as np

from veg_maturity.config import VegetableProfile

logger = logging.getLogger(__name__)


@dataclass
class Detection:
    """Single vegetable detection with bounding box, class label, and optional mask."""

    bbox: tuple[int, int, int, int]
    confidence: float
    label: str
    mask: np.ndarray | None = None


def _resolve_device(device: str | None) -> str:
    if device and device != "auto":
        return device
    try:
        import torch

        return "cuda:0" if torch.cuda.is_available() else "cpu"
    except Exception:
        return "cpu"


def _letterbox(
    image_bgr: np.ndarray,
    new_shape: int = 640,
    color: tuple[int, int, int] = (114, 114, 114),
) -> tuple[np.ndarray, float, tuple[int, int]]:
    """Resize and pad image to square (new_shape, new_shape) preserving aspect ratio."""
    h, w = image_bgr.shape[:2]
    scale = min(new_shape / h, new_shape / w)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    resized = cv2.resize(image_bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    pad_w = new_shape - nw
    pad_h = new_shape - nh
    left = pad_w // 2
    right = pad_w - left
    top = pad_h // 2
    bottom = pad_h - top
    padded = cv2.copyMakeBorder(resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    return padded, scale, (left, top)


def _parse_names_metadata(raw_names: Any, fallback: Sequence[str]) -> dict[int, str]:
    if isinstance(raw_names, dict):
        return {int(k): str(v) for k, v in raw_names.items()}
    if isinstance(raw_names, str):
        try:
            parsed = ast.literal_eval(raw_names)
            if isinstance(parsed, dict):
                return {int(k): str(v) for k, v in parsed.items()}
            if isinstance(parsed, (list, tuple)):
                return {i: str(v) for i, v in enumerate(parsed)}
        except Exception:
            pass
    return {i: str(name) for i, name in enumerate(fallback)}


class _OnnxYoloRunner:
    """Lightweight YOLO detect/seg ONNX inference without PyTorch or Ultralytics."""

    def __init__(self, model_path: str, fallback_names: Sequence[str]) -> None:
        self.model_path = model_path
        self.input_size = 640
        self.end2end = False
        self.names: dict[int, str] = {}
        self._ort_session = None
        self._ort_input_name = ""
        self._cv_net = None

        try:
            import onnxruntime as ort

            sess_opts = ort.SessionOptions()
            sess_opts.intra_op_num_threads = int(os.environ.get("VEG_ORT_THREADS", "4"))
            self._ort_session = ort.InferenceSession(
                model_path,
                sess_options=sess_opts,
                providers=["CPUExecutionProvider"],
            )
            inp = self._ort_session.get_inputs()[0]
            self._ort_input_name = inp.name
            if len(inp.shape) == 4 and isinstance(inp.shape[2], int) and inp.shape[2] > 0:
                self.input_size = int(inp.shape[2])
            meta = self._ort_session.get_modelmeta().custom_metadata_map
            self.names = _parse_names_metadata(meta.get("names"), fallback_names)
            self.end2end = str(meta.get("end2end", "false")).strip().lower() == "true"
        except ImportError:
            self._cv_net = cv2.dnn.readNetFromONNX(model_path)
            self.names = _parse_names_metadata(None, fallback_names)

    def predict(
        self,
        image_bgr: np.ndarray,
        conf: float,
        iou: float,
        imgsz: int | None = None,
    ) -> list[Detection]:
        img_h, img_w = image_bgr.shape[:2]
        target_sz = imgsz or self.input_size
        if self._ort_session is not None:
            inp_shape = self._ort_session.get_inputs()[0].shape
            if len(inp_shape) == 4 and isinstance(inp_shape[2], int) and inp_shape[2] > 0:
                target_sz = int(inp_shape[2])

        padded, scale, (pad_x, pad_y) = _letterbox(image_bgr, target_sz)
        rgb = cv2.cvtColor(padded, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        blob = np.transpose(rgb, (2, 0, 1))[None, ...]

        if self._ort_session is not None:
            outputs = self._ort_session.run(None, {self._ort_input_name: blob})
        else:
            assert self._cv_net is not None
            self._cv_net.setInput(blob)
            outputs = self._cv_net.forward(self._cv_net.getUnconnectedOutLayersNames())

        proto = np.asarray(outputs[1])[0] if len(outputs) > 1 else None
        nm = proto.shape[0] if proto is not None else 0

        preds = np.asarray(outputs[0])
        if preds.ndim == 3:
            preds = preds[0]

        if self.end2end or (preds.ndim == 2 and preds.shape[1] == 6 + nm and preds.shape[0] > preds.shape[1]):
            # End-to-end head (e.g. YOLOE-26 / YOLO26): [x1, y1, x2, y2, score, cls_id, mask_coeffs...]
            if preds.shape[1] < 6:
                return []
            confs = preds[:, 4]
            keep = confs >= conf
            if not np.any(keep):
                return []
            preds = preds[keep]
            confs = confs[keep]
            cls_ids = preds[:, 5].astype(int)
            x1y1x2y2 = preds[:, :4]
            nms_boxes = np.stack(
                [x1y1x2y2[:, 0], x1y1x2y2[:, 1], x1y1x2y2[:, 2] - x1y1x2y2[:, 0], x1y1x2y2[:, 3] - x1y1x2y2[:, 1]],
                axis=1,
            ).tolist()
            mask_coeffs = preds[:, 6:] if nm > 0 and preds.shape[1] > 6 else None
        else:
            expected_ch = 4 + len(self.names) + nm
            if preds.shape[0] == expected_ch and preds.shape[1] != expected_ch:
                preds = preds.T
            elif preds.shape[0] < preds.shape[1]:
                preds = preds.T

            nc = preds.shape[1] - 4 - nm
            if nc <= 0:
                return []

            boxes_xywh = preds[:, :4]
            cls_scores = preds[:, 4 : 4 + nc]
            mask_coeffs = preds[:, 4 + nc :] if nm > 0 else None

            cls_ids = np.argmax(cls_scores, axis=1)
            confs = cls_scores[np.arange(len(cls_scores)), cls_ids]
            keep = confs >= conf
            if not np.any(keep):
                return []

            boxes_xywh = boxes_xywh[keep]
            confs = confs[keep]
            cls_ids = cls_ids[keep]
            if mask_coeffs is not None:
                mask_coeffs = mask_coeffs[keep]

            x_tl = boxes_xywh[:, 0] - boxes_xywh[:, 2] / 2.0
            y_tl = boxes_xywh[:, 1] - boxes_xywh[:, 3] / 2.0
            nms_boxes = np.stack([x_tl, y_tl, boxes_xywh[:, 2], boxes_xywh[:, 3]], axis=1).tolist()

        indices = cv2.dnn.NMSBoxes(nms_boxes, confs.tolist(), conf, iou)
        if len(indices) == 0:
            return []
        flat_idx = np.asarray(indices).reshape(-1)

        detections: list[Detection] = []
        for idx in flat_idx:
            bx, by, bw, bh = nms_boxes[idx]
            x1 = int(round((bx - pad_x) / scale))
            y1 = int(round((by - pad_y) / scale))
            x2 = int(round((bx + bw - pad_x) / scale))
            y2 = int(round((by + bh - pad_y) / scale))
            x1 = max(0, min(img_w - 1, x1))
            y1 = max(0, min(img_h - 1, y1))
            x2 = max(x1 + 1, min(img_w, x2))
            y2 = max(y1 + 1, min(img_h, y2))

            cls_id = int(cls_ids[idx])
            label = self.names.get(cls_id, self.names.get(0, str(cls_id)))

            mask_bool: np.ndarray | None = None
            if proto is not None and mask_coeffs is not None:
                raw_m = np.tensordot(mask_coeffs[idx], proto, axes=(0, 0))
                raw_m = 1.0 / (1.0 + np.exp(-np.clip(raw_m, -30.0, 30.0)))
                upsampled = cv2.resize(raw_m.astype(np.float32), (target_sz, target_sz), interpolation=cv2.INTER_LINEAR)
                unpad_h = int(round(img_h * scale))
                unpad_w = int(round(img_w * scale))
                cropped = upsampled[pad_y : pad_y + unpad_h, pad_x : pad_x + unpad_w]
                if cropped.size > 0:
                    full_m = cv2.resize(cropped, (img_w, img_h), interpolation=cv2.INTER_LINEAR) > 0.5
                    boxed = np.zeros((img_h, img_w), dtype=bool)
                    boxed[y1:y2, x1:x2] = full_m[y1:y2, x1:x2]
                    mask_bool = boxed

            detections.append(
                Detection(
                    bbox=(x1, y1, x2, y2),
                    confidence=float(confs[idx]),
                    label=label,
                    mask=mask_bool,
                )
            )
        return detections


class VegetableDetector:
    """Unified detector supporting YOLOE, YOLO-World, custom YOLO, pure ONNX, and OpenCV."""

    def __init__(
        self,
        backend: str = "auto",
        model_path: str | None = None,
        prompts: Sequence[str] | None = None,
        profiles: Sequence[VegetableProfile] | None = None,
        conf: float = 0.25,
        iou: float = 0.45,
        imgsz: int = 640,
        device: str = "auto",
        min_area_ratio: float = 0.004,
    ) -> None:
        self.requested_backend = backend.lower()
        self.model_path = model_path
        self.prompts = list(prompts) if prompts else ["capsicum", "bell pepper"]
        self.profiles = list(profiles) if profiles else []
        self.conf = conf
        self.iou = iou
        self.imgsz = imgsz
        self.device = _resolve_device(device)
        self.min_area_ratio = min_area_ratio
        self.backend: str = ""
        self._model: Any = None
        self._onnx_runner: _OnnxYoloRunner | None = None

        self._init_backend()

    def _init_backend(self) -> None:
        req = self.requested_backend
        if req == "auto":
            if self.model_path:
                lower = self.model_path.lower()
                if lower.endswith(".onnx"):
                    req = "onnx"
                elif "yoloe" in lower:
                    req = "yoloe"
                elif "world" in lower:
                    req = "yoloworld"
                else:
                    req = "yolo"
            else:
                req = "yoloe"

        if req == "opencv":
            self.backend = "opencv"
            return

        if req == "onnx":
            if not self.model_path:
                raise ValueError("`model_path` to a .onnx file is required when backend='onnx'.")
            fallback = [p.name for p in self.profiles] if self.profiles else self.prompts
            self._onnx_runner = _OnnxYoloRunner(self.model_path, fallback_names=fallback)
            self.backend = "onnx"
            return

        if req == "yolo":
            if not self.model_path:
                raise ValueError("`model_path` is required when backend='yolo'.")
            from ultralytics import YOLO

            self._model = YOLO(self.model_path)
            self.backend = "yolo"
            return

        if req == "yoloe":
            try:
                if importlib.util.find_spec("clip") is None or importlib.util.find_spec("mobileclip") is None:
                    raise ImportError(
                        "YOLOE requires 'clip' and 'mobileclip'. On edge devices like RPi 4B, "
                        "use '--backend onnx --model <file.onnx>' or '--backend opencv'."
                    )
                from ultralytics import YOLOE

                weights = self.model_path or "yoloe-11s-seg.pt"
                model = YOLOE(weights)
                model.set_classes(self.prompts)
                self._model = model
                self.backend = "yoloe"
                return
            except Exception as exc:
                if self.requested_backend == "yoloe":
                    raise RuntimeError(f"Failed to initialize YOLOE backend: {exc}") from exc
                logger.warning("YOLOE backend unavailable (%s); trying YOLO-World.", exc)
                req = "yoloworld"

        if req == "yoloworld":
            try:
                if importlib.util.find_spec("clip") is None:
                    raise ImportError(
                        "YOLO-World requires 'clip'. Use '--backend onnx' or '--backend opencv' instead."
                    )
                from ultralytics import YOLOWorld

                weights = self.model_path or "yolov8s-worldv2.pt"
                model = YOLOWorld(weights)
                model.set_classes(self.prompts)
                self._model = model
                self.backend = "yoloworld"
                return
            except Exception as exc:
                if self.requested_backend == "yoloworld":
                    raise RuntimeError(f"Failed to initialize YOLO-World backend: {exc}") from exc
                logger.warning("YOLO-World unavailable (%s); falling back to OpenCV detector.", exc)
                self.backend = "opencv"
                return

        raise ValueError(
            f"Unsupported detector backend '{self.requested_backend}'. "
            "Choose from: auto, yoloe, yoloworld, yolo, onnx, opencv."
        )

    def detect(self, image_bgr: np.ndarray) -> list[Detection]:
        """Run detection on a BGR image and return a list of Detection objects."""
        if self.backend == "opencv":
            return self._detect_opencv(image_bgr)
        if self.backend == "onnx":
            assert self._onnx_runner is not None
            return self._onnx_runner.predict(image_bgr, conf=self.conf, iou=self.iou, imgsz=self.imgsz)
        return self._detect_ultralytics(image_bgr)

    def _detect_ultralytics(self, image_bgr: np.ndarray) -> list[Detection]:
        assert self._model is not None
        img_h, img_w = image_bgr.shape[:2]
        results = self._model.predict(
            source=image_bgr,
            conf=self.conf,
            iou=self.iou,
            imgsz=self.imgsz,
            device=self.device,
            verbose=False,
        )
        detections: list[Detection] = []
        if not results:
            return detections

        res = results[0]
        boxes = res.boxes
        if boxes is None or len(boxes) == 0:
            return detections

        names = res.names if hasattr(res, "names") else {}
        masks_data = None
        if getattr(res, "masks", None) is not None and res.masks.data is not None:
            masks_data = res.masks.data.detach().cpu().numpy()

        xyxy = boxes.xyxy.detach().cpu().numpy()
        confs = boxes.conf.detach().cpu().numpy()
        clss = boxes.cls.detach().cpu().numpy().astype(int)

        for idx in range(len(xyxy)):
            x1, y1, x2, y2 = [int(round(v)) for v in xyxy[idx]]
            x1 = max(0, min(img_w - 1, x1))
            y1 = max(0, min(img_h - 1, y1))
            x2 = max(x1 + 1, min(img_w, x2))
            y2 = max(y1 + 1, min(img_h, y2))

            cls_id = int(clss[idx])
            if isinstance(names, dict):
                label = str(names.get(cls_id, cls_id))
            elif isinstance(names, (list, tuple)) and cls_id < len(names):
                label = str(names[cls_id])
            else:
                label = str(cls_id)

            mask_bool: np.ndarray | None = None
            if masks_data is not None and idx < len(masks_data):
                raw_mask = masks_data[idx]
                if raw_mask.shape != (img_h, img_w):
                    raw_mask = cv2.resize(
                        raw_mask.astype(np.float32),
                        (img_w, img_h),
                        interpolation=cv2.INTER_LINEAR,
                    )
                mask_bool = raw_mask > 0.5

            detections.append(
                Detection(
                    bbox=(x1, y1, x2, y2),
                    confidence=float(confs[idx]),
                    label=label,
                    mask=mask_bool,
                )
            )

        return detections

    def _detect_opencv(self, image_bgr: np.ndarray) -> list[Detection]:
        """Heuristic HSV color-contour detector for clean backgrounds / offline / RPi runs."""
        img_h, img_w = image_bgr.shape[:2]
        hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)

        fg = np.zeros((img_h, img_w), dtype=np.uint8)
        if self.profiles:
            h_ch, s_ch, v_ch = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
            for profile in self.profiles:
                for band in profile.color_bands:
                    if band.is_blemish:
                        continue
                    h_mask = np.zeros((img_h, img_w), dtype=bool)
                    for h_min, h_max in band.h_ranges:
                        h_mask |= (h_ch >= h_min) & (h_ch <= h_max)
                    band_ok = (
                        h_mask
                        & (s_ch >= max(band.s_range[0], 45))
                        & (s_ch <= band.s_range[1])
                        & (v_ch >= max(band.v_range[0], 35))
                        & (v_ch <= band.v_range[1])
                    )
                    fg[band_ok] = 255
        else:
            fg[(hsv[:, :, 1] >= 50) & (hsv[:, :, 2] >= 35)] = 255

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, kernel, iterations=2)
        fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, kernel, iterations=1)

        contours, _ = cv2.findContours(fg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        min_area = max(150.0, self.min_area_ratio * img_h * img_w)
        default_label = self.profiles[0].name if self.profiles else self.prompts[0]

        detections: list[Detection] = []
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < min_area:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            aspect = max(w, h) / max(min(w, h), 1)
            if aspect > 6.0:
                continue

            mask_bool = np.zeros((img_h, img_w), dtype=np.uint8)
            cv2.drawContours(mask_bool, [cnt], -1, 1, thickness=cv2.FILLED)
            fill_ratio = float(area) / float(max(w * h, 1))
            conf = float(np.clip(0.55 + 0.40 * fill_ratio, 0.5, 0.95))

            detections.append(
                Detection(
                    bbox=(int(x), int(y), int(x + w), int(y + h)),
                    confidence=conf,
                    label=default_label,
                    mask=mask_bool.astype(bool),
                )
            )

        detections.sort(key=lambda d: d.confidence, reverse=True)
        return detections
