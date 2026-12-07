"""End-to-end vegetable detection and maturity estimation pipeline."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import cv2
import numpy as np

from veg_maturity.color_maturity import MaturityAnalyzer, MaturityResult
from veg_maturity.config import VegetableConfig, VegetableProfile, load_vegetable_config
from veg_maturity.detector import Detection, VegetableDetector


@dataclass
class AnalyzedDetection:
    """Paired object detection and color/maturity analysis."""

    detection: Detection
    maturity: MaturityResult

    def to_dict(self) -> dict[str, Any]:
        return {
            "label": self.detection.label,
            "confidence": round(self.detection.confidence, 4),
            "bbox": list(self.detection.bbox),
            "has_mask": self.detection.mask is not None,
            "maturity": self.maturity.to_dict(),
        }


@dataclass
class FrameAnalysis:
    """All analyzed vegetable detections for a single frame or image."""

    source: str
    width: int
    height: int
    backend: str
    items: list[AnalyzedDetection]

    def to_dict(self) -> dict[str, Any]:
        return {
            "source": self.source,
            "image_size": {"width": self.width, "height": self.height},
            "backend": self.backend,
            "count": len(self.items),
            "detections": [item.to_dict() for item in self.items],
        }


class VegetableMaturityPipeline:
    """High-level pipeline combining VegetableDetector and MaturityAnalyzer."""

    def __init__(
        self,
        vegetable: str | None = None,
        vegetables: Sequence[str] | None = None,
        config_path: str | Path | None = None,
        backend: str = "auto",
        model_path: str | None = None,
        conf: float = 0.25,
        iou: float = 0.45,
        imgsz: int = 640,
        device: str = "auto",
        use_grabcut: bool = True,
        max_analysis_dim: int = 160,
    ) -> None:
        self.config: VegetableConfig = load_vegetable_config(config_path)

        target_names = list(vegetables) if vegetables else [vegetable or self.config.default_vegetable]
        self.profiles: list[VegetableProfile] = [self.config.get(name) for name in target_names]
        self.primary_profile: VegetableProfile = self.profiles[0]

        prompts: list[str] = []
        seen: set[str] = set()
        for prof in self.profiles:
            for prompt in prof.prompts:
                if prompt.lower() not in seen:
                    seen.add(prompt.lower())
                    prompts.append(prompt)

        self.detector = VegetableDetector(
            backend=backend,
            model_path=model_path,
            prompts=prompts,
            profiles=self.profiles,
            conf=conf,
            iou=iou,
            imgsz=imgsz,
            device=device,
        )
        self.analyzer = MaturityAnalyzer(use_grabcut=use_grabcut, max_analysis_dim=max_analysis_dim)

    def analyze_image(self, image_bgr: np.ndarray, source: str = "<frame>") -> FrameAnalysis:
        """Detect vegetables in a BGR image and measure each one's color & maturity."""
        h, w = image_bgr.shape[:2]
        detections = self.detector.detect(image_bgr)
        items: list[AnalyzedDetection] = []

        for det in detections:
            profile = self.config.resolve_for_label(
                det.label, fallback=self.primary_profile.name
            )
            maturity = self.analyzer.analyze(
                image_bgr=image_bgr,
                bbox=det.bbox,
                profile=profile,
                mask=det.mask,
            )
            items.append(AnalyzedDetection(detection=det, maturity=maturity))

        return FrameAnalysis(
            source=source,
            width=w,
            height=h,
            backend=self.detector.backend,
            items=items,
        )

    def analyze_path(self, image_path: str | Path) -> tuple[np.ndarray, FrameAnalysis]:
        """Load an image from disk and run full analysis."""
        path = Path(image_path)
        image_bgr = cv2.imread(str(path))
        if image_bgr is None:
            raise FileNotFoundError(f"Could not read image: {path}")
        return image_bgr, self.analyze_image(image_bgr, source=str(path))
