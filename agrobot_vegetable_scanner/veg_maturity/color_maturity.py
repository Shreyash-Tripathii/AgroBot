"""Color-space maturity analysis (HSV + CIELAB) with foreground mask refinement."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any

import cv2
import numpy as np

from veg_maturity.config import ColorBand, VegetableProfile


@dataclass(frozen=True)
class MaturityResult:
    """Structured color and maturity measurement for one detected vegetable."""

    vegetable: str
    maturity_score: float
    maturity_stage: str
    stage_label: str
    quality_status: str
    is_blemished: bool
    dominant_color: str
    color_distribution: dict[str, float]
    blemish_ratio: float
    lab_ripeness: float
    band_ripeness: float
    mean_hsv: tuple[float, float, float]
    mean_lab: tuple[float, float, float]
    pixel_count: int

    def to_dict(self) -> dict[str, Any]:
        """Serialize result to a JSON-friendly dictionary."""
        data = asdict(self)
        data["maturity_score"] = round(self.maturity_score, 4)
        data["maturity_percent"] = round(self.maturity_score * 100.0, 1)
        data["blemish_ratio"] = round(self.blemish_ratio, 4)
        data["lab_ripeness"] = round(self.lab_ripeness, 4)
        data["band_ripeness"] = round(self.band_ripeness, 4)
        data["mean_hsv"] = [round(v, 2) for v in self.mean_hsv]
        data["mean_lab"] = [round(v, 2) for v in self.mean_lab]
        data["color_distribution"] = {
            k: round(v, 4) for k, v in self.color_distribution.items()
        }
        return data


def refine_foreground_mask(
    roi_bgr: np.ndarray,
    mask: np.ndarray | None = None,
    use_grabcut: bool = True,
) -> np.ndarray:
    """Return a clean boolean foreground mask inside the bounding-box ROI."""
    h, w = roi_bgr.shape[:2]
    if h == 0 or w == 0:
        return np.zeros((h, w), dtype=bool)

    if mask is not None:
        fg = mask.astype(bool)
        if fg.shape != (h, w):
            fg = cv2.resize(fg.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST).astype(bool)
        # Light erosion removes background edge bleed on segmentation masks
        if int(fg.sum()) > 400:
            kernel = np.ones((3, 3), np.uint8)
            eroded = cv2.erode(fg.astype(np.uint8), kernel, iterations=1).astype(bool)
            if int(eroded.sum()) >= 30:
                return eroded
        return fg

    # Fallback elliptical core prior
    yy, xx = np.ogrid[:h, :w]
    cy, cx = h / 2.0, w / 2.0
    ry, rx = max(h * 0.38, 1.0), max(w * 0.38, 1.0)
    ellipse_mask = (((yy - cy) / ry) ** 2 + ((xx - cx) / rx) ** 2) <= 1.0

    if not use_grabcut or min(h, w) < 24:
        return ellipse_mask

    gc_mask = np.full((h, w), cv2.GC_PR_BGD, dtype=np.uint8)
    pad_y, pad_x = max(1, int(h * 0.12)), max(1, int(w * 0.12))
    gc_mask[pad_y : h - pad_y, pad_x : w - pad_x] = cv2.GC_PR_FGD
    gc_mask[ellipse_mask] = cv2.GC_FGD

    bgd_model = np.zeros((1, 65), np.float64)
    fgd_model = np.zeros((1, 65), np.float64)
    try:
        cv2.grabCut(roi_bgr, gc_mask, None, bgd_model, fgd_model, 3, cv2.GC_INIT_WITH_MASK)
        refined = (gc_mask == cv2.GC_FGD) | (gc_mask == cv2.GC_PR_FGD)
        # Guard against degenerate GrabCut collapse
        if int(refined.sum()) >= max(30, int(0.08 * h * w)):
            return refined
    except cv2.error:
        pass
    return ellipse_mask


def _band_mask(hsv_pixels: np.ndarray, band: ColorBand) -> np.ndarray:
    """Compute boolean mask of pixels matching a ColorBand (Nx3 HSV array)."""
    h_ch = hsv_pixels[:, 0]
    s_ch = hsv_pixels[:, 1]
    v_ch = hsv_pixels[:, 2]

    h_match = np.zeros(len(hsv_pixels), dtype=bool)
    for h_min, h_max in band.h_ranges:
        h_match |= (h_ch >= h_min) & (h_ch <= h_max)

    s_match = (s_ch >= band.s_range[0]) & (s_ch <= band.s_range[1])
    v_match = (v_ch >= band.v_range[0]) & (v_ch <= band.v_range[1])
    return h_match & s_match & v_match


class MaturityAnalyzer:
    """Measure vegetable color distribution and maturity from HSV + CIELAB features."""

    def __init__(self, use_grabcut: bool = True, max_analysis_dim: int = 160) -> None:
        self.use_grabcut = use_grabcut
        self.max_analysis_dim = max_analysis_dim

    def analyze(
        self,
        image_bgr: np.ndarray,
        bbox: tuple[int, int, int, int],
        profile: VegetableProfile,
        mask: np.ndarray | None = None,
    ) -> MaturityResult:
        """Analyze a detected vegetable region and return a MaturityResult."""
        img_h, img_w = image_bgr.shape[:2]
        x1, y1, x2, y2 = bbox
        x1 = max(0, min(img_w - 1, int(x1)))
        y1 = max(0, min(img_h - 1, int(y1)))
        x2 = max(x1 + 1, min(img_w, int(x2)))
        y2 = max(y1 + 1, min(img_h, int(y2)))

        roi_bgr = image_bgr[y1:y2, x1:x2]
        roi_mask = mask[y1:y2, x1:x2] if (mask is not None and mask.shape[:2] == (img_h, img_w)) else mask

        # Downsample large ROIs for fast edge execution (e.g. Raspberry Pi 4B)
        roi_h, roi_w = roi_bgr.shape[:2]
        longest = max(roi_h, roi_w)
        if self.max_analysis_dim > 0 and longest > self.max_analysis_dim:
            scale = self.max_analysis_dim / float(longest)
            new_w = max(1, int(round(roi_w * scale)))
            new_h = max(1, int(round(roi_h * scale)))
            roi_bgr = cv2.resize(roi_bgr, (new_w, new_h), interpolation=cv2.INTER_AREA)
            if roi_mask is not None:
                roi_mask = cv2.resize(
                    roi_mask.astype(np.uint8),
                    (new_w, new_h),
                    interpolation=cv2.INTER_NEAREST,
                ).astype(bool)

        fg_mask = refine_foreground_mask(roi_bgr, mask=roi_mask, use_grabcut=self.use_grabcut)

        hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
        lab = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2LAB)

        fg_hsv = hsv[fg_mask]
        fg_lab = lab[fg_mask]

        if len(fg_hsv) == 0:
            fg_hsv = hsv.reshape(-1, 3)
            fg_lab = lab.reshape(-1, 3)

        # Suppress specular glare and pure-black shadows when sufficient pixels remain
        valid = ~((fg_hsv[:, 2] > 245) & (fg_hsv[:, 1] < 28)) & (fg_hsv[:, 2] >= 12)
        if int(valid.sum()) >= 20:
            fg_hsv = fg_hsv[valid]
            fg_lab = fg_lab[valid]

        n_pixels = int(len(fg_hsv))

        # Assign each pixel to its first matching color band so shares are mutually exclusive
        assigned = np.zeros(n_pixels, dtype=bool)
        band_counts: dict[str, int] = {}
        blemish_mask = np.zeros(n_pixels, dtype=bool)
        band_weights: dict[str, float] = {}

        for band in profile.color_bands:
            matches = _band_mask(fg_hsv, band) & (~assigned)
            cnt = int(matches.sum())
            assigned |= matches
            out_key = "blemish" if band.is_blemish else band.name
            band_counts[out_key] = band_counts.get(out_key, 0) + cnt
            if band.is_blemish:
                blemish_mask |= matches
            else:
                band_weights[out_key] = band.maturity_weight

        classified_total = int(assigned.sum())
        denom = max(classified_total, 1)
        color_dist: dict[str, float] = {
            name: cnt / denom for name, cnt in band_counts.items()
        }

        healthy_total = sum(cnt for name, cnt in band_counts.items() if name != "blemish")
        if healthy_total > 0:
            band_ripeness = sum(
                (band_counts[name] / healthy_total) * w for name, w in band_weights.items()
            )
            dominant_color = max(
                ((name, cnt) for name, cnt in band_counts.items() if name != "blemish"),
                key=lambda kv: kv[1],
            )[0]
        elif classified_total > 0:
            band_ripeness = 0.0
            dominant_color = "blemish"
        else:
            band_ripeness = 0.0
            dominant_color = "unknown"

        blemish_count = int(blemish_mask.sum())
        blemish_ratio = blemish_count / max(n_pixels, 1)

        # Compute CIELAB chromaticity on healthy pixels when enough exist so blemishes don't skew ripeness
        lab_sample = fg_lab[~blemish_mask] if int((~blemish_mask).sum()) >= 20 else fg_lab
        l_star = lab_sample[:, 0].astype(np.float32) * (100.0 / 255.0)
        a_star = lab_sample[:, 1].astype(np.float32) - 128.0
        b_star = lab_sample[:, 2].astype(np.float32) - 128.0

        mean_lab = (
            float(np.mean(l_star)),
            float(np.mean(a_star)),
            float(np.mean(b_star)),
        )
        mean_hsv = (
            float(np.mean(fg_hsv[:, 0])),
            float(np.mean(fg_hsv[:, 1])),
            float(np.mean(fg_hsv[:, 2])),
        )

        # Project mean (a*, b*) onto each unripe -> ripe cultivar chromaticity vector
        unripe_ab = np.array(profile.lab_unripe[1:], dtype=np.float32)
        mean_ab = np.array(mean_lab[1:], dtype=np.float32)
        targets = profile.lab_ripe_targets or (profile.lab_ripe,)
        projs: list[float] = []
        for target in targets:
            ripe_ab = np.array(target[1:], dtype=np.float32)
            delta_ab = ripe_ab - unripe_ab
            denom_ab = float(np.dot(delta_ab, delta_ab))
            if denom_ab > 1e-6:
                proj = float(np.dot(mean_ab - unripe_ab, delta_ab)) / denom_ab
                projs.append(float(np.clip(proj, 0.0, 1.0)))
        lab_ripeness = max(projs) if projs else band_ripeness

        total_w = max(profile.band_weight + profile.lab_weight, 1e-6)
        maturity_score = float(
            np.clip(
                (profile.band_weight * band_ripeness + profile.lab_weight * lab_ripeness) / total_w,
                0.0,
                1.0,
            )
        )

        is_blemished = blemish_ratio >= profile.blemish_overripe_threshold
        quality_status = "blemished" if is_blemished else "healthy"
        maturity_stage = self._classify_stage(maturity_score, is_blemished, profile)
        stage_label = profile.stage_labels.get(maturity_stage, maturity_stage.title())

        return MaturityResult(
            vegetable=profile.name,
            maturity_score=maturity_score,
            maturity_stage=maturity_stage,
            stage_label=stage_label,
            quality_status=quality_status,
            is_blemished=is_blemished,
            dominant_color=dominant_color,
            color_distribution=color_dist,
            blemish_ratio=blemish_ratio,
            lab_ripeness=lab_ripeness,
            band_ripeness=band_ripeness,
            mean_hsv=mean_hsv,
            mean_lab=mean_lab,
            pixel_count=n_pixels,
        )

    @staticmethod
    def _classify_stage(
        maturity_score: float,
        is_blemished: bool,
        profile: VegetableProfile,
    ) -> str:
        unripe_thr = profile.stage_thresholds.get("unripe", 0.40)
        turning_thr = profile.stage_thresholds.get("turning", 0.78)
        if is_blemished and maturity_score >= turning_thr:
            return "overripe"
        if maturity_score < unripe_thr:
            return "unripe"
        if maturity_score < turning_thr:
            return "turning"
        return "ripe"
