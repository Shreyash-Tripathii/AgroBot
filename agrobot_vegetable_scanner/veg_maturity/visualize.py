"""Visualization helpers for annotated bounding boxes, masks, and maturity bars."""

from __future__ import annotations

import cv2
import numpy as np

from veg_maturity.config import VegetableConfig
from veg_maturity.pipeline import FrameAnalysis

STAGE_COLORS_BGR: dict[str, tuple[int, int, int]] = {
    "unripe": (60, 180, 75),      # green
    "turning": (30, 190, 245),    # amber/yellow
    "ripe": (50, 50, 235),        # red
    "overripe": (45, 70, 120),    # dark brown
}


def annotate_frame(
    image_bgr: np.ndarray,
    analysis: FrameAnalysis,
    config: VegetableConfig | None = None,
    mask_alpha: float = 0.28,
    show_color_bars: bool = True,
) -> np.ndarray:
    """Render masks, bounding boxes, maturity labels, and color bars on a copy of the frame."""
    canvas = image_bgr.copy()
    overlay = canvas.copy()

    for item in analysis.items:
        det = item.detection
        mat = item.maturity
        color = STAGE_COLORS_BGR.get(mat.maturity_stage, (220, 220, 220))

        if det.mask is not None and det.mask.shape[:2] == canvas.shape[:2]:
            overlay[det.mask] = color

    canvas = cv2.addWeighted(overlay, mask_alpha, canvas, 1.0 - mask_alpha, 0)

    img_h, img_w = canvas.shape[:2]
    for item in analysis.items:
        det = item.detection
        mat = item.maturity
        x1, y1, x2, y2 = det.bbox
        color = STAGE_COLORS_BGR.get(mat.maturity_stage, (220, 220, 220))

        cv2.rectangle(canvas, (x1, y1), (x2, y2), color, 2)

        pct = int(round(mat.maturity_score * 100))
        dom_pct = int(round(mat.color_distribution.get(mat.dominant_color, 0.0) * 100))
        blemish_tag = f" | BLEMISH {int(round(mat.blemish_ratio * 100))}%" if mat.is_blemished else ""
        text = (
            f"{mat.vegetable} | {mat.maturity_stage.upper()} {pct}% "
            f"({mat.dominant_color} {dom_pct}%){blemish_tag}"
        )

        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.52
        thickness = 1
        (tw, th), baseline = cv2.getTextSize(text, font, font_scale, thickness)

        pill_y1 = max(0, y1 - th - baseline - 8)
        pill_y2 = pill_y1 + th + baseline + 8
        pill_x2 = min(img_w, x1 + tw + 10)
        cv2.rectangle(canvas, (x1, pill_y1), (pill_x2, pill_y2), color, -1)
        cv2.putText(
            canvas,
            text,
            (x1 + 5, pill_y2 - baseline - 4),
            font,
            font_scale,
            (255, 255, 255),
            thickness,
            cv2.LINE_AA,
        )

        if show_color_bars and config is not None:
            _draw_color_bar(canvas, x1, y2, max(x2 - x1, 60), mat.vegetable, mat.color_distribution, config)

    # Top-left HUD summary
    hud = f"Detections: {len(analysis.items)} | Backend: {analysis.backend}"
    cv2.rectangle(canvas, (8, 8), (12 + len(hud) * 8, 34), (20, 20, 20), -1)
    cv2.putText(
        canvas,
        hud,
        (14, 26),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (240, 240, 240),
        1,
        cv2.LINE_AA,
    )
    return canvas


def _draw_color_bar(
    canvas: np.ndarray,
    x1: int,
    y2: int,
    width: int,
    veg_name: str,
    dist: dict[str, float],
    config: VegetableConfig,
) -> None:
    img_h, img_w = canvas.shape[:2]
    bar_y1 = min(img_h - 10, y2 + 3)
    bar_y2 = min(img_h - 2, bar_y1 + 8)
    if bar_y2 <= bar_y1:
        return

    try:
        profile = config.get(veg_name)
        band_colors = {b.name: b.bgr_vis for b in profile.color_bands}
    except KeyError:
        band_colors = {}

    cur_x = x1
    total_w = min(width, img_w - x1)
    for band_name, frac in dist.items():
        seg_w = int(round(frac * total_w))
        if seg_w <= 0:
            continue
        col = band_colors.get(band_name, (180, 180, 180))
        end_x = min(img_w, cur_x + seg_w)
        cv2.rectangle(canvas, (cur_x, bar_y1), (end_x, bar_y2), col, -1)
        cur_x = end_x
