"""Unit tests for vegetable config loading and HSV/CIELAB maturity analysis."""

from __future__ import annotations

import cv2
import numpy as np

from veg_maturity.color_maturity import MaturityAnalyzer
from veg_maturity.config import load_vegetable_config


def _make_pepper_image(
    hsv_color: tuple[int, int, int],
    size: tuple[int, int] = (240, 240),
    bg_bgr: tuple[int, int, int] = (230, 230, 230),
    second_hsv: tuple[int, int, int] | None = None,
    blemish_fraction: float = 0.0,
) -> tuple[np.ndarray, tuple[int, int, int, int], np.ndarray]:
    """Create a synthetic bell-pepper image on a clean background with ground-truth mask."""
    h, w = size
    img = np.full((h, w, 3), bg_bgr, dtype=np.uint8)
    mask = np.zeros((h, w), dtype=bool)

    cy, cx = h // 2, w // 2
    ry, rx = int(h * 0.32), int(w * 0.28)
    yy, xx = np.ogrid[:h, :w]
    pepper = (((yy - cy) / ry) ** 2 + ((xx - cx) / rx) ** 2) <= 1.0
    mask |= pepper

    hsv_patch = np.zeros((h, w, 3), dtype=np.uint8)
    hsv_patch[:, :] = hsv_color
    if second_hsv is not None:
        hsv_patch[:, cx:] = second_hsv

    if blemish_fraction > 0.0:
        # Inject dark-brown bruised region inside the pepper ellipse
        r_blemish = int(min(ry, rx) * np.sqrt(blemish_fraction))
        blemish = (((yy - cy) ** 2 + (xx - cx) ** 2) <= max(r_blemish, 1) ** 2) & pepper
        hsv_patch[blemish] = (14, 70, 30)

    bgr_patch = cv2.cvtColor(hsv_patch, cv2.COLOR_HSV2BGR)
    img[pepper] = bgr_patch[pepper]

    ys, xs = np.where(pepper)
    bbox = (int(xs.min()) - 8, int(ys.min()) - 8, int(xs.max()) + 8, int(ys.max()) + 8)
    return img, bbox, mask


def test_load_profiles_and_prompt_resolution() -> None:
    cfg = load_vegetable_config()
    assert cfg.default_vegetable == "capsicum"
    assert "capsicum" in cfg.profiles
    assert "tomato" in cfg.profiles
    assert "chili" in cfg.profiles

    resolved = cfg.resolve_for_label("bell pepper")
    assert resolved.name == "capsicum"
    assert cfg.resolve_for_label("cherry tomato").name == "tomato"


def test_capsicum_maturity_stages_with_mask() -> None:
    cfg = load_vegetable_config()
    profile = cfg.get("capsicum")
    analyzer = MaturityAnalyzer(use_grabcut=True)

    # 1. Unripe green capsicum
    img_g, bbox_g, mask_g = _make_pepper_image((60, 200, 170))
    res_g = analyzer.analyze(img_g, bbox_g, profile, mask=mask_g)
    assert res_g.dominant_color == "green"
    assert res_g.maturity_stage == "unripe"
    assert res_g.maturity_score < 0.38

    # 2. Turning green capsicum with red patches (red cultivar: green -> red blemishes -> red)
    img_m, bbox_m, mask_m = _make_pepper_image((60, 200, 180), second_hsv=(2, 220, 210))
    res_m = analyzer.analyze(img_m, bbox_m, profile, mask=mask_m)
    assert res_m.color_distribution["green"] > 0.35
    assert res_m.color_distribution["red"] > 0.35
    assert res_m.maturity_stage == "turning"
    assert 0.38 <= res_m.maturity_score < 0.78

    # 3. Turning yellow-green capsicum (yellow cultivar transition)
    img_yg, bbox_yg, mask_yg = _make_pepper_image((36, 175, 170))
    res_yg = analyzer.analyze(img_yg, bbox_yg, profile, mask=mask_yg)
    assert res_yg.dominant_color == "yellow_green"
    assert res_yg.maturity_stage == "turning"

    # 4. Ripe yellow capsicum (distinct yellow cultivar: green -> yellow)
    img_y, bbox_y, mask_y = _make_pepper_image((26, 220, 220))
    res_y = analyzer.analyze(img_y, bbox_y, profile, mask=mask_y)
    assert res_y.dominant_color == "yellow"
    assert res_y.maturity_stage == "ripe"
    assert res_y.maturity_score >= 0.78

    # 5. Ripe red capsicum
    img_r, bbox_r, mask_r = _make_pepper_image((2, 225, 210))
    res_r = analyzer.analyze(img_r, bbox_r, profile, mask=mask_r)
    assert res_r.dominant_color == "red"
    assert res_r.maturity_stage == "ripe"
    assert res_r.maturity_score >= 0.78

    # 6. Overripe / heavily blemished ripe capsicum
    img_o, bbox_o, mask_o = _make_pepper_image((2, 210, 190), blemish_fraction=0.45)
    res_o = analyzer.analyze(img_o, bbox_o, profile, mask=mask_o)
    assert res_o.blemish_ratio >= profile.blemish_overripe_threshold
    assert res_o.is_blemished is True
    assert res_o.quality_status == "blemished"
    assert res_o.maturity_stage == "overripe"

    # 7. Unripe green capsicum with daylight brown sunscald/damage -> unripe + blemished
    img_gd, bbox_gd, mask_gd = _make_pepper_image((48, 163, 129))
    h_gd, w_gd = img_gd.shape[:2]
    hsv_gd = cv2.cvtColor(img_gd, cv2.COLOR_BGR2HSV)
    # Paint ~20% upper-center patch with real sunscald HSV (26, 91, 82)
    hsv_gd[int(h_gd * 0.26) : int(h_gd * 0.44), int(w_gd * 0.36) : int(w_gd * 0.64)] = (26, 91, 82)
    img_gd = cv2.cvtColor(hsv_gd, cv2.COLOR_HSV2BGR)
    res_gd = analyzer.analyze(img_gd, bbox_gd, profile, mask=mask_gd)
    assert res_gd.maturity_stage == "unripe"
    assert res_gd.is_blemished is True
    assert res_gd.quality_status == "blemished"


def test_bbox_only_grabcut_refinement() -> None:
    cfg = load_vegetable_config()
    profile = cfg.get("capsicum")
    analyzer = MaturityAnalyzer(use_grabcut=True)

    img, bbox, _ = _make_pepper_image((4, 220, 210), bg_bgr=(40, 140, 40))
    # Even on a greenish background without a detector mask, GrabCut focuses on central pepper
    res = analyzer.analyze(img, bbox, profile, mask=None)
    assert res.dominant_color == "red"
    assert res.maturity_stage == "ripe"
