"""End-to-end tests for pipeline, OpenCV fallback detector, visualization, and CLI."""

from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

from veg_maturity.cli import main as cli_main
from veg_maturity.pipeline import VegetableMaturityPipeline
from veg_maturity.visualize import annotate_frame


def _make_multi_capsicum_scene() -> np.ndarray:
    """Create a 360x880 scene with green (unripe), green+red (turning), yellow (ripe), and red (ripe)."""
    canvas = np.full((360, 880, 3), (235, 235, 235), dtype=np.uint8)
    specs = [
        (110, 180, (60, 200, 175), None),             # unripe green
        (330, 180, (60, 200, 175), (2, 225, 210)),    # turning green + red patches
        (550, 180, (26, 220, 225), None),             # ripe yellow cultivar
        (770, 180, (2, 225, 210), None),              # ripe red cultivar
    ]
    yy, xx = np.ogrid[:360, :880]
    for cx, cy, hsv_col, patch_col in specs:
        ell = (((yy - cy) / 90.0) ** 2 + ((xx - cx) / 70.0) ** 2) <= 1.0
        hsv_layer = np.zeros((360, 880, 3), dtype=np.uint8)
        hsv_layer[:, :] = hsv_col
        if patch_col is not None:
            patch = (((yy - (cy - 10)) / 50.0) ** 2 + ((xx - (cx + 15)) / 42.0) ** 2) <= 1.0
            hsv_layer[patch] = patch_col
        bgr_layer = cv2.cvtColor(hsv_layer, cv2.COLOR_HSV2BGR)
        canvas[ell] = bgr_layer[ell]
    return canvas


def test_opencv_pipeline_end_to_end() -> None:
    scene = _make_multi_capsicum_scene()
    pipeline = VegetableMaturityPipeline(vegetable="capsicum", backend="opencv")
    analysis = pipeline.analyze_image(scene, source="synthetic.png")

    assert analysis.backend == "opencv"
    assert len(analysis.items) == 4

    # Sort left-to-right by x1
    ordered = sorted(analysis.items, key=lambda it: it.detection.bbox[0])
    stages = [it.maturity.maturity_stage for it in ordered]
    colors = [it.maturity.dominant_color for it in ordered]
    assert stages == ["unripe", "turning", "ripe", "ripe"]
    assert colors == ["green", "green", "yellow", "red"]
    assert ordered[1].maturity.color_distribution["red"] > 0.25

    annotated = annotate_frame(scene, analysis, config=pipeline.config)
    assert annotated.shape == scene.shape


def test_cli_predict_and_profiles(tmp_path: Path) -> None:
    scene = _make_multi_capsicum_scene()
    img_path = tmp_path / "capsicums.png"
    out_img = tmp_path / "out" / "capsicums.png"
    json_out = tmp_path / "out" / "report.json"
    cv2.imwrite(str(img_path), scene)

    rc_prof = cli_main(["profiles"])
    assert rc_prof == 0

    rc_pred = cli_main([
        "predict",
        "--source", str(img_path),
        "--vegetable", "capsicum",
        "--backend", "opencv",
        "--output", str(out_img),
        "--json-out", str(json_out),
    ])
    assert rc_pred == 0
    assert out_img.exists()
    assert json_out.exists()

    report = json.loads(json_out.read_text(encoding="utf-8"))
    assert len(report) == 1
    assert report[0]["count"] == 4


def test_cli_usb_camera_720p_mjpg_and_atomic_json(tmp_path: Path, monkeypatch) -> None:
    scene = _make_multi_capsicum_scene()
    json_out = tmp_path / "live_report.json"

    class FakeCapture:
        def __init__(self, *args, **kwargs) -> None:
            self.props: dict[int, float] = {}
            self.grabs = 0
            self.reads = 0

        def isOpened(self) -> bool:
            return True

        def set(self, prop_id: int, val: float) -> bool:
            self.props[prop_id] = val
            return True

        def grab(self) -> bool:
            self.grabs += 1
            return True

        def read(self) -> tuple[bool, np.ndarray]:
            self.reads += 1
            return True, scene

        def release(self) -> None:
            pass

    fake_cap = FakeCapture()
    monkeypatch.setattr(cv2, "VideoCapture", lambda *args, **kwargs: fake_cap)

    rc = cli_main([
        "predict",
        "--source", "0",
        "--backend", "opencv",
        "--cam-width", "1280",
        "--cam-height", "720",
        "--cam-fourcc", "MJPG",
        "--skip-frames", "2",
        "--max-frames", "2",
        "--json-out", str(json_out),
    ])
    assert rc == 0
    assert fake_cap.props[cv2.CAP_PROP_FRAME_WIDTH] == 1280
    assert fake_cap.props[cv2.CAP_PROP_FRAME_HEIGHT] == 720
    assert fake_cap.props[cv2.CAP_PROP_BUFFERSIZE] == 1
    assert fake_cap.grabs == 2
    assert fake_cap.reads == 2

    live_payload = json.loads(json_out.read_text(encoding="utf-8"))
    assert live_payload["count"] == 4
    assert live_payload["backend"] == "opencv"
