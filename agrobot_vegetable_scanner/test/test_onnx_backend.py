"""Unit & integration tests for the lightweight ONNX backend (no PyTorch at runtime)."""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np
import pytest

onnx = pytest.importorskip("onnx")   # only needed to build the test model
from onnx import TensorProto, helper  # noqa: E402

from veg_maturity.pipeline import VegetableMaturityPipeline


def _build_dummy_yolo_onnx(path: Path, imgsz: int = 320) -> None:
    """Create a tiny constant-output ONNX model mimicking YOLO detect output (1, 5, 1)."""
    # Output shape (1, 5, 1): [cx=160, cy=160, w=120, h=140, class0_conf=0.92]
    const_tensor = helper.make_tensor(
        name="det_const",
        data_type=TensorProto.FLOAT,
        dims=[1, 5, 1],
        vals=[160.0, 160.0, 120.0, 140.0, 0.92],
    )
    const_node = helper.make_node("Constant", inputs=[], outputs=["output0"], value=const_tensor)
    # Identity on input so the input tensor 'images' is used in the graph
    shape_node = helper.make_node("Shape", inputs=["images"], outputs=["img_shape"])
    graph = helper.make_graph(
        nodes=[shape_node, const_node],
        name="DummyYoloCapsicum",
        inputs=[helper.make_tensor_value_info("images", TensorProto.FLOAT, [1, 3, imgsz, imgsz])],
        outputs=[helper.make_tensor_value_info("output0", TensorProto.FLOAT, [1, 5, 1])],
    )
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 12)])
    meta = model.metadata_props.add()
    meta.key = "names"
    meta.value = "{0: 'capsicum'}"
    onnx.save(model, str(path))


def test_onnx_backend_pipeline_end_to_end(tmp_path: Path) -> None:
    onnx_path = tmp_path / "dummy_capsicum.onnx"
    _build_dummy_yolo_onnx(onnx_path, imgsz=320)

    # Create a 320x320 image with a ripe red capsicum centered at (160, 160)
    img = np.full((320, 320, 3), 235, dtype=np.uint8)
    hsv = np.zeros((320, 320, 3), dtype=np.uint8)
    hsv[90:230, 100:220] = (2, 225, 210)
    bgr = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
    img[90:230, 100:220] = bgr[90:230, 100:220]

    pipeline = VegetableMaturityPipeline(
        vegetable="capsicum",
        backend="onnx",
        model_path=str(onnx_path),
        imgsz=320,
        conf=0.5,
    )
    analysis = pipeline.analyze_image(img, source="onnx_test.png")

    assert analysis.backend == "onnx"
    assert len(analysis.items) == 1
    item = analysis.items[0]
    assert item.maturity.vegetable == "capsicum"
    assert item.maturity.dominant_color == "red"
    assert item.maturity.maturity_stage == "ripe"


def test_onnx_end2end_backend_pipeline(tmp_path: Path) -> None:
    """Verify end2end=True ONNX layout (e.g. YOLOE-26n / YOLO26): [x1, y1, x2, y2, score, cls]."""
    onnx_path = tmp_path / "dummy_e2e.onnx"
    const_tensor = helper.make_tensor(
        name="det_e2e",
        data_type=TensorProto.FLOAT,
        dims=[1, 1, 6],
        vals=[100.0, 90.0, 220.0, 230.0, 0.88, 0.0],
    )
    const_node = helper.make_node("Constant", inputs=[], outputs=["output0"], value=const_tensor)
    shape_node = helper.make_node("Shape", inputs=["images"], outputs=["img_shape"])
    graph = helper.make_graph(
        nodes=[shape_node, const_node],
        name="DummyE2EYolo",
        inputs=[helper.make_tensor_value_info("images", TensorProto.FLOAT, [1, 3, 320, 320])],
        outputs=[helper.make_tensor_value_info("output0", TensorProto.FLOAT, [1, 1, 6])],
    )
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 12)])
    for k, v in [("names", "{0: 'capsicum', 1: 'bell pepper'}"), ("end2end", "True")]:
        meta = model.metadata_props.add()
        meta.key = k
        meta.value = v
    onnx.save(model, str(onnx_path))

    img = np.full((320, 320, 3), 235, dtype=np.uint8)
    hsv = np.zeros((320, 320, 3), dtype=np.uint8)
    hsv[90:230, 100:220] = (26, 220, 225)
    bgr = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
    img[90:230, 100:220] = bgr[90:230, 100:220]

    pipeline = VegetableMaturityPipeline(
        vegetable="capsicum",
        backend="onnx",
        model_path=str(onnx_path),
        imgsz=320,
        conf=0.5,
    )
    analysis = pipeline.analyze_image(img, source="e2e.png")
    assert len(analysis.items) == 1
    assert analysis.items[0].maturity.dominant_color == "yellow"
    assert analysis.items[0].maturity.maturity_stage == "ripe"
