"""Vegetable detection and color-based maturity estimation package."""

from veg_maturity.color_maturity import MaturityAnalyzer, MaturityResult
from veg_maturity.config import VegetableConfig, VegetableProfile, load_vegetable_config
from veg_maturity.detector import Detection, VegetableDetector
from veg_maturity.pipeline import FrameAnalysis, VegetableMaturityPipeline

__all__ = [
    "Detection",
    "FrameAnalysis",
    "MaturityAnalyzer",
    "MaturityResult",
    "VegetableConfig",
    "VegetableDetector",
    "VegetableMaturityPipeline",
    "VegetableProfile",
    "load_vegetable_config",
]
