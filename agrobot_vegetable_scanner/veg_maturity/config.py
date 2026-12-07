"""Configuration loader and schema for vegetable color & maturity profiles."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

def _default_config_path() -> Path:
    """config/vegetables.yaml of agrobot_vegetable_scanner (installed share dir, else the source tree)."""
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory("agrobot_vegetable_scanner")) / "config" / "vegetables.yaml"
    except Exception:
        return Path(__file__).resolve().parents[1] / "config" / "vegetables.yaml"


DEFAULT_CONFIG_PATH = _default_config_path()


@dataclass(frozen=True)
class ColorBand:
    """HSV color band mapped to a maturity contribution weight."""

    name: str
    h_ranges: tuple[tuple[int, int], ...]
    s_range: tuple[int, int]
    v_range: tuple[int, int]
    maturity_weight: float
    is_blemish: bool = False
    bgr_vis: tuple[int, int, int] = (200, 200, 200)


@dataclass(frozen=True)
class VegetableProfile:
    """Color and maturity profile for a single vegetable type."""

    name: str
    display_name: str
    prompts: tuple[str, ...]
    lab_unripe: tuple[float, float, float]
    lab_ripe: tuple[float, float, float]
    lab_ripe_targets: tuple[tuple[float, float, float], ...]
    lab_weight: float
    band_weight: float
    blemish_overripe_threshold: float
    stage_thresholds: dict[str, float]
    stage_labels: dict[str, str]
    color_bands: tuple[ColorBand, ...]

    def match_prompt(self, label: str) -> bool:
        """Return True if a detector label corresponds to this vegetable profile."""
        norm = label.strip().lower()
        if norm == self.name.lower():
            return True
        return any(p.lower() in norm or norm in p.lower() for p in self.prompts)


@dataclass(frozen=True)
class VegetableConfig:
    """Top-level collection of vegetable profiles."""

    default_vegetable: str
    profiles: dict[str, VegetableProfile] = field(default_factory=dict)

    def get(self, name: str | None = None) -> VegetableProfile:
        """Retrieve a vegetable profile by name or return the default profile."""
        key = (name or self.default_vegetable).strip().lower()
        if key in self.profiles:
            return self.profiles[key]
        for profile in self.profiles.values():
            if profile.match_prompt(key):
                return profile
        available = ", ".join(sorted(self.profiles.keys()))
        raise KeyError(f"Unknown vegetable profile '{key}'. Available: {available}")

    def resolve_for_label(self, label: str, fallback: str | None = None) -> VegetableProfile:
        """Resolve the matching profile for a detected class label."""
        for profile in self.profiles.values():
            if profile.match_prompt(label):
                return profile
        return self.get(fallback)


def _parse_color_band(name: str, raw: dict[str, Any]) -> ColorBand:
    h_ranges = tuple((int(pair[0]), int(pair[1])) for pair in raw["h_ranges"])
    s_range = (int(raw["s_range"][0]), int(raw["s_range"][1]))
    v_range = (int(raw["v_range"][0]), int(raw["v_range"][1]))
    bgr = raw.get("bgr_vis", [200, 200, 200])
    return ColorBand(
        name=name,
        h_ranges=h_ranges,
        s_range=s_range,
        v_range=v_range,
        maturity_weight=float(raw["maturity_weight"]),
        is_blemish=bool(raw.get("is_blemish", False)),
        bgr_vis=(int(bgr[0]), int(bgr[1]), int(bgr[2])),
    )


def _parse_profile(name: str, raw: dict[str, Any]) -> VegetableProfile:
    bands = tuple(
        _parse_color_band(band_name, band_cfg)
        for band_name, band_cfg in raw["color_bands"].items()
    )
    lab_ripe = tuple(float(x) for x in raw["lab_ripe"])
    raw_targets = raw.get("lab_ripe_targets")
    if raw_targets:
        lab_ripe_targets = tuple(tuple(float(x) for x in t) for t in raw_targets)
    else:
        lab_ripe_targets = (lab_ripe,)  # type: ignore[assignment]
    return VegetableProfile(
        name=name.lower(),
        display_name=str(raw.get("display_name", name.title())),
        prompts=tuple(str(p) for p in raw.get("prompts", [name])),
        lab_unripe=tuple(float(x) for x in raw["lab_unripe"]),  # type: ignore[arg-type]
        lab_ripe=lab_ripe,  # type: ignore[arg-type]
        lab_ripe_targets=lab_ripe_targets,  # type: ignore[arg-type]
        lab_weight=float(raw.get("lab_weight", 0.35)),
        band_weight=float(raw.get("band_weight", 0.65)),
        blemish_overripe_threshold=float(raw.get("blemish_overripe_threshold", 0.22)),
        stage_thresholds={k: float(v) for k, v in raw["stage_thresholds"].items()},
        stage_labels={k: str(v) for k, v in raw.get("stage_labels", {}).items()},
        color_bands=bands,
    )


def load_vegetable_config(path: str | Path | None = None) -> VegetableConfig:
    """Load vegetable maturity profiles from a YAML file."""
    cfg_path = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    if not cfg_path.exists():
        raise FileNotFoundError(f"Vegetable config file not found: {cfg_path}")

    with cfg_path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f)

    profiles = {
        name.lower(): _parse_profile(name, raw_profile)
        for name, raw_profile in data["vegetables"].items()
    }
    default_veg = str(data.get("default_vegetable", next(iter(profiles)))).lower()
    return VegetableConfig(default_vegetable=default_veg, profiles=profiles)
