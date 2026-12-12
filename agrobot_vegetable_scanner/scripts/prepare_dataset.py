#!/usr/bin/env python3
"""Dataset scaffolding and color-based maturity auto-labeling utilities."""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import yaml

from veg_maturity.color_maturity import MaturityAnalyzer
from veg_maturity.config import load_vegetable_config

MATURITY_STAGES = ["unripe", "turning", "ripe", "overripe"]


def scaffold_dataset(root: Path, vegetable: str = "capsicum", mode: str = "single") -> None:
    """Create a standard YOLO dataset directory layout and data.yaml."""
    for split in ("train", "val"):
        (root / "images" / split).mkdir(parents=True, exist_ok=True)
        (root / "labels" / split).mkdir(parents=True, exist_ok=True)

    if mode == "single":
        names = {0: vegetable}
    elif mode == "maturity":
        names = {idx: f"{vegetable}_{stage}" for idx, stage in enumerate(MATURITY_STAGES)}
    else:
        raise ValueError(f"Unsupported mode '{mode}'. Use 'single' or 'maturity'.")

    data_yaml = {
        "path": str(root.resolve()),
        "train": "images/train",
        "val": "images/val",
        "names": names,
    }
    yaml_path = root / "data.yaml"
    with yaml_path.open("w", encoding="utf-8") as f:
        yaml.safe_dump(data_yaml, f, sort_keys=False)
    print(f"Scaffolded YOLO dataset at {root} ({mode} mode) -> {yaml_path}")


def auto_label_maturity(
    dataset_root: Path,
    out_root: Path,
    vegetable: str = "capsicum",
    config_path: str | None = None,
) -> None:
    """Convert single-class YOLO bbox labels into 4-class maturity labels using HSV/Lab analysis."""
    cfg = load_vegetable_config(config_path)
    profile = cfg.get(vegetable)
    analyzer = MaturityAnalyzer(use_grabcut=True)
    stage_to_id = {stage: idx for idx, stage in enumerate(MATURITY_STAGES)}

    scaffold_dataset(out_root, vegetable=vegetable, mode="maturity")

    converted = 0
    for split in ("train", "val"):
        img_dir = dataset_root / "images" / split
        lbl_dir = dataset_root / "labels" / split
        if not img_dir.exists() or not lbl_dir.exists():
            continue

        for lbl_file in sorted(lbl_dir.glob("*.txt")):
            img_file = next(
                (p for p in img_dir.glob(f"{lbl_file.stem}.*") if p.suffix.lower() in {".jpg", ".jpeg", ".png", ".webp"}),
                None,
            )
            if img_file is None:
                continue
            img = cv2.imread(str(img_file))
            if img is None:
                continue
            h, w = img.shape[:2]

            new_lines: list[str] = []
            for line in lbl_file.read_text(encoding="utf-8").splitlines():
                parts = line.strip().split()
                if len(parts) < 5:
                    continue
                _, cx, cy, bw, bh = map(float, parts[:5])
                x1 = int((cx - bw / 2.0) * w)
                y1 = int((cy - bh / 2.0) * h)
                x2 = int((cx + bw / 2.0) * w)
                y2 = int((cy + bh / 2.0) * h)

                result = analyzer.analyze(img, (x1, y1, x2, y2), profile)
                new_cls = stage_to_id[result.maturity_stage]
                new_lines.append(f"{new_cls} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}")

            (out_root / "labels" / split / lbl_file.name).write_text(
                "\n".join(new_lines) + ("\n" if new_lines else ""),
                encoding="utf-8",
            )
            target_img = out_root / "images" / split / img_file.name
            if not target_img.exists():
                target_img.write_bytes(img_file.read_bytes())
            converted += 1

    print(f"Auto-labeled {converted} images with maturity classes into {out_root}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Dataset preparation helpers for veg-maturity.")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_scaf = sub.add_parser("scaffold", help="Create empty YOLO dataset structure + data.yaml.")
    p_scaf.add_argument("--root", required=True, type=Path)
    p_scaf.add_argument("--vegetable", default="capsicum")
    p_scaf.add_argument("--mode", default="single", choices=["single", "maturity"])

    p_auto = sub.add_parser("auto-label-maturity", help="Assign maturity class IDs to single-class YOLO boxes.")
    p_auto.add_argument("--src", required=True, type=Path)
    p_auto.add_argument("--dst", required=True, type=Path)
    p_auto.add_argument("--vegetable", default="capsicum")
    p_auto.add_argument("--config", default=None)

    args = parser.parse_args()
    if args.cmd == "scaffold":
        scaffold_dataset(args.root, args.vegetable, args.mode)
    elif args.cmd == "auto-label-maturity":
        auto_label_maturity(args.src, args.dst, args.vegetable, args.config)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
