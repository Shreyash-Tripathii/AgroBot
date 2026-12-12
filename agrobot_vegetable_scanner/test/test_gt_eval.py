"""The ground-truth scorer: a perfect map scores perfectly, a shifted / partial map scores worse."""
import numpy as np

from agrobot_vegetable_scanner.voxel.gt_eval import evaluate, load_gt, rot_rpy, sample_solid

SOLIDS = {"solids": [
    {"kind": "box", "pos": [1.0, 0.6, 0.1], "rpy": [0, 0, 0], "size": [1.0, 0.3, 0.2], "group": "bed"},
    {"kind": "cylinder", "pos": [1.0, 0.6, 0.3], "rpy": [0, 0, 0], "size": [0.01, 0.2], "group": "stem"},
    {"kind": "ellipsoid", "pos": [1.0, 0.46, 0.25], "rpy": [0, 0, 0], "size": [0.03, 0.03, 0.04], "group": "capsicum"},
    {"kind": "box", "pos": [1.0, 0.0, -0.01], "rpy": [0, 0, 0], "size": [3.0, 3.0, 0.02], "group": "ground"}]}


def gt(tmp_path):
    import yaml
    p = tmp_path / "gt.yaml"
    p.write_text(yaml.safe_dump(SOLIDS))
    return load_gt(str(p), spacing=0.01)


def test_samples_lie_on_the_surface_with_outward_normals():
    p, n = sample_solid(SOLIDS["solids"][2])
    q = (p - [1.0, 0.46, 0.25]) / [0.03, 0.03, 0.04]
    assert np.allclose(np.linalg.norm(q, axis=1), 1.0, atol=1e-6)
    assert (np.einsum("ij,ij->i", p - [1.0, 0.46, 0.25], n) > 0).all()
    assert np.allclose(rot_rpy(0, 0, np.pi / 2) @ [1, 0, 0], [0, 1, 0], atol=1e-9)


def test_perfect_map_scores_perfectly_and_a_shifted_one_does_not(tmp_path):
    pts, nrm, grp = gt(tmp_path)
    lo, hi = np.array([0.0, -1.0, -0.05]), np.array([2.0, 1.0, 0.6])
    pts_in = pts[((pts >= lo) & (pts <= hi)).all(axis=1)]            # a real map only exists inside its grid
    vox = np.unique(np.floor((pts_in - lo) / 0.02).astype(int), axis=0)
    centres = lo + (vox + 0.5) * 0.02
    r = evaluate(centres, pts, nrm, grp, 0.02, lo, hi)
    assert r["precision_3cm"] > 0.99 and r["completeness_5cm"] > 0.99 and r["accuracy_mean_cm"] < 1.5
    bad = evaluate(centres + [0.0, 0.0, 0.10], pts, nrm, grp, 0.02, lo, hi)      # 10 cm too high (the soil dominates)
    assert bad["precision_5cm"] < 0.5 and bad["completeness_5cm"] < r["completeness_5cm"] - 0.3
    half = evaluate(centres[centres[:, 0] < 1.0], pts, nrm, grp, 0.02, lo, hi)
    assert 0.3 < half["completeness_5cm"] < 0.7 and half["precision_5cm"] > 0.99
