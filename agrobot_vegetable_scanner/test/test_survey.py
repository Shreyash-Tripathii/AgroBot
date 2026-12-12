import os

from agrobot_vegetable_scanner.voxel import survey


def test_latest_survey_and_banner(tmp_path, monkeypatch, capsys):
    maps = tmp_path / "maps"
    for name, need in (("a_3d", "bag"), ("b_3d", "bag"), ("c_3d", "voxels.npz")):
        (maps / name / need).parent.mkdir(parents=True)
        (maps / name / need).mkdir() if need == "bag" else (maps / name / need).write_text("x")
    os.utime(maps / "a_3d", (1, 1))
    os.utime(maps / "b_3d", (9, 9))
    monkeypatch.setattr(survey, "maps_dirs", lambda: [str(maps)])
    assert survey.latest_survey() == str(maps / "b_3d")
    assert survey.latest_survey("voxels.npz") == str(maps / "c_3d")
    assert survey.survey_dir("/m/map_1.yaml") == "/m/map_1_3d"
    survey.red_banner(["NO VOXEL LAYER FOUND"])
    assert "NO VOXEL LAYER FOUND" in capsys.readouterr().err
