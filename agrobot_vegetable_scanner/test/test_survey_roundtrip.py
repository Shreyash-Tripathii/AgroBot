"""Robot -> PC -> robot: survey_push.sh (local mode) and process_survey.py's pick / push-back."""
import importlib.util
import os
import subprocess
import time
from pathlib import Path

import yaml

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
spec = importlib.util.spec_from_file_location("process_survey", SCRIPTS / "process_survey.py")
ps = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ps)


def fake_mapping_run(maps: Path, name: str) -> None:
    (maps / f"{name}_3d" / "bag").mkdir(parents=True)
    (maps / f"{name}_3d" / "bag" / "metadata.yaml").write_text("x")
    (maps / f"{name}_3d" / "survey_info.yaml").write_text(f"map: {name}\n")
    (maps / f"{name}.pgm").write_bytes(b"P5")
    (maps / f"{name}.yaml").write_text("image: x.pgm\n")


def test_push_pick_and_send_back(tmp_path):
    maps, surveys = tmp_path / "robot_maps", tmp_path / "pc_surveys"
    for name in ("map_20261210_101010", "map_20261209_235959"):
        fake_mapping_run(maps, name)
        env = dict(os.environ, AGROBOT_PC="local", AGROBOT_PC_SURVEYS=str(surveys))
        r = subprocess.run([str(SCRIPTS / "survey_push.sh"), str(maps), name], env=env, timeout=60)
        assert r.returncode == 0, (maps / f"{name}_3d" / "push.log").read_text()
    os.utime(surveys / "map_20261209_235959_3d", (time.time() + 99, time.time() + 99))   # newer mtime, older name
    assert (surveys / "map_20261210_101010.yaml").is_file() and (surveys / "map_20261210_101010_3d" / "bag").is_dir()
    info = yaml.safe_load((surveys / "map_20261210_101010_3d" / "survey_info.yaml").read_text())
    assert info["robot"] == "local" and info["robot_maps_dir"] == str(maps)

    newest = ps.pick_survey(str(surveys))
    assert newest.endswith("map_20261210_101010_3d")                     # by the time in the name
    (Path(newest) / "voxels.npz").write_bytes(b"npz")
    (Path(newest) / "build_report.json").write_text("{}")
    sent = ps.push_back(newest, "local", info["robot_maps_dir"])
    assert sorted(sent) == ["build_report.json", "voxels.npz"]
    assert (maps / "map_20261210_101010_3d" / "voxels.npz").read_bytes() == b"npz"


def test_push_without_a_pc_does_nothing(tmp_path):
    fake_mapping_run(tmp_path, "m")
    env = {k: v for k, v in os.environ.items() if not k.startswith("AGROBOT_PC")}
    env["AGROBOT_PC"] = ""
    r = subprocess.run([str(SCRIPTS / "survey_push.sh"), str(tmp_path), "m"], env=env, timeout=30)
    assert r.returncode == 0 and "not pushed" in (tmp_path / "m_3d" / "push.log").read_text()
