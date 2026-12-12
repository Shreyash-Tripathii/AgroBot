"""survey_push.sh deletes the robot's recording only after the copy to the PC succeeded."""
import os
import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parent.parent / "scripts" / "survey_push.sh"


@pytest.mark.parametrize("rsync_exit, recording_kept", [(0, False), (23, True)])
def test_the_recording_goes_only_after_a_successful_copy(tmp_path, rsync_exit, recording_kept):
    stubs = tmp_path / "bin"                    # a PC that answers ssh, and an rsync that succeeds or fails
    stubs.mkdir()
    for name, code in (("ssh", 0), ("rsync", rsync_exit)):
        (stubs / name).write_text(f"#!/bin/sh\nexit {code}\n")
        (stubs / name).chmod(0o755)
    survey = tmp_path / "m_3d"
    (survey / "bag").mkdir(parents=True)
    (survey / "bag" / "metadata.yaml").write_text("x")
    (tmp_path / "m.yaml").write_text("x")
    (tmp_path / "m.pgm").write_text("x")
    env = dict(os.environ, AGROBOT_PC="user@pc.invalid", PATH=f"{stubs}:{os.environ['PATH']}")
    r = subprocess.run([str(SCRIPT), str(tmp_path), "m"], env=env, timeout=60)
    assert r.returncode == rsync_exit
    assert (survey / "bag").exists() == recording_kept
    assert (tmp_path / "m.yaml").exists() and (tmp_path / "m.pgm").exists() and (survey / "survey_info.yaml").exists()
