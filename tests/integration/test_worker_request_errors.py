"""Malformed local command requests must reach the normal worker error channel."""

import json
from pathlib import Path
import subprocess
import sys

import pytest


@pytest.mark.parametrize(("command", "invalid", "expected"), [
    ("create", "[]", "JSON object"),
    ("author-ground", "{}", "project"),
    ("compare-source", "{}", "frozen_run"),
    ("autorotation-sim", '{"mass_kg": true}', "mass_kg"),
    ("vtol-transition", '{"ambient_temp_c": "25"}', "ambient_temp_c"),
    ("adverse-weather", '{"oat_c": -3, "lwc_g_m3": false, "exposure_s": 60}', "lwc_g_m3"),
    ("verify-release-bundle", "{}", "package_dir"),
    ("import-vsp3", "{}", "vsp3_path"),
])
def test_worker_error_receipt(tmp_path: Path, command: str, invalid: str, expected: str) -> None:
    worker = Path(__file__).resolve().parents[2] / "scripts" / "lab_project.py"
    request, output, error, done = (tmp_path / f"{key}.json" for key in ("request", "out", "err", "done"))
    request.write_text(invalid, encoding="utf-8")
    result = subprocess.run(
        [sys.executable, str(worker), command, str(request), str(output),
         "--error-output", str(error), "--completion-output", str(done)],
        capture_output=True, text=True, timeout=90,
    )
    assert result.returncode == 2, result.stderr
    assert "Traceback" not in result.stderr
    receipt = json.loads(error.read_text(encoding="utf-8"))
    assert receipt["status"] == "failed" and expected in receipt["error"]
    assert not done.exists() and not output.exists()
    assert request.read_text(encoding="utf-8") == invalid
