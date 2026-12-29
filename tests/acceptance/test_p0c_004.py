"""P0C-004: Helicopter autorotation missions, flare recovery, RPM decay FAIL, and CLI reproducibility."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys

import pytest

from physics.aerodynamics.rotorcraft_vtol import run_helicopter_autorotation_mission

ROOT = Path(__file__).resolve().parents[2]


def test_p0c_004_autorotation_flare_rpm_guard_and_cli_match(tmp_path):
    ok = run_helicopter_autorotation_mission(flare_altitude_m=8.0, min_safe_rpm=950.0)
    assert ok["verdict"] == "INCONCLUSIVE"
    assert ok["telemetry"]["z"][-1] > 0
    assert ok["touchdown_sink_m_s"] is None
    assert ok["aircraft_family"] == "helicopter"

    rpm_fail = run_helicopter_autorotation_mission(initial_rpm=1100.0, min_safe_rpm=1080.0, flare_altitude_m=2.0)
    assert rpm_fail["verdict"] == "FAIL"

    in_p = tmp_path / "auto_in.json"
    out_p = tmp_path / "auto_out.json"
    in_p.write_text(json.dumps({"flare_altitude_m": 8.0, "min_safe_rpm": 950.0}), encoding="utf-8")
    subprocess.run([sys.executable, str(ROOT / "scripts/lab_project.py"), "autorotation-sim", str(in_p), str(out_p)], check=True, cwd=ROOT)
    cli_res = json.loads(out_p.read_text(encoding="utf-8"))
    assert cli_res["touchdown_sink_m_s"] is None
    assert cli_res["telemetry"] == ok["telemetry"]
    assert cli_res["verdict"] == ok["verdict"]


def test_autorotation_uses_assembly_and_signed_vertical_speed(tmp_path):
    spec = dict(mass_kg=3.409, rotor_radius_m=0.765, initial_rpm=1450,
                initial_vertical_speed_m_s=-2.1)
    source, output = tmp_path / "in.json", tmp_path / "out.json"
    source.write_text(json.dumps(spec), encoding="utf-8")
    subprocess.run([sys.executable, "scripts/lab_project.py", "autorotation-sim", source, output],
                   check=True, cwd=ROOT)
    result = json.loads(output.read_text(encoding="utf-8"))
    assert result["telemetry"]["rotor_rpm"][0] == 1450
    assert result["telemetry"]["sink_rate_m_s"][0] == 2.1
    expected = run_helicopter_autorotation_mission(**spec, flare_altitude_m=8)
    assert result["telemetry"] == expected["telemetry"]
    assert result["physical_validation_status"] == "UNVALIDATED"


def test_landing_outcomes_require_contact():
    landing = run_helicopter_autorotation_mission(initial_altitude_m=0.08, initial_vertical_speed_m_s=-2)
    assert landing["telemetry"]["z"][-1] == 0
    assert 0 < landing["touchdown_sink_m_s"] < 2.6
    assert landing["verdict"] == "NO_MODELED_LIMIT_BREACHED"
    hard = run_helicopter_autorotation_mission(flare_altitude_m=8, duration_s=24)
    assert hard["touchdown_sink_m_s"] == pytest.approx(3.193, abs=0.001)
    assert hard["verdict"] == "FAIL"


@pytest.mark.parametrize("duration", [0.1, 0.01, 0.075])
def test_autorotation_timeout_is_not_a_zero_sink_landing(duration):
    result = run_helicopter_autorotation_mission(duration_s=duration)
    assert result["telemetry"]["t"][-1] == pytest.approx(duration)
    assert result["telemetry"]["z"][-1] > 0
    assert result["verdict"] == "INCONCLUSIVE"
    assert result["touchdown_sink_m_s"] is None
