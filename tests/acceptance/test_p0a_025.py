"""P0A-025: Numerical fidelity recording, interactive-vs-offline agreement, and resource/budget refusal."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys

import pytest

from aeroforge_schemas.project import import_legacy_project
from physics.scenarios.desktop_runner import run_authoritative_desktop_simulation
from physics.scenarios.mission_authoring import author_mission

ROOT = Path(__file__).resolve().parents[2]
LEGACY_DESIGN = ROOT / "data" / "designs" / "quad_mn3508_6s.json"


def _sample_project():
    raw = json.loads(LEGACY_DESIGN.read_text(encoding="utf-8"))
    proj = import_legacy_project(raw)
    return author_mission(
        proj,
        {
            "controller_dt_s": 0.005,
            "seed": 99,
            "phases": [
                {"phase": "takeoff", "duration_s": 0.3, "target_altitude_m": 2.5},
                {"phase": "hover", "duration_s": 0.2, "target_altitude_m": 2.5},
            ],
        },
    )


def test_interactive_cli_and_offline_integration_agree_within_tolerance(tmp_path):
    proj = _sample_project()
    offline = run_authoritative_desktop_simulation(proj)
    fid = offline["execution_fidelity"]
    assert fid["requested_dt_s"] == pytest.approx(0.005)
    assert fid["effective_dt_s"] == pytest.approx(0.005)
    assert fid["step_count"] == 100
    assert fid["solver_rate_hz"] == pytest.approx(200.0)
    assert fid["numerical_error_estimate"] >= 0.0
    assert fid["quaternion_max_norm_drift"] < 1e-6
    assert fid["budget_within_limit"] is True

    in_path = tmp_path / "req.json"
    out_path = tmp_path / "res.json"
    in_path.write_text(json.dumps({"project": proj.model_dump(mode="json")}), encoding="utf-8")
    subprocess.run(
        [sys.executable, str(ROOT / "scripts/lab_project.py"), "simulate", str(in_path), str(out_path)],
        check=True,
        cwd=ROOT,
    )
    interactive = json.loads(out_path.read_text(encoding="utf-8"))
    assert interactive["result"]["telemetry"]["z"] == pytest.approx(offline["result"]["telemetry"]["z"], abs=1e-12)
    assert interactive["result"]["telemetry"]["v_bus_v"] == pytest.approx(offline["result"]["telemetry"]["v_bus_v"], abs=1e-12)
    assert interactive["project_sha256"] == offline["project_sha256"]


def test_budget_refusal_preserves_project_without_corruption():
    proj = _sample_project()
    before_sha = proj.fingerprint()
    with pytest.raises(ValueError, match="step_budget_exceeded"):
        run_authoritative_desktop_simulation(proj, dt_s=0.0001, step_budget=100)
    assert proj.fingerprint() == before_sha


@pytest.mark.parametrize(
    ("duration", "period", "expected_times", "fine_steps"),
    [
        (0.021, 0.010, [0.0, 0.010, 0.020, 0.021], 5),
        (0.025, 0.010, [0.0, 0.010, 0.020, 0.025], 5),
        (0.0200000001, 0.010, [0.0, 0.010, 0.020, 0.0200000001], 5),
        (0.007, 0.010, [0.0, 0.007], 2),
        (0.030, 0.010, [0.0, 0.010, 0.020, 0.030], 6),
    ],
)
def test_rk4_clock_and_bus_sag_use_elapsed_time_at_partial_endpoint(duration, period, expected_times, fine_steps):
    project = _sample_project()
    project.experiment.parameters["mission"]["phases"] = [
        {"phase": "hover", "duration_s": duration, "target_altitude_m": 2.0}
    ]
    run = run_authoritative_desktop_simulation(project, dt_s=period, verify_temporal_refinement=True)
    assert not run["result"]["aborted"]
    trace = run["result"]["telemetry"]
    assert trace["t"] == expected_times
    for i, start_s in enumerate(expected_times[:-1], 1):
        expected_voltage = 25.2 - 0.05 * 1.4 * sum(trace["motor_thrusts_n"][i]) - 0.015 * start_s
        assert trace["v_bus_v"][i] == pytest.approx(expected_voltage, abs=1e-12, rel=0)
    fidelity = run["execution_fidelity"]
    steps = len(expected_times) - 1
    assert fidelity["step_count"] == steps
    assert fidelity["effective_dt_s"] == pytest.approx(duration / steps)
    assert fidelity["solver_rate_hz"] == round(steps / duration, 3)
    assert fidelity["last_step_dt_s"] == pytest.approx(duration - expected_times[-2])
    diagnostic = run["multi_axis_evidence"]["refinement_diagnostics"]
    assert diagnostic["coarse_effective_dt_s"] == pytest.approx(duration / steps)
    assert diagnostic["fine_effective_dt_s"] == pytest.approx(duration / fine_steps)
    assert diagnostic["effective_dt_ratio"] == pytest.approx(fine_steps / steps)
    if fine_steps != 2 * steps:
        assert diagnostic["endpoint_position_richardson_est_m"] is None
        assert diagnostic["endpoint_position_diagnostic_ok"] is None
        assert diagnostic["endpoint_position_diff_m"] >= 0.0
    assert run["multi_axis_evidence"]["whole_trajectory_temporal_verified"] is False


def test_rk4_cancel_before_first_step_has_no_fictitious_solver_rate_or_error():
    run = run_authoritative_desktop_simulation(_sample_project(), cancel_check=lambda: True)
    assert run["result"]["telemetry"]["t"] == [0.0]
    assert run["multi_axis_evidence"]["abort_kind"] == "cancelled"
    assert run["multi_axis_evidence"]["local_rk4_step_doubling_error_m"] is None
    assert run["multi_axis_evidence"]["local_diagnostic_passed"] is False
    assert run["execution_fidelity"]["step_count"] == 0
    assert run["execution_fidelity"]["solver_rate_hz"] == 0.0
    assert run["execution_fidelity"]["last_step_dt_s"] == 0.0


def test_desktop_fidelity_panel_wiring():
    gd = (ROOT / "apps/desktop/main.gd").read_text(encoding="utf-8")
    for token in ('"Fidelity / Budgets"', "_open_fidelity_dialog", "execution_fidelity"):
        assert token in gd, token
