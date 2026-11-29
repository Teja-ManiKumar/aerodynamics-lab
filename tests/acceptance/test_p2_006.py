"""P2-006 Acceptance Tests: CLI `phase2-eval` Worker & Native C++20 Human-Scale CAD/Physics Wiring."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_p2_006_cli_phase2_eval_end_to_end(tmp_path: Path) -> None:
    in_path = tmp_path / "in.json"
    out_path = tmp_path / "out.json"
    in_path.write_text("{}", encoding="utf-8")
    subprocess.run(
        [sys.executable, str(ROOT / "scripts" / "lab_project.py"), "phase2-eval", str(in_path), str(out_path)],
        cwd=str(ROOT),
        capture_output=True,
        text=True,
        check=True,
    )
    payload = json.loads(out_path.read_text(encoding="utf-8"))
    assert payload["phase"] == 2
    assert payload["policy_role"] == "DEVELOPMENT"
    assert payload["badge"] == "UNVALIDATED_HUMAN_SCALE"
    assert payload["crewed_flight_authorized"] is False
    assert payload["physical_acceptance_granted"] is False
    assert payload["evtol_eval"]["all_modeled_gates_ok"] is True
    assert payload["daedalus_hpa_eval"]["human_power_feasible"] is True
    assert payload["bio_human_hover_eval"]["human_power_feasible"] is False


def test_p2_006_native_workbench_has_human_scale_controls_and_solver() -> None:
    panels = (ROOT / "apps" / "native" / "src" / "menus_and_panels.cpp").read_text(encoding="utf-8")
    builder = (ROOT / "apps" / "native" / "src" / "cad_mesh_builder.cpp").read_text(encoding="utf-8")
    header = (ROOT / "packages" / "engineering-core" / "include" / "lab" / "human_scale.hpp").read_text(
        encoding="utf-8"
    )
    assert "VehicleFamily::HumanScale" in panels
    assert "Human Scale" in panels
    assert "BRS Sink:" in panels
    assert "Eiband Seat Impact:" in panels
    assert "lab::evaluate_human_scale_flight" in builder
    assert "evaluate_human_scale_flight" in header
