"""Tests for DARPA X-65 Active Flow Control, Universal Invention Composer, K-Factor Sheet Flat Unfold & Offline Installers."""

from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

from desktop_worker.windows_packaging import stage_standalone_package, verify_staged_package_integrity
from geometry.freeform_cad import unfold_sheet_metal_flat_pattern
from physics.aerodynamics.active_flow_control import evaluate_active_flow_control
from physics.dynamics.universal_inventor import synthesize_and_test_invention

REPO_ROOT = Path(__file__).resolve().parents[2]


def test_x65_active_flow_control_and_backup_flap_safety() -> None:
    afc = evaluate_active_flow_control(
        {"airspeed_m_s": 145.0, "n_slots": 14, "bleed_mass_flow_kg_s": 0.65, "backup_flaps_locked": True}
    )
    assert afc["momentum_coeff_c_mu"] > 0.0
    assert afc["delta_cl_afc"] > 0.08
    assert afc["cm_pitch_authority"] < -0.03
    assert afc["cl_roll_authority"] > 0.025
    assert afc["flapless_rcs_delta_dbsm"] == -6.8
    assert afc["thrust_penalty_pct"] > 0.0
    assert afc["control_authority_ok"] is True

    approach = evaluate_active_flow_control(
        {"airspeed_m_s": 75.0, "n_slots": 14, "bleed_mass_flow_kg_s": 0.65, "backup_flaps_locked": True}
    )
    assert approach["delta_cl_afc"] > 0.16

    off = evaluate_active_flow_control({"bleed_mass_flow_kg_s": 0.0, "backup_flaps_locked": True})
    assert off["momentum_coeff_c_mu"] == off["thrust_penalty_pct"] == 0.0
    assert off["flapless_rcs_delta_dbsm"] == off["wing_mass_saving_pct"] == off["hinge_drag_delta_cd0"] == 0.0
    assert off["control_authority_ok"] is False

    failed_locked = evaluate_active_flow_control({"simulate_afc_failure": True, "backup_flaps_locked": True})
    assert failed_locked["momentum_coeff_c_mu"] == 0.0
    assert failed_locked["control_authority_ok"] is False

    failed_backup_unlocked = evaluate_active_flow_control({"simulate_afc_failure": True, "backup_flaps_locked": False})
    assert failed_backup_unlocked["control_authority_ok"] is True


def test_universal_inventor_presets_and_custom_concept() -> None:
    x65 = synthesize_and_test_invention({"preset": "x65_flapless_crane", "duration_s": 1.5})
    assert x65["trim_feasible"] is True
    assert x65["invention_flyable"] is True
    assert x65["control_rank_attitude_vert"] >= 3

    vtol = synthesize_and_test_invention({"preset": "hybrid_quad_afc_vtol", "duration_s": 1.5})
    assert vtol["trim_feasible"] is True
    assert vtol["invention_flyable"] is True
    assert vtol["control_rank_6dof"] >= 5

    # Arbitrary user-invented biplane-canard with mixed electric thrusters + Coanda slots
    custom = synthesize_and_test_invention(
        {
            "name": "User_Tandem_Coanda_Invention",
            "fuselage_mass_kg": 1.5,
            "payload_mass_kg": 0.8,
            "airspeed_m_s": 24.0,
            "surfaces": [
                {"id": "canard", "pos_m": [0.55, 0.0, 0.05], "area_m2": 0.14, "span_m": 0.8, "mass_kg": 0.25},
                {"id": "main_wing", "pos_m": [-0.15, 0.0, 0.0], "area_m2": 0.55, "span_m": 2.0, "mass_kg": 1.1},
            ],
            "effectors": [
                {"id": "canard_slot", "kind": "afc_fluidic_slot", "pos_m": [0.55, 0.0, 0.05], "force_dir": [0.0, 0.0, 1.0], "max_force_n": 18.0},
                {"id": "roll_port", "kind": "afc_fluidic_slot", "pos_m": [-0.15, 0.85, 0.0], "force_dir": [0.0, 0.0, 1.0], "max_force_n": 20.0},
                {"id": "roll_stbd", "kind": "afc_fluidic_slot", "pos_m": [-0.15, -0.85, 0.0], "force_dir": [0.0, 0.0, 1.0], "max_force_n": 20.0},
                {"id": "twin_jet_l", "kind": "jet_engine", "pos_m": [-0.45, 0.35, 0.0], "force_dir": [1.0, 0.0, 0.0], "max_force_n": 35.0, "min_force_n": 0.0},
                {"id": "twin_jet_r", "kind": "jet_engine", "pos_m": [-0.45, -0.35, 0.0], "force_dir": [1.0, 0.0, 0.0], "max_force_n": 35.0, "min_force_n": 0.0},
            ],
            "duration_s": 1.5,
        }
    )
    assert custom["trim_feasible"] is True
    assert custom["invention_flyable"] is True
    assert custom["total_mass_kg"] > 3.5


def test_sheet_metal_k_factor_flat_unfold_and_installers(tmp_path: Path) -> None:
    dxf_path = tmp_path / "flat_bracket.dxf"
    res = unfold_sheet_metal_flat_pattern(
        {"thickness_m": 0.002, "inner_radius_m": 0.002, "k_factor": 0.44, "bend_angle_deg": 90.0, "base_length_m": 0.10, "flange_lengths_m": [0.03, 0.03]},
        output_dxf=dxf_path,
    )
    # Exact analytical 90-deg Bend Allowance: pi/2 * (2 + 0.44 * 2) = 4.5239 mm
    assert math.isclose(res["bend_allowance_mm"], 4.5239, rel_tol=1e-3)
    assert dxf_path.is_file() and dxf_path.stat().st_size > 500
    assert "BEND_LINES" in dxf_path.read_text(encoding="utf-8")

    stage = tmp_path / "pkg"
    stage_standalone_package(stage, repo_root=REPO_ROOT)
    assert (stage / "install_windows.ps1").is_file()
    assert (stage / "install_linux.sh").is_file()
    assert verify_staged_package_integrity(stage)["integrity_ok"] is True


def test_cli_x65_inventor_sheet_roundtrips(tmp_path: Path) -> None:
    for cmd, payload, key in [
        ("afc-x65-solve", {"airspeed_m_s": 145.0, "n_slots": 14}, "momentum_coeff_c_mu"),
        ("invent-vehicle-sim", {"preset": "hybrid_quad_afc_vtol", "duration_s": 1.2}, "invention_flyable"),
        ("sheet-flat-pattern", {"k_factor": 0.44, "output_dxf": str(tmp_path / "cli_flat.dxf")}, "bend_allowance_mm"),
    ]:
        in_p = tmp_path / f"{cmd}.json"
        out_p = tmp_path / f"{cmd}.out.json"
        in_p.write_text(json.dumps(payload), encoding="utf-8")
        proc = subprocess.run(
            [sys.executable, str(REPO_ROOT / "scripts" / "lab_project.py"), cmd, str(in_p), str(out_p)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 0, proc.stderr
        data = json.loads(out_p.read_text(encoding="utf-8"))
        assert key in data
    assert (tmp_path / "cli_flat.dxf").is_file()
