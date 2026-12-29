"""Tests for Multi-Surface 3D Prandtl-Glauert VLM, Iterative MTOW Sizing, 2D Riemann FVM CFD, and OpenFOAM/SU2 Export."""

from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

import pytest

from physics.aerodynamics.aero_sizing_cfd import (
    export_openfoam_su2_cfd_cases,
    run_conceptual_sizing_and_mission,
    solve_2d_euler_fvm_airfoil,
    solve_3d_vlm_and_trim,
)

REPO_ROOT = Path(__file__).resolve().parents[2]


def test_desktop_cfd_matches_exported_freestream(tmp_path: Path) -> None:
    spec = {"airspeed_m_s": 18.0, "altitude_m": 0.0, "alpha_deg": 5.5, "chord_m": 0.28}
    solved = solve_2d_euler_fvm_airfoil(spec)
    exported = export_openfoam_su2_cfd_cases(spec, tmp_path)
    assert solved["mach_inf"] == exported["mach"]
    with pytest.raises(ValueError, match="Mach"):
        solve_2d_euler_fvm_airfoil({**spec, "airspeed_m_s": 5.0})


def test_3d_vlm_stability_trim_and_prandtl_glauert() -> None:
    low_m = solve_3d_vlm_and_trim(
        {
            "wingspan_m": 2.0,
            "root_chord_m": 0.28,
            "tip_chord_m": 0.16,
            "sweep_deg": 10.0,
            "dihedral_deg": 4.0,
            "twist_tip_deg": -2.0,
            "tail_span_m": 0.68,
            "tail_chord_m": 0.14,
            "tail_arm_m": 0.90,
            "airspeed_m_s": 20.0,
            "altitude_m": 0.0,
            "mass_kg": 4.0,
            "x_cg_m": 0.06,
        }
    )
    assert low_m["CL_alpha_per_rad"] > 3.0
    assert low_m["Cm_alpha_per_rad"] < 0.0
    assert low_m["static_margin_pct"] > 0.0
    assert low_m["Cm_q_per_rad"] < 0.0
    assert low_m["Cl_p_per_rad"] < 0.0
    assert low_m["x_np_m"] > low_m["x_cg_m"]
    assert -15.0 <= low_m["alpha_trim_deg"] <= 20.0
    assert -30.0 <= low_m["elevator_trim_deg"] <= 30.0
    assert low_m["L_over_D_trim"] > 4.0

    high_m = solve_3d_vlm_and_trim(
        {
            "wingspan_m": 2.0,
            "root_chord_m": 0.28,
            "tip_chord_m": 0.16,
            "sweep_deg": 10.0,
            "dihedral_deg": 4.0,
            "twist_tip_deg": -2.0,
            "tail_span_m": 0.68,
            "tail_chord_m": 0.14,
            "tail_arm_m": 0.90,
            "airspeed_m_s": 221.0,
            "altitude_m": 0.0,
            "mass_kg": 4.0,
            "x_cg_m": 0.06,
        }
    )
    assert high_m["beta_pg"] < 0.80
    assert high_m["CL_alpha_per_rad"] > low_m["CL_alpha_per_rad"]


def test_iterative_mtow_conceptual_sizing_electric_and_turbine() -> None:
    elec = run_conceptual_sizing_and_mission(
        {
            "propulsion_type": "electric",
            "payload_mass_kg": 2.5,
            "cruise_range_km": 60.0,
            "loiter_min": 20.0,
            "cruise_speed_m_s": 25.0,
            "stall_speed_req_m_s": 12.0,
            "climb_roc_m_s": 4.5,
            "turn_load_factor_n": 2.0,
            "takeoff_dist_req_m": 55.0,
        }
    )
    assert elec["converged"] is True
    assert elec["mtow_kg"] > elec["empty_weight_kg"] + elec["energy_or_fuel_mass_kg"]
    assert math.isclose(
        elec["mtow_kg"],
        elec["empty_weight_kg"] + elec["energy_or_fuel_mass_kg"] + elec["payload_mass_kg"],
        rel_tol=0.02,
        abs_tol=0.1,
    )
    assert all(v > 0.0 for v in elec["constraints_tw"].values())
    ranges = [pt["range_km"] for pt in elec["payload_range_km"]]
    assert ranges[0] < ranges[1] < ranges[2]

    turb = run_conceptual_sizing_and_mission(
        {
            "propulsion_type": "turbine",
            "payload_mass_kg": 15.0,
            "cruise_range_km": 400.0,
            "loiter_min": 30.0,
            "cruise_speed_m_s": 75.0,
            "stall_speed_req_m_s": 24.0,
            "tsfc_1_hr": 0.65,
        }
    )
    assert turb["converged"] is True
    assert turb["mtow_kg"] > 20.0
    assert turb["energy_or_fuel_mass_kg"] > 0.0
    assert turb["ws_max_stall_n_m2"] > 0.0


@pytest.mark.parametrize("mach,expect_shock", [(0.45, False), (0.82, True), (1.40, True)])
def test_2d_euler_rusanov_fvm_across_regimes(mach: float, expect_shock: bool) -> None:
    res = solve_2d_euler_fvm_airfoil(
        {
            "mach": mach,
            "alpha_deg": 3.5,
            "thickness_frac": 0.12,
            "camber_frac": 0.02,
            "altitude_m": 3000.0,
            "chord_m": 0.35,
            "nx": 36,
            "ny": 18,
            "n_steps": 75,
        }
    )
    assert math.isfinite(res["residual_final"])
    assert all(math.isfinite(v) for v in res["residual_history_head_tail"])
    assert res["y_plus_1_first_cell_mm"] > 0.0
    assert res["cd_viscous_plus_wave"] > 0.0
    if expect_shock:
        assert res["max_local_mach"] >= 1.02
        assert res["shock_detected"] is True
    else:
        assert res["max_local_mach"] < 1.02
        assert res["shock_detected"] is False


def test_openfoam_and_su2_case_exporters(tmp_path: Path) -> None:
    incomp_dir = tmp_path / "incomp"
    out_incomp = export_openfoam_su2_cfd_cases(
        {"name": "IncompWing", "airspeed_m_s": 35.0, "alpha_deg": 4.0, "chord_m": 0.30},
        incomp_dir,
    )
    assert out_incomp["openfoam_solver"] == "simpleFoam"
    assert (incomp_dir / "openfoam" / "system" / "controlDict").exists()
    assert (incomp_dir / "openfoam" / "system" / "snappyHexMeshDict").exists()
    assert "kOmegaSST" in (incomp_dir / "openfoam" / "constant" / "turbulenceProperties").read_text(encoding="utf-8")
    for field in ("U", "k", "omega", "nut"):
        assert (incomp_dir / "openfoam" / "0" / field).exists()
    assert (incomp_dir / "su2" / "aerolab_rans.cfg").exists()
    su2_mesh_txt = (incomp_dir / "su2" / "domain.su2").read_text(encoding="utf-8")
    assert out_incomp["su2_mesh_points"] > 200 and out_incomp["su2_mesh_elements"] > 400
    assert "MARKER_TAG= airfoil\nMARKER_ELEMS= 36" in su2_mesh_txt

    comp_dir = tmp_path / "comp"
    out_comp = export_openfoam_su2_cfd_cases(
        {"name": "TransonicWing", "airspeed_m_s": 240.0, "alpha_deg": 2.5, "chord_m": 0.50},
        comp_dir,
    )
    assert out_comp["openfoam_solver"] == "rhoSimpleFoam"
    assert "rhoSimpleFoam" in (comp_dir / "openfoam" / "system" / "controlDict").read_text(encoding="utf-8")


def test_lab_project_cli_section4_roundtrips(tmp_path: Path) -> None:
    for cmd, payload, check_key in [
        ("aero-vlm-trim", {"wingspan_m": 1.8, "airspeed_m_s": 24.0, "mass_kg": 3.5}, "static_margin_pct"),
        ("conceptual-sizing", {"propulsion_type": "electric", "payload_mass_kg": 2.0}, "mtow_kg"),
        (
            "high-fidelity-cfd",
            {"mach": 0.72, "nx": 30, "ny": 16, "n_steps": 55, "export_dir": str(tmp_path / "cli_cfd")},
            "cfd_cases",
        ),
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
        assert check_key in data
    assert (tmp_path / "cli_cfd" / "su2" / "aerolab_rans.cfg").exists()
