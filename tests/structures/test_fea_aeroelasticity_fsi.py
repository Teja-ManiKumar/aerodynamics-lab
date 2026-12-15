"""Tests for Thin-Walled Wing-Box Shell/Beam FEM, SOL 103 Modal / SOL 105 Buckling / p-k Flutter, Two-Way FSI & NASTRAN/CalculiX Export."""

from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

from physics.structures.wingbox_fea_fsi import (
    export_nastran_bdf_and_calculix_shell,
    run_two_way_fsi_wing,
    solve_modal_buckling_and_pk_flutter,
    solve_wingbox_shell_beam_fea,
)

REPO_ROOT = Path(__file__).resolve().parents[2]


def test_wingbox_shell_beam_fea_and_load_scaling() -> None:
    mat = {"E_pa": 71.0e9, "nu": 0.33, "material_density_kg_m3": 2780.0, "yield_mpa": 310.0}
    res_1g = solve_wingbox_shell_beam_fea({"wingspan_m": 2.4, "mass_kg": 14.0, "load_factor_n": 1.0, **mat})
    res_4g = solve_wingbox_shell_beam_fea({"wingspan_m": 2.4, "mass_kg": 14.0, "load_factor_n": 4.0, **mat})
    assert res_1g["tip_deflection_mm"] > 0.0
    assert res_4g["tip_deflection_mm"] > 3.5 * res_1g["tip_deflection_mm"]
    assert res_4g["peak_tresca_mpa"] >= res_4g["peak_von_mises_mpa"] > 0.0
    assert res_4g["structural_fos_available"] is True
    assert res_4g["structural_fos"] > 0.0
    assert len(res_4g["station_von_mises_mpa"]) == res_4g["n_elements"]


def test_modal_buckling_and_pk_flutter_checks() -> None:
    stiff = solve_modal_buckling_and_pk_flutter(
        {"wingspan_m": 2.2, "skin_thickness_m": 0.0022, "rib_pitch_m": 0.16, "airspeed_m_s": 35.0}
    )
    freqs = stiff["natural_frequencies_hz"]
    assert len(freqs) == 6
    assert all(freqs[i] < freqs[i + 1] for i in range(len(freqs) - 1))
    assert stiff["modal_orthogonality_error"] < 1e-4
    assert stiff["min_buckling_load_factor"] >= 1.5
    assert stiff["buckling_safe"] is True
    assert 20.0 < stiff["flutter_speed_m_s"] <= stiff["divergence_speed_m_s"]

    thin = solve_modal_buckling_and_pk_flutter(
        {"wingspan_m": 2.2, "skin_thickness_m": 0.00035, "rib_pitch_m": 0.45, "load_factor_n": 5.5}
    )
    assert thin["local_skin_buckling_factor"] < 1.5
    assert thin["buckling_safe"] is False


def test_two_way_fsi_washout_and_forward_sweep() -> None:
    aft = run_two_way_fsi_wing(
        {"wingspan_m": 2.6, "sweep_deg": 20.0, "skin_thickness_m": 0.0010, "airspeed_m_s": 48.0, "alpha_deg": 5.0}
    )
    assert aft["converged"] is True
    assert aft["iterations"] >= 2
    assert aft["residual_history"][-1] < 1e-4
    # Positive swept-back wing upward bending causes elastic wash-out (lift reduction)
    assert 0.5 < aft["aeroelastic_lift_ratio"] < 1.0
    assert aft["root_bending_relief_pct"] > 0.0
    assert 0.0 <= aft["aileron_effectiveness"] <= 1.0

    fwd = run_two_way_fsi_wing(
        {"wingspan_m": 2.6, "sweep_deg": -15.0, "skin_thickness_m": 0.0012, "airspeed_m_s": 40.0, "alpha_deg": 5.0}
    )
    assert fwd["converged"] is True
    # Forward sweep causes elastic wash-in (higher lift than rigid)
    assert fwd["aeroelastic_lift_ratio"] > 1.0

    # Mesh convergence stability across 8, 16, 32 elements (fixes Prandtl downwash sign divergence)
    lifts = [
        run_two_way_fsi_wing({"wingspan_m": 2.4, "sweep_deg": 10.0, "airspeed_m_s": 40.0, "n_elem": ne})["elastic_half_lift_n"]
        for ne in (8, 16, 32)
    ]
    spread_pct = (max(lifts) - min(lifts)) / max(1e-6, lifts[-1]) * 100.0
    assert spread_pct < 12.0, f"FSI lift unstable across refinement: {lifts}"


def test_nastran_bdf_and_calculix_shell_export(tmp_path: Path) -> None:
    out = export_nastran_bdf_and_calculix_shell({"wingspan_m": 2.4, "n_elem": 8}, tmp_path)
    bdf_text = Path(out["nastran_bdf_path"]).read_text(encoding="utf-8")
    inp_text = Path(out["calculix_shell_inp_path"]).read_text(encoding="utf-8")
    for card in ("SOL 103", "EIGRL", "MAT1", "PSHELL", "CQUAD4", "CBAR", "SPC1", "FORCE", "ENDDATA"):
        assert card in bdf_text
    for kw in ("*NODE", "*ELEMENT, TYPE=S4", "*ELEMENT, TYPE=B31", "*SHELL SECTION", "*STATIC", "*FREQUENCY"):
        assert kw in inp_text
    assert out["shell_element_count"] == 32
    assert out["beam_element_count"] == 16


def test_cli_section5_roundtrips(tmp_path: Path) -> None:
    for cmd, payload, key in [
        ("wingbox-fea", {"wingspan_m": 2.2, "export_dir": str(tmp_path / "wb_out")}, "fea_decks"),
        ("modal-buckling-flutter", {"wingspan_m": 2.2, "airspeed_m_s": 36.0}, "natural_frequencies_hz"),
        ("two-way-fsi", {"wingspan_m": 2.2, "airspeed_m_s": 40.0, "export_dir": str(tmp_path / "fsi_out")}, "aeroelastic_lift_ratio"),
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
        assert math.isfinite(1.0) and key in data
    assert (tmp_path / "fsi_out" / "wingbox_nastran.bdf").exists()
    assert (tmp_path / "wb_out" / "wingbox_shell_s4.inp").exists()
