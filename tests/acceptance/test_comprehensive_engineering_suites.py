"""Acceptance Tests for Full-Spectrum Missing Engineering Suites & Supporting Domains."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_comprehensive_engineering_all_solvers_and_gates(tmp_path: Path) -> None:
    from physics.aerodynamics.rans_and_area_rule import (
        solve_compressible_rans_2d,
        whitcomb_area_rule_analysis,
        zhukovsky_conformal_airfoil,
    )
    from physics.controller.eigen_lqr_bode import compute_6dof_eigenmodes_and_lqr, evaluate_tmr_qmr_voter
    from physics.structures.flutter_and_fracture import (
        evaluate_thin_walled_shear_and_cure,
        integrate_paris_crack_growth,
        solve_pk_flutter_2dof,
    )
    from physics.systems.comprehensive_engineering import (
        evaluate_all_comprehensive_engineering,
        evaluate_sizing_safety_hmi_mro,
        evaluate_subsystems_and_survivability,
        generate_cnc_gcode,
    )

    z = zhukovsky_conformal_airfoil(camber_frac=0.04, alpha_deg=4.5)
    assert z["zhukovsky_cl"] > 0.5 and len(z["x_norm"]) == 64

    ar = whitcomb_area_rule_analysis(cross_section_areas_m2=[0.0, 0.08, 0.14, 0.16, 0.14, 0.08, 0.0], mach=0.96)
    assert ar["wave_drag_multiplier"] >= 1.0

    rans = solve_compressible_rans_2d(alpha_deg=5.0, mach=0.72, vortex_generators=True)
    assert rans["converged"] is True
    assert rans["rans_pde_solved"] is False
    assert rans["cl"] > 0.2 and rans["cd"] > 0.005

    sup = solve_compressible_rans_2d(alpha_deg=5.0, mach=2.0, reynolds=1.0e6, thickness_frac=0.04, camber_frac=0.0)
    assert 0.18 <= sup["cl"] <= 0.22

    flt = solve_pk_flutter_2dof(half_chord_m=0.14, plunging_freq_hz=14.0, torsional_freq_hz=34.0)
    assert flt["flutter_speed_m_s"] > 20.0 and flt["divergence_speed_m_s"] >= flt["flutter_speed_m_s"]

    frac = integrate_paris_crack_growth(initial_crack_mm=1.2)
    assert frac["fracture_safe"] is True and frac["ndi_interval_cycles"] < frac["cycles_to_critical"]

    sc = evaluate_thin_walled_shear_and_cure(cure_temp_c=180.0, autoclave_bar=6.5)
    assert sc["cure_ok"] is True and sc["resin_degree_of_cure"] >= 0.90

    ctl = compute_6dof_eigenmodes_and_lqr()
    assert ctl["modes_stable"] is True
    assert ctl["lqr_gains"]["k_theta"] > 0.0 and ctl["bode_gain_margin_db"] >= 6.0
    assert ctl["arinc429_util_pct"] < 70.0 and ctl["mil1553_util_pct"] < 70.0

    voter_ok = evaluate_tmr_qmr_voter(values=[10.1, 10.2, 28.5, 10.15])
    assert voter_ok["faults_isolated"] == 1 and 10.0 <= voter_ok["voted_value"] <= 10.3

    sub_bad_bolt = evaluate_subsystems_and_survivability(lightning_ka=200.0, emf_mesh_g_m2=5.0)
    assert sub_bad_bolt["lightning_emc_ok"] is False

    s_simplex = evaluate_sizing_safety_hmi_mro(redundant_channels=1)
    s_triplex = evaluate_sizing_safety_hmi_mro(redundant_channels=3)
    assert s_simplex["arp4761_1e9_ok"] is False
    assert s_triplex["arp4761_1e9_ok"] is True
    assert s_triplex["certification_status"] == "DESIGN_ASSESSMENT_ONLY_NOT_CERTIFIED"

    nc_path = tmp_path / "wing_rib.nc"
    gc = generate_cnc_gcode(part_name="WingRib_01", output_path=nc_path)
    assert nc_path.exists() and "G21 G90 G17" in nc_path.read_text(encoding="utf-8") and gc["line_count"] > 10

    full = evaluate_all_comprehensive_engineering()
    assert full["orbital"]["hohmann_total_dv_m_s"] > 3500.0
    assert full["propulsion_cycles"]["surge_safe"] is True
    assert full["alt_propulsion"]["ehd_ion"]["breakdown_safe"] is True
    assert full["alt_propulsion"]["ehd_ion"]["acoustic_delta_dba"] < -20.0
    assert full["alt_propulsion"]["cyclorotor"]["thrust_n"] > 5.0
    assert full["alt_propulsion"]["toroidal"]["toroidal_ki_factor"] < 1.0

    from physics.systems.comprehensive_engineering import evaluate_alternative_propulsion
    spark = evaluate_alternative_propulsion(mode="ehd_ion", ehd_voltage_kv=80.0, ehd_gap_mm=10.0)
    assert spark["breakdown_safe"] is False and spark["thrust_n"] == 0.0


def test_cli_full_engineering_eval_and_export_gcode(tmp_path: Path) -> None:
    in_p = tmp_path / "in.json"
    out_p = tmp_path / "out.json"
    in_p.write_text("{}", encoding="utf-8")
    subprocess.run(
        [sys.executable, str(ROOT / "scripts" / "lab_project.py"), "full-engineering-eval", str(in_p), str(out_p)],
        cwd=str(ROOT),
        capture_output=True,
        text=True,
        check=True,
    )
    payload = json.loads(out_p.read_text(encoding="utf-8"))
    assert payload["certification_status"] == "DESIGN_ASSESSMENT_ONLY_NOT_CERTIFIED"
    assert payload["rans_2d"]["converged"] is True
    assert payload["controls_6dof"]["modes_stable"] is True

    nc_out = tmp_path / "exported_rib.nc"
    gin = tmp_path / "gin.json"
    gout = tmp_path / "gout.json"
    gin.write_text(json.dumps({"part_name": "RibA", "output_path": str(nc_out)}), encoding="utf-8")
    subprocess.run(
        [sys.executable, str(ROOT / "scripts" / "lab_project.py"), "export-gcode", str(gin), str(gout)],
        cwd=str(ROOT),
        capture_output=True,
        text=True,
        check=True,
    )
    assert nc_out.exists() and "M30" in nc_out.read_text(encoding="utf-8")

    from physics.aerodynamics.rans_and_area_rule import solve_compressible_2d_fvm_rans_pde
    from physics.aerodynamics.embedded_3d_cfd_fea import execute_external_openfoam_or_calculix
    fvm2d = solve_compressible_2d_fvm_rans_pde(alpha_deg=4.5, mach=0.72, reynolds=3.2e6)
    assert fvm2d["rans_pde_solved"] is True and fvm2d["converged"] is True and fvm2d["cf_wall_mean"] > 0.0

    ext = execute_external_openfoam_or_calculix(tmp_path / "missing_case")
    assert ext["status"] in ("EXECUTABLE_NOT_INSTALLED_EXPORTED_DECK", "EXECUTED_OK", "EXECUTION_FAILED")

    sbom_p = tmp_path / "sbom.json"
    subprocess.run(
        [sys.executable, str(ROOT / "scripts" / "export_sbom.py"), "--output", str(sbom_p)],
        cwd=str(ROOT),
        capture_output=True,
        text=True,
        check=True,
    )
    sbom_doc = json.loads(sbom_p.read_text(encoding="utf-8"))
    assert sbom_doc["spdxVersion"] == "SPDX-2.3" and sbom_doc["counts"]["cpp_native"] >= 4
