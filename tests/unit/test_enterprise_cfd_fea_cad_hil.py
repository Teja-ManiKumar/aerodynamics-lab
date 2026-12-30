"""Enterprise CFD, Nonlinear/Composite FEA, Class-A Surfacing, PDM Vault & HIL UDP Lockstep Tests."""

from __future__ import annotations

from pathlib import Path

from desktop_worker.plm_vault import run_plm_vault_action
from geometry.class_a_surfacing import evaluate_gordon_class_a_network
from physics.aerodynamics.rans_and_area_rule import solve_compressible_2d_screening
from physics.aerodynamics.viscous_3d_cfd import run_viscous_3d_navier_stokes
from physics.autonomy.gnc_autopilot_hil import run_autopilot_hil_sitl_cosim
from physics.structures.nonlinear_composites_fea import solve_nonlinear_composite_impact_fea


def test_viscous_3d_cfd_subsonic_transonic_and_ddes() -> None:
    sub = run_viscous_3d_navier_stokes({"airspeed_m_s": 28.0, "alpha_deg": 5.0, "closure": "RANS_KW_SST"})
    assert sub["solver_fidelity"] == "QUASI_3D_CORRELATION_MODEL"
    assert sub["is_full_3d_fvm_navier_stokes"] is False
    assert sub["cl_3d"] > 0.25
    assert sub["cd_friction"] > 0.0 and sub["cd_pressure"] > 0.0 and sub["cd_induced"] > 0.0
    assert sub["estimated_y_plus"] > 0.0

    trans = run_viscous_3d_navier_stokes({
        "airspeed_m_s": 295.0,
        "alpha_deg": 3.0,
        "closure": "DDES_SST",
        "wall_heat_flux_w_m2": 1500.0,
    })
    assert trans["cd_wave"] > 0.0
    assert trans["strouhal_shedding"] > 0.05
    assert trans["max_wall_temp_k"] > 290.0


def test_tm4074_compares_the_symmetric_section_at_measured_conditions() -> None:
    spec = {"airspeed_m_s": 18.0, "alpha_deg": 5.5, "camber_frac": 0.04}
    result = run_viscous_3d_navier_stokes(spec)
    check = result["tm4074_naca0012_check"]
    assert check["available"] and check["policy_status"] == "DEVELOPMENT"
    assert check["ref_alpha_deg"] == 6.09 and check["ref_cl_2d"] == 0.6546
    assert check["ref_mach"] == 0.15 and check["ref_reynolds"] == 6_000_000
    ref = solve_compressible_2d_screening(
        alpha_deg=6.09, mach=0.15, reynolds=6_000_000, camber_frac=0.0, thickness_frac=0.12, n_chord=48
    )
    assert check["model_cl_2d"] == round(ref["cl"], 4)
    assert check["delta_cl_2d"] == round(ref["cl"] - 0.6546, 4)
    assert result["mach_inf"] != check["ref_mach"]


def test_tm4074_refuses_missing_altered_and_out_of_range_references(tmp_path: Path) -> None:
    spec = {"alpha_deg": 5.5}
    assert not run_viscous_3d_navier_stokes(spec, repo_root=tmp_path)["tm4074_naca0012_check"]["available"]
    relative = Path("data/benchmarks/public/nasa_tm4074_ladson_naca0012/ladson_naca0012_benchmark.json")
    source = (Path(__file__).resolve().parents[2] / relative).read_text(encoding="utf-8")
    target = tmp_path / relative
    target.parent.mkdir(parents=True)
    target.write_text(source.replace("0.6546", "0.9999"), encoding="utf-8")
    assert not run_viscous_3d_navier_stokes(spec, repo_root=tmp_path)["tm4074_naca0012_check"]["available"]
    assert not run_viscous_3d_navier_stokes({"alpha_deg": 21})["tm4074_naca0012_check"]["available"]


def test_nonlinear_composite_plastic_and_impact_fea() -> None:
    comp = solve_nonlinear_composite_impact_fea({
        "mode": "progressive_composite_cdm",
        "aero_lift_n": 320.0,
        "load_factor_g": 6.0,
    })
    assert comp["converged"]
    assert 0.0 < comp["geometric_nonlinear_ratio"] <= 1.0
    assert comp["lpf_ultimate_factor"] > comp["fpf_load_factor"]
    assert len(comp["laminate_summary"]["plies"]) == 8

    plastic = solve_nonlinear_composite_impact_fea({
        "mode": "j2_plasticity",
        "aero_lift_n": 28000.0,
        "load_factor_g": 8.0,
        "thickness_m": 0.014,
        "yield_strength_mpa": 180.0,
    })
    assert plastic["peak_eq_plastic_strain"] > 0.0

    imp = solve_nonlinear_composite_impact_fea({
        "mode": "explicit_bird_strike",
        "impact_velocity_m_s": 70.0,
        "impactor_mass_kg": 0.9,
    })
    assert imp["peak_impact_force_n"] > 1000.0
    assert imp["peak_impact_accel_g"] > 100.0


def test_class_a_surfacing_and_stateful_pdm_vault(tmp_path: Path) -> None:
    ca = evaluate_gordon_class_a_network({"length_m": 1.25, "width_m": 0.45, "crown_height_m": 0.14}, export_dir=tmp_path / "ca")
    assert ca["class_a_g2_pass"] is True
    assert ca["max_g0_gap_mm"] < 0.05
    assert ca["max_g1_kink_deg"] < 1.0

    vdir = tmp_path / "vault"
    r0 = run_plm_vault_action({"action": "inspect", "user": "eng1", "mass_kg": 3.2}, vdir)
    assert r0["latest_rev"] == "A" and r0["lifecycle"] == "IN_WORK"
    r_co = run_plm_vault_action({"action": "checkout", "user": "eng1"}, vdir)
    assert r_co["checked_out_by"] == "eng1"
    r_ci = run_plm_vault_action({"action": "checkin", "user": "eng1", "mass_kg": 3.45}, vdir)
    assert r_ci["latest_rev"] == "B" and r_ci["checked_out_by"] is None
    r_eco = run_plm_vault_action({"action": "eco", "user": "ccb"}, vdir)
    assert r_eco["eco_count"] == 1
    run_plm_vault_action({"action": "promote", "user": "rev1"}, vdir)
    r_rel = run_plm_vault_action({"action": "promote", "user": "chief_eng"}, vdir)
    assert r_rel["lifecycle"] == "RELEASED"


def test_hil_udp_lockstep_and_disconnect_refusal() -> None:
    out = run_autopilot_hil_sitl_cosim({
        "firmware_kind": "px4",
        "duration_s": 2.0,
        "sensor_delay_steps": 1,
        "inject_link_loss_s": 1.2,
    })
    assert out["udp_loopback_ok"] is True
    assert out["udp_disconnect_timeout_caught"] is True
    assert out["sensor_delay_ms"] > 0.0
    assert out["udp_timing_scope"] == "local_software_sensor_to_actuator_roundtrip"
    assert out["execution_status"] == "INCONCLUSIVE_LINK_LOSS"
    assert out["link_loss_at_s"] == out["final_time_s"] == 1.2
    assert out["link_loss_failsafe_steps"] == 0
    assert out["cosim_stable"] is False
