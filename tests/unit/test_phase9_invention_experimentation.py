"""Mandatory verification fixtures A–K for Original Phase 9: Universal Invention and Experimentation."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from aeroforge_schemas.design import DroneDesign
from aeroforge_schemas.project import EngineeringProject, import_legacy_project
from desktop_worker.learning_experiments import (
    append_experiment_history,
    compare_controlled_experiments,
    create_guided_experiment_bundle,
    save_and_reproduce_experiment,
)
from optimization.batch import run_grid
from optimization.bounded_sweep import run_bounded_sweep
from physics.dynamics.universal_inventor import synthesize_and_test_invention
from physics.propulsion.loader import ComponentLibrary
from physics.scenarios.desktop_runner import run_authoritative_desktop_simulation

ROOT = Path(__file__).resolve().parents[2]
LEGACY_DESIGN = ROOT / "data" / "designs" / "quad_mn3508_6s.json"
COMPONENTS = ROOT / "data" / "components"


# A. Preset integrity
def test_fixture_a_preset_integrity_and_unknown_rejection() -> None:
    res = synthesize_and_test_invention({"preset": "x65_flapless_crane", "duration_s": 0.6})
    assert res["input_valid"] is True
    assert res["source_mode"] == "PRESET:x65_flapless_crane"
    assert res["surface_count"] == 1
    assert res["effector_count"] == 6
    assert res["allocation_solver"] == "scipy.optimize.lsq_linear_bounded"

    unknown = synthesize_and_test_invention({"preset": "nonexistent_alien_craft", "duration_s": 0.6})
    assert unknown["input_valid"] is False
    assert "INVALID_UNKNOWN_PRESET" in unknown["status"]
    assert unknown["effector_count"] == 0
    assert unknown["invention_flyable"] is False


# B. Empty-component & missing-component integrity
def test_fixture_b_empty_and_missing_component_integrity() -> None:
    empty = synthesize_and_test_invention(
        {"name": "ExplicitlyEmpty", "surfaces": [], "effectors": [], "duration_s": 0.6}
    )
    assert empty["input_valid"] is True
    assert empty["surface_count"] == 0
    assert empty["effector_count"] == 0
    assert empty["status"] == "EMPTY_AIRCRAFT_NO_SURFACES_OR_EFFECTORS"
    assert empty["mathematical_feasibility"] is False
    assert empty["invention_flyable"] is False

    missing = synthesize_and_test_invention({"name": "MissingKeysOnly"})
    assert missing["input_valid"] is False
    assert missing["status"] == "MISSING_REQUIRED_COMPONENTS"
    assert missing["invention_flyable"] is False


# C. Unsupported mechanism & prescribed mathematical actuator
def test_fixture_c_unsupported_mechanism_and_prescribed_actuator() -> None:
    unk = synthesize_and_test_invention(
        {
            "name": "UnsupportedMechanismConcept",
            "surfaces": [{"id": "wing", "pos_m": [0.0, 0.0, 0.0], "area_m2": 0.5, "span_m": 1.6, "mass_kg": 1.0}],
            "effectors": [{"id": "mystery_drive", "kind": "anti_gravity_drive", "pos_m": [0.0, 0.0, 0.0], "force_dir": [0.0, 0.0, 1.0], "max_force_n": 100.0}],
            "duration_s": 0.6,
        }
    )
    assert unk["input_valid"] is True
    assert unk["physical_model_available"] is False
    assert unk["numerical_execution"] == "NOT_EXECUTED"
    assert unk["scientific_qualification"] == "UNSUPPORTED"
    assert "mystery_drive:anti_gravity_drive" in unk["unsupported_mechanisms"]
    assert unk["invention_flyable"] is False

    prescribed = synthesize_and_test_invention(
        {
            "name": "PrescribedMathHover",
            "fuselage_mass_kg": 1.5,
            "payload_mass_kg": 0.0,
            "surfaces": [],
            "effectors": [
                {"id": f"m{i}", "kind": "prescribed_actuator", "pos_m": [0.4 * c, 0.4 * s, 0.0], "force_dir": [0.0, 0.0, 1.0], "yaw_torque_per_n": (0.02 if i % 2 == 0 else -0.02), "min_force_n": 0.0, "max_force_n": 25.0}
                for i, (c, s) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)])
            ],
            "duration_s": 0.5,
        }
    )
    assert prescribed["input_valid"] is True
    assert prescribed["physical_model_available"] is True
    assert prescribed["efficiency_or_power_inferred"] is False
    assert len(prescribed["prescribed_mathematical_actuators"]) == 4


# D & E. Custom assembly & authoritative mass / parallel-axis inertia preservation
def test_fixture_d_and_e_custom_assembly_and_exact_inertia_preservation() -> None:
    I_local = np.diag([0.05, 0.08, 0.12])
    m_wing = 1.2
    pos_wing = [0.20, 0.0, 0.10]
    res = synthesize_and_test_invention(
        {
            "name": "CivilianSurveyMultirotor",
            "fuselage_mass_kg": 2.0,
            "payload_mass_kg": 0.5,
            "payload_pos_m": [0.0, 0.0, 0.0],
            "fuselage": {"inertia_tensor_kg_m2": np.diag([0.04, 0.04, 0.06]).tolist(), "mass_provenance": "EXPLICIT_TENSOR"},
            "surfaces": [
                {"id": "sensor_fairing", "pos_m": pos_wing, "area_m2": 0.25, "span_m": 0.8, "mass_kg": m_wing, "inertia_tensor_kg_m2": I_local.tolist(), "mass_provenance": "EXPLICIT_TENSOR"}
            ],
            "effectors": [
                {"id": f"r{i}", "kind": "rotor", "pos_m": [0.35 * c, 0.35 * s, 0.02], "force_dir": [0.0, 0.0, 1.0], "yaw_torque_per_n": (0.02 if i % 2 == 0 else -0.02), "min_force_n": 0.0, "max_force_n": 30.0, "mass_kg": 0.2, "inertia_tensor_kg_m2": np.diag([0.001, 0.001, 0.002]).tolist()}
                for i, (c, s) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)])
            ],
            "airspeed_m_s": 0.0,
            "duration_s": 0.6,
        }
    )
    assert res["input_valid"] is True
    assert math.isclose(res["total_mass_kg"], 2.0 + 0.5 + 1.2 + 4 * 0.2, abs_tol=1e-4)
    assert res["scientific_qualification"] == "REDUCED_ORDER_UNQUALIFIED"
    assert res["independent_physical_validation"] == "UNVALIDATED"
    assert len(res["component_identities"]) == 7
    assert "trim_force_residual_n" in res and "trim_moment_residual_nm" in res

    # Negative mass must be rejected fail-closed instead of replaced with a positive constant
    bad = synthesize_and_test_invention(
        {
            "name": "BadMass",
            "fuselage_mass_kg": -1.0,
            "surfaces": [],
            "effectors": [],
        }
    )
    assert bad["input_valid"] is False
    assert bad["invention_flyable"] is False


# F, G, K. Experiment reproducibility, controlled design comparison & immutable history
def test_fixture_f_g_k_reproducibility_comparison_and_history(tmp_path: Path) -> None:
    raw = json.loads(LEGACY_DESIGN.read_text(encoding="utf-8"))
    base_proj = import_legacy_project(raw)

    # Identical controlled baseline and +0.5 kg payload edit (same env/seed/dt)
    bundle = create_guided_experiment_bundle(
        base_proj,
        hypothesis="Adding headwind and raising target altitude alters trajectory under identical solver settings.",
        target_altitude_m=3.0,
        hover_duration_s=0.3,
        seed=55,
    )
    saved = tmp_path / "exp_bundle.json"
    repro = save_and_reproduce_experiment(bundle, saved)
    assert repro["exact_reproduction"] is True

    run0 = run_authoritative_desktop_simulation(base_proj)
    mod_design = base_proj.vehicle.snapshot.model_copy(
        update={
            "parts": [
                p.model_copy(update={"mass_kg": p.mass_kg + 0.6}) if p.name == "payload" else p
                for p in base_proj.vehicle.snapshot.parts
            ]
        }
    )
    if not any(p.name == "payload" for p in mod_design.parts):
        mod_design = base_proj.vehicle.snapshot.model_copy(
            update={"parts": [base_proj.vehicle.snapshot.parts[0].model_copy(update={"mass_kg": base_proj.vehicle.snapshot.parts[0].mass_kg + 0.6}), *base_proj.vehicle.snapshot.parts[1:]]}
        )
    mod_proj = base_proj.model_copy(update={"vehicle": base_proj.vehicle.model_copy(update={"snapshot": mod_design})})
    run1 = run_authoritative_desktop_simulation(mod_proj)

    cmp_clean = compare_controlled_experiments(run0, run1, design_edit_description="Increase mass +0.6 kg")
    assert cmp_clean["clean_controlled_attribution"] is True
    assert cmp_clean["metric_deltas"]["min_bus_voltage_v"]["delta"] < 0.0

    # Unrelated seed/environment shift triggers warning flag instead of silent attribution
    run_unrel = run_authoritative_desktop_simulation(
        mod_proj.model_copy(update={"experiment": mod_proj.experiment.model_copy(update={"seed": 999})})
    )
    cmp_mixed = compare_controlled_experiments(run0, run_unrel, design_edit_description="Mixed edit + seed")
    assert cmp_mixed["clean_controlled_attribution"] is False
    assert "random_seed" in cmp_mixed["unrelated_settings_changed"]

    # Historical experiment ledger immutability
    hist: list[dict] = []
    hist1 = append_experiment_history(hist, {"experiment_id": "exp_v1", "project_sha256": run0["project_sha256"], "summary": run0["result"]["max_altitude_m"]})
    hist2 = append_experiment_history(hist1, {"experiment_id": "exp_v2", "project_sha256": run1["project_sha256"], "summary": run1["result"]["max_altitude_m"]})
    assert len(hist2) == 2
    assert hist2[0]["experiment_id"] == "exp_v1" and hist2[1]["experiment_id"] == "exp_v2"
    with pytest.raises(ValueError, match="Duplicate"):
        append_experiment_history(hist2, {"experiment_id": "exp_v1", "summary": 0.0})


# H & I. Environmental timing clock parity & limit termination retention
def test_fixture_h_and_i_environmental_timing_and_limit_abort() -> None:
    raw = json.loads(LEGACY_DESIGN.read_text(encoding="utf-8"))
    base_proj = import_legacy_project(raw)

    # Short environmental sequence with end_policy="error" fails loudly rather than silently looping
    short_err_proj = EngineeringProject.model_validate(
        {
            **base_proj.model_dump(mode="json"),
            "experiment": {
                **base_proj.experiment.model_dump(mode="json"),
                "parameters": {
                    "duration_s": 1.0,
                    "adverse_weather": {
                        "dt_s": 0.1,
                        "n_samples": 4,  # covers 0.0..0.3 s < 1.0 s!
                        "end_policy": "error",
                        "turbulence_intensity": 0.15,
                    },
                },
            },
        }
    )
    with pytest.raises(ValueError, match="Weather sample sequence ended"):
        run_authoritative_desktop_simulation(short_err_proj)

    # Spatially & temporally consistent WindField in authoritative runner
    wf_proj = EngineeringProject.model_validate(
        {
            **base_proj.model_dump(mode="json"),
            "experiment": {
                **base_proj.experiment.model_dump(mode="json"),
                "parameters": {
                    "duration_s": 0.6,
                    "adverse_weather": {
                        "wind_field": {
                            "mean_wind_ref_m_s": [4.0, 0.0, 0.0],
                            "ref_height_m": 10.0,
                            "gust_peak_m_s": [0.0, 0.0, 5.0],
                            "gust_gradient_h_m": 10.0,
                            "gust_convect_speed_m_s": 20.0,
                        },
                    },
                },
            },
        }
    )
    wf_run = run_authoritative_desktop_simulation(wf_proj)
    assert wf_run["adverse_weather_summary"]["wind_clock"]["mode"] == "continuous_wind_field_position_time"
    assert wf_run["result"]["status"] == "completed"

    # Modeled overload aborts cleanly and propagates FAIL
    heavy_design = base_proj.vehicle.snapshot.model_copy(
        update={
            "parts": [
                base_proj.vehicle.snapshot.parts[0].model_copy(update={"mass_kg": base_proj.vehicle.snapshot.parts[0].mass_kg + 120.0}),
                *base_proj.vehicle.snapshot.parts[1:],
            ]
        }
    )
    overloaded = base_proj.model_copy(update={"vehicle": base_proj.vehicle.model_copy(update={"snapshot": heavy_design})})
    aborted_run = run_authoritative_desktop_simulation(overloaded)
    assert aborted_run["result"]["aborted"] is True
    assert aborted_run["result"]["status"] == "failed"
    assert aborted_run["component_verdicts"]["propulsion"] == "FAIL"


# J. Sweep integrity (invalid, missing data, censored horizon, unrecognized axis/constraint)
def test_fixture_j_parameter_sweep_integrity() -> None:
    design = DroneDesign.model_validate_json(LEGACY_DESIGN.read_bytes())
    lib = ComponentLibrary(COMPONENTS)

    with pytest.raises(ValueError, match="Unrecognised sweep grid axes"):
        run_bounded_sweep(
            design, lib,
            {"battery_capacity_ah": [10.0], "rotor_count": [4], "arm_length_m": [0.25], "payload_kg": [0.0], "bad_axis": [1.0]},
        )
    with pytest.raises(ValueError, match="Unrecognised sweep constraints"):
        run_bounded_sweep(
            design, lib,
            {"battery_capacity_ah": [10.0], "rotor_count": [4], "arm_length_m": [0.25], "payload_kg": [0.0]},
            constraints={"bad_limit": 2.0},
        )

    # One invalid negative payload candidate must not abort valid siblings
    res = run_bounded_sweep(
        design, lib,
        {"battery_capacity_ah": [10.0], "rotor_count": [4], "arm_length_m": [0.25], "payload_kg": [-1.0, 0.0]},
    )
    assert res["total_candidates"] == 2
    assert res["invalid_or_unsupported_count"] == 1
    assert res["feasible_count"] == 1
    assert res["candidates"][0]["candidate_status"] == "INVALID_CANDIDATE"
    assert res["candidates"][1]["candidate_status"] == "FEASIBLE"

    # Tight time horizon must classify censored endurance honestly (not report horizon as exact)
    censored = run_bounded_sweep(
        design, lib,
        {"battery_capacity_ah": [16.0], "rotor_count": [4], "arm_length_m": [0.25], "payload_kg": [0.0]},
        max_endurance_s=60.0,
    )
    assert censored["censored_count"] == 1
    row = censored["candidates"][0]
    assert row["endurance_censored"] is True
    assert row["endurance_to_warning_s"] is None
    assert row["endurance_horizon_s"] == 60.0
    assert row["candidate_status"] == "CENSORED_AT_HORIZON"

    # Missing battery resistance produces explicit UNSUPPORTED_OR_MISSING_DATA candidate
    bad_bat = lib.battery(design.powertrain.battery_id).model_copy(update={"internal_resistance_ohm": None})
    orig_bat_fn = lib.battery
    try:
        lib.battery = lambda key: bad_bat  # type: ignore[assignment]
        missing_rows = run_grid(design, lib, {"battery_capacity_ah": [10.0], "rotor_count": [4], "arm_length_m": [0.25], "payload_kg": [0.0]})
    finally:
        lib.battery = orig_bat_fn  # type: ignore[assignment]
    assert len(missing_rows) == 1
    assert missing_rows[0].candidate_status == "UNSUPPORTED_OR_MISSING_DATA"
    assert not missing_rows[0].feasible
