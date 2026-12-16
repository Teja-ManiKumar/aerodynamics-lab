"""Phase F6 verification: Multiphysics, Universal Invention and Experimentation."""

from __future__ import annotations

from pathlib import Path

import pytest

from aeroforge_schemas.design import DroneDesign
from desktop_worker.learning_experiments import append_experiment_history, compare_controlled_experiments
from optimization.bounded_sweep import run_bounded_sweep
from physics.dynamics.universal_inventor import synthesize_and_test_invention
from physics.propulsion.loader import ComponentLibrary
from physics.structures.wingbox_fea_fsi import run_two_way_fsi_wing, solve_scalar_fixed_point_aitken

ROOT = Path(__file__).resolve().parents[2]


def test_wingbox_fsi_separates_equilibrium_work_from_interface_conservation() -> None:
    res = run_two_way_fsi_wing({"airspeed_m_s": 42.0})
    assert res["converged"] is True
    assert res["fsi_model_hierarchy"] == "REDUCED_ORDER_LIFTING_LINE_BEAM_FSI"
    assert res["structural_equilibrium_work_rel_error"] < 1e-7
    assert res["aero_to_fem_force_err_n"] < 1e-9
    assert res["aero_to_fem_moment_err_nm"] < 1e-9
    assert res["aero_to_fem_torsion_err_nm"] < 1e-9


def test_coupled_scalar_fixed_point_aitken_and_singularity_guard() -> None:
    # §49: x = 1 + 0.2y, y = 2 + 0.3x => x = (1 + 0.2*2)/(1 - 0.06) = 1.48936170212766
    a, b, c, d = 1.0, 0.2, 2.0, 0.3
    fp = solve_scalar_fixed_point_aitken(a + b * c, b * d, x0=0.0, tol=1e-13)
    assert fp["converged"] is True
    x_val = float(fp["x"])
    y_val = c + d * x_val
    assert x_val == pytest.approx(1.48936170212766, abs=1e-11)
    assert y_val == pytest.approx(2.44680851063830, abs=1e-11)

    sing = solve_scalar_fixed_point_aitken(1.0, 1.0, x0=0.0)
    assert sing["converged"] is False and sing["status"] == "SINGULAR_FIXED_POINT"


def test_controlled_experiment_comparison_and_universal_inventor_boundaries() -> None:
    # §68 Controlled experiment comparison handles zero baseline cleanly & flags unrelated diffs
    cmp_res = compare_controlled_experiments(
        {
            "result": {"max_altitude_m": 0.0, "min_bus_voltage_v": 24.0},
            "project": {"experiment": {"seed": 1}},
        },
        {
            "result": {"max_altitude_m": 2.5, "min_bus_voltage_v": 22.8},
            "project": {"experiment": {"seed": 2}},
        },
        design_edit_description="shape_change",
    )
    assert cmp_res["metric_deltas"]["max_altitude_m"]["relative_change"] is None
    assert cmp_res["metric_deltas"]["max_altitude_m"]["relative_note"] == "ZERO_OR_NEAR_ZERO_BASELINE_RELATIVE_UNDEFINED"
    assert cmp_res["metric_deltas"]["min_bus_voltage_v"]["relative_change"] == pytest.approx(-0.05)
    assert "random_seed" in cmp_res["unrelated_settings_changed"]
    assert cmp_res["clean_controlled_attribution"] is False

    # §61-63 Arbitrary empty / unsupported / passive objects remain honest
    empty = synthesize_and_test_invention({"name": "PassiveEmpty", "surfaces": [], "effectors": []})
    assert empty["mathematical_feasibility"] is False
    unsupported = synthesize_and_test_invention(
        {
            "name": "BadMech",
            "surfaces": [],
            "effectors": [{"id": "drv", "kind": "anti_gravity_drive", "pos_m": [0, 0, 0], "force_dir": [0, 0, 1]}],
        }
    )
    assert unsupported["physical_model_available"] is False
    assert "drv:anti_gravity_drive" in unsupported["unsupported_mechanisms"]

    # §69 Invalid sweep parameters rejected fail-closed
    design = DroneDesign.model_validate_json((ROOT / "data" / "designs" / "quad_mn3508_6s.json").read_text(encoding="utf-8"))
    lib = ComponentLibrary(ROOT / "data" / "components")
    with pytest.raises(ValueError):
        run_bounded_sweep(design, lib, {"bogus_param": [1.0, 2.0]})

    # §70 Append-only experiment history rejects duplicate IDs
    ledger = append_experiment_history([], {"experiment_id": "exp_f6_001", "status": "ok"})
    assert len(ledger) == 1
    with pytest.raises(ValueError):
        append_experiment_history(ledger, {"experiment_id": "exp_f6_001", "status": "dup"})
