"""Phase F4 verification: Materials, Structural Mechanics and Thermodynamics."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from geometry.composites_layup import evaluate_composite_laminate
from physics.structures.materials import (
    derived_isotropic_moduli,
    evaluate_material_properties_at_temp,
    load_materials,
)
from physics.structures.nonlinear_composites_fea import solve_nonlinear_composite_impact_fea

REPO_ROOT = Path(__file__).resolve().parents[2]
MATERIALS_JSON = REPO_ROOT / "data" / "components" / "materials.json"


def test_materials_catalog_complete_and_isotropic_moduli_guarded() -> None:
    mats = load_materials(MATERIALS_JSON)
    for expected_id in (
        "alu_6061_t6",
        "pa12_nylon",
        "ti_6al_4v",
        "steel_4130",
        "cfrp_quasi_iso",
        "pla_fdg",
    ):
        assert expected_id in mats

    ti = mats["ti_6al_4v"]
    assert ti.density_kg_m3 == pytest.approx(4430.0)
    assert ti.youngs_modulus_pa == pytest.approx(113.8e9)
    assert ti.poisson_ratio == pytest.approx(0.342)
    mod_ti = derived_isotropic_moduli(ti)
    assert mod_ti["shear_modulus_pa"] == pytest.approx(113.8e9 / (2.0 * 1.342))
    assert mod_ti["bulk_modulus_pa"] == pytest.approx(113.8e9 / (3.0 * (1.0 - 0.684)))

    cfrp = mats["cfrp_quasi_iso"]
    with pytest.raises(ValueError, match="composite laminate"):
        derived_isotropic_moduli(cfrp)
    hom = derived_isotropic_moduli(cfrp, allow_homogenized_composite=True)
    assert hom["constitutive_scope"] == "HOMOGENIZED_QUASI_ISOTROPIC_SCREEN"

    eval_ok = evaluate_material_properties_at_temp(ti, 120.0)
    assert eval_ok["within_service_bounds"] is True
    assert eval_ok["temperature_dependence_model"] == "CONSTANT_WITHIN_SERVICE_BOUNDS_NO_EXTRAPOLATION"

    with pytest.raises(ValueError, match="max_service_temp_c"):
        evaluate_material_properties_at_temp(ti, 500.0)
    with pytest.raises(ValueError, match="min_service_temp_c"):
        evaluate_material_properties_at_temp(mats["pla_fdg"], -50.0)


def test_clt_laminate_symmetry_and_asymmetric_thermal_coupling() -> None:
    sym = evaluate_composite_laminate({
        "plies": [
            {"material": "T700_EPOXY_UD", "angle_deg": 0.0},
            {"material": "T700_EPOXY_UD", "angle_deg": 90.0},
            {"material": "T700_EPOXY_UD", "angle_deg": 90.0},
            {"material": "T700_EPOXY_UD", "angle_deg": 0.0},
        ],
        "Nx_n_m": 1.0e4,
        "delta_temp_c": -120.0,
    })
    assert sym["coupling_norm_B"] == pytest.approx(0.0, abs=1e-6)
    assert sym["layup_rules"]["symmetric"] is True

    asym = evaluate_composite_laminate({
        "plies": [
            {"material": "T700_EPOXY_UD", "angle_deg": 0.0},
            {"material": "T700_EPOXY_UD", "angle_deg": 90.0},
        ],
        "Nx_n_m": 0.0,
        "delta_temp_c": -120.0,
    })
    assert asym["coupling_norm_B"] > 1.0
    assert asym["layup_rules"]["symmetric"] is False
    assert abs(asym["cure_warp_kappa_1_m"][0]) > 0.1


def test_python_nonlinear_composite_screening_explicitly_labeled() -> None:
    res = solve_nonlinear_composite_impact_fea({
        "mode": "progressive_composite_cdm",
        "wingspan_m": 1.5,
        "root_chord_m": 0.25,
        "aero_lift_n": 150.0,
    })
    assert res["model_fidelity"] == "ANALYTICAL_REDUCED_ORDER_SCREENING"
    assert res["is_3d_fea"] is False
    assert res["lpf_status"] == "UNVERIFIED_ESTIMATE_SCREENING_MULTIPLIER_1_38X"
    assert math.isfinite(res["fpf_load_factor"])
