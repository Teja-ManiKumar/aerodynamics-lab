"""Original Phase 6 Structural, Material Provenance & Thermal Bounds Verification Tests."""

from __future__ import annotations

import json
import math
from copy import deepcopy
from pathlib import Path

import pytest

from physics.structures.materials import (
    load_materials,
    require_thermal_properties,
    validate_operating_temperature,
)
from physics.structures.nonlinear_composites_fea import solve_nonlinear_composite_impact_fea

REPO_ROOT = Path(__file__).resolve().parents[2]
MATERIALS_JSON = REPO_ROOT / "data" / "components" / "materials.json"


def test_materials_catalog_thermal_provenance_and_operating_limits(tmp_path: Path) -> None:
    raw = json.loads(MATERIALS_JSON.read_text(encoding="utf-8"))
    assert raw["version"] == "1.0"
    mats = load_materials(MATERIALS_JSON)
    assert set(mats.keys()) >= {"alu_6061_t6", "cfrp_quasi_iso", "pa12_nylon", "pla_fdg"}

    for mat_id, mat in mats.items():
        assert mat.version == "1.0"
        assert mat.status == "UNVERIFIED_ESTIMATE"
        assert mat.poisson_ratio is not None and -1.0 < mat.poisson_ratio < 0.5
        cte, k_w_mk, cp_j_kgk = require_thermal_properties(mat, temp_c=25.0)
        assert math.isfinite(cte)
        assert k_w_mk > 0.0 and cp_j_kgk > 0.0

    # Fail closed on out-of-range temperature extrapolation
    alu = mats["alu_6061_t6"]
    assert validate_operating_temperature(alu, 25.0) == 25.0
    with pytest.raises(ValueError, match="exceeds max_service_temp_c"):
        validate_operating_temperature(alu, 200.0)
    with pytest.raises(ValueError, match="below min_service_temp_c"):
        validate_operating_temperature(alu, -80.0)
    with pytest.raises(ValueError, match="below absolute zero"):
        validate_operating_temperature(alu, -300.0)

    pla = mats["pla_fdg"]
    with pytest.raises(ValueError, match="exceeds max_service_temp_c"):
        require_thermal_properties(pla, temp_c=65.0)

    # Missing thermal property fails closed when thermal analysis requires it
    no_therm = deepcopy(raw)
    del no_therm["materials"][0]["thermal_conductivity_w_mk"]
    p = tmp_path / "materials_missing_k.json"
    p.write_text(json.dumps(no_therm), encoding="utf-8")
    loaded_missing = load_materials(p)
    with pytest.raises(ValueError, match="missing required thermal properties"):
        require_thermal_properties(loaded_missing["alu_6061_t6"], temp_c=25.0)


def test_python_composite_wrapper_discloses_screening_fidelity_and_no_hidden_thermal() -> None:
    base = solve_nonlinear_composite_impact_fea({"mode": "progressive_composite_cdm", "aero_lift_n": 320.0})
    zero_explicit = solve_nonlinear_composite_impact_fea({
        "mode": "progressive_composite_cdm",
        "aero_lift_n": 320.0,
        "thermal_delta_c": 0.0,
    })
    assert base["model_fidelity"] == "ANALYTICAL_REDUCED_ORDER_SCREENING"
    assert base["is_3d_fea"] is False
    assert base["lpf_status"] == "UNVERIFIED_ESTIMATE_SCREENING_MULTIPLIER_1_38X"
    assert base["fpf_load_factor"] == zero_explicit["fpf_load_factor"]
