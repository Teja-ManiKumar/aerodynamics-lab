"""Regression tests for Aerodynamics Lab Independent Product Audit remediations (D06-D18)."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from aeroforge_schemas.document_v2 import DocumentMetadataV2, EngineeringDocumentV2
from geometry.ewis_harness import evaluate_ewis_harness
from geometry.mechanical_mates import solve_mechanical_mates
from physics.aerodynamics.embedded_3d_cfd_fea import run_embedded_3d_cfd_fea
from physics.aerodynamics.viscous_3d_cfd import run_viscous_3d_navier_stokes
from physics.structures.wingbox_fea_fsi import solve_wingbox_shell_beam_fea
from physics.validation.virtual_evidence_scorecard import compute_virtual_evidence_scorecard


def test_d06_opposing_loop_mates_fail_closed_and_order_independent() -> None:
    bodies = [
        {"id": "base", "name": "Base", "mass_kg": 1.0, "grounded": True, "half_extents_m": [0.1, 0.1, 0.05]},
        {"id": "link", "name": "Link", "mass_kg": 0.5, "grounded": False, "half_extents_m": [0.1, 0.05, 0.05]},
    ]
    ma = {
        "id": "r1",
        "kind": "revolute",
        "parent_body": "base",
        "child_body": "link",
        "anchor_parent_m": [0.2, 0.0, 0.0],
        "anchor_child_m": [0.0, 0.0, 0.0],
        "axis_local": [0.0, 0.0, 1.0],
        "drive_value": 90.0,
    }
    mb = {
        "id": "r2",
        "kind": "revolute",
        "parent_body": "base",
        "child_body": "link",
        "anchor_parent_m": [0.2, 0.0, 0.0],
        "anchor_child_m": [0.0, 0.0, 0.0],
        "axis_local": [0.0, 0.0, 1.0],
        "drive_value": -90.0,
    }
    sol_fwd = solve_mechanical_mates({"bodies": bodies, "mates": [ma, mb]})
    sol_rev = solve_mechanical_mates({"bodies": bodies, "mates": [mb, ma]})
    assert sol_fwd["valid"] is False and sol_rev["valid"] is False
    assert sol_fwd["has_inconsistent_loop"] is True and sol_rev["has_inconsistent_loop"] is True
    q_fwd = next(bp["quat_wxyz"] for bp in sol_fwd["body_poses"] if bp["body_id"] == "link")
    q_rev = next(bp["quat_wxyz"] for bp in sol_rev["body_poses"] if bp["body_id"] == "link")
    assert q_fwd == q_rev
    assert sol_fwd["max_rot_error_deg"] > 170.0


def test_d07_wingbox_fea_rejects_invalid_and_scales_modulus() -> None:
    base_spec = {
        "wingspan_m": 1.6,
        "root_chord_m": 0.25,
        "tip_chord_m": 0.14,
        "box_height_m": 0.03,
        "skin_thickness_m": 0.002,
        "material_density_kg_m3": 1580.0,
        "E_pa": 1.0e9,
        "G_pa": 4.0e8,
        "nu": 0.30,
        "n_elem": 12,
        "total_lift_n": 100.0,
    }
    for bad_spec in (
        {},
        {**base_spec, "E_pa": -1.0},
        {**base_spec, "E_pa": -1.0e8},
        {**base_spec, "G_pa": 0.0},
        {**base_spec, "nu": 0.6},
        {**base_spec, "n_elem": 0},
    ):
        with pytest.raises(ValueError):
            solve_wingbox_shell_beam_fea(bad_spec)

    r_1g = solve_wingbox_shell_beam_fea({**base_spec, "E_pa": 1.0e9})
    r_05g = solve_wingbox_shell_beam_fea({**base_spec, "E_pa": 5.0e8, "G_pa": 2.0e8})
    assert math.isclose(r_05g["tip_deflection_mm"], 2.0 * r_1g["tip_deflection_mm"], rel_tol=1e-6)


def test_d08_viscous_cfd_config_rejects_invalid_grid_and_closure() -> None:
    base_spec = {
        "airspeed_m_s": 18.0,
        "alpha_deg": 4.0,
        "nx": 12,
        "ny": 8,
        "nz": 8,
        "closure": "RANS_KW_SST",
    }
    for bad_spec in (
        {**base_spec, "nx": -4},
        {**base_spec, "nx": 0},
        {**base_spec, "closure": "BAD_CLOSURE"},
        {**base_spec, "airspeed_m_s": -5.0},
    ):
        with pytest.raises(ValueError):
            run_viscous_3d_navier_stokes(bad_spec)


def test_d12_active_workplane_default_canonical_sha_stable() -> None:
    doc = EngineeringDocumentV2(
        metadata=DocumentMetadataV2(
            project_id="00000000-0000-4000-8000-000000000001",
            name="D12 Canonical Test",
        )
    )
    d1 = doc.model_dump(mode="json")
    s1 = doc.engineering_input_sha256()
    d2 = json.loads(json.dumps(d1))
    d2["part_studio"].pop("active_workplane", None)
    doc2 = EngineeringDocumentV2.model_validate(d2)
    assert doc2.engineering_input_sha256() == s1


def test_custom_density_source_is_bound_and_optional_for_legacy_documents() -> None:
    doc = EngineeringDocumentV2(metadata=DocumentMetadataV2(
        project_id="00000000-0000-4000-8000-000000000001", name="Mass source"
    ))
    legacy = doc.model_dump(mode="json")
    assert "density_override_source" not in doc.engineering_input_payload()["part_studio"]
    legacy["part_studio"]["density_override_source"] = "UNVERIFIED_ESTIMATE: sample A"
    supplied = EngineeringDocumentV2.model_validate(legacy)
    assert supplied.engineering_input_sha256() != doc.engineering_input_sha256()
    assert supplied.part_studio.density_override_source == "UNVERIFIED_ESTIMATE: sample A"
    legacy["part_studio"]["density_override_source"] = ""
    with pytest.raises(ValueError):
        EngineeringDocumentV2.model_validate(legacy)


def test_d13_scorecard_rejects_nonpositive_mass_and_out_of_range_percent() -> None:
    for kw in (
        {"vehicle_family": "multirotor", "cpp_mass_kg": -1.0, "python_mass_kg": 1.0, "clearance_ok": True, "mach": 0.05, "alpha_deg": 5.0, "benchmark_twin_percent": 90.0},
        {"vehicle_family": "multirotor", "cpp_mass_kg": 0.0, "python_mass_kg": 1.0, "clearance_ok": True, "mach": 0.05, "alpha_deg": 5.0, "benchmark_twin_percent": 90.0},
        {"vehicle_family": "multirotor", "cpp_mass_kg": 1.0, "python_mass_kg": 1.0, "clearance_ok": True, "mach": 0.05, "alpha_deg": 5.0, "benchmark_twin_percent": 150.0},
        {"vehicle_family": "multirotor", "cpp_mass_kg": 1.0, "python_mass_kg": 1.0, "clearance_ok": True, "mach": 0.05, "alpha_deg": 5.0, "benchmark_twin_percent": -5.0},
    ):
        with pytest.raises(ValueError):
            compute_virtual_evidence_scorecard(**kw)


def test_d14_ewis_empty_harness_not_marked_compliant() -> None:
    res = evaluate_ewis_harness({"wires": [], "ambient_temp_c": 25.0})
    assert res["evaluated_harness_present"] is False
    assert res["compliance_status"] == "NOT_EVALUATED_EMPTY_HARNESS"
    assert res["all_ampacity_ok"] is False
    assert res["all_bend_radius_ok"] is False
    assert res["emi_compliant"] is False


def test_d16_embedded_result_sha_distinguishes_modulus_and_ignores_paths(tmp_path: Path) -> None:
    base = {
        "wingspan_m": 1.4,
        "root_chord_m": 0.25,
        "tip_chord_m": 0.14,
        "sweep_deg": 10.0,
        "airspeed_m_s": 18.0,
        "alpha_deg": 5.0,
        "mass_kg": 2.2,
        "structural_material_id": "alu_6061_t6",
        "fastener_material": "titanium",
    }
    r42 = run_embedded_3d_cfd_fea({**base, "youngs_modulus_pa": 42.0e9}, export_dir=tmp_path / "run_a")
    r42_b = run_embedded_3d_cfd_fea({**base, "youngs_modulus_pa": 42.0e9}, export_dir=tmp_path / "run_b")
    r110 = run_embedded_3d_cfd_fea({**base, "youngs_modulus_pa": 110.0e9}, export_dir=tmp_path / "run_c")
    assert r42["result_sha256"] and r110["result_sha256"]
    assert r42["result_sha256"] == r42_b["result_sha256"]
    assert r42["result_sha256"] != r110["result_sha256"]
    assert r110["max_disp_mm"] < r42["max_disp_mm"]


def test_d18_duplicate_mates_do_not_inflate_free_dof() -> None:
    bodies = [
        {"id": "chassis", "name": "Chassis", "mass_kg": 1.0, "grounded": True, "half_extents_m": [0.2, 0.2, 0.05]},
        {"id": "flap", "name": "Flap", "mass_kg": 0.2, "grounded": False, "half_extents_m": [0.05, 0.1, 0.01]},
    ]
    m1 = {
        "id": "h1",
        "kind": "revolute",
        "parent_body": "chassis",
        "child_body": "flap",
        "anchor_parent_m": [0.1, 0.0, 0.0],
        "axis_local": [0.0, 1.0, 0.0],
        "drive_value": 0.0,
    }
    m2 = {**m1, "id": "h2_dup"}
    s1 = solve_mechanical_mates({"bodies": bodies, "mates": [m1]})
    s2 = solve_mechanical_mates({"bodies": bodies, "mates": [m1, m2]})
    assert s1["total_free_dof"] == 1
    assert s2["total_free_dof"] == 1
    assert s2["redundant_constraints"] == 5


def test_d07_wingbox_material_provenance_disclosed() -> None:
    omitted = solve_wingbox_shell_beam_fea({
        "wingspan_m": 2.0,
        "root_chord_m": 0.30,
        "tip_chord_m": 0.16,
        "mass_kg": 8.0,
    })
    assert omitted["material_provenance_complete"] is False
    assert omitted["material_provenance_status"] == "UNVERIFIED_ESTIMATE_OMITTED_DEFAULTS"
    assert omitted["structural_fos"] is None
    assert omitted["structural_fos_available"] is False
    assert omitted["authoritative_result_accepted"] is False
    assert omitted["exploratory_default_structural_fos"] > 0.0
    assert len(omitted["material_provenance_warnings"]) == 4

    explicit = solve_wingbox_shell_beam_fea({
        "wingspan_m": 2.0,
        "root_chord_m": 0.30,
        "tip_chord_m": 0.16,
        "mass_kg": 8.0,
        "E_pa": 45.0e9,
        "nu": 0.31,
        "material_density_kg_m3": 1600.0,
        "yield_mpa": 500.0,
    })
    assert explicit["material_provenance_complete"] is True
    assert explicit["material_provenance_status"] == "EXPLICIT_INPUTS"
    assert explicit["structural_fos_available"] is True
    assert explicit["authoritative_result_accepted"] is True
    assert explicit["structural_fos"] > 0.0
    assert explicit["material_provenance_warnings"] == []
