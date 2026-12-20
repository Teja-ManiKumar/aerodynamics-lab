"""Foundation Phase F1 verification tests: object/document integrity, OCCT mass/inertia parity, workplane basis, and fail-closed diagnostics."""

from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from aeroforge_schemas.component import SourceInfo
from aeroforge_schemas.document_v2 import DocumentMetadataV2, EngineeringDocumentV2
from geometry.freeform_cad import (
    FreeformFeatureBuildError,
    build_freeform_cad_model,
    normalize_workplane,
)
from geometry.primitives import box_inertia
from physics.dynamics.mass_properties import Part, assemble_mass_properties
from physics.structures.wingbox_fea_fsi import solve_wingbox_shell_beam_fea

REPO_ROOT = Path(__file__).resolve().parents[2]


def test_f1_ui01_trainer_alu_6061_t6_strict_validation_and_negative_controls() -> None:
    base_doc = EngineeringDocumentV2(
        metadata=DocumentMetadataV2(
            project_id="00000000-0000-4000-8000-000000000002",
            name="F1 Trainer UI01",
        )
    )
    doc_dict = base_doc.model_dump(mode="json")
    doc_dict["discipline_params"]["structural_material_id"] = "alu_6061_t6"
    doc_dict["discipline_params"]["structural_youngs_modulus_pa"] = 68.9e9
    doc_dict["discipline_params"]["structural_yield_mpa"] = 276.0

    trainer_path = REPO_ROOT / ".local" / "results" / "ui-a460" / "projects" / "trainer.json"
    if trainer_path.is_file():
        trainer_doc = json.loads(trainer_path.read_text(encoding="utf-8"))
        validated_trainer = EngineeringDocumentV2.model_validate(trainer_doc)
        assert validated_trainer.discipline_params.structural_material_id == "alu_6061_t6"

    validated = EngineeringDocumentV2.model_validate(doc_dict)
    assert validated.discipline_params.structural_material_id == "alu_6061_t6"
    assert validated.discipline_params.structural_youngs_modulus_pa == pytest.approx(68.9e9)

    bad_neg = json.loads(json.dumps(doc_dict))
    bad_neg["discipline_params"]["structural_youngs_modulus_pa"] = -1.0
    with pytest.raises(Exception):
        EngineeringDocumentV2.model_validate(bad_neg)

    bad_empty = json.loads(json.dumps(doc_dict))
    bad_empty["discipline_params"]["structural_material_id"] = ""
    with pytest.raises(Exception):
        EngineeringDocumentV2.model_validate(bad_empty)


def test_f1_ui09_xy_workplane_right_handed() -> None:
    origin, u, v, n = normalize_workplane({"normal": [0.0, 0.0, 1.0]})
    assert np.allclose(origin, [0.0, 0.0, 0.0], atol=1e-12)
    assert np.allclose(u, [1.0, 0.0, 0.0], atol=1e-12)
    assert np.allclose(v, [0.0, 1.0, 0.0], atol=1e-12)
    assert np.allclose(n, [0.0, 0.0, 1.0], atol=1e-12)


def test_f1_ui09_occt_box_inertia_parity(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")

    # Asymmetric rectangular plate (0.200 m along X, 0.100 m along Y, 0.050 m along Z), density=1000 kg/m3
    spec = {
        "part_name": "AnalyticPlateX",
        "density_kg_m3": 1000.0,
        "density_source": "analytical_verification_fixture",
        "features": [
            {
                "id": "plate_boss",
                "op": "extrude_boss",
                "depth_m": 0.050,
                "sketch": {
                    "workplane": {"kind": "XY", "normal": [0.0, 0.0, 1.0]},
                    "entities": [
                        {"id": "e1", "kind": "line", "p0": [0.0, 0.0], "p1": [0.200, 0.0]},
                        {"id": "e2", "kind": "line", "p0": [0.200, 0.0], "p1": [0.200, 0.100]},
                        {"id": "e3", "kind": "line", "p0": [0.200, 0.100], "p1": [0.0, 0.100]},
                        {"id": "e4", "kind": "line", "p0": [0.0, 0.100], "p1": [0.0, 0.0]},
                    ],
                    "constraints": [],
                },
            }
        ],
    }
    res = build_freeform_cad_model(spec, export_dir=tmp_path / "exports")
    bbox_min = np.asarray(res["bbox_min_m"], dtype=float)
    bbox_max = np.asarray(res["bbox_max_m"], dtype=float)
    ext = bbox_max - bbox_min
    assert ext[0] == pytest.approx(0.200, abs=1e-4)
    assert ext[1] == pytest.approx(0.100, abs=1e-4)
    assert ext[2] == pytest.approx(0.050, abs=1e-4)
    assert res["volume_m3"] == pytest.approx(0.001, rel=1e-9)
    assert res["mass_kg"] == pytest.approx(1.0, rel=1e-9)
    assert np.allclose(res["center_of_mass_m"], [0.100, 0.050, 0.025], atol=1e-7)

    # Compare OCCT BRepGProp inertia matrix against analytical box_inertia
    i_analytical = box_inertia(1.0, 0.200, 0.100, 0.050)
    assert np.allclose(res["inertia_about_cog_kg_m2"], i_analytical, atol=1e-9)
    props = assemble_mass_properties(
        [Part(name="occt_box", mass_kg=res["mass_kg"], position_m=res["center_of_mass_m"], inertia_about_own_cog=i_analytical)]
    )
    assert np.allclose(props.inertia_about_cog, res["inertia_about_cog_kg_m2"], atol=1e-9)


def test_f1_ui08_disconnected_wire_reports_structured_feature_and_stage(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")
    bad_spec = {
        "part_name": "BrokenCutPart",
        "density_kg_m3": 1550.0,
        "density_source": "material_catalog:cfrp_quasi_iso",
        "mesh_out_path": str(tmp_path / "occt_mesh.json"),
        "features": [
            {
                "id": "base_box",
                "op": "extrude_boss",
                "depth_m": 0.020,
                "sketch": {
                    "entities": [
                        {"id": "b1", "kind": "line", "p0": [0.0, 0.0], "p1": [0.10, 0.0]},
                        {"id": "b2", "kind": "line", "p0": [0.10, 0.0], "p1": [0.10, 0.10]},
                        {"id": "b3", "kind": "line", "p0": [0.10, 0.10], "p1": [0.0, 0.10]},
                        {"id": "b4", "kind": "line", "p0": [0.0, 0.10], "p1": [0.0, 0.0]},
                    ],
                    "constraints": [],
                },
            },
            {
                "id": "broken_cut",
                "op": "extrude_cut",
                "depth_m": 0.010,
                "sketch": {
                    "entities": [
                        {"id": "d1", "kind": "line", "p0": [0.01, 0.01], "p1": [0.04, 0.01]},
                        {"id": "d2", "kind": "line", "p0": [0.06, 0.03], "p1": [0.08, 0.06]},
                    ],
                    "constraints": [],
                },
            },
        ],
    }
    with pytest.raises(FreeformFeatureBuildError) as exc_info:
        build_freeform_cad_model(bad_spec, export_dir=tmp_path / "exports")
    assert exc_info.value.feature_idx == 1
    assert exc_info.value.feature_id == "broken_cut"
    assert exc_info.value.stage == "wire_assembly"

    # Verify CLI wrapper writes structured failure JSON to mesh_out_path
    in_p = tmp_path / "bad_in.json"
    out_p = tmp_path / "bad_out.json"
    in_p.write_text(json.dumps(bad_spec), encoding="utf-8")
    proc = subprocess.run(
        [sys.executable, str(REPO_ROOT / "scripts" / "lab_project.py"), "freeform-cad", str(in_p), str(out_p)],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode != 0
    mesh_err = json.loads(Path(bad_spec["mesh_out_path"]).read_text(encoding="utf-8"))
    assert mesh_err["ok"] is False
    assert mesh_err["status"] == "failed"
    assert mesh_err["failed_feature"] == "broken_cut"
    assert mesh_err["failed_feature_idx"] == 1
    assert mesh_err["failed_stage"] == "wire_assembly"


def test_f1_ui08_complete_boolean_cut_reports_feature_and_recovery_action(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")
    cut_profile = {"id": "cut", "kind": "rect", "center": [0.0, 0.0], "width_m": 0.1, "height_m": 0.08}
    mesh = tmp_path / "occt_mesh.json"
    exports = tmp_path / "exports"
    spec = {
        "part_name": "Boolean cut diagnostic",
        "density_kg_m3": 2700.0,
        "density_source": "analytical_verification_fixture",
        "mesh_out_path": str(mesh),
        "export_dir": str(exports),
        "design_rev_hash": 871204,
        "features": [
            {
                "id": "base-plate",
                "op": "extrude_boss",
                "depth_m": 0.012,
                "sketch": {"entities": [
                    {"id": "plate", "kind": "rect", "center": [0.0, 0.0], "width_m": 0.06, "height_m": 0.04}
                ]},
            },
            {
                "id": "full-removal", "op": "extrude_cut", "depth_m": 0.024,
                "flip_direction": True, "sketch": {"entities": [cut_profile]},
            },
        ],
    }
    inp = tmp_path / "request.json"
    out = tmp_path / "result.json"
    inp.write_text(json.dumps(spec), encoding="utf-8")
    proc = subprocess.run(
        [sys.executable, str(REPO_ROOT / "scripts" / "lab_project.py"), "freeform-cad", str(inp), str(out)],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode != 0
    failure = json.loads(mesh.read_text(encoding="utf-8"))
    assert failure["ok"] is False and failure["status"] == "failed"
    assert failure["design_rev_hash"] == 871204
    assert failure["failed_feature"] == "full-removal"
    assert failure["failed_feature_idx"] == 1
    assert failure["failed_op"] == "extrude_cut"
    assert failure["failed_stage"] == "boolean_cut"
    assert "Reduce the cut depth or profile size" in failure["error"]
    assert not out.exists() and not exports.exists()

    cut_profile.update(width_m=0.02, height_m=0.01)
    rebuilt = build_freeform_cad_model({**spec, "mesh_out_path": None})
    assert rebuilt["brep_check_valid"] is True
    assert rebuilt["volume_m3"] == pytest.approx((0.06 * 0.04 - 0.02 * 0.01) * 0.012, rel=1e-9)


@pytest.mark.parametrize(
    ("feature", "expected_stage", "detail"),
    [
        ({"op": "revolve", "angle_deg": 0.1}, "revolve", "angle_deg"),
        ({"op": "loft", "loft_offset_m": 0.0}, "loft", "loft_offset_m"),
        ({"op": "sweep", "path_points_m": [[0.0, 0.0, 0.0]]}, "sweep", "path_points_m"),
        ({"op": "fillet", "radius_m": 0.0}, "fillet", "value must be"),
        ({"op": "shell", "thickness_m": 0.0}, "shell", "wall thickness"),
    ],
    ids=["revolve-angle", "loft-offset", "sweep-path", "fillet-radius", "shell-thickness"],
)
def test_f1_ui08_feature_failure_retains_identity_through_worker(
    tmp_path: Path, feature: dict, expected_stage: str, detail: str,
) -> None:
    pytest.importorskip("cadquery")
    mesh = tmp_path / "occt_mesh.json"
    exports = tmp_path / "exports"
    sketch = {"entities": [
        {"id": "profile", "kind": "rect", "center": [0.0, 0.0], "width_m": 0.06, "height_m": 0.04}
    ]}
    spec = {
        "part_name": "CAD feature refusal",
        "density_kg_m3": 2700.0,
        "density_source": "analytical_verification_fixture",
        "mesh_out_path": str(mesh),
        "export_dir": str(exports),
        "design_rev_hash": 871205,
        "features": [
            {"id": "base", "op": "extrude_boss", "depth_m": 0.012, "sketch": sketch},
            {"id": "failed-feature", "sketch": sketch, **feature},
        ],
    }
    inp = tmp_path / "request.json"
    out = tmp_path / "result.json"
    inp.write_text(json.dumps(spec), encoding="utf-8")
    proc = subprocess.run(
        [sys.executable, str(REPO_ROOT / "scripts" / "lab_project.py"), "freeform-cad", str(inp), str(out)],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode != 0
    failure = json.loads(mesh.read_text(encoding="utf-8"))
    assert failure["ok"] is False and failure["status"] == "failed"
    assert failure["design_rev_hash"] == 871205
    assert failure["failed_feature"] == "failed-feature"
    assert failure["failed_feature_idx"] == 1
    assert failure["failed_op"] == feature["op"]
    assert failure["failed_stage"] == expected_stage
    assert detail in failure["error"]
    assert not out.exists() and not exports.exists()


def test_f1_uncertainty_and_omitted_material_fos_provenance() -> None:
    s_default = SourceInfo(source="Manufacturer summary sheet")
    assert s_default.uncertainty_source == "ASSUMED_DEFAULT"
    assert s_default.has_explicit_uncertainty is False

    s_measured = SourceInfo(source="Bench load-cell calibration", uncertainty_pct=1.8, uncertainty_source="MEASURED")
    assert s_measured.uncertainty_source == "MEASURED"
    assert s_measured.has_explicit_uncertainty is True

    wb_omit = solve_wingbox_shell_beam_fea({"wingspan_m": 2.0, "mass_kg": 8.0})
    assert wb_omit["structural_fos"] is None
    assert wb_omit["structural_fos_available"] is False
    assert wb_omit["authoritative_result_accepted"] is False
    assert math.isfinite(wb_omit["exploratory_default_structural_fos"])
