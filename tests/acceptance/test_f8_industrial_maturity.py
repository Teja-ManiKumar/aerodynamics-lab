"""Phase F8 industrial product maturity, audit remediation, credibility fail-closed, and packaging integrity tests."""

from __future__ import annotations

import json
from math import pi
from pathlib import Path

import pytest

from desktop_worker.windows_packaging import (
    stage_standalone_package,
    verify_staged_package_integrity,
)
from geometry.freeform_cad import build_freeform_cad_model
from geometry.part_designer import CustomPartRecipe, build_custom_part
from physics.validation.credibility import (
    PhysicalEvidenceStatus,
    propagate_upstream_qualification,
)

REPO_ROOT = Path(__file__).resolve().parents[2]


def test_f8_unauthenticated_software_caller_cannot_self_promote() -> None:
    """Section 96: Software callers passing boolean independent_validation_accepted=True without signed receipt must fail closed."""
    promoted_attempt = propagate_upstream_qualification(
        upstream_statuses={"cfd": "VERIFIED", "structural": "VERIFIED"},
        diagnostics_available=True,
        iterative_converged=True,
        discretization_verified=True,
        independent_validation_accepted=True,
    )
    assert promoted_attempt["model_validated"] is False
    assert promoted_attempt["promoted_to_validated"] is False
    assert promoted_attempt["physical_evidence_status"] == PhysicalEvidenceStatus.DEVELOPMENT_COMPARISON.value
    assert "unauthenticated_software_caller_cannot_self_promote" in promoted_attempt["propagated_limitations"]

    # Partial or forged receipt without custody / hash attestation also fails closed.
    forged_receipt = propagate_upstream_qualification(
        upstream_statuses={"cfd": "VERIFIED"},
        diagnostics_available=True,
        iterative_converged=True,
        discretization_verified=True,
        independent_validation_accepted=True,
        external_validation_receipt={
            "reviewer_id": "rev-1",
            "custody_verified": True,
            "receipt_sha256": "deadbeef",
        },
    )
    assert forged_receipt["model_validated"] is False
    assert forged_receipt["promoted_to_validated"] is False


def test_f8_occt_rounded_plate_exact_volume_mass_and_bounds(tmp_path: Path) -> None:
    """Section 51: Exact OCCT B-Rep RoundedPlate (453x145x12 mm, r=8 mm, rho=1580 kg/m3) volume/mass oracle."""
    r = 0.008
    t = 0.012
    length, width = 0.453, 0.145
    expected_v = ((length - width) * width + pi * (width / 2) ** 2 - pi * r**2) * t
    recipe = CustomPartRecipe(
        part_name="F8RoundedPlate",
        sketch_kind="rounded_plate",
        width_m=0.145,
        length_m=0.453,
        thickness_m=t,
        hole_radius_m=r,
        circular_pattern_count=1,
        density_kg_m3=1580.0,
        density_source="F8_EXACT_REFERENCE",
    )
    out = build_custom_part(recipe, export_dir=tmp_path)
    assert out["mass_kg"] == pytest.approx(expected_v * 1580.0, rel=1e-7)
    assert out["volume_m3"] == pytest.approx(expected_v, rel=1e-7)

    import ezdxf

    drawing = ezdxf.readfile(out["exports"]["dxf"])
    assert drawing.units == ezdxf.units.MM
    arcs = drawing.modelspace().query("ARC")
    assert sorted(arc.dxf.center.x for arc in arcs) == pytest.approx([-154, 154])
    assert [arc.dxf.radius for arc in arcs] == pytest.approx([72.5, 72.5])
    (bore,) = drawing.modelspace().query("CIRCLE")
    assert tuple(bore.dxf.center) == pytest.approx((0, 0, 0))
    assert bore.dxf.radius == pytest.approx(8)

    cq = pytest.importorskip("cadquery")
    assert out["occt_exact_brep"]
    shape = cq.importers.importStep(out["exports"]["step"]).val()
    assert shape.isValid() and len(shape.Solids()) == 1
    box = shape.BoundingBox()
    assert (box.xlen, box.ylen, box.zlen) == pytest.approx((453, 145, 12))
    assert shape.Volume() * 1e-9 == pytest.approx(expected_v, rel=1e-7)
    assert shape.Center().toTuple() == pytest.approx((0, 0, 6), abs=1e-7)
    walls = [face for face in shape.Faces() if face.geomType() == "CYLINDER"]
    assert sorted(f.Area() for f in walls) == pytest.approx([2*pi*8*12, pi*72.5*12, pi*72.5*12])
    for z in (0.1, 6, 11.9):
        assert not shape.Solids()[0].isInside((0, 0, z))
        assert shape.Solids()[0].isInside((8.1, 0, z))
        assert not shape.Solids()[0].isInside((220, 65, z))

    # Independent centroidal moments of the web and two offset semicircles
    # less the centre bore. The recipe's longitudinal direction is X.
    a, R = (length - width) / 2, width / 2
    caps = pi * (R**4 - r**4) / 4
    xx = (2*a) * width**3 / 12 + caps
    yy = width * (2*a)**3 / 12 + caps + 8*a*R**3 / 3 + pi*a*a*R**2
    depth = expected_v * t**2 / 12
    expected = (xx*t + depth, yy*t + depth, (xx + yy)*t)
    tensor = shape.matrixOfInertia(shape)
    for i in range(3):
        for j in range(3):
            assert tensor[i][j] * 1e-15 == pytest.approx(expected[i] if i == j else 0, abs=1e-13)


def test_f8_occt_rectangular_plate_with_through_bore(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")
    r, t = 0.008, 0.012

    # Verify build_freeform_cad_model exact B-Rep on box + circular bore using closed features
    hx, hy = 0.2265, 0.0725
    ff_spec = {
        "part_name": "F8ExactPlate",
        "density_kg_m3": 1580.0,
        "density_source": "F8_EXACT_REFERENCE",
        "features": [
            {
                "op": "extrude_boss",
                "depth_m": t,
                "sketch": {
                    "entities": [
                        {"id": "l0", "kind": "line", "p0": [-hx, -hy], "p1": [hx, -hy]},
                        {"id": "l1", "kind": "line", "p0": [hx, -hy], "p1": [hx, hy]},
                        {"id": "l2", "kind": "line", "p0": [hx, hy], "p1": [-hx, hy]},
                        {"id": "l3", "kind": "line", "p0": [-hx, hy], "p1": [-hx, -hy]},
                    ],
                },
            },
            {
                "op": "extrude_cut",
                "symmetric": True,
                "depth_m": 2.0 * t,
                "sketch": {
                    "entities": [
                        {"id": "c0", "kind": "circle", "center": [0.0, 0.0], "radius": r},
                    ],
                },
            },
        ],
    }
    ff_out = build_freeform_cad_model(ff_spec, export_dir=tmp_path / "ff")
    assert ff_out["ok"] is True
    assert ff_out["brep_check_valid"] is True
    assert ff_out["is_valid"] is True
    expected_v = (0.453 * 0.145 - 3.141592653589793 * r * r) * t
    assert ff_out["volume_m3"] == pytest.approx(expected_v, rel=1e-7)
    assert ff_out["mass_kg"] == pytest.approx(expected_v * 1580.0, rel=1e-7)


def test_f8_strict_packaging_integrity_and_negative_controls(tmp_path: Path) -> None:
    """Reject modified payload, unlisted extra payload file, tampered manifest, and missing NOTICE."""
    stage_dir = tmp_path / "pkg with spaces"
    stage_standalone_package(stage_dir, repo_root=REPO_ROOT)

    clean = verify_staged_package_integrity(stage_dir, strict_filesystem=True)
    assert clean["integrity_ok"] is True

    # 1. Extra unlisted payload file
    rogue = stage_dir / "rogue_payload.dll"
    rogue.write_bytes(b"unlisted")
    extra_res = verify_staged_package_integrity(stage_dir, strict_filesystem=True)
    assert extra_res["integrity_ok"] is False
    assert any("unexpected_unlisted_payload_file:rogue_payload.dll" in m for m in extra_res["mismatches"])
    rogue.unlink()

    # 2. Tampered NOTICE / missing NOTICE
    notice_path = stage_dir / "NOTICE"
    saved_notice = notice_path.read_bytes()
    notice_path.unlink()
    missing_notice = verify_staged_package_integrity(stage_dir, strict_filesystem=True)
    assert missing_notice["integrity_ok"] is False
    assert any("NOTICE" in m for m in missing_notice["mismatches"])
    notice_path.write_bytes(saved_notice)

    # 3. Corrupted payload file hash mismatch
    lic_path = stage_dir / "LICENSE"
    saved_lic = lic_path.read_bytes()
    lic_path.write_bytes(saved_lic + b"\nTAMPERED")
    tamper_res = verify_staged_package_integrity(stage_dir, strict_filesystem=True)
    assert tamper_res["integrity_ok"] is False
    lic_path.write_bytes(saved_lic)


def test_f8_governance_contracts_and_policy_preserved() -> None:
    """Preserve ELv2 license, prospective policy, 81/150 task counts, and 0/20 physical acceptance."""
    lic_text = (REPO_ROOT / "LICENSE").read_text(encoding="utf-8")
    assert "Elastic License 2.0" in lic_text

    tasks = json.loads((REPO_ROOT / "docs" / "planning" / "tasks.json").read_text(encoding="utf-8"))
    task_list = tasks.get("tasks", [])
    assert len(task_list) == 150
    done_cnt = sum(1 for t in task_list if t.get("status") == "done")
    assert done_cnt == 81

    reg = json.loads((REPO_ROOT / "data" / "registry.json").read_text(encoding="utf-8"))
    sources = reg.get("sources", [])
    campaigns = reg.get("campaigns", [])
    assert len(sources) == 70
    assert len(campaigns) == 20
    assert all(c.get("validation_status") != "PHYSICAL_VALIDATION_ACCEPTED" for c in campaigns)

    tol_text = (REPO_ROOT / "docs" / "VALIDATION_TOLERANCES.md").read_text(encoding="utf-8")
    assert "PROSPECTIVE_PENDING_OWNER_AND_QUALIFIED_REVIEW" in tol_text
