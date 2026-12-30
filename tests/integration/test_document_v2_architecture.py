"""Phase 2 Universal Engineering Document Architecture (document_version = '2.0') tests."""

from __future__ import annotations

from hashlib import sha256
import json
import math
import os
from pathlib import Path
import sys
import time

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "apps/api"), str(ROOT / "packages"), str(ROOT / "packages/shared-schemas")]

from aeroforge_schemas.document_v2 import (  # noqa: E402
    AssemblyInstanceV2,
    AssemblyV2,
    ElectricalConnectionV2,
    EngineeringDocumentV2,
    EvidenceRecordV2,
    LegacyExportIncompatibilityError,
    MechanicalMateV2,
    PartDefinitionV2,
    check_v1_export_compatibility,
    export_v2_to_v1,
    export_v2_to_v1_with_report,
    fork_document,
    jcs_canonical_bytes,
    jcs_canonicalize,
    migrate_to_v2,
    strict_json_loads,
)
from aeroforge_schemas.project import GeometryAsset  # noqa: E402
from app.services.project_assets import asset_bytes  # noqa: E402
from desktop_worker.project_workflow import (  # noqa: E402
    ProjectWorkflowError,
    create_document_v2,
    fork_project_document_file,
    inspect_and_validate_document_v2,
    list_document_versions_v2,
    recover_last_valid_document_v2,
    save_and_version_document_v2,
)

FIXTURES_DIR = ROOT / "tests" / "fixtures" / "phase2_documents"


@pytest.mark.parametrize("transient", [True, False])
def test_recovery_directory_publication_lock(tmp_path: Path, monkeypatch, transient: bool) -> None:
    from desktop_worker import io, project_workflow

    doc = create_document_v2("Directory publication")
    project = tmp_path / "project.json"
    original = os.replace
    attempts = []

    def replace(src, dst):
        if Path(src).name.startswith(".staging_"):
            attempts.append(Path(dst))
            if len(attempts) == 1 or not transient:
                raise PermissionError("Acquisition failed")
        return original(src, dst)

    monkeypatch.setattr(os, "replace", replace)
    monkeypatch.setattr(io, "_windows_access_lock", lambda exc: transient and isinstance(exc, PermissionError))
    if transient:
        project_workflow.write_recovery_snapshot_v2(doc, project, tmp_path)
        assert len(attempts) == 2 and attempts[0] == attempts[1]
        pointer = json.loads((attempts[0].parent / "committed.v2.json").read_text(encoding="utf-8"))
        assert pointer["generation_dir"] == attempts[0].name
        assert (attempts[0] / "snapshot.v2.json").is_file()
    else:
        with pytest.raises(PermissionError, match="Acquisition failed"):
            project_workflow.write_recovery_snapshot_v2(doc, project, tmp_path)
        assert len(attempts) == 1 and not attempts[0].exists()
        assert not (attempts[0].parent / "committed.v2.json").exists()


def test_jcs_golden_vectors_match_rfc8785_and_cpp() -> None:
    vectors = json.loads((FIXTURES_DIR / "jcs_golden_vectors.json").read_text(encoding="utf-8"))
    for v in vectors:
        parsed = strict_json_loads(v["json_text"])
        got = jcs_canonicalize(parsed)
        assert got == v["expected_jcs"], v["id"]
        assert sha256(jcs_canonical_bytes(parsed)).hexdigest() == v["expected_sha256"], v["id"]


def test_strict_json_rejects_duplicates_and_nonfinite() -> None:
    with pytest.raises(ValueError, match="Duplicate"):
        strict_json_loads('{"a": 1, "a": 2}')
    with pytest.raises(ValueError, match="Duplicate"):
        strict_json_loads('{"nested": {"x": 1, "x": 2}}')
    with pytest.raises(ValueError):
        strict_json_loads('{"x": NaN}')
    with pytest.raises(ValueError):
        strict_json_loads('{"x": Infinity}')


def test_uuid4_independence_and_fork_lineage(tmp_path: Path) -> None:
    d1 = create_document_v2("Same Name", vehicle_family="multirotor")
    d2 = create_document_v2("Same Name", vehicle_family="multirotor")
    assert d1.metadata.project_id != d2.metadata.project_id
    assert d1.metadata.revision_id != d2.metadata.revision_id

    forked = fork_document(d1, new_name="Forked Concept")
    assert forked.metadata.project_id != d1.metadata.project_id
    assert forked.metadata.forked_from_project_id == d1.metadata.project_id
    assert forked.metadata.forked_from_revision_id == d1.metadata.revision_id
    assert forked.engineering_input_sha256() == d1.engineering_input_sha256()

    src = tmp_path / "src.v2.json"
    save_and_version_document_v2(d1, tmp_path, src, note="base")
    dst = tmp_path / "fork.v2.json"
    res = fork_project_document_file(src, dst, asset_root=tmp_path, new_name="ForkFile")
    assert res["project_id"] != d1.metadata.project_id
    assert res["document"]["metadata"]["forked_from_project_id"] == d1.metadata.project_id


def test_all_frozen_phase2_fixtures_migrate_and_preserve_unknown_backends() -> None:
    manifest = json.loads((FIXTURES_DIR / "MANIFEST.json").read_text(encoding="utf-8"))
    for item in manifest["fixtures"]:
        fn = item["filename"]
        if fn == "jcs_golden_vectors.json":
            continue
        raw_bytes = (FIXTURES_DIR / fn).read_bytes()
        assert sha256(raw_bytes).hexdigest() == item["sha256"]
        if fn == "legacy_evidence_bundle_meta.json":
            # PeerBundleManifest metadata fixture is not a vehicle design doc; skip vehicle migration
            continue
        doc = migrate_to_v2(raw_bytes)
        assert doc.document_version == "2.0"
        assert doc.conventions.units == "SI"
        assert doc.conventions.quaternion_order == "wxyz"
        if fn == "native_fixed_wing.json":
            assert doc.classification.vehicle_family == "fixed_wing"
            assert math.isclose(doc.vehicle_params.wingspan_m, 2.2)
        if fn == "with_composite_plies.json":
            assert len(doc.composite_layup.plies) == 4
            assert math.isclose(doc.composite_layup.plies[1].angle_rad, math.radians(45.0), rel_tol=1e-9)
        if fn == "with_controller_dag.json":
            assert len(doc.control_graph.nodes) == 3
            assert doc.control_graph.output_node_id == 2
        if fn == "with_cfd_fea_bcs.json":
            assert doc.boundary_conditions.fea_fixed_face_ids == [0, 3]
            assert doc.boundary_conditions.cfd_inlet_face_ids == [4]
        if fn in ("legacy_multirotor.json", "v1_engineering_project.json"):
            # True Version 1.0 compatible fixtures MUST export cleanly and match representable semantics on re-import
            assert check_v1_export_compatibility(doc) == []
            v1_back = export_v2_to_v1(doc)
            assert v1_back.document_version == "1.0"
            reimported = migrate_to_v2(v1_back.model_dump(mode="json"))
            assert reimported.metadata.project_id == doc.metadata.project_id
            assert reimported.metadata.name == doc.metadata.name
            assert reimported.classification.vehicle_family == doc.classification.vehicle_family
            assert reimported.environment.model_dump(mode="json") == doc.environment.model_dump(mode="json")
            assert reimported.experiment.model_dump(mode="json") == doc.experiment.model_dump(mode="json")
            assert [a.model_dump(mode="json") for a in reimported.geometry.assets] == [
                a.model_dump(mode="json") for a in doc.geometry.assets
            ]
            assert len(reimported.assembly.instances) == len(doc.assembly.instances)
            assert reimported.geometry.legacy_parts == doc.geometry.legacy_parts
            assert reimported.geometry.legacy_rotors == doc.geometry.legacy_rotors
        else:
            # Fixtures with native V2 properties/backends CANNOT pretend lossless V1 export without lossy consent
            issues = check_v1_export_compatibility(doc)
            assert issues
            with pytest.raises(LegacyExportIncompatibilityError):
                export_v2_to_v1(doc)
            orig_fp = doc.fingerprint()
            lossy_rep = export_v2_to_v1_with_report(doc, allow_lossy=True)
            assert lossy_rep["lossy"] is True
            assert lossy_rep["incompatible_properties"] == issues
            assert doc.fingerprint() == orig_fp  # Original V2 document unchanged

    # Unknown historical backend_id preserved cleanly without dropping experiment record
    custom_v2 = create_document_v2("Historical Solver Doc")
    custom_v2.experiment.backend_id = "legacy_custom_vlm_1998"
    roundtrip = migrate_to_v2(custom_v2.canonical_bytes())
    assert roundtrip.experiment.backend_id == "legacy_custom_vlm_1998"


def test_assembly_cycles_self_mates_and_nonunit_quaternions_rejected() -> None:
    with pytest.raises(ValueError, match="Containment cycle"):
        AssemblyV2(
            part_definitions=[PartDefinitionV2(part_def_id="arm")],
            instances=[
                AssemblyInstanceV2(instance_id="a", part_def_id="arm", parent_instance_id="b"),
                AssemblyInstanceV2(instance_id="b", part_def_id="arm", parent_instance_id="a"),
            ],
        )
    with pytest.raises(ValueError, match="Self-mate"):
        AssemblyV2(
            mechanical_mates=[MechanicalMateV2(id="m1", parent_body="chassis", child_body="chassis")]
        )
    with pytest.raises(ValueError, match="unit norm"):
        AssemblyInstanceV2(instance_id="a", part_def_id="arm", orientation_wxyz=(2.0, 0.0, 0.0, 0.0))


def test_dependency_invalidation_preserves_evidence_and_ignores_presentation() -> None:
    doc = create_document_v2("Dependency Proof")
    h0 = doc.engineering_input_sha256()
    doc.evidence_records.append(
        EvidenceRecordV2(
            status="CURRENT",
            qualification_state="DEVELOPMENT",
            solver_id="lab_core_viscous_cfd",
            document_revision=doc.metadata.document_revision,
            revision_id=doc.metadata.revision_id,
            engineering_input_sha256=h0,
            summary="Run 1 OK",
        )
    )

    # Presentation changes MUST NOT invalidate physics or evidence
    doc.presentation_preferences.camera_yaw_rad = 1.9
    doc.presentation_preferences.unit_system = "AviationImperial"
    doc.reconcile_evidence_staleness()
    assert doc.engineering_input_sha256() == h0
    assert doc.evidence_records[0].status == "CURRENT"

    # Physical change transitions CURRENT -> STALE while preserving historical record
    doc.vehicle_params.arm_length_m = 0.55
    doc.bump_revision("lengthen arm")
    assert doc.engineering_input_sha256() != h0
    assert len(doc.evidence_records) == 1
    assert doc.evidence_records[0].status == "STALE"
    assert doc.evidence_records[0].summary == "Run 1 OK"


def test_native_part_appearance_survives_worker_document_roundtrip(tmp_path: Path) -> None:
    doc = create_document_v2("Native appearance compatibility")
    expected_hash = doc.engineering_input_sha256()
    native_payload = doc.model_dump(mode="json")
    appearance = {
        "preset_id": "custom", "base_color_srgb": [0.2, 0.5, 0.85],
        "metalness": 0.18, "roughness": 0.61, "f0": 0.05, "opacity": 0.75,
    }
    native_payload["presentation_preferences"]["custom_part_appearance"] = appearance
    loaded = inspect_and_validate_document_v2(json.dumps(native_payload))
    assert loaded.engineering_input_sha256() == expected_hash
    assert loaded.model_dump(mode="json")["presentation_preferences"]["custom_part_appearance"] == appearance

    path = tmp_path / "appearance.v2.json"
    save_and_version_document_v2(loaded, tmp_path, path)
    reopened = inspect_and_validate_document_v2(path.read_text(encoding="utf-8"))
    assert reopened.engineering_input_sha256() == expected_hash
    assert reopened.model_dump(mode="json")["presentation_preferences"]["custom_part_appearance"] == appearance

    native_payload["presentation_preferences"]["custom_part_appearance"]["opacity"] = 1.1
    with pytest.raises(ProjectWorkflowError, match="opacity"):
        inspect_and_validate_document_v2(json.dumps(native_payload))


def test_unset_structural_overrides_match_native_engineering_digest() -> None:
    doc = create_document_v2("Native optional-field identity")
    native_payload = doc.model_dump(mode="json")
    native_engineering = doc.engineering_input_payload()
    fields = ("structural_material_id", "structural_youngs_modulus_pa", "structural_yield_mpa")
    for key in fields:
        native_payload["discipline_params"].pop(key, None)
        native_engineering["discipline_params"].pop(key, None)
    expected = sha256(jcs_canonical_bytes(native_engineering)).hexdigest()
    loaded = EngineeringDocumentV2.model_validate(native_payload)
    assert doc.engineering_input_sha256() == loaded.engineering_input_sha256() == expected
    for key in fields:
        native_payload["discipline_params"][key] = None
    legacy = EngineeringDocumentV2.model_validate(native_payload)
    assert legacy.engineering_input_sha256() == expected
    legacy.discipline_params.structural_material_id = "alu_6061_t6"
    legacy.discipline_params.structural_youngs_modulus_pa = 68.9e9
    legacy.discipline_params.structural_yield_mpa = 276.0
    assert legacy.engineering_input_sha256() != expected


@pytest.mark.parametrize("field,value", [
    ("generation", 2), ("document_revision", 2), ("revision_id", "24ec1360-b146-49b5-ba3d-718037f7a345"),
])
def test_recovery_refuses_a_pointer_with_mismatched_generation_identity(tmp_path, field, value) -> None:
    project = tmp_path / "primary.v2.json"
    doc = create_document_v2("Recovery generation identity")
    saved = save_and_version_document_v2(doc, tmp_path, project)
    pointer = Path(saved["recovery_path"]).parent.parent / "committed.v2.json"
    original = pointer.read_bytes()
    mutated = json.loads(original)
    mutated[field] = value
    pointer.write_text(json.dumps(mutated), encoding="utf-8")
    restored_path = tmp_path / "restored.v2.json"
    with pytest.raises(ProjectWorkflowError, match="mismatch") as err:
        recover_last_valid_document_v2(project, restore_to=restored_path)
    assert err.value.category == "corrupt_recovery" and not restored_path.exists()
    pointer.write_bytes(original)
    assert recover_last_valid_document_v2(project)["recovered"]


def test_legacy_python_null_override_recovery_preserves_current_evidence(tmp_path: Path) -> None:
    doc = create_document_v2("Legacy Python recovery digest")
    legacy_digest = doc.legacy_null_materials_sha256()
    assert legacy_digest != doc.engineering_input_sha256()
    doc.evidence_records.append(EvidenceRecordV2(
        engineering_input_sha256=legacy_digest,
        document_revision=doc.metadata.document_revision,
        revision_id=doc.metadata.revision_id,
    ))
    project = tmp_path / "legacy.v2.json"
    saved = save_and_version_document_v2(doc, tmp_path, project)
    manifest_path = Path(saved["recovery_path"]).parent / "manifest.v2.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    manifest["engineering_input_sha256"] = legacy_digest
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
    restored = recover_last_valid_document_v2(project)
    assert restored["document"]["evidence_records"][0]["status"] == "CURRENT"
    assert restored["document"]["evidence_records"][0]["engineering_input_sha256"] == legacy_digest
    doc.vehicle_params.arm_length_m += 0.05
    doc.reconcile_evidence_staleness()
    assert doc.evidence_records[0].status == "STALE"


def test_project_isolated_recovery_and_version_corruption_guard(tmp_path: Path) -> None:
    doc_a = create_document_v2("Proj A")
    doc_b = create_document_v2("Proj B")
    file_a = tmp_path / "proj_a.v2.json"
    file_b = tmp_path / "proj_b.v2.json"

    save_and_version_document_v2(doc_a, tmp_path, file_a, note="A v1")
    save_and_version_document_v2(doc_b, tmp_path, file_b, note="B v1")

    doc_a.vehicle_params.wingspan_m = 2.5
    doc_a.bump_revision()
    save_and_version_document_v2(doc_a, tmp_path, file_a, note="A v2")

    vers_a = list_document_versions_v2(file_a)
    vers_b = list_document_versions_v2(file_b)
    assert len(vers_a["versions"]) == 2
    assert len(vers_b["versions"]) == 1
    assert vers_a["project_id"] == doc_a.metadata.project_id
    assert vers_b["project_id"] == doc_b.metadata.project_id

    # Corrupt file_a on disk and verify isolated recovery restores Proj A cleanly
    file_a.write_text("{corrupt", encoding="utf-8")
    rec = recover_last_valid_document_v2(file_a, restore_to=file_a)
    assert rec["recovered"] is True
    assert rec["document"]["metadata"]["project_id"] == doc_a.metadata.project_id
    assert rec["document"]["vehicle_params"]["wingspan_m"] == 2.5

    # Corrupt version index fails closed without silently overwriting versions directory
    idx_a = tmp_path / "versions" / doc_a.metadata.project_id / "index.v2.json"
    idx_a.write_text("{corrupt index", encoding="utf-8")
    with pytest.raises(ProjectWorkflowError, match="Version index is corrupted") as exc_info:
        save_and_version_document_v2(doc_a, tmp_path, file_a, note="should fail")
    assert exc_info.value.category == "corrupt_version_index"


def test_asset_symlink_and_traversal_rejected(tmp_path: Path) -> None:
    outside = tmp_path / "outside.txt"
    outside.write_text("secret", encoding="utf-8")
    root = tmp_path / "proj"
    root.mkdir()
    with pytest.raises(ValueError, match="Unsafe relative|relative"):
        asset_bytes(root, "../outside.txt", sha256(b"secret").hexdigest())

    link_path = root / "link.step"
    try:
        os.symlink(outside, link_path)
    except (OSError, NotImplementedError):
        return  # Windows without Developer Mode symlink privilege skips OS symlink creation
    with pytest.raises(ValueError, match="symlink|reparse"):
        asset_bytes(root, "link.step", sha256(b"secret").hexdigest())


def test_benchmark_200_v2_migration_and_save_open_latency(tmp_path: Path) -> None:
    v1_path = ROOT / "data" / "benchmarks" / "assembly-200" / "project.json"
    doc = inspect_and_validate_document_v2(v1_path.read_text(encoding="utf-8"), v1_path.parent)
    assert doc.classification.benchmark_preset == "benchmark_200"
    assert len(doc.assembly.instances) == 200
    assert len(doc.assembly.part_definitions) <= 20

    t0 = time.perf_counter()
    dst = tmp_path / "bench200.v2.json"
    save_and_version_document_v2(doc, v1_path.parent, dst, create_version=False)
    save_cold_assets_s = time.perf_counter() - t0

    t_warm = time.perf_counter()
    save_and_version_document_v2(doc, v1_path.parent, dst, create_version=False)
    save_warm_s = time.perf_counter() - t_warm

    t_json = time.perf_counter()
    doc.canonical_bytes()
    json_s = time.perf_counter() - t_json

    t1 = time.perf_counter()
    reopened = inspect_and_validate_document_v2(dst.read_text(encoding="utf-8"), tmp_path)
    open_s = time.perf_counter() - t1
    assert reopened.fingerprint() == doc.fingerprint()
    assert json_s < 1.0 and open_s < 3.0 and save_cold_assets_s < 20.0 and save_warm_s < 20.0


def test_supported_and_unsupported_v1_export_contract_all_families() -> None:
    """Test F & G: all 4 V1 classifications roundtrip without helicopter->multirotor substitution;
    unsupported classifications/backends/properties fail closed unless lossy export explicitly authorized."""
    for fam in ("multirotor", "fixed_wing", "helicopter", "vtol"):
        doc = create_document_v2(f"Clean V1 {fam}", vehicle_family=fam)
        doc.experiment.backend_id = "unassigned"
        doc.experiment.parameters = {"alpha_rad": 0.12, "tag": fam}
        doc.assembly.part_definitions.append(
            PartDefinitionV2(part_def_id="comp_root", catalog_id="comp_root", name="Root", category="AssemblyComponent")
        )
        doc.assembly.instances.append(
            AssemblyInstanceV2(instance_id="root", part_def_id="comp_root", name="Root", orientation_wxyz=(1.0, 0.0, 0.0, 0.0))
        )
        assert check_v1_export_compatibility(doc) == []
        v1 = export_v2_to_v1(doc)
        assert v1.aircraft_family == fam
        assert v1.experiment.backend_id == "unassigned"
        assert v1.experiment.parameters == {"alpha_rad": 0.12, "tag": fam}
        reimp = migrate_to_v2(v1.model_dump(mode="json"))
        assert reimp.classification.vehicle_family == fam
        assert reimp.metadata.project_id == doc.metadata.project_id
        assert [i.instance_id for i in reimp.assembly.instances] == ["root"]

    # Unsupported backend or family or electrical connections refuses lossless export cleanly
    heli_native = create_document_v2("Native Heli", vehicle_family="helicopter")
    heli_native.experiment.backend_id = "custom_rotary_cfd_solver"
    heli_native.assembly.electrical_connections.append(
        ElectricalConnectionV2(id="wire_1", source_node="bat", target_node="esc")
    )
    orig_fp = heli_native.fingerprint()
    with pytest.raises(LegacyExportIncompatibilityError) as exc_info:
        export_v2_to_v1(heli_native)
    assert any("experiment.backend_id" in s for s in exc_info.value.incompatibilities)
    assert any("electrical_connections" in s for s in exc_info.value.incompatibilities)
    rep = export_v2_to_v1_with_report(heli_native, allow_lossy=True)
    assert rep["lossy"] is True
    assert rep["project"].aircraft_family == "helicopter"
    assert heli_native.fingerprint() == orig_fp


def test_python_recovery_failures_interruption_and_concurrent_sessions(tmp_path: Path) -> None:
    """Test H & I & K in Python workflow: missing/corrupt manifest, digest/project mismatch, missing asset,
    interrupted generation updates preserving prior generation, concurrent conflict, and immutable version protection."""
    from desktop_worker.project_workflow import write_recovery_snapshot_v2

    work_dir = tmp_path / "work"
    work_dir.mkdir()
    asset_rel = "assets/wing.step"
    asset_file = work_dir / asset_rel
    asset_file.parent.mkdir(parents=True)
    asset_bytes_data = b"ISO-10303-21;SYNTHETIC_WING;"
    asset_file.write_bytes(asset_bytes_data)
    asset_sha = sha256(asset_bytes_data).hexdigest()

    doc = create_document_v2("Recovery Suite")
    doc.geometry.assets.append(GeometryAsset(id="wing_step", path=asset_rel, sha256=asset_sha, role="exact_geometry"))
    doc.evidence_records.append(
        EvidenceRecordV2(
            status="CURRENT",
            qualification_state="DEVELOPMENT",
            solver_id="lab_core_viscous_cfd",
            document_revision=1,
            revision_id=doc.metadata.revision_id,
            engineering_input_sha256=doc.engineering_input_sha256(),
            summary="Baseline CFD",
            metrics={"cl": 0.72, "cd": 0.045},
            artifacts=["results/cl_cd.csv"],
        )
    )
    proj_file = work_dir / "proj.v2.json"
    save1 = save_and_version_document_v2(doc, work_dir, proj_file, session_id="sess_a", expected_base_generation=0, note="v1")
    gen1 = save1["recovery_generation"]
    assert gen1 == 1

    # Test K: attempting to save directly onto immutable version snapshot file refuses fail-closed
    ver_file = work_dir / save1["version"]["path"]
    ver_bytes_before = ver_file.read_bytes()
    with pytest.raises(ProjectWorkflowError, match="immutable"):
        save_and_version_document_v2(doc, work_dir, ver_file, create_version=False)
    assert ver_file.read_bytes() == ver_bytes_before

    # Interrupted gen 2 across all fault stages leaves gen 1 cleanly recoverable
    doc2 = EngineeringDocumentV2.model_validate(doc.model_dump(mode="json"))
    doc2.vehicle_params.wingspan_m = 2.9
    doc2.bump_revision("expand span")
    for stage in ("before_snapshot", "after_snapshot_before_manifest", "after_manifest_before_commit", "at_commit"):
        with pytest.raises(ProjectWorkflowError):
            write_recovery_snapshot_v2(
                doc2, proj_file, work_dir, session_id="sess_a", expected_base_generation=gen1, fault_stage=stage
            )
        rec = recover_last_valid_document_v2(proj_file)
        assert rec["recovered"] is True
        assert rec["document"]["metadata"]["document_revision"] == 1
        assert rec["document"]["evidence_records"][0]["metrics"] == {"cl": 0.72, "cd": 0.045}
        assert rec["document"]["evidence_records"][0]["artifacts"] == ["results/cl_cd.csv"]

    # Commit gen 2 cleanly under sess_a; concurrent stale sess_b at base gen1 MUST fail conflict check
    write_recovery_snapshot_v2(doc2, proj_file, work_dir, session_id="sess_a", expected_base_generation=gen1)
    with pytest.raises(ProjectWorkflowError, match="Concurrent session conflict"):
        write_recovery_snapshot_v2(doc, proj_file, work_dir, session_id="sess_b", expected_base_generation=gen1)

    # Sequential stale-session primary-file safeguard: Session A saves RA; Session B from outdated base
    # MUST fail BEFORE modifying RA on disk (file bytes + SHA-256 remain identical).
    ra_doc = EngineeringDocumentV2.model_validate(doc2.model_dump(mode="json"))
    ra_doc.vehicle_params.wingspan_m = 3.7
    ra_doc.bump_revision("Session A RA")
    ra_res = save_and_version_document_v2(
        ra_doc, work_dir, proj_file, create_version=False, session_id="sess_a",
        expected_base_generation=2, expected_target_sha256=doc.fingerprint(),
    )
    ra_bytes = proj_file.read_bytes()
    ra_file_sha = sha256(ra_bytes).hexdigest()

    sb_doc = EngineeringDocumentV2.model_validate(doc.model_dump(mode="json"))
    sb_doc.vehicle_params.wingspan_m = 9.9
    sb_doc.bump_revision("Stale Session B")
    with pytest.raises(ProjectWorkflowError, match="Stale-session"):
        save_and_version_document_v2(
            sb_doc, work_dir, proj_file, create_version=False, session_id="sess_b",
            expected_base_generation=gen1, expected_target_sha256=doc.fingerprint(),
        )
    assert proj_file.read_bytes() == ra_bytes
    assert sha256(proj_file.read_bytes()).hexdigest() == ra_file_sha

    # Genuinely overlapping concurrent save_and_version_document_v2 threads from same base generation
    from concurrent.futures import ThreadPoolExecutor

    c1_doc = EngineeringDocumentV2.model_validate(ra_doc.model_dump(mode="json"))
    c1_doc.vehicle_params.wingspan_m = 4.2
    c1_doc.bump_revision("Concurrent 1")
    c2_doc = EngineeringDocumentV2.model_validate(ra_doc.model_dump(mode="json"))
    c2_doc.vehicle_params.wingspan_m = 5.5
    c2_doc.bump_revision("Concurrent 2")

    def _try_save(d: EngineeringDocumentV2, sid: str) -> str:
        try:
            save_and_version_document_v2(
                d, work_dir, proj_file, create_version=False, session_id=sid,
                expected_base_generation=3, expected_target_sha256=ra_res["document_sha256"],
            )
            return "ok:" + sid
        except ProjectWorkflowError as exc:
            return "err:" + exc.category

    with ThreadPoolExecutor(max_workers=2) as pool:
        f1 = pool.submit(_try_save, c1_doc, "sess_c1")
        f2 = pool.submit(_try_save, c2_doc, "sess_c2")
        outcomes = [f1.result(), f2.result()]
    assert sorted(o.split(":")[0] for o in outcomes) == ["err", "ok"]
    winner_doc = c1_doc if "ok:sess_c1" in outcomes else c2_doc
    loaded_winner = inspect_and_validate_document_v2(proj_file.read_text(encoding="utf-8"), work_dir)
    assert loaded_winner.fingerprint() == winner_doc.fingerprint()
    assert sha256(proj_file.read_bytes()).hexdigest() == sha256(
        (json.dumps(winner_doc.model_dump(mode="json"), indent=2) + "\n").encode("utf-8")
    ).hexdigest()

    # Reload gen3 pointer so corrupt-manifest checks operate on latest committed generation (gen_000004)
    committed_gen_dir = sorted(p.name for p in (work_dir / ".aerolab-recovery" / doc.metadata.project_id).iterdir() if p.is_dir() and p.name.startswith("gen_"))[-1]

    # Corrupt/missing manifest, digest, project_id, missing asset on committed generation MUST fail closed
    rec_root = work_dir / ".aerolab-recovery" / doc.metadata.project_id
    man_file = rec_root / committed_gen_dir / "manifest.v2.json"
    orig_man = man_file.read_text(encoding="utf-8")

    man_file.write_text('{"document_version":"2.0","project_id":"' + doc.metadata.project_id + '"}', encoding="utf-8")
    with pytest.raises(ProjectWorkflowError):
        recover_last_valid_document_v2(proj_file)

    man_file.write_text("{corrupt", encoding="utf-8")
    with pytest.raises(ProjectWorkflowError):
        recover_last_valid_document_v2(proj_file)

    man_file.unlink()
    with pytest.raises(ProjectWorkflowError):
        recover_last_valid_document_v2(proj_file)

    # Missing asset inside generation dir fails recovery
    man_file.write_text(orig_man, encoding="utf-8")
    (rec_root / committed_gen_dir / asset_rel).unlink()
    with pytest.raises(ProjectWorkflowError):
        recover_last_valid_document_v2(proj_file)


def test_python_v2_validation_rejects_invalid_variants() -> None:
    """Section 10 validation coverage in Python matching strict C++ rules."""
    base = create_document_v2("Validation Parity Base").model_dump(mode="json")
    bad_cases = [
        dict(base, schema_id="wrong.schema"),
        dict(base, conventions=dict(base["conventions"], units="Imperial")),
        dict(base, conventions=dict(base["conventions"], world_frame="ned")),
        dict(base, vehicle_params=dict(base["vehicle_params"], rotor_count="four")),
        dict(base, vehicle_params=dict(base["vehicle_params"], wingspan_m=-1.5)),
        dict(base, classification=dict(base["classification"], vehicle_family="submarine")),
        dict(base, mandatory_extension={"active": True}),
    ]
    for bad in bad_cases:
        with pytest.raises(ProjectWorkflowError):
            inspect_and_validate_document_v2(json.dumps(bad))
