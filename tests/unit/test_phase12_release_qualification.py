from __future__ import annotations

import hashlib
import json
import shutil
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(REPO_ROOT / "packages"))

from aeroforge_schemas.project import import_legacy_project
from desktop_worker.windows_packaging import (
    safe_stage_update_or_rollback,
    stage_standalone_package,
    verify_bundled_runtime_capabilities,
    verify_staged_package_integrity,
)
from physics.scenarios.desktop_runner import run_authoritative_desktop_simulation
from physics.validation.credibility import (
    EngineeringDecisionStatus,
    ImplementationStatus,
    NumericalStatus,
    propagate_upstream_qualification,
)
from scripts.export_sbom import build_sbom
from scripts.package_unix_app import stage_linux_appdir, stage_macos_app_bundle
from scripts.verify_release_ci import AUDIT_STEP, RELEASE_REQUIRED, REQUIRED, check_attempt


def _load_sample_project():
    raw = json.loads((REPO_ROOT / "data" / "designs" / "quad_mn3508_6s.json").read_text(encoding="utf-8"))
    proj = import_legacy_project(raw)
    proj.experiment.parameters["duration_s"] = 0.08
    return proj


def test_section4_rk4_termination_and_discretization_combinations() -> None:
    """Explicit RK4 must distinguish local proxy from whole-trajectory verification and never conflate timeout/cancel with failure."""
    proj = _load_sample_project()

    # 1. Default run: single-step local Richardson proxy only -> TEMPORAL_INCOMPLETE
    res_default = run_authoritative_desktop_simulation(proj, verify_temporal_refinement=False)
    ma = res_default["multi_axis_evidence"]
    assert ma["iterative_convergence_applicable"] is False
    assert ma["discretization_verified"] is False
    assert ma["numerical_status"] == NumericalStatus.TEMPORAL_INCOMPLETE.value
    assert ma["temporal_verification_basis"] == "single_step_rk4_richardson_local_proxy"
    assert ma["abort_kind"] is None
    assert ma["adverse_outcome_predicted"] is False

    # 2. Endpoint + quantity refinement diagnostic must NOT promote complete trajectory verification
    res_refined = run_authoritative_desktop_simulation(proj, verify_temporal_refinement=True)
    ma_v = res_refined["multi_axis_evidence"]
    assert ma_v["discretization_verified"] is False
    assert ma_v["whole_trajectory_temporal_verified"] is False
    assert ma_v["whole_trajectory_error_m"] is None
    assert ma_v["temporal_verification_basis"] == "endpoint_position_and_quantity_refinement_diagnostic"
    assert ma_v["numerical_status"] == NumericalStatus.TEMPORAL_INCOMPLETE.value
    assert ma_v["endpoint_position_richardson_est_m"] >= 0.0
    ref_diag = ma_v["refinement_diagnostics"]
    assert ref_diag["promotes_complete_trajectory_qualification"] is False
    assert ref_diag["effective_dt_ratio"] > 1.5
    assert ref_diag["endpoint_velocity_diff_m_s"] >= 0.0
    assert ref_diag["endpoint_orientation_geodesic_rad"] >= 0.0
    assert ref_diag["endpoint_angular_velocity_diff_rad_s"] >= 0.0
    assert ref_diag["max_altitude_diff_m"] >= 0.0
    assert ref_diag["final_bus_voltage_diff_v"] >= 0.0
    assert ref_diag["abort_event_agreement"] is True

    # 2b. User-supplied whole_trajectory_temporal_verified=True parameter MUST NOT grant verification
    p_param = _load_sample_project()
    p_param.experiment.parameters["whole_trajectory_temporal_verified"] = True
    res_param = run_authoritative_desktop_simulation(p_param, verify_temporal_refinement=False)
    ma_p = res_param["multi_axis_evidence"]
    assert ma_p["discretization_verified"] is False
    assert ma_p["whole_trajectory_temporal_verified"] is False
    assert ma_p["numerical_status"] == NumericalStatus.TEMPORAL_INCOMPLETE.value
    assert ma_p["temporal_verification_basis"] == "single_step_rk4_richardson_local_proxy"
    assert ma_p["model_validated"] is False
    assert ma_p["promoted_to_validated"] is False

    # 3. Computational budget timeout must NOT set adverse_outcome_predicted / limit_exceeded=True
    p_budget = _load_sample_project()
    p_budget.experiment.parameters["duration_s"] = 4.0
    res_budget = run_authoritative_desktop_simulation(p_budget, wall_budget_s=1e-6)
    ma_b = res_budget["multi_axis_evidence"]
    assert ma_b["abort_kind"] == "budget_exceeded"
    assert ma_b["budget_exceeded"] is True
    assert ma_b["adverse_outcome_predicted"] is False
    assert ma_b["engineering_decision_status"] == EngineeringDecisionStatus.INCONCLUSIVE.value

    # 4. User cancellation must propagate distinctly from aircraft failure
    res_cancel = run_authoritative_desktop_simulation(proj, cancel_check=lambda: True)
    ma_c = res_cancel["multi_axis_evidence"]
    assert ma_c["abort_kind"] == "cancelled"
    assert ma_c["cancelled"] is True
    assert ma_c["adverse_outcome_predicted"] is False
    assert ma_c["engineering_decision_status"] == EngineeringDecisionStatus.INCONCLUSIVE.value

    # 5. Physical limit abort propagates distinctly from timeout/cancel
    p_limit = _load_sample_project()
    p_limit.experiment.parameters["duration_s"] = 1.0
    p_limit.vehicle.snapshot.parts[0].mass_kg = 50.0
    res_limit = run_authoritative_desktop_simulation(p_limit)
    ma_l = res_limit["multi_axis_evidence"]
    assert res_limit["result"]["aborted"] is True
    assert ma_l["abort_kind"] == "physical_limit"
    assert ma_l["adverse_outcome_predicted"] is True
    assert ma_l["engineering_decision_status"] == EngineeringDecisionStatus.MODELED_LIMIT_EXCEEDED.value

    # 6. Direct propagation guard for numerical_failure / invalid_input
    cred_num = propagate_upstream_qualification(
        independent_validation_accepted=True,
        numerical_failure=True,
    )
    assert cred_num["numerical_status"] == NumericalStatus.DIAGNOSTIC_UNAVAILABLE.value
    assert cred_num["implementation_status"] == ImplementationStatus.EXECUTION_FAILED.value
    assert cred_num["adverse_outcome_predicted"] is False
    assert cred_num["promoted_to_validated"] is False

    cred_inv = propagate_upstream_qualification(
        independent_validation_accepted=True,
        invalid_input=True,
    )
    assert cred_inv["numerical_status"] == NumericalStatus.DIAGNOSTIC_UNAVAILABLE.value
    assert cred_inv["implementation_status"] == ImplementationStatus.INVALID_INPUT.value
    assert cred_inv["adverse_outcome_predicted"] is False
    assert cred_inv["promoted_to_validated"] is False


def test_section17_ci_required_jobs_include_all_six_and_release_jobs() -> None:
    """verify_release_ci.py must require all 6 ci.yml jobs and support release-desktop verification."""
    assert len(REQUIRED) == 6
    assert set(REQUIRED) == {
        "python-tests",
        "desktop-foundation",
        "windows-worker",
        "macos-native",
        "web-build",
        "packaged-app",
    }
    assert set(RELEASE_REQUIRED) == {
        "build-windows-app",
        "build-linux-app",
        "build-macos-app",
    }
    run_obj = {
        "id": 42,
        "run_attempt": 1,
        "head_sha": "deadbeef",
        "status": "completed",
        "conclusion": "success",
        "repository": {"full_name": "Teja-ManiKumar/aerodynamics-lab"},
    }
    jobs = [
        {
            "name": job_name,
            "run_id": 42,
            "head_sha": "deadbeef",
            "status": "completed",
            "conclusion": "success",
            "steps": [{"name": st, "status": "completed", "conclusion": "success"} for st in req_steps],
        }
        for job_name, req_steps in REQUIRED.items()
        if job_name != "macos-native"
    ]
    wf_bytes = f"    - name: {AUDIT_STEP}\n      run: npm audit --audit-level=moderate\n".encode("utf-8")
    res_missing = check_attempt(run_obj, jobs, wf_bytes)
    assert res_missing["software_ci_verified"] is False
    assert any("macos-native" in b for b in res_missing["blockers"])


def test_section13_sbom_package_reconciliation_and_unknown_license(tmp_path: Path) -> None:
    """SBOM builder must reconcile staged site-packages and preserve UNKNOWN licenses."""
    pkg = tmp_path / "pkg"
    dist_info = pkg / "python_runtime" / "Lib" / "site-packages" / "custom_unlicensed-0.1.2.dist-info"
    dist_info.mkdir(parents=True)
    (dist_info / "METADATA").write_text("Name: custom_unlicensed\nVersion: 0.1.2\n", encoding="utf-8")
    (pkg / "python_runtime" / "Lib" / "site-packages" / "ext_native.pyd").write_bytes(b"MZstub")

    sbom = build_sbom(REPO_ROOT, package_dir=pkg)
    names = {c["name"]: c for c in sbom["components"]}
    assert "custom_unlicensed" in names
    assert names["custom_unlicensed"]["license"] == "UNKNOWN"
    assert any("ext_native.pyd" in s for s in sbom["bundled_compiled_extensions_sample"])
    assert sbom["reconciliation"]["bundled_python_distributions_count"] == 1
    assert sbom["reconciliation"]["unresolved_cad_lock_selectors"] == ["contourpy", "numpy", "scipy"]


def test_sbom_keeps_vendored_versions_separate_from_worker_lock(tmp_path: Path) -> None:
    repo = tmp_path / "repo"
    lock = repo / "apps/desktop/requirements-cad.lock"
    lock.parent.mkdir(parents=True)
    lock.write_text("packaging==26.3\nzipp==2.0\n", encoding="utf-8")
    bundle = tmp_path / "app"
    site = bundle / "python_runtime/Lib/site-packages"
    vendor = site / "setuptools/_vendor"
    for directory, name, version in (
        (site, "packaging", "26.3"),
        (vendor, "packaging", "26.0"),
        (vendor, "zipp", "2.0"),
    ):
        info = directory / f"{name}-{version}.dist-info"
        info.mkdir(parents=True)
        (info / "METADATA").write_text(f"Name: {name}\nVersion: {version}\n", encoding="utf-8")

    sbom = build_sbom(repo, package_dir=bundle)
    reconciliation = sbom["reconciliation"]
    assert reconciliation["bundled_cad_version_differences"] == []
    assert reconciliation["declared_cad_lock_missing_from_bundle"] == ["zipp"]
    assert reconciliation["bundled_python_distributions_count"] == 3
    assert reconciliation["direct_python_distributions_count"] == 1
    components = [row for row in sbom["components"] if row["ecosystem"] == "pypi-bundled"]
    assert len({row["metadata_path"] for row in components}) == 3
    for row in components:
        assert (bundle / row["metadata_path"]).is_file()
        assert row["direct_install"] == (row["version"] == "26.3")


@pytest.mark.parametrize(
    ("layout", "site", "expected"),
    [
        ("usr/share/aerodynamics-lab", "lib/python3.11/site-packages", {"core": "1", "uvloop": "1"}),
        ("Contents/Resources", "lib/python3.12/site-packages", {"core": "2", "uvloop": "1"}),
        ("", "Lib/site-packages", {"core": "1", "colorama": "1"}),
    ],
)
def test_sbom_honors_staged_interpreter_and_os_selectors(tmp_path, layout, site, expected):
    lock = tmp_path / "apps/desktop/requirements-cad.lock"
    lock.parent.mkdir(parents=True)
    lock.write_text(
        "core==1 ; python_full_version < '3.12' \\\n"
        "core==2 ; python_full_version >= '3.12' \\\n"
        "colorama==1 ; sys_platform == 'win32' \\\n"
        "uvloop==1 ; platform_python_implementation != 'PyPy' and sys_platform != 'win32' \\\n",
        encoding="utf-8",
    )
    bundle = tmp_path / "package"
    runtime = bundle / layout / "python_runtime"
    if not layout:
        runtime.mkdir(parents=True)
        (runtime / "python311.dll").write_bytes(b"offline fixture")
    for name, version in expected.items():
        info = runtime / site / f"{name}-{version}.dist-info"
        info.mkdir(parents=True)
        (info / "METADATA").write_text(f"Name: {name}\nVersion: {version}\n", encoding="utf-8")
    document = build_sbom(tmp_path, package_dir=bundle)
    reconciliation = document["reconciliation"]
    for key in ("bundled_cad_version_differences", "declared_cad_lock_missing_from_bundle", "bundled_not_in_cad_lock"):
        assert reconciliation[key] == []
    assert reconciliation["unresolved_cad_lock_selectors"] == []
    assert len([row for row in document["components"]
                if row["lock_group"] == "cad_worker" and row["ecosystem"] == "pypi"]) == 4


def test_unix_staging_matches_binary_format_and_debian_architecture(tmp_path: Path) -> None:
    repo = tmp_path / "sources"
    native = repo / "apps/native/build/AerodynamicsLab"
    native.parent.mkdir(parents=True)
    # Only the identification and e_machine fields are needed by the header inspector.
    elf = bytearray(64)
    elf[:7] = b"\x7fELF\x02\x01\x01"
    elf[18:20] = (183).to_bytes(2, "little")
    native.write_bytes(elf)
    linux = stage_linux_appdir(tmp_path / "linux", repo_root=repo)
    assert linux["arch"] == "arm64" and linux["runnable_binary_bundled"]
    assert "Architecture: arm64" in Path(linux["deb_control"]).read_text(encoding="utf-8").splitlines()
    assert not stage_macos_app_bundle(tmp_path / "wrong-mac", repo_root=repo)["runnable_binary_bundled"]

    native.write_bytes(b"\xcf\xfa\xed\xfe\x0c\x00\x00\x01" + bytes(24))
    assert stage_macos_app_bundle(tmp_path / "mac", repo_root=repo)["runnable_binary_bundled"]
    assert not stage_linux_appdir(tmp_path / "wrong-linux", repo_root=repo)["runnable_binary_bundled"]


@pytest.mark.parametrize(("stage", "bundle"), [
    (stage_linux_appdir, "AerodynamicsLab.AppDir"),
    (stage_macos_app_bundle, "AerodynamicsLab.app"),
])
def test_unix_staging_preserves_and_refuses_old_payloads(tmp_path: Path, stage, bundle) -> None:
    stale = tmp_path / bundle / "old-build.bin"
    stale.parent.mkdir()
    stale.write_bytes(b"previous release")
    with pytest.raises(FileExistsError, match="not empty"):
        stage(tmp_path, repo_root=tmp_path / "sources")
    assert list(stale.parent.iterdir()) == [stale]
    assert stale.read_bytes() == b"previous release"


def test_unix_sbom_tracks_staged_native_and_python_files(tmp_path: Path) -> None:
    repo = tmp_path / "offline sources"
    site = repo / "python_runtime/lib/python3.11/site-packages"
    info = site / "cadquery-2.8.0.dist-info"
    info.mkdir(parents=True)
    (info / "METADATA").write_text("Name: cadquery\nVersion: 2.8.0\n", encoding="utf-8")
    (site / "example.so").write_bytes(b"compiled extension fixture")
    lock = repo / "apps/desktop/requirements-cad.lock"
    lock.parent.mkdir(parents=True)
    lock.write_text("cadquery==2.7.0\n", encoding="utf-8")
    (repo / "LICENSE").write_text("inventory test license", encoding="utf-8")
    (repo / "NOTICE").write_text("inventory test notice", encoding="utf-8")
    native = repo / "apps/native/build/AerodynamicsLab"
    native.parent.mkdir(parents=True)
    native.write_bytes(b"native inventory fixture")
    library = native.parent / "engineering-core/liblab_core.so"
    library.parent.mkdir()
    library.write_bytes(b"shared library fixture")
    linux = stage_linux_appdir(tmp_path / "linux", repo_root=repo)
    mac = stage_macos_app_bundle(tmp_path / "mac", repo_root=repo)
    for bundle, resources, binary in (
        (Path(linux["appdir"]), "usr/share/aerodynamics-lab", "usr/bin/AerodynamicsLab"),
        (Path(mac["bundle"]), "Contents/Resources", "Contents/MacOS/AerodynamicsLab"),
    ):
        sbom = json.loads((bundle / resources / "SBOM_CycloneDX.json").read_bytes())
        assert sbom["reconciliation"]["bundled_python_distributions_count"] == 1
        assert sbom["reconciliation"]["declared_cad_lock_missing_from_bundle"] == []
        assert sbom["reconciliation"]["bundled_cad_version_differences"] == [
            {"name": "cadquery", "locked": "2.7.0", "bundled": "2.8.0"}
        ]
        assert sbom["notice_files"] == [f"{resources}/LICENSE", f"{resources}/NOTICE"]
        assert sbom["license_sha256"] == hashlib.sha256((bundle / resources / "LICENSE").read_bytes()).hexdigest()
        assert sbom["built_artifact_sha256"][binary] == hashlib.sha256(native.read_bytes()).hexdigest()
        assert sbom["bundled_compiled_extensions_sample"] == [
            f"{resources}/python_runtime/lib/python3.11/site-packages/example.so"
        ]
    linux_sbom = json.loads(
        (Path(linux["appdir"]) / "usr/share/aerodynamics-lab/SBOM_CycloneDX.json").read_bytes()
    )
    library_sha256 = hashlib.sha256(library.read_bytes()).hexdigest()
    assert linux_sbom["built_artifact_sha256"]["usr/lib/liblab_core.so"] == library_sha256


def _write_fake_pe_exe(path: Path) -> None:
    """Write a minimal syntactically valid PE32+ (AMD64 / x86_64) header for arch inspection tests."""
    buf = bytearray(256)
    buf[0:2] = b"MZ"
    buf[0x3C:0x40] = (0x80).to_bytes(4, "little")
    buf[0x80:0x84] = b"PE\x00\x00"
    buf[0x84:0x86] = (0x8664).to_bytes(2, "little")
    path.write_bytes(bytes(buf))


def _tamper_rehash_manifest_only(pkg: Path, rel_path: str, new_bytes: bytes) -> None:
    (pkg / rel_path).write_bytes(new_bytes)
    manifest = json.loads((pkg / "package_manifest.json").read_text(encoding="utf-8"))
    digest = hashlib.sha256(new_bytes).hexdigest()
    for rec in manifest["files"]:
        if rec["path"] == rel_path:
            rec["sha256"] = digest
    (pkg / "package_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")


def test_section12_fourteen_package_integrity_cases(tmp_path: Path) -> None:
    """All 14 package integrity negative and positive cases must behave strictly fail-closed."""
    fake_rt = tmp_path / "rt"
    (fake_rt / "Lib" / "site-packages" / "cadquery").mkdir(parents=True)
    (fake_rt / "Lib" / "site-packages" / "OCP").mkdir(parents=True)
    (fake_rt / "python.exe").write_bytes(b"stub-py")
    (fake_rt / "Lib" / "site-packages" / "cadquery" / "__init__.py").write_text("#\n", encoding="utf-8")
    (fake_rt / "Lib" / "site-packages" / "OCP" / "__init__.py").write_text("#\n", encoding="utf-8")

    # Stage baseline once with bundled runtime and clone per test case for speed
    fake_exe = tmp_path / "fixture.exe"
    _write_fake_pe_exe(fake_exe)
    base_bundled = tmp_path / "base_bundled"
    stage_standalone_package(
        base_bundled, repo_root=REPO_ROOT, python_runtime_dir=fake_rt,
        target_platform="windows", native_executable=fake_exe,
    )

    base_unbundled = tmp_path / "base_unbundled"
    stage_standalone_package(base_unbundled, repo_root=REPO_ROOT, python_runtime_dir=None, target_platform="windows")

    def clone(src: Path, name: str) -> Path:
        dst = tmp_path / name
        shutil.copytree(src, dst)
        return dst

    # 1. Valid complete runnable synthetic package passes
    pkg_ok = clone(base_bundled, "case1_ok")
    assert verify_staged_package_integrity(pkg_ok, require_runnable=True, expected_platform="windows", expected_arch="x86_64")["integrity_ok"] is True

    # 2. Missing native executable rejected when require_runnable=True
    pkg2 = clone(base_bundled, "case2_no_exe")
    (pkg2 / "AerodynamicsLab.exe").unlink()
    chk2 = verify_staged_package_integrity(pkg2, require_runnable=True)
    assert chk2["integrity_ok"] is False

    # 3. Missing required python runtime rejected
    chk3 = verify_staged_package_integrity(base_unbundled, require_python_runtime=True)
    assert chk3["integrity_ok"] is False and "missing_required_python_runtime" in chk3["mismatches"]

    # 4. Modified payload file rejected
    pkg4 = clone(base_bundled, "case4_modified")
    (pkg4 / "NOTICE_STANDALONE.txt").write_text("TAMPERED", encoding="utf-8")
    chk4 = verify_staged_package_integrity(pkg4)
    assert chk4["integrity_ok"] is False and any("sha256_mismatch" in x for x in chk4["mismatches"])

    # 5. Malformed manifest JSON rejected
    pkg5 = clone(base_bundled, "case5_bad_json")
    (pkg5 / "package_manifest.json").write_text("{broken json", encoding="utf-8")
    chk5 = verify_staged_package_integrity(pkg5)
    assert chk5["integrity_ok"] is False and any("malformed_manifest" in x for x in chk5["mismatches"])

    # 6. Wrong file_count rejected
    pkg6 = clone(base_bundled, "case6_wrong_count")
    m6 = json.loads((pkg6 / "package_manifest.json").read_text(encoding="utf-8"))
    m6["file_count"] = 999999
    (pkg6 / "package_manifest.json").write_text(json.dumps(m6, indent=2) + "\n", encoding="utf-8")
    chk6 = verify_staged_package_integrity(pkg6)
    assert chk6["integrity_ok"] is False and any("file_count_mismatch" in x for x in chk6["mismatches"])

    # 7. Duplicate path rejected
    pkg7 = clone(base_bundled, "case7_dup")
    m7 = json.loads((pkg7 / "package_manifest.json").read_text(encoding="utf-8"))
    m7["files"].append(dict(m7["files"][0]))
    m7["file_count"] = len(m7["files"])
    (pkg7 / "package_manifest.json").write_text(json.dumps(m7, indent=2) + "\n", encoding="utf-8")
    chk7 = verify_staged_package_integrity(pkg7)
    assert chk7["integrity_ok"] is False and any("duplicate_manifest_path" in x for x in chk7["mismatches"])

    # 8. Path traversal rejected
    pkg8 = clone(base_bundled, "case8_traversal")
    m8 = json.loads((pkg8 / "package_manifest.json").read_text(encoding="utf-8"))
    m8["files"].append({"path": "../outside.txt", "sha256": "0" * 64})
    m8["file_count"] = len(m8["files"])
    (pkg8 / "package_manifest.json").write_text(json.dumps(m8, indent=2) + "\n", encoding="utf-8")
    chk8 = verify_staged_package_integrity(pkg8)
    assert chk8["integrity_ok"] is False and any("path_traversal_or_unsafe" in x for x in chk8["mismatches"])

    # 9. Missing SHA256SUMS entry rejected
    pkg9 = clone(base_bundled, "case9_missing_sum")
    lines9 = (pkg9 / "SHA256SUMS.txt").read_text(encoding="utf-8").splitlines()
    (pkg9 / "SHA256SUMS.txt").write_text("\n".join(lines9[:-1]) + "\n", encoding="utf-8")
    chk9 = verify_staged_package_integrity(pkg9)
    assert chk9["integrity_ok"] is False and any("missing_checksum_entry" in x for x in chk9["mismatches"])

    # 10. Manifest vs SHA256SUMS disagreement rejected even if re-hashed in manifest
    pkg10 = clone(base_bundled, "case10_disagree")
    _tamper_rehash_manifest_only(pkg10, "NOTICE_STANDALONE.txt", b"changed")
    chk10 = verify_staged_package_integrity(pkg10)
    assert chk10["integrity_ok"] is False and any("manifest_checksum_disagreement" in x for x in chk10["mismatches"])

    # 11. Invalid capability claim without runtime rejected
    pkg11 = clone(base_unbundled, "case11_fake_cap")
    m11 = json.loads((pkg11 / "package_manifest.json").read_text(encoding="utf-8"))
    m11["supported_bundled_python_capabilities"] = ["exact_occt_brep"]
    (pkg11 / "package_manifest.json").write_text(json.dumps(m11, indent=2) + "\n", encoding="utf-8")
    chk11 = verify_staged_package_integrity(pkg11)
    assert chk11["integrity_ok"] is False and "invalid_python_capability_claim_without_runtime" in chk11["mismatches"]

    # 12. Wrong executable arch rejected
    pkg12 = clone(base_bundled, "case12_bad_arch")
    chk12 = verify_staged_package_integrity(pkg12, expected_arch="aarch64")
    assert chk12["integrity_ok"] is False

    # 13. Missing license/notice rejected
    pkg13 = clone(base_bundled, "case13_no_license")
    (pkg13 / "LICENSE").unlink()
    chk13 = verify_staged_package_integrity(pkg13)
    assert chk13["integrity_ok"] is False and any("missing_license_or_notice" in x for x in chk13["mismatches"])

    # 14. Stub/incompatible runtime rejected cleanly by verify_runtime=True (no unhandled OSError)
    pkg14 = clone(base_bundled, "case14_bad_dep")
    chk14 = verify_staged_package_integrity(pkg14, verify_runtime=True)
    assert chk14["integrity_ok"] is False and any("runtime_capability_failed:runtime_incompatible" in x for x in chk14["mismatches"])

    # 15. Unexpected unlisted payload file on disk rejected by strict filesystem check
    pkg15 = clone(base_bundled, "case15_unlisted_file")
    (pkg15 / "unexpected_drop.dll").write_bytes(b"rogue")
    chk15 = verify_staged_package_integrity(pkg15)
    assert chk15["integrity_ok"] is False
    assert "unexpected_unlisted_payload_file:unexpected_drop.dll" in chk15["mismatches"]
    assert chk15["executable_launch_verified"] is False

    # 16. Executable binary format mismatch (ELF header claiming Windows) rejected
    pkg16 = clone(base_bundled, "case16_wrong_fmt")
    elf_hdr = b"\x7fELF\x02\x01\x01" + b"\x00" * 11 + (62).to_bytes(2, "little") + b"\x00" * 64
    _tamper_rehash_manifest_only(pkg16, "AerodynamicsLab.exe", elf_hdr)
    (pkg16 / "SHA256SUMS.txt").write_text(
        "\n".join(f"{r['sha256']}  {r['path']}" for r in json.loads((pkg16 / "package_manifest.json").read_text(encoding="utf-8"))["files"]) + "\n",
        encoding="utf-8",
    )
    chk16 = verify_staged_package_integrity(pkg16, require_runnable=True)
    assert chk16["integrity_ok"] is False and any("executable_format_mismatch" in x for x in chk16["mismatches"])

    # 17. Claiming verified python capabilities without runtime probe rejected even if runtime files exist
    pkg17 = clone(base_bundled, "case17_unprobed_cap_claim")
    m17 = json.loads((pkg17 / "package_manifest.json").read_text(encoding="utf-8"))
    m17["supported_bundled_python_capabilities"] = ["exact_occt_brep"]
    (pkg17 / "package_manifest.json").write_text(json.dumps(m17, indent=2) + "\n", encoding="utf-8")
    chk17 = verify_staged_package_integrity(pkg17)
    assert chk17["integrity_ok"] is False
    assert "invalid_python_capability_claim_without_runtime_probe" in chk17["mismatches"]


def test_section14_safe_update_rollback_and_guards(tmp_path: Path) -> None:
    """Update staging enforces capability preservation, atomic locking, rollback, and restricts production use."""
    install_dir = tmp_path / "AerodynamicsLabInstall"
    user_proj = tmp_path / "UserProjects" / "keep_me.aerolab.json"
    user_proj.parent.mkdir(parents=True)
    user_proj.write_text('{"keep": true}\n', encoding="utf-8")

    # Initial valid install
    init = safe_stage_update_or_rollback(REPO_ROOT, install_dir)
    assert init["status"] == "updated"
    assert init["update_semantics"] == "staged_directory_swap_with_backup_rollback"
    assert init["production_in_place_updater_enabled"] is False
    assert init["recommended_distribution_mechanism"] == "manual_versioned_standalone_zip_extraction"
    assert init["running_lock_detection_scope"] == "synthetic_test_fixture_only"

    # Source-only tree lacking native executable MUST NOT replace a runnable release
    if (install_dir / "package_manifest.json").is_file() and json.loads((install_dir / "package_manifest.json").read_text(encoding="utf-8")).get("native_binary_bundled"):
        src_only = tmp_path / "src_only_checkout"
        for sub in (
            "apps/desktop", "apps/api/app/services", "packages/engineering-core", "packages/desktop_worker",
            "packages/aerolab", "packages/physics", "packages/geometry", "packages/optimization",
            "packages/shared-schemas/aeroforge_schemas",
            "scripts", "data", "apps/native/src",
        ):
            src_p = REPO_ROOT / sub
            if src_p.is_dir():
                shutil.copytree(src_p, src_only / sub, ignore=shutil.ignore_patterns("__pycache__", "*.pyc", ".git"))
        for frel in (
            "apps/native/CMakeLists.txt", "apps/desktop/requirements-cad.lock", "apps/api/requirements.lock",
            "LICENSE", "NOTICE",
        ):
            (src_only / frel).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(REPO_ROOT / frel, src_only / frel)
        downgrade = safe_stage_update_or_rollback(src_only, install_dir)
        assert downgrade["status"] == "rejected_capability_downgrade"
        assert verify_staged_package_integrity(install_dir, require_runnable=True)["integrity_ok"] is True

    # Corrupt candidate rejected pre-swap
    corrupt = safe_stage_update_or_rollback(REPO_ROOT, install_dir, simulate_corrupt=True)
    assert corrupt["status"] == "rejected_corrupt_candidate"
    assert verify_staged_package_integrity(install_dir)["integrity_ok"] is True

    # Running app lock (synthetic fixture) rejected
    running = safe_stage_update_or_rollback(REPO_ROOT, install_dir, simulate_running_lock=True)
    assert running["status"] == "rejected_application_running"

    # Concurrent atomic lockfile rejected
    lock_file = install_dir.parent / f".{install_dir.name}.update.lock"
    lock_file.write_text("pid=99999\n", encoding="utf-8")
    try:
        conc = safe_stage_update_or_rollback(REPO_ROOT, install_dir)
        assert conc["status"] == "rejected_concurrent_update"
    finally:
        lock_file.unlink(missing_ok=True)

    # Low disk space rejected
    low_disk = safe_stage_update_or_rollback(REPO_ROOT, install_dir, min_free_bytes=10**18)
    assert low_disk["status"] == "rejected_insufficient_disk_space"

    # Simulated swap failure rolls back cleanly without corrupting install_dir or user files
    failed = safe_stage_update_or_rollback(REPO_ROOT, install_dir, simulate_failure=True)
    assert failed["status"] == "failed_rolled_back" and failed["rolled_back"] is True
    assert verify_staged_package_integrity(install_dir)["integrity_ok"] is True
    assert json.loads(user_proj.read_text(encoding="utf-8"))["keep"] is True


def test_section6_runtime_capability_statuses_and_unix_staging(tmp_path: Path) -> None:
    """Runtime verifier distinguishes all 5 capability stages; unix packager emits honest labels."""
    empty_pkg = tmp_path / "empty_pkg"
    empty_pkg.mkdir()
    r_abs = verify_bundled_runtime_capabilities(empty_pkg)
    assert r_abs["status"] == "runtime_absent"
    assert r_abs["interpreter_available"] is False
    assert r_abs["dependencies_available"] is False
    assert r_abs["capability_probe_successful"] is False
    assert r_abs["production_workflow_demonstrated"] is False
    assert r_abs["exact_cad_available"] is False

    mac_stage = tmp_path / "mac_stage"
    res_mac = stage_macos_app_bundle(mac_stage)
    assert res_mac["signature_status"] == "unsigned"
    assert res_mac["platform_runtime_qualification"] == "STAGED / PLATFORM_RUNTIME_QUALIFICATION_OPEN"
    assert res_mac["artifact_classification"] == "unsigned_macos_app_bundle_and_dmg_recipe"
    assert (mac_stage / "AerodynamicsLab.app" / "Contents" / "Resources" / "SBOM_CycloneDX.json").is_file()

    lin_stage = tmp_path / "lin_stage"
    res_lin = stage_linux_appdir(lin_stage)
    assert res_lin["platform"] == "linux"
    assert res_lin["platform_runtime_qualification"] == "STAGED / PLATFORM_RUNTIME_QUALIFICATION_OPEN"
    assert res_lin["artifact_classification"] == "appdir_staging_bundle_not_compiled_appimage_or_installed_deb"
    assert (lin_stage / "AerodynamicsLab.AppDir" / "usr" / "share" / "aerodynamics-lab" / "SBOM_CycloneDX.json").is_file()
