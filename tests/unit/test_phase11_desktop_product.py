"""Original Phase 11 regression suite: status consistency, installed paths, worker lifecycle, OS resources, rendering cache, and standalone packaging."""

from __future__ import annotations

import json
from pathlib import Path

from aeroforge_schemas.project import import_legacy_project
from physics.dynamics.universal_inventor import synthesize_and_test_invention
from physics.scenarios.desktop_runner import run_authoritative_desktop_simulation
from physics.validation.credibility import (
    EngineeringDecisionStatus,
    ImplementationStatus,
    NumericalStatus,
    PhysicalEvidenceStatus,
    propagate_upstream_qualification,
)

REPO_ROOT = Path(__file__).resolve().parents[2]


# Section 2.1: Contradictory validation status combinations
def test_phase10_status_consistency_contradictory_combinations() -> None:
    # 1. Unsupported mechanism/model must NEVER promote even if independent_validation_accepted=True
    unsupp = propagate_upstream_qualification(
        independent_validation_accepted=True,
        unsupported_reason="transonic_stall_flutter",
    )
    assert unsupp["promoted_to_validated"] is False
    assert unsupp["model_validated"] is False
    assert unsupp["physical_evidence_status"] == PhysicalEvidenceStatus.VALIDATION_INCOMPLETE.value
    assert unsupp["engineering_decision_status"] == EngineeringDecisionStatus.OUTSIDE_MODEL_DOMAIN.value

    # 2. Outside applicable domain must NEVER promote even if independent_validation_accepted=True
    outside = propagate_upstream_qualification(
        independent_validation_accepted=True,
        outside_domain=True,
    )
    assert outside["promoted_to_validated"] is False
    assert outside["model_validated"] is False
    assert outside["physical_evidence_status"] == PhysicalEvidenceStatus.VALIDATION_INCOMPLETE.value
    assert outside["engineering_decision_status"] == EngineeringDecisionStatus.OUTSIDE_MODEL_DOMAIN.value

    # 3. Unauthenticated caller boolean `independent_validation_accepted=True` must FAIL CLOSED (F8 §96)
    #    while still preserving adverse-limit classification (MODELED_LIMIT_EXCEEDED != ACCEPTED/promoted).
    adverse_validated = propagate_upstream_qualification(
        independent_validation_accepted=True,
        limit_exceeded=True,
        diagnostics_available=True,
        iterative_converged=True,
        discretization_verified=True,
    )
    assert adverse_validated["model_validated"] is False
    assert adverse_validated["adverse_outcome_predicted"] is True
    assert adverse_validated["physical_evidence_status"] == PhysicalEvidenceStatus.VALIDATION_INCOMPLETE.value
    assert adverse_validated["engineering_decision_status"] == EngineeringDecisionStatus.MODELED_LIMIT_EXCEEDED.value
    assert adverse_validated["promoted_to_validated"] is False
    assert "unauthenticated_software_caller_cannot_self_promote" in adverse_validated["propagated_limitations"]

    # 4. Budget termination is NOT an aircraft limit failure
    budget_cut = propagate_upstream_qualification(
        independent_validation_accepted=True,
        budget_exceeded=True,
        limit_exceeded=False,
    )
    assert budget_cut["implementation_status"] == ImplementationStatus.EXECUTION_FAILED.value
    assert budget_cut["engineering_decision_status"] == EngineeringDecisionStatus.INCONCLUSIVE.value
    assert budget_cut["model_validated"] is False
    assert budget_cut["promoted_to_validated"] is False


# Section 2.2: Actual numerical evidence in desktop_runner (no fabricated iterative convergence)
def test_desktop_runner_reports_explicit_rk4_numerical_status() -> None:
    raw = json.loads((REPO_ROOT / "data" / "designs" / "quad_mn3508_6s.json").read_text(encoding="utf-8"))
    proj = import_legacy_project(raw)
    proj.experiment.parameters["duration_s"] = 0.08
    sim = run_authoritative_desktop_simulation(proj)
    ma = sim["multi_axis_evidence"]
    assert ma["iterative_convergence_applicable"] is False
    assert ma["discretization_verified"] is False
    assert ma["whole_trajectory_temporal_verified"] is False
    assert ma["local_diagnostic_passed"] is True
    assert ma["numerical_status"] == NumericalStatus.TEMPORAL_INCOMPLETE.value
    assert ma["temporal_verification_basis"] == "single_step_rk4_richardson_local_proxy"
    assert ma["budget_exceeded"] is False

    sim_ref = run_authoritative_desktop_simulation(proj, verify_temporal_refinement=True)
    ma_ref = sim_ref["multi_axis_evidence"]
    assert ma_ref["discretization_verified"] is False
    assert ma_ref["whole_trajectory_temporal_verified"] is False
    assert ma_ref["temporal_verification_basis"] == "endpoint_position_and_quantity_refinement_diagnostic"
    assert ma_ref["numerical_status"] == NumericalStatus.TEMPORAL_INCOMPLETE.value
    assert ma_ref["refinement_diagnostics"]["promotes_complete_trajectory_qualification"] is False


# Section 2.3 & 2.4: Reduced-order invention assumption disclosure & Phase 10 GCI note
def test_invention_assumptions_disclosed_and_phase10_gci_note_corrected() -> None:
    res = synthesize_and_test_invention(
        {
            "name": "ParametricDisclosureCheck",
            "experiment_mode": "authoritative_project",
            "fuselage_mass_kg": 1.2,
            "surfaces": [
                {"id": "main_wing", "pos_m": [0.0, 0.0, 0.0], "area_m2": 0.4, "span_m": 1.6, "mass_kg": 0.42, "provenance": "PARAMETRIC_SURFACE_ESTIMATE"}
            ],
            "effectors": [
                {
                    "id": "rotor_0",
                    "kind": "rotor",
                    "pos_m": [0.3, 0.0, 0.02],
                    "force_dir": [0.0, 0.0, 1.0],
                    "min_force_n": 0.0,
                    "max_force_n": 24.5,
                    "mass_kg": 0.1,
                    "yaw_torque_per_n": -0.025,
                    "yaw_torque_provenance": "ASSUMED_DEFAULT_YAW_TORQUE_COEFF",
                    "placement_provenance": "PARAMETRIC_CIRCLE_PLACEMENT_ESTIMATE",
                }
            ],
            "duration_s": 0.4,
        }
    )
    assert res["reduced_order_assumptions_present"] is True
    assert any("PARAMETRIC_SURFACE_ESTIMATE" in d for d in res["assumption_disclosures"])
    assert any("ASSUMED_DEFAULT_YAW_TORQUE_COEFF" in d for d in res["assumption_disclosures"])

    p10_md = (REPO_ROOT / "docs" / "review" / "PHASE_10_SCIENTIFIC_EVIDENCE_VALIDATION_REPORT.md").read_text(encoding="utf-8")
    assert "4.075%" in p10_md and "1.762%" in p10_md


# Section 10 & 17: Accurate OS resources and unavailable-telemetry handling (including macOS)
def test_os_resources_and_metrics_accurate_no_fabricated_zeros(monkeypatch) -> None:
    import os
    import subprocess
    import sys
    import pytest
    from desktop_worker import metrics, resources

    # 1. Host live capacity & observer report
    cap = resources.memory_capacity()
    assert cap["total_bytes"] > 0 and cap["available_bytes"] >= 0
    assert cap["available_bytes"] <= cap["total_bytes"]
    obs = metrics.ProcessTreeObserver(os.getpid())
    try:
        s = obs.sample()
        assert len(s["processes"]) >= 1
        rep = obs.report()
        assert rep["desktop_os_peak_resident_bytes"] is not None
        assert rep["desktop_os_peak_resident_bytes"] > 0
        assert "limitations" in rep and "double-count shared pages" in rep["limitations"]
    finally:
        obs.close()

    # 2. Mocked macOS sysctl + vm_stat path (never falls through to /proc/meminfo)
    monkeypatch.setattr(resources.os, "name", "posix")
    monkeypatch.setattr(resources.sys, "platform", "darwin")

    def fake_check_output(cmd, text=True):
        if cmd == ["sysctl", "-n", "hw.memsize"]:
            return "17179869184\n"
        if cmd == ["sysctl", "-n", "hw.pagesize"]:
            return "16384\n"
        if cmd == ["vm_stat"]:
            return (
                "Mach Virtual Memory Statistics: (page size of 16384 bytes)\n"
                "Pages free:                              120000.\n"
                "Pages active:                            300000.\n"
                "Pages inactive:                           80000.\n"
                "Pages speculative:                        10000.\n"
            )
        raise AssertionError(f"Unexpected cmd: {cmd}")

    monkeypatch.setattr(resources.subprocess, "check_output", fake_check_output)
    mac_cap = resources.memory_capacity()
    assert mac_cap["total_bytes"] == 17179869184
    assert mac_cap["available_bytes"] == (120000 + 80000 + 10000) * 16384

    # 3. Mocked macOS resident memory & ProcessTreeObserver unavailable peak -> None (not 0)
    monkeypatch.setattr(metrics.os, "name", "posix")
    monkeypatch.setattr(metrics.sys, "platform", "darwin")
    monkeypatch.setattr(
        metrics.subprocess,
        "check_output",
        lambda cmd, text=True: "  45056\n" if cmd[:2] == ["ps", "-o"] else " 100 1\n",
    )

    class _DummyRef:
        def __init__(self, pid: int):
            self.pid = pid

        def alive(self) -> bool:
            return True

        def record(self) -> dict:
            return {"pid": self.pid}

    mac_mem = metrics.resident_memory(_DummyRef(100))
    assert mac_mem["resident_bytes"] == 45056 * 1024
    assert mac_mem["os_peak_resident_bytes"] is None
    assert mac_mem["private_commit_bytes"] is None

    # 4. Unsupported platform fails honestly instead of fabricating zero memory
    monkeypatch.setattr(resources.sys, "platform", "plan9")
    with pytest.raises(NotImplementedError):
        resources.memory_capacity()


# Section 4 & 5: Standalone offline packaging, runtime DLLs, honest optional runtime accounting & zero-Godot launcher
def test_standalone_packaging_runtime_accounting_and_launcher(tmp_path: Path) -> None:
    from desktop_worker.windows_packaging import (
        _find_mingw_runtime_dlls,
        stage_standalone_package,
        verify_staged_package_integrity,
    )

    launcher_src = (REPO_ROOT / "scripts" / "build_windows_launcher.py").read_text(encoding="utf-8")
    assert "Godot" not in launcher_src
    assert "AerodynamicsLab.exe" in launcher_src

    stage_unbundled = tmp_path / "stage_without_py_rt"
    res_u = stage_standalone_package(stage_unbundled, repo_root=REPO_ROOT)
    assert res_u["python_venv_bundled"] is False
    assert res_u["python_runtime_bundled"] is False
    assert res_u["unavailable_without_external_or_bundled_python"] == [
        "occt_brep_step_export",
        "python_worker_commands",
    ]
    assert verify_staged_package_integrity(stage_unbundled)["integrity_ok"] is True
    if res_u["native_binary_bundled"] and (stage_unbundled / "AerodynamicsLab.exe").is_file():
        for dll in _find_mingw_runtime_dlls():
            assert (stage_unbundled / dll.name).is_file()

    fake_rt = tmp_path / "fake_python_runtime"
    fake_rt.mkdir()
    (fake_rt / "python.exe").write_bytes(b"stub-py")
    stage_bundled = tmp_path / "stage with spaces" / "AerodynamicsLab"
    res_b = stage_standalone_package(stage_bundled, repo_root=REPO_ROOT, python_runtime_dir=fake_rt)
    assert res_b["python_runtime_bundled"] is True
    assert res_b["python_venv_bundled"] is False
    assert res_b["unavailable_without_external_or_bundled_python"] == [
        "occt_brep_step_export",
        "python_worker_commands",
    ]
    assert verify_staged_package_integrity(stage_bundled)["integrity_ok"] is True

    # Adding OCCT/CadQuery markers alone only stages unverified files until a runtime capability probe executes.
    (fake_rt / "Lib" / "site-packages" / "cadquery").mkdir(parents=True)
    (fake_rt / "Lib" / "site-packages" / "OCP").mkdir(parents=True)
    ((fake_rt / "Lib" / "site-packages" / "cadquery") / "__init__.py").write_text("# stub\n", encoding="utf-8")
    ((fake_rt / "Lib" / "site-packages" / "OCP") / "__init__.py").write_text("# stub\n", encoding="utf-8")
    stage_full = tmp_path / "stage_full" / "AerodynamicsLab"
    res_full = stage_standalone_package(stage_full, repo_root=REPO_ROOT, python_runtime_dir=fake_rt)
    assert res_full["runtime_capability_status"] == "staged_unverified_files_only"
    assert res_full["runtime_capability_stages"]["runtime_files_present"] is True
    assert res_full["runtime_capability_stages"]["capability_probe_successful"] is False
    assert res_full["supported_bundled_python_capabilities"] == []
    assert res_full["staged_python_capabilities"] == [
        "exact_occt_brep",
        "step_export",
        "python_scientific_worker",
    ]
    assert verify_staged_package_integrity(stage_full)["integrity_ok"] is True
