"""Tests for Offline PDM/PLM Vault, ECO Change Orders, Physical Evidence V&V Pipeline & Cross-Platform Package Integrity."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor, TimeoutError
import json
import subprocess
import sys
from pathlib import Path
from threading import Event

import pytest

from desktop_worker.plm_vault import PlmEngineeringVault, PlmVaultError, run_plm_vault_action, run_plm_vault_workflow
from desktop_worker.windows_packaging import stage_standalone_package, verify_staged_package_integrity
from physics.validation.physical_evidence_pipeline import ingest_and_audit_physical_evidence

REPO_ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("options", [{}, {"reset_vault": True}])
def test_eco_demo_never_resets_project_vault(tmp_path: Path, options: dict) -> None:
    vault = PlmEngineeringVault(tmp_path)
    vault.register_or_revise("REAL", name="Rotor", revision="A", payload={"radius_m": 0.1})
    vault.checkout("REAL", user="designer")
    original = vault.db_path.read_bytes()
    result = run_plm_vault_workflow(options, tmp_path)
    assert vault.db_path.read_bytes() == original
    assert result["demonstration_only"] is True
    sample = Path(result["vault_dir"]) / "plm_vault.json"
    assert sample != vault.db_path
    assert json.loads(sample.read_bytes())["items"]["AIRFRAME-TOP"]["latest_rev"] == "B"


def test_vault_transient_replace_denial_does_not_lose_revision(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    vault = PlmEngineeringVault(tmp_path)
    replace = Path.replace
    blocked = False

    def transient_busy(path: Path, target: Path) -> Path:
        nonlocal blocked
        if not blocked:
            blocked = True
            raise PermissionError("busy")
        return replace(path, target)

    monkeypatch.setattr(Path, "replace", transient_busy)
    vault.register_or_revise("A", name="Bracket", revision="A", payload={})
    assert blocked
    assert "A" in PlmEngineeringVault(tmp_path).db["items"]
    assert list(tmp_path.iterdir()) == [vault.db_path]


def test_plm_vault_locking_lifecycle_eco_and_where_used(tmp_path: Path) -> None:
    vault = PlmEngineeringVault(tmp_path / "vault")
    vault.register_or_revise(
        "BOLT-M4",
        name="M4 Ti Fastener",
        revision="A",
        payload={"length_mm": 16},
        unit_mass_kg=0.004,
        unit_cost_usd=0.80,
    )
    vault.register_or_revise(
        "SPAR-KIT",
        name="Carbon Spar Kit",
        revision="A",
        payload={"od_mm": 14},
        bom_children=[{"child_id": "BOLT-M4", "qty": 4}],
        unit_mass_kg=0.22,
        unit_cost_usd=35.0,
    )
    vault.register_or_revise(
        "UAV-FRAME",
        name="Airframe Rev A",
        revision="A",
        payload={"wingspan_m": 2.0},
        bom_children=[{"child_id": "SPAR-KIT", "qty": 1}],
        unit_mass_kg=1.80,
        unit_cost_usd=210.0,
    )

    vault.checkout("UAV-FRAME", user="alice")
    with pytest.raises(PlmVaultError):
        vault.checkout("UAV-FRAME", user="bob")

    # Cannot release while checked out or directly from IN_WORK
    with pytest.raises(PlmVaultError):
        vault.transition_lifecycle("UAV-FRAME", revision="A", target_state="IN_REVIEW", reviewer="qa")

    rev_b = vault.checkin(
        "UAV-FRAME",
        user="alice",
        new_revision="B",
        payload={"wingspan_m": 2.2},
        bom_children=[{"child_id": "SPAR-KIT", "qty": 2}],
        unit_mass_kg=1.85,
        note="Dual spar stiffness upgrade",
    )
    with pytest.raises(PlmVaultError):
        vault.transition_lifecycle("UAV-FRAME", revision="B", target_state="RELEASED", reviewer="chief")

    vault.transition_lifecycle("UAV-FRAME", revision="B", target_state="IN_REVIEW", reviewer="qa")
    rel = vault.transition_lifecycle(
        "UAV-FRAME",
        revision="B",
        target_state="RELEASED",
        reviewer="chief_eng",
        verification_digest=rev_b["content_sha256"],
    )
    assert rel["lifecycle"] == "RELEASED"

    with pytest.raises(PlmVaultError):
        vault.transition_lifecycle("UAV-FRAME", revision="B", target_state="IN_WORK", reviewer="alice")

    eco = vault.create_eco_change_order(
        "UAV-FRAME",
        from_rev="A",
        to_rev="B",
        rationale="Add second spar kit for +0.2m wingspan",
        approver="ccb_chair",
    )
    assert eco["param_changes"]["wingspan_m"] == {"from": 2.0, "to": 2.2}
    assert eco["bom_qty_changes"]["SPAR-KIT"] == {"from": 1.0, "to": 2.0}

    rollup = vault.compute_where_used_and_bom_rollup("UAV-FRAME", revision="B")
    assert rollup["where_used"]["BOLT-M4"] == ["SPAR-KIT"]
    assert rollup["where_used"]["SPAR-KIT"] == ["UAV-FRAME"]
    assert abs(rollup["total_mass_kg"] - (1.85 + 2.0 * (0.22 + 4.0 * 0.004))) < 1e-4


def test_vault_actions_cannot_both_acquire_same_checkout(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    run_plm_vault_action({"action": "inspect"}, tmp_path)
    first_opened = Event()
    first_can_write = Event()
    second_started = Event()
    original_checkout = PlmEngineeringVault.checkout

    def paused_checkout(vault: PlmEngineeringVault, item_id: str, *, user: str) -> dict:
        if user == "alice":
            first_opened.set()
            assert first_can_write.wait(10)
        return original_checkout(vault, item_id, user=user)

    def competing_checkout() -> dict:
        second_started.set()
        return run_plm_vault_action({"action": "checkout", "user": "bob"}, tmp_path)

    monkeypatch.setattr(PlmEngineeringVault, "checkout", paused_checkout)
    with ThreadPoolExecutor(max_workers=2) as executor:
        first = executor.submit(run_plm_vault_action, {"action": "checkout", "user": "alice"}, tmp_path)
        try:
            assert first_opened.wait(5)
            second = executor.submit(competing_checkout)
            assert second_started.wait(5)
            with pytest.raises(TimeoutError):
                second.result(timeout=0.25)
        finally:
            first_can_write.set()
        assert first.result(timeout=5)["checked_out_by"] == "alice"
        with pytest.raises(PlmVaultError, match="Checkout conflict"):
            second.result(timeout=5)
    assert run_plm_vault_action({"action": "inspect"}, tmp_path)["checked_out_by"] == "alice"


def test_physical_evidence_pipeline_gates_and_dossier(tmp_path: Path) -> None:
    sample_csv = (
        "t_s,measured,predicted\n"
        "0.0,12.10,12.00\n0.5,14.85,14.90\n1.0,18.20,18.05\n1.5,21.40,21.50\n"
        "2.0,22.05,22.00\n2.5,22.10,22.00\n3.0,21.92,22.00\n3.5,22.04,22.00\n"
    )

    # Counterexample 1: signoff alone without supplied external measurements must NEVER grant acceptance
    no_csv = ingest_and_audit_physical_evidence({"external_reviewer_signoff": "arbitrary text"})
    assert no_csv["verdict"] == "INCONCLUSIVE"
    assert no_csv["physical_validation_accepted"] is False
    assert any("No external telemetry CSV" in b for b in no_csv["blockers"])
    sample = ingest_and_audit_physical_evidence(
        {"dataset_kind": "reported_physical_measurements", "partition_role": "holdout"}, out_dir=tmp_path
    )
    assert sample["dataset_kind"] == "built_in_example_sample"
    assert sample["partition_role"] == "demo_only"
    assert not sample["physical_validation_accepted"]

    # Counterexample 2: an out-of-bounds max error blocker must NEVER coexist with physical acceptance
    spike_rows = ["t_s,measured,predicted"] + [f"{i * 0.5:.1f},10.0,10.0" for i in range(9)] + ["4.5,11.75,10.0"]
    spike = ingest_and_audit_physical_evidence(
        {
            "csv_text": "\n".join(spike_rows),
            "dataset_kind": "reported_physical_measurements",
            "partition_role": "holdout",
            "tolerance_abs": 1.0,
            "external_reviewer_signoff": "Flight Test Authority #2026-01",
        }
    )
    assert spike["verdict"] == "FAIL"
    assert spike["physical_validation_accepted"] is False
    assert any("out of bounds" in b for b in spike["blockers"])

    synth = ingest_and_audit_physical_evidence({"csv_text": sample_csv, "dataset_kind": "synthetic", "partition_role": "holdout"})
    assert synth["verdict"] == "INCONCLUSIVE"
    assert synth["physical_validation_accepted"] is False

    breach = ingest_and_audit_physical_evidence(
        {
            "csv_text": sample_csv,
            "dataset_kind": "reported_physical_measurements",
            "partition_role": "holdout",
            "physical_min_limit": 15.0,
        }
    )
    assert breach["verdict"] == "FAIL"
    assert len(breach["limit_breaches"]) >= 1

    awaiting = ingest_and_audit_physical_evidence(
        {
            "csv_text": sample_csv,
            "dataset_kind": "reported_physical_measurements",
            "partition_role": "holdout",
            "tolerance_abs": 1.0,
        },
        out_dir=tmp_path / "vv",
    )
    assert awaiting["verdict"] == "HOLDOUT_WITHIN_TOLERANCE_AWAITING_REVIEW"
    assert awaiting["physical_validation_accepted"] is False
    assert (tmp_path / "vv" / "physical_vv_dossier.json").is_file()
    assert (tmp_path / "vv" / "physical_vv_dossier.md").is_file()

    signed = ingest_and_audit_physical_evidence(
        {
            "csv_text": sample_csv,
            "dataset_kind": "reported_physical_measurements",
            "partition_role": "holdout",
            "tolerance_abs": 1.0,
            "external_reviewer_signoff": "Flight Test Authority #2026-01",
        }
    )
    # F7 security hardening (§49-57): a caller string alone without authenticated custody/prereg/calibration cannot authorize physical acceptance
    assert signed["verdict"] == "COMPARISON_WITHIN_TOLERANCE_UNAUTHENTICATED_EXTERNAL_EVIDENCE"
    assert signed["numerical_comparison_passed"] is True
    assert signed["physical_validation_accepted"] is False
    assert any("UNAUTHENTICATED_SOFTWARE_GATE" in b for b in signed["blockers"])


def test_staged_package_sha256sums_and_tamper_detection(tmp_path: Path) -> None:
    stage_dir = tmp_path / "stage"
    staged = stage_standalone_package(stage_dir, repo_root=REPO_ROOT)
    assert Path(staged["sha256sums_path"]).is_file()
    ok = verify_staged_package_integrity(stage_dir)
    assert ok["integrity_ok"] is True
    assert ok["verified_files"] == ok["total_listed"]

    # Corrupt one file and ensure verification fails closed
    (stage_dir / "NOTICE_STANDALONE.txt").write_text("TAMPERED", encoding="utf-8")
    bad = verify_staged_package_integrity(stage_dir)
    assert bad["integrity_ok"] is False
    assert "sha256_mismatch:NOTICE_STANDALONE.txt" in bad["mismatches"]

    (stage_dir / "NOTICE_STANDALONE.txt").unlink()
    missing = verify_staged_package_integrity(stage_dir)
    assert missing["integrity_ok"] is False
    assert "missing:NOTICE_STANDALONE.txt" in missing["mismatches"]
    assert "symlink_refused:NOTICE_STANDALONE.txt" not in missing["mismatches"]


def test_cli_section7_plm_and_evidence_roundtrips(tmp_path: Path) -> None:
    pkg_dir = tmp_path / "stage_cli"
    stage_standalone_package(pkg_dir, repo_root=REPO_ROOT)
    for cmd, payload, key in [
        ("plm-vault-eco", {"wingspan_m": 2.0, "vault_dir": str(tmp_path / "v")}, "eco"),
        ("physical-vv-dossier", {"out_dir": str(tmp_path / "vv_cli")}, "dossier_sha256"),
        ("verify-release-bundle", {"package_dir": str(pkg_dir)}, "integrity_ok"),
    ]:
        in_p = tmp_path / f"{cmd}.json"
        out_p = tmp_path / f"{cmd}.out.json"
        in_p.write_text(json.dumps(payload), encoding="utf-8")
        proc = subprocess.run(
            [sys.executable, str(REPO_ROOT / "scripts" / "lab_project.py"), cmd, str(in_p), str(out_p)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 0, proc.stderr
        data = json.loads(out_p.read_text(encoding="utf-8"))
        assert key in data
    assert (tmp_path / "v" / "plm_vault.json").is_file()
    assert (tmp_path / "vv_cli" / "physical_vv_dossier.md").is_file()
