"""Contract tests for release/verification JSON receipts (prevent schema drift before long builds)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

from validate_release_receipts import (  # noqa: E402
    ReceiptSchemaError,
    validate_cross_platform_bundle,
    validate_receipt_file,
)


def _sha(ch: str = "a") -> str:
    return ch * 64


def _commit(ch: str = "1") -> str:
    return ch * 40


def _valid_bundle(tmp_path: Path) -> Path:
    win = tmp_path / "windows"
    lin = tmp_path / "linux"
    win.mkdir()
    lin.mkdir()
    src = _commit("1")
    (win / "verified.json").write_text(
        json.dumps(
            {
                "source": src,
                "archive": "app-win64.zip",
                "archive_sha256": _sha("a"),
                "entries": 100,
                "sbom_member_sha256": _sha("b"),
                "native_binary_sha256": _sha("c"),
                "runtime_sha256": _sha("d"),
                "mission_receipt_sha256": _sha("e"),
                "composite_receipt_sha256": _sha("f"),
                "atmosphere_receipt_sha256": _sha("0"),
                "native_launch_exit": 0,
                "temporary_probe_removed": True,
                "stage_verified_against_archived_manifest": True,
                "unsigned": True,
                "independent_physical_acceptance": False,
            }
        ),
        encoding="utf-8",
    )
    (lin / "verified.json").write_text(
        json.dumps(
            {
                "source": src,
                "native_compiled_at": src,
                "archive": "app-linux-x64.tar.gz",
                "archive_sha256": _sha("2"),
                "archive_bytes": 1000,
                "archive_entries": 100,
                "native_launch_exit": 0,
                "native_binary_sha256": _sha("3"),
                "native_smoke_sha256": _sha("4"),
                "verified_changes": {},
                "runtime_sha256": _sha("5"),
                "mission_receipt_sha256": _sha("6"),
                "composite_receipt_sha256": _sha("7"),
                "archive_payload_entry_comparison": "passed",
                "atmosphere_receipt_sha256": _sha("8"),
                "unsigned": True,
                "physical_acceptance": False,
                "temporary_files_removed": True,
                "elapsed_seconds": 12.5,
            }
        ),
        encoding="utf-8",
    )
    for d in (win, lin):
        (d / "dispatcher.json").write_text(
            json.dumps(
                {
                    "source": src,
                    "source_sha256": {"scripts/lab_project.py": _sha("9")},
                    "bundled_runtime": True,
                    "cli": {f"c{i}": {"command": "x", "exit": 0} for i in range(13)},
                    "analytic": {},
                    "physical_acceptance": False,
                    "temporary_workspace_removed": True,
                }
            ),
            encoding="utf-8",
        )
        (d / "composite-cli-packaged.json").write_text(
            json.dumps(
                {
                    "source": src,
                    "source_hashes": {"scripts/lab_project.py": _sha("9")},
                    "module_measurements": {"m0": {"observed": 1.0, "within_tolerance": True}},
                    "software_only": True,
                    "bundled_runtime": True,
                    "temporary_workspace_removed": True,
                }
            ),
            encoding="utf-8",
        )
        (d / "packaged-atmosphere.json").write_text(
            json.dumps(
                {
                    "candidate": src,
                    "source_sha256": _sha("9"),
                    "geometric_m": 32162.0,
                    "geopotential_m": 32000.0,
                    "pressure_pa": 868.0,
                    "temperature_k": 228.65,
                    "adjacent_outside_refused": True,
                }
            ),
            encoding="utf-8",
        )
    return tmp_path


def test_valid_cross_platform_bundle_passes(tmp_path: Path) -> None:
    bundle = _valid_bundle(tmp_path)
    report = validate_cross_platform_bundle(bundle)
    assert report["source"] == _commit("1")
    assert report["platforms"] == ["linux", "win32"]
    assert report["physical_acceptance"] is False


def test_missing_physical_acceptance_on_dispatcher_fails_fast(tmp_path: Path) -> None:
    bundle = _valid_bundle(tmp_path)
    disp = bundle / "linux" / "dispatcher.json"
    data = json.loads(disp.read_text(encoding="utf-8"))
    del data["physical_acceptance"]
    disp.write_text(json.dumps(data), encoding="utf-8")

    with pytest.raises(ReceiptSchemaError, match="physical_acceptance"):
        validate_receipt_file("dispatcher", disp)


def test_composite_uses_software_only_not_physical_acceptance(tmp_path: Path) -> None:
    bundle = _valid_bundle(tmp_path)
    comp = bundle / "windows" / "composite-cli-packaged.json"
    data = json.loads(comp.read_text(encoding="utf-8"))
    # Reproduces the exact RC57 compare-platforms.py KeyError contract mismatch.
    assert "physical_acceptance" not in data
    assert data["software_only"] is True
    parsed = validate_receipt_file("composite", comp)
    assert parsed["software_only"] is True


def test_forged_physical_acceptance_true_is_rejected(tmp_path: Path) -> None:
    bundle = _valid_bundle(tmp_path)
    win_v = bundle / "windows" / "verified.json"
    data = json.loads(win_v.read_text(encoding="utf-8"))
    data["independent_physical_acceptance"] = True
    win_v.write_text(json.dumps(data), encoding="utf-8")

    with pytest.raises(ReceiptSchemaError, match="independent_physical_acceptance"):
        validate_cross_platform_bundle(bundle)


def test_mismatched_source_commits_across_platforms_rejected(tmp_path: Path) -> None:
    bundle = _valid_bundle(tmp_path)
    lin_v = bundle / "linux" / "verified.json"
    data = json.loads(lin_v.read_text(encoding="utf-8"))
    data["source"] = _commit("2")
    lin_v.write_text(json.dumps(data), encoding="utf-8")

    with pytest.raises(ReceiptSchemaError, match="source mismatch"):
        validate_cross_platform_bundle(bundle)


def test_nonfinite_atmosphere_value_rejected(tmp_path: Path) -> None:
    bundle = _valid_bundle(tmp_path)
    atm = bundle / "windows" / "packaged-atmosphere.json"
    raw = atm.read_text(encoding="utf-8").replace("868.0", "NaN")
    atm.write_text(raw, encoding="utf-8")

    with pytest.raises(ReceiptSchemaError, match="finite|NaN"):
        validate_receipt_file("atmosphere", atm)
