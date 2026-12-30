"""Contract tests for release/verification JSON receipts (prevent schema drift before long builds)."""

from __future__ import annotations

import json
from hashlib import sha256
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
                    "module_measurements": {
                        f"m{i}": {"observed": {"strength": 1.0}, "within_tolerance": True} for i in range(8)
                    },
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
    (tmp_path / "ASTRA_WORK_LEDGER.json").write_text(json.dumps({
        "schema_version": 1, "complete": False, "assignment_sha256": _sha(),
        "local_head_at_collection": src, "candidate_sources": {"RC57": src},
        "section_counts": {"OPEN": 1, "VERIFIED": 143, "RESTRICTED": 1},
        "remaining_work": {"OPEN": [1], "RESTRICTED": [2]},
    }), encoding="utf-8")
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


@pytest.mark.parametrize(("member", "location"), [
    ("linux/dispatcher.json", ("cli", "c0", "command")),
    ("windows/dispatcher.json", ("cli", "c0", "exit")),
    ("windows/composite-cli-packaged.json", ("module_measurements", "m1", "observed")),
    ("linux/composite-cli-packaged.json", ("module_measurements", "m0")),
    ("ASTRA_WORK_LEDGER.json", ("remaining_work", "RESTRICTED")),
    ("ASTRA_WORK_LEDGER.json", ("section_counts", "VERIFIED")),
])
def test_parity_and_ledger_inputs_are_required(tmp_path, member, location):
    path = _valid_bundle(tmp_path) / member
    payload = node = json.loads(path.read_bytes())
    for key in location[:-1]:
        node = node[key]
    del node[location[-1]]
    path.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(ReceiptSchemaError):
        validate_cross_platform_bundle(tmp_path)


def test_nested_exponent_overflow_is_rejected(tmp_path):
    path = _valid_bundle(tmp_path) / "linux/composite-cli-packaged.json"
    path.write_bytes(path.read_bytes().replace(b"1.0", b"1e999"))
    with pytest.raises(ReceiptSchemaError, match="finite"):
        validate_cross_platform_bundle(tmp_path)


def test_candidate_requires_passed_offline_replay_bound_to_receipt(tmp_path):
    bundle = _valid_bundle(tmp_path)
    path = bundle / "linux/verified.json"
    data = json.loads(path.read_bytes())
    with pytest.raises(ReceiptSchemaError, match="offline"):
        validate_cross_platform_bundle(bundle, require_offline=True)
    data["network_namespace_replay"] = {"state": "no_pass_receipt"}
    path.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(ReceiptSchemaError, match="network_namespace_replay"):
        validate_cross_platform_bundle(bundle, require_offline=True)
    replay = path.with_name("offline-namespace.json")
    hashes = {}
    for name in ("runtime.json", "dispatcher.json"):
        path.with_name(f"offline-{name}").write_bytes(b"{}")
        hashes[name] = sha256(b"{}").hexdigest()
    replay.write_bytes(json.dumps({
        "source": data["source"], "native_binary_sha256": data["native_binary_sha256"],
        "passed": ["native_launch", "bundled_worker_CAD_and_RK4", "bundled_mission_dispatcher"],
        "worker_and_mission_receipts": hashes,
    }).encode())
    data["network_namespace_replay"] = {"state": "passed", "sha256": sha256(replay.read_bytes()).hexdigest()}
    path.write_text(json.dumps(data), encoding="utf-8")
    validate_cross_platform_bundle(bundle, require_offline=True)
    replay.write_bytes(b"{}")
    with pytest.raises(ReceiptSchemaError, match="offline"):
        validate_cross_platform_bundle(bundle, require_offline=True)
