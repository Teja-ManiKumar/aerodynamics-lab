"""Fail-fast Pydantic validator for cross-platform release and replay receipts.

Prevents multi-hour build/parity pipelines from crashing late on key drift
(such as RC57 compare-platforms.py expecting `physical_acceptance` on
`composite-cli-packaged.json`, which records `software_only` instead).
"""

from __future__ import annotations

import argparse
import json
import sys
from hashlib import sha256
from pathlib import Path
from typing import Annotated, Any, Literal

from pydantic import BaseModel, ConfigDict, Field, ValidationError, model_validator

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "packages"))
from desktop_worker.io import read_strict_json  # noqa: E402

Sha256Hex = Annotated[str, Field(pattern=r"^[0-9a-f]{64}$")]
GitCommitHex = Annotated[str, Field(pattern=r"^[0-9a-f]{40}$")]


class ReceiptSchemaError(ValueError):
    """Raised when a release/replay receipt fails schema or integrity checks."""


class _StrictReceipt(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)


class WindowsVerifiedReceipt(_StrictReceipt):
    source: GitCommitHex
    archive: str = Field(min_length=1)
    archive_sha256: Sha256Hex
    entries: int = Field(gt=0)
    sbom_member_sha256: Sha256Hex
    native_binary_sha256: Sha256Hex
    runtime_sha256: Sha256Hex
    mission_receipt_sha256: Sha256Hex
    composite_receipt_sha256: Sha256Hex
    atmosphere_receipt_sha256: Sha256Hex
    native_launch_exit: Literal[0]
    temporary_probe_removed: Literal[True]
    stage_verified_against_archived_manifest: Literal[True]
    unsigned: Literal[True]
    independent_physical_acceptance: Literal[False]


class ReplayReference(_StrictReceipt):
    state: Literal["passed"]
    sha256: Sha256Hex


class LinuxVerifiedReceipt(_StrictReceipt):
    source: GitCommitHex
    native_compiled_at: GitCommitHex
    archive: str = Field(min_length=1)
    archive_sha256: Sha256Hex
    archive_bytes: int = Field(gt=0)
    archive_entries: int = Field(gt=0)
    native_launch_exit: Literal[0]
    native_binary_sha256: Sha256Hex
    native_smoke_sha256: Sha256Hex
    verified_changes: dict[str, Any]
    runtime_sha256: Sha256Hex
    mission_receipt_sha256: Sha256Hex
    composite_receipt_sha256: Sha256Hex
    archive_payload_entry_comparison: Literal["passed"]
    atmosphere_receipt_sha256: Sha256Hex
    unsigned: Literal[True]
    physical_acceptance: Literal[False]
    temporary_files_removed: Literal[True]
    elapsed_seconds: float = Field(ge=0.0)
    network_namespace_replay: ReplayReference | None = None


class CommandResult(BaseModel):
    model_config = ConfigDict(strict=True, extra="allow")
    command: str = Field(min_length=1)
    exit: int
    refused: str | None = None


class Measurement(BaseModel):
    model_config = ConfigDict(strict=True, extra="allow")
    observed: dict[str, float | bool] = Field(min_length=1)
    within_tolerance: Literal[True]


class DispatcherReceipt(_StrictReceipt):
    source: GitCommitHex
    source_sha256: dict[str, Sha256Hex]
    bundled_runtime: Literal[True]
    cli: dict[str, CommandResult] = Field(min_length=13, max_length=13)
    analytic: dict[str, Any]
    physical_acceptance: Literal[False]
    temporary_workspace_removed: Literal[True]


class CompositeCliReceipt(_StrictReceipt):
    source: GitCommitHex
    source_hashes: dict[str, Sha256Hex]
    module_measurements: dict[str, Measurement] = Field(min_length=8, max_length=8)
    software_only: Literal[True]
    bundled_runtime: Literal[True]
    temporary_workspace_removed: Literal[True]


class AtmosphereReceipt(_StrictReceipt):
    candidate: GitCommitHex
    source_sha256: Sha256Hex
    geometric_m: float
    geopotential_m: float
    pressure_pa: float
    temperature_k: float
    adjacent_outside_refused: Literal[True]


class RemainingWork(BaseModel):
    model_config = ConfigDict(strict=True)
    OPEN: list[int]
    RESTRICTED: list[int]


class WorkLedger(BaseModel):
    """Validate the continuation fields consumed before starting a release build."""
    model_config = ConfigDict(strict=True)
    schema_version: Literal[1]
    complete: bool
    assignment_sha256: Sha256Hex
    local_head_at_collection: GitCommitHex
    candidate_sources: dict[str, GitCommitHex] = Field(min_length=1)
    section_counts: dict[Literal["OPEN", "RESTRICTED", "VERIFIED"], int]
    remaining_work: RemainingWork

    @model_validator(mode="after")
    def check_sections(self) -> WorkLedger:
        outstanding = self.remaining_work.OPEN + self.remaining_work.RESTRICTED
        if len(set(outstanding)) != len(outstanding) or any(i < 1 or i > 145 for i in outstanding):
            raise ValueError("Invalid or repeated assignment section")
        expected = {"OPEN": len(self.remaining_work.OPEN), "RESTRICTED": len(self.remaining_work.RESTRICTED),
                    "VERIFIED": 145 - len(outstanding)}
        if self.section_counts != expected or (self.complete and outstanding):
            raise ValueError("Assignment counts or completion disagree with remaining work")
        return self


_SCHEMA_BY_KIND: dict[str, type[BaseModel]] = {
    "ledger": WorkLedger,
    "windows_verified": WindowsVerifiedReceipt,
    "linux_verified": LinuxVerifiedReceipt,
    "dispatcher": DispatcherReceipt,
    "composite": CompositeCliReceipt,
    "atmosphere": AtmosphereReceipt,
}


def _load_strict_json(path: Path) -> Any:
    try:
        return read_strict_json(path.read_bytes())
    except (OSError, ValueError) as exc:
        raise ReceiptSchemaError(f"Invalid JSON in {path}: {exc}") from exc


def validate_receipt_file(kind: str, path: Path) -> dict[str, Any]:
    if kind not in _SCHEMA_BY_KIND:
        raise ReceiptSchemaError(f"Unknown receipt kind: {kind}")
    payload = _load_strict_json(path)
    model_cls = _SCHEMA_BY_KIND[kind]
    try:
        parsed = model_cls.model_validate(payload)
    except ValidationError as exc:
        raise ReceiptSchemaError(f"{kind} schema failed for {path}: {exc}") from exc
    return parsed.model_dump()


def _check_offline_replay(directory: Path, verified: dict[str, Any]) -> None:
    reference = verified["network_namespace_replay"]
    if not reference:
        raise ReceiptSchemaError("Missing offline namespace replay")
    path = directory / "offline-namespace.json"
    try:
        raw = path.read_bytes()
        if sha256(raw).hexdigest() != reference["sha256"]:
            raise ReceiptSchemaError("Linux offline receipt digest mismatch")
        receipt = read_strict_json(raw)
        if any(receipt[field] != verified[field] for field in ("source", "native_binary_sha256")):
            raise ReceiptSchemaError("Linux offline replay source or binary mismatch")
        if set(receipt["passed"]) != {"native_launch", "bundled_worker_CAD_and_RK4", "bundled_mission_dispatcher"}:
            raise ReceiptSchemaError("Incomplete offline replay")
        for name in ("runtime.json", "dispatcher.json"):
            observed = sha256((directory / f"offline-{name}").read_bytes()).hexdigest()
            if observed != receipt["worker_and_mission_receipts"][name]:
                raise ReceiptSchemaError(f"Linux offline {name} digest mismatch")
    except (KeyError, TypeError, OSError, ValueError) as exc:
        raise ReceiptSchemaError(f"Invalid offline replay: {exc}") from exc


def validate_cross_platform_bundle(
    stage_dir: Path, ledger_path: Path | None = None, *, require_offline: bool = False,
) -> dict[str, Any]:
    ledger = validate_receipt_file("ledger", ledger_path or stage_dir / "ASTRA_WORK_LEDGER.json")
    win_dir = stage_dir / "windows"
    lin_dir = stage_dir / "linux"
    loaded: dict[str, dict[str, dict[str, Any]]] = {
        "win32": {
            "verified": validate_receipt_file("windows_verified", win_dir / "verified.json"),
            "dispatcher": validate_receipt_file("dispatcher", win_dir / "dispatcher.json"),
            "composite": validate_receipt_file("composite", win_dir / "composite-cli-packaged.json"),
            "atmosphere": validate_receipt_file("atmosphere", win_dir / "packaged-atmosphere.json"),
        },
        "linux": {
            "verified": validate_receipt_file("linux_verified", lin_dir / "verified.json"),
            "dispatcher": validate_receipt_file("dispatcher", lin_dir / "dispatcher.json"),
            "composite": validate_receipt_file("composite", lin_dir / "composite-cli-packaged.json"),
            "atmosphere": validate_receipt_file("atmosphere", lin_dir / "packaged-atmosphere.json"),
        },
    }
    sources = {receipt["candidate" if name == "atmosphere" else "source"]
               for platform in loaded.values() for name, receipt in platform.items()}
    sources.add(loaded["linux"]["verified"]["native_compiled_at"])
    if len(sources) != 1 or not sources.issubset(ledger["candidate_sources"].values()):
        raise ReceiptSchemaError(f"Cross-platform source mismatch: {sorted(sources)}")
    for kind, field in (("dispatcher", "cli"), ("composite", "module_measurements")):
        if loaded["win32"][kind][field].keys() != loaded["linux"][kind][field].keys():
            raise ReceiptSchemaError(f"Cross-platform case mismatch: {field}")
    source = next(iter(sources))
    linux = loaded["linux"]["verified"]
    if require_offline or linux["network_namespace_replay"] is not None:
        _check_offline_replay(lin_dir, linux)
    return {
        "source": source,
        "platforms": sorted(loaded.keys()),
        "unsigned": True,
        "software_only": True,
        "physical_acceptance": False,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Validate cross-platform release receipt schemas.")
    parser.add_argument("stage_dir", type=Path, help="Directory containing windows/ and linux/ receipt folders.")
    parser.add_argument("--ledger", type=Path, help="Continuation ledger if held outside the stage directory")
    parser.add_argument("--require-offline", action="store_true", help="Require the Linux network isolation replay")
    args = parser.parse_args(argv)
    try:
        summary = validate_cross_platform_bundle(
            args.stage_dir.resolve(strict=True), args.ledger, require_offline=args.require_offline,
        )
    except (ReceiptSchemaError, FileNotFoundError) as exc:
        print(f"RECEIPT_SCHEMA_FAIL: {exc}", file=sys.stderr)
        return 1
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
