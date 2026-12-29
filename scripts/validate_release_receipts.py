"""Fail-fast Pydantic validator for cross-platform release and replay receipts.

Prevents multi-hour build/parity pipelines from crashing late on key drift
(such as RC57 compare-platforms.py expecting `physical_acceptance` on
`composite-cli-packaged.json`, which records `software_only` instead).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Annotated, Any, Literal

from pydantic import BaseModel, ConfigDict, Field, ValidationError, field_validator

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


class DispatcherReceipt(_StrictReceipt):
    source: GitCommitHex
    source_sha256: dict[str, Sha256Hex]
    bundled_runtime: Literal[True]
    cli: dict[str, Any] = Field(min_length=1)
    analytic: dict[str, Any]
    physical_acceptance: Literal[False]
    temporary_workspace_removed: Literal[True]


class CompositeCliReceipt(_StrictReceipt):
    source: GitCommitHex
    source_hashes: dict[str, Sha256Hex]
    module_measurements: dict[str, Any] = Field(min_length=1)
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

    @field_validator("geometric_m", "geopotential_m", "pressure_pa", "temperature_k")
    @classmethod
    def _require_finite(cls, value: float) -> float:
        if not math.isfinite(value):
            raise ValueError("atmosphere value must be finite")
        return value


_SCHEMA_BY_KIND: dict[str, type[_StrictReceipt]] = {
    "windows_verified": WindowsVerifiedReceipt,
    "linux_verified": LinuxVerifiedReceipt,
    "dispatcher": DispatcherReceipt,
    "composite": CompositeCliReceipt,
    "atmosphere": AtmosphereReceipt,
}


def _reject_nonfinite_json_constant(token: str) -> Any:
    raise ReceiptSchemaError(f"Non-finite JSON constant rejected: {token}")


def _load_strict_json(path: Path) -> Any:
    try:
        raw = path.read_text(encoding="utf-8")
    except OSError as exc:
        raise ReceiptSchemaError(f"Unable to read receipt {path}: {exc}") from exc
    try:
        return json.loads(raw, parse_constant=_reject_nonfinite_json_constant)
    except json.JSONDecodeError as exc:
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


def validate_cross_platform_bundle(stage_dir: Path) -> dict[str, Any]:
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
    sources = {
        loaded[plat]["verified"]["source"] for plat in ("win32", "linux")
    } | {
        loaded[plat]["dispatcher"]["source"] for plat in ("win32", "linux")
    } | {
        loaded[plat]["composite"]["source"] for plat in ("win32", "linux")
    } | {
        loaded[plat]["atmosphere"]["candidate"] for plat in ("win32", "linux")
    }
    if len(sources) != 1:
        raise ReceiptSchemaError(f"Cross-platform source mismatch: {sorted(sources)}")
    source = next(iter(sources))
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
    args = parser.parse_args(argv)
    try:
        summary = validate_cross_platform_bundle(args.stage_dir.resolve(strict=True))
    except (ReceiptSchemaError, FileNotFoundError) as exc:
        print(f"RECEIPT_SCHEMA_FAIL: {exc}", file=sys.stderr)
        return 1
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
