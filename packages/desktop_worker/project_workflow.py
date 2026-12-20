"""Standalone desktop project lifecycle: create, import, validate, version, recover.

All operations run locally with zero HTTP server dependency. Corrupt/missing assets
and incompatible document versions fail closed without overwriting valid projects.
"""

from __future__ import annotations

from contextlib import contextmanager
from datetime import datetime, timezone
from hashlib import sha256
import json
import os
from pathlib import Path
import threading
import time
from typing import Any
from uuid import uuid4
import weakref

from pydantic import ValidationError

from aeroforge_schemas.document_v2 import (
    DOCUMENT_V2_VERSION,
    ClassificationV2,
    DocumentMetadataV2,
    EngineeringDocumentV2,
    fork_document,
    jcs_canonicalize,
    migrate_to_v2,
    new_uuid4,
    strict_json_loads,
)
from aeroforge_schemas.project import (
    AssemblyVehicle,
    EngineeringProject,
    Family,
    import_legacy_project,
)
from app.services.project_assets import copy_assets, verify_asset, verify_assets
from desktop_worker.io import write_result

SUPPORTED_DOCUMENT_VERSION = "1.0"
RECOVERY_DIR = ".aerolab-recovery"
VERSIONS_DIR = "versions"


class ProjectWorkflowError(ValueError):
    """Typed failure carrying machine-readable category for desktop UI recovery."""

    def __init__(self, category: str, message: str, *, recoverable: bool = True) -> None:
        super().__init__(message)
        self.category = category
        self.recoverable = recoverable


def create_project_document(
    name: str,
    *,
    aircraft_family: Family = "multirotor",
    template: str = "assembly_empty",
    reference_design_path: Path | None = None,
) -> EngineeringProject:
    clean_name = name.strip()
    if not clean_name:
        raise ProjectWorkflowError("invalid_input", "Project name must be non-empty", recoverable=False)
    if template == "legacy_reference":
        if aircraft_family != "multirotor":
            raise ProjectWorkflowError(
                "invalid_input",
                "Legacy reference template is only valid for multirotor family",
                recoverable=False,
            )
        if reference_design_path is None or not reference_design_path.is_file():
            raise ProjectWorkflowError(
                "missing_asset",
                "Reference multirotor design file is missing",
                recoverable=False,
            )
        raw = json.loads(reference_design_path.read_text(encoding="utf-8"))
        project = import_legacy_project(raw)
        return project.model_copy(update={"name": clean_name})
    if template != "assembly_empty":
        raise ProjectWorkflowError("invalid_input", f"Unsupported project template: {template!r}", recoverable=False)
    return EngineeringProject(
        id=str(uuid4()),
        name=clean_name,
        aircraft_family=aircraft_family,
        vehicle=AssemblyVehicle(),
    )


def inspect_and_validate_project(raw_text: str, asset_root: Path) -> EngineeringProject:
    try:
        parsed = strict_json_loads(raw_text)
    except (json.JSONDecodeError, ValueError) as exc:
        raise ProjectWorkflowError("corrupt_document", f"Malformed project JSON: {exc}") from exc
    if not isinstance(parsed, dict):
        raise ProjectWorkflowError("corrupt_document", "Project document must be a JSON object")
    doc_ver = parsed.get("document_version")
    if doc_ver != SUPPORTED_DOCUMENT_VERSION:
        raise ProjectWorkflowError(
            "incompatible_version",
            f"Unsupported project document_version {doc_ver!r}; supported version is {SUPPORTED_DOCUMENT_VERSION!r}",
        )
    try:
        project = EngineeringProject.model_validate(parsed)
    except ValidationError as exc:
        raise ProjectWorkflowError("invalid_project", f"Project schema validation failed: {exc}") from exc
    _verify_assets_classified(project, asset_root)
    return project


def _reject_nonfinite(constant: str) -> None:
    raise ValueError(f"Nonfinite JSON constant {constant!r} is forbidden")


def _verify_assets_classified(project: Any, asset_root: Path) -> None:
    assets = project.geometry.assets if hasattr(project, "geometry") else project.assets
    for asset in assets:
        try:
            verify_asset(asset_root, asset.path, asset.sha256)
        except FileNotFoundError as exc:
            raise ProjectWorkflowError("missing_asset", f"Missing project asset {asset.path}: {exc}") from exc
        except ValueError as exc:
            raise ProjectWorkflowError("corrupt_asset", f"Corrupt or invalid asset {asset.path}: {exc}") from exc


def _target_key(project_path: Path) -> str:
    try:
        resolved = str(project_path.resolve())
    except OSError:
        resolved = str(project_path.absolute())
    return sha256(resolved.encode("utf-8")).hexdigest()[:24]


def _resolve_project_id_for_path(root: Path, project_path: Path) -> str | None:
    if project_path.is_file():
        try:
            parsed = json.loads(project_path.read_text(encoding="utf-8"))
            if isinstance(parsed, dict):
                if isinstance(parsed.get("metadata"), dict) and isinstance(parsed["metadata"].get("project_id"), str):
                    return parsed["metadata"]["project_id"].lower()
                if isinstance(parsed.get("id"), str):
                    return parsed["id"].lower()
        except (OSError, ValueError):
            pass
    ptr = root / RECOVERY_DIR / "by-target" / f"{_target_key(project_path)}.json"
    if ptr.is_file():
        try:
            data = json.loads(ptr.read_text(encoding="utf-8"))
            pid = data.get("project_id")
            if isinstance(pid, str) and pid:
                return pid.lower()
        except (OSError, ValueError):
            pass
    return None


def _record_target_pointer(root: Path, project_path: Path, project_id: str) -> None:
    by_target = root / RECOVERY_DIR / "by-target"
    by_target.mkdir(parents=True, exist_ok=True)
    write_result(by_target / f"{_target_key(project_path)}.json", {"project_id": project_id, "project_file": project_path.name})


def write_recovery_snapshot(project: EngineeringProject, project_path: Path, source_root: Path) -> Path:
    """Persist an atomic last-valid recovery snapshot isolated by project UUID."""
    pid = str(project.id).lower()
    recovery_root = project_path.parent / RECOVERY_DIR / pid
    recovery_root.mkdir(parents=True, exist_ok=True)
    snapshot_path = recovery_root / "last-valid.json"
    copy_assets(project, source_root, snapshot_path)
    write_result(snapshot_path, project.model_dump(mode="json"))
    manifest = {
        "project_id": pid,
        "project_path": project_path.name,
        "project_sha256": project.fingerprint(),
        "saved_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
    }
    write_result(recovery_root / "manifest.json", manifest)
    _record_target_pointer(project_path.parent, project_path, pid)
    return snapshot_path


def save_and_version_project(
    project: EngineeringProject,
    source_root: Path,
    destination: Path,
    *,
    create_version: bool = True,
    note: str = "",
) -> dict[str, Any]:
    """Verify source assets, publish project + isolated recovery snapshot, and optionally append a version."""
    _verify_assets_classified(project, source_root)
    destination.parent.mkdir(parents=True, exist_ok=True)
    copy_assets(project, source_root, destination)
    write_result(destination, project.model_dump(mode="json"))
    recovery_path = write_recovery_snapshot(project, destination, source_root)

    version_entry = None
    if create_version:
        pid = str(project.id).lower()
        versions_root = destination.parent / VERSIONS_DIR / pid
        versions_root.mkdir(parents=True, exist_ok=True)
        index_path = versions_root / "index.json"
        existing: list[dict[str, Any]] = []
        if index_path.is_file():
            try:
                loaded = strict_json_loads(index_path.read_text(encoding="utf-8"))
            except (json.JSONDecodeError, ValueError) as exc:
                raise ProjectWorkflowError("corrupt_version_index", f"Version index is corrupted: {exc}") from exc
            if not isinstance(loaded, dict) or not isinstance(loaded.get("versions"), list):
                raise ProjectWorkflowError("corrupt_version_index", "Version index has invalid structure")
            existing = list(loaded["versions"])
        next_num = (max((int(item.get("version", 0)) for item in existing), default=0) + 1)
        fp = project.fingerprint()
        rel_dir = f"v{next_num:04d}_{fp[:12]}"
        version_dir = versions_root / rel_dir
        version_dir.mkdir(parents=True, exist_ok=True)
        version_file = version_dir / "project.json"
        copy_assets(project, source_root, version_file)
        write_result(version_file, project.model_dump(mode="json"))
        version_entry = {
            "version": next_num,
            "id": rel_dir,
            "project_id": pid,
            "path": f"{VERSIONS_DIR}/{pid}/{rel_dir}/project.json",
            "project_sha256": fp,
            "parent_sha256": existing[-1]["project_sha256"] if existing else None,
            "saved_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "note": note,
        }
        existing.append(version_entry)
        write_result(index_path, {"project_id": pid, "project_name": project.name, "versions": existing})

    return {
        "project": project.model_dump(mode="json"),
        "project_path": str(destination),
        "project_sha256": project.fingerprint(),
        "recovery_path": str(recovery_path),
        "version": version_entry,
    }


def list_project_versions(project_path: Path) -> dict[str, Any]:
    root = project_path if project_path.is_dir() else project_path.parent
    pid = _resolve_project_id_for_path(root, project_path) if not project_path.is_dir() else None
    versions: list[dict[str, Any]] = []
    index_path = (root / VERSIONS_DIR / pid / "index.json") if pid else (root / VERSIONS_DIR / "index.json")
    if not index_path.is_file() and pid:
        legacy_idx = root / VERSIONS_DIR / "index.json"
        if legacy_idx.is_file():
            index_path = legacy_idx
    if index_path.is_file():
        data = json.loads(index_path.read_text(encoding="utf-8"))
        versions = list(data.get("versions", []))
    rec_base = (root / RECOVERY_DIR / pid) if pid and (root / RECOVERY_DIR / pid / "last-valid.json").is_file() else (root / RECOVERY_DIR)
    recovery_manifest = rec_base / "manifest.json"
    recovery = None
    if recovery_manifest.is_file() and (rec_base / "last-valid.json").is_file():
        recovery = json.loads(recovery_manifest.read_text(encoding="utf-8"))
    return {"versions": versions, "recovery": recovery, "project_id": pid}


def recover_last_valid_project(project_path: Path, restore_to: Path | None = None) -> dict[str, Any]:
    root = project_path if project_path.is_dir() else project_path.parent
    pid = _resolve_project_id_for_path(root, project_path) if not project_path.is_dir() else None
    recovery_root = (root / RECOVERY_DIR / pid) if pid and (root / RECOVERY_DIR / pid / "last-valid.json").is_file() else (root / RECOVERY_DIR)
    snapshot_path = recovery_root / "last-valid.json"
    manifest_path = recovery_root / "manifest.json"
    if not snapshot_path.is_file():
        raise ProjectWorkflowError("missing_recovery", "No last-valid recovery snapshot exists", recoverable=False)
    project = inspect_and_validate_project(snapshot_path.read_text(encoding="utf-8"), recovery_root)
    if manifest_path.is_file():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        expected_sha = manifest.get("project_sha256")
        if expected_sha and project.fingerprint() != expected_sha:
            raise ProjectWorkflowError("corrupt_recovery", "Recovery snapshot failed integrity check", recoverable=False)
    if restore_to is not None:
        copy_assets(project, recovery_root, restore_to)
        write_result(restore_to, project.model_dump(mode="json"))
    return {
        "recovered": True,
        "project": project.model_dump(mode="json"),
        "project_sha256": project.fingerprint(),
        "restored_to": str(restore_to) if restore_to else None,
    }


def _copy_v2_assets(doc: EngineeringDocumentV2, source_root: Path, destination: Path) -> None:
    if not doc.geometry.assets:
        return
    from types import SimpleNamespace
    copy_assets(SimpleNamespace(assets=doc.geometry.assets), source_root, destination)  # type: ignore[arg-type]


def _publish_record(source: str | Path, destination: Path) -> None:
    """Retry transient Windows locks on either a record or a staged generation."""
    from desktop_worker.io import _windows_access_lock

    deadline = time.monotonic() + 0.5
    while True:
        try:
            os.replace(source, destination)
            return
        except OSError as error:
            if not _windows_access_lock(error) or time.monotonic() >= deadline:
                raise
            time.sleep(0.01)


def _write_jcs_file(destination: Path, payload_text: str) -> None:
    import tempfile

    descriptor, temporary = tempfile.mkstemp(prefix=".lab-docv2-", dir=destination.parent)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8", newline="\n") as stream:
            stream.write(payload_text)
            stream.flush()
            os.fsync(stream.fileno())
        _publish_record(temporary, destination)
    finally:
        Path(temporary).unlink(missing_ok=True)


_PROCESS_LOCKS_GUARD = threading.Lock()
_PROCESS_LOCKS: weakref.WeakValueDictionary[str, threading.Lock] = weakref.WeakValueDictionary()


def _get_process_lock(lock_path: Path) -> threading.Lock:
    key = str(lock_path.resolve())
    with _PROCESS_LOCKS_GUARD:
        mu = _PROCESS_LOCKS.get(key)
        if mu is None:
            mu = threading.Lock()
            _PROCESS_LOCKS[key] = mu
        return mu


@contextmanager
def _project_write_lock(lock_path: Path):
    """Cross-thread + OS-backed exclusive advisory lock for project and recovery commits."""
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    proc_mu = _get_process_lock(lock_path)
    with proc_mu:
        with open(lock_path, "a+b") as fh:
            if os.name == "nt":
                import msvcrt

                fh.seek(0)
                deadline = time.monotonic() + 30.0
                while True:
                    try:
                        msvcrt.locking(fh.fileno(), msvcrt.LK_NBLCK, 1)
                        break
                    except OSError:
                        if time.monotonic() >= deadline:
                            raise
                        time.sleep(0.01)
                try:
                    yield
                finally:
                    fh.seek(0)
                    try:
                        msvcrt.locking(fh.fileno(), msvcrt.LK_UNLCK, 1)
                    except OSError:
                        pass
            else:
                import fcntl

                fcntl.flock(fh.fileno(), fcntl.LOCK_EX)
                try:
                    yield
                finally:
                    fcntl.flock(fh.fileno(), fcntl.LOCK_UN)


def create_document_v2(
    name: str,
    *,
    vehicle_family: str = "multirotor",
    design_template: str | None = None,
    benchmark_preset: str | None = None,
    author: str = "lead_eng",
) -> EngineeringDocumentV2:
    clean_name = name.strip()
    if not clean_name:
        raise ProjectWorkflowError("invalid_input", "Project name must be non-empty", recoverable=False)
    return EngineeringDocumentV2(
        metadata=DocumentMetadataV2(project_id=new_uuid4(), name=clean_name, author=author),
        classification=ClassificationV2(
            vehicle_family=vehicle_family,  # type: ignore[arg-type]
            design_template=design_template,
            benchmark_preset=benchmark_preset,
        ),
    )


def inspect_and_validate_document_v2(raw_text: str, asset_root: Path | None = None) -> EngineeringDocumentV2:
    try:
        parsed = strict_json_loads(raw_text)
    except (json.JSONDecodeError, ValueError) as exc:
        raise ProjectWorkflowError("corrupt_document", f"Malformed document JSON: {exc}") from exc
    if not isinstance(parsed, dict):
        raise ProjectWorkflowError("corrupt_document", "Document root must be a JSON object")
    try:
        doc = migrate_to_v2(parsed)
    except (ValidationError, ValueError) as exc:
        raise ProjectWorkflowError("invalid_project", f"Document schema v2 validation failed: {exc}") from exc
    if asset_root is not None:
        _verify_assets_classified(doc, asset_root)
    return doc


def _read_committed_v2_pointer(recovery_root: Path, pid: str) -> dict[str, Any] | None:
    committed_path = recovery_root / "committed.v2.json"
    if not committed_path.is_file():
        return None
    try:
        data = strict_json_loads(committed_path.read_text(encoding="utf-8"))
    except (json.JSONDecodeError, ValueError, OSError) as exc:
        raise ProjectWorkflowError("corrupt_recovery", f"Committed recovery pointer is corrupted: {exc}") from exc
    if not isinstance(data, dict):
        raise ProjectWorkflowError("corrupt_recovery", "Committed recovery pointer must be a JSON object")
    if str(data.get("project_id", "")).lower() != pid.lower():
        raise ProjectWorkflowError("corrupt_recovery", "Committed recovery pointer project_id mismatch")
    return data


def _verify_recovery_manifest_and_doc(
    manifest_path: Path,
    snapshot_path: Path,
    asset_root: Path,
    expected_project_id: str,
    committed_meta: dict[str, Any] | None = None,
) -> tuple[EngineeringDocumentV2, dict[str, Any]]:
    if not snapshot_path.is_file():
        raise ProjectWorkflowError("missing_recovery", "Recovery snapshot file is missing", recoverable=False)
    if not manifest_path.is_file():
        raise ProjectWorkflowError("corrupt_recovery", "Required recovery manifest is missing", recoverable=False)
    try:
        manifest = strict_json_loads(manifest_path.read_text(encoding="utf-8"))
    except (json.JSONDecodeError, ValueError, OSError) as exc:
        raise ProjectWorkflowError("corrupt_recovery", f"Recovery manifest is corrupted: {exc}", recoverable=False) from exc
    if not isinstance(manifest, dict):
        raise ProjectWorkflowError("corrupt_recovery", "Recovery manifest must be a JSON object", recoverable=False)
    if manifest.get("document_version") != DOCUMENT_V2_VERSION:
        raise ProjectWorkflowError("corrupt_recovery", "Recovery manifest document_version mismatch", recoverable=False)
    man_pid = str(manifest.get("project_id", "")).lower()
    if man_pid != expected_project_id.lower():
        raise ProjectWorkflowError("corrupt_recovery", "Recovery manifest project_id mismatch", recoverable=False)
    expected_sha = manifest.get("document_sha256")
    expected_eng_sha = manifest.get("engineering_input_sha256")
    expected_rev_id = str(manifest.get("revision_id", "")).lower()
    if not isinstance(expected_sha, str) or len(expected_sha) != 64:
        raise ProjectWorkflowError("corrupt_recovery", "Recovery manifest missing valid document_sha256", recoverable=False)
    if not isinstance(expected_eng_sha, str) or len(expected_eng_sha) != 64:
        raise ProjectWorkflowError("corrupt_recovery", "Recovery manifest missing valid engineering_input_sha256", recoverable=False)
    if not expected_rev_id:
        raise ProjectWorkflowError("corrupt_recovery", "Recovery manifest missing revision_id", recoverable=False)
    if committed_meta is not None:
        generation = committed_meta.get("generation")
        document_revision = committed_meta.get("document_revision")
        if (type(generation) is not int or generation < 1 or
                type(manifest.get("generation")) is not int or generation != manifest["generation"] or
                type(document_revision) is not int or document_revision < 1 or
                type(manifest.get("document_revision")) is not int or
                document_revision != manifest["document_revision"] or
                committed_meta.get("revision_id") != manifest.get("revision_id") or
                committed_meta.get("document_sha256") != expected_sha):
            raise ProjectWorkflowError("corrupt_recovery", "Committed pointer mismatches recovery manifest identity", recoverable=False)

    doc = inspect_and_validate_document_v2(snapshot_path.read_text(encoding="utf-8"), asset_root)
    if doc.metadata.project_id.lower() != expected_project_id.lower():
        raise ProjectWorkflowError("corrupt_recovery", "Recovery snapshot project_id mismatches requested project", recoverable=False)
    if doc.metadata.revision_id.lower() != expected_rev_id:
        raise ProjectWorkflowError("corrupt_recovery", "Recovery snapshot revision_id mismatches manifest", recoverable=False)
    if committed_meta is not None and doc.metadata.document_revision != manifest["document_revision"]:
        raise ProjectWorkflowError("corrupt_recovery", "Recovery snapshot document_revision mismatches manifest", recoverable=False)
    if doc.fingerprint() != expected_sha:
        raise ProjectWorkflowError("corrupt_recovery", "Recovery v2 snapshot failed JCS SHA-256 check", recoverable=False)
    if expected_eng_sha not in (doc.engineering_input_sha256(), doc.legacy_null_materials_sha256()):
        raise ProjectWorkflowError("corrupt_recovery", "Recovery v2 snapshot failed engineering fingerprint check", recoverable=False)
    return doc, manifest


def write_recovery_snapshot_v2(
    doc: EngineeringDocumentV2,
    project_path: Path,
    source_root: Path,
    *,
    session_id: str | None = None,
    expected_base_generation: int | None = None,
    fault_stage: str | None = None,
) -> Path:
    import shutil

    pid = doc.metadata.project_id.lower()
    recovery_root = project_path.parent / RECOVERY_DIR / pid
    recovery_root.mkdir(parents=True, exist_ok=True)
    with _project_write_lock(recovery_root / "writer.lock"):
        cur_gen = 0
        existing_committed = _read_committed_v2_pointer(recovery_root, pid) if (recovery_root / "committed.v2.json").is_file() else None
        if existing_committed is not None:
            cur_gen = int(existing_committed.get("generation", 0))
            if expected_base_generation is not None and cur_gen != expected_base_generation:
                raise ProjectWorkflowError(
                    "recovery_conflict",
                    f"Concurrent session conflict on project {pid}: committed generation {cur_gen} != expected {expected_base_generation}",
                )

        max_seen_gen = cur_gen
        for entry in recovery_root.iterdir():
            if entry.is_dir() and entry.name.startswith("gen_"):
                try:
                    max_seen_gen = max(max_seen_gen, int(entry.name.split("_", 1)[1]))
                except ValueError:
                    pass

        next_gen = max_seen_gen + 1
        gen_name = f"gen_{next_gen:06d}"
        gen_dir = recovery_root / gen_name
        stage_dir = recovery_root / f".staging_{os.getpid()}_{uuid4().hex[:8]}"
        stage_dir.mkdir(parents=True, exist_ok=True)

        snapshot_path = stage_dir / "snapshot.v2.json"
        try:
            _copy_v2_assets(doc, source_root, snapshot_path)
            if fault_stage == "before_snapshot":
                raise ProjectWorkflowError("recovery_fault", "Simulated fault before snapshot publication")
            _write_jcs_file(snapshot_path, json.dumps(doc.model_dump(mode="json"), indent=2) + "\n")
            if fault_stage == "after_snapshot_before_manifest":
                raise ProjectWorkflowError("recovery_fault", "Simulated fault after snapshot before manifest publication")

            doc_sha = doc.fingerprint()
            eng_sha = doc.engineering_input_sha256()
            manifest = {
                "document_version": DOCUMENT_V2_VERSION,
                "generation": next_gen,
                "base_generation": cur_gen,
                "session_id": session_id or "",
                "project_id": pid,
                "revision_id": doc.metadata.revision_id,
                "document_revision": doc.metadata.document_revision,
                "project_path": project_path.name,
                "document_sha256": doc_sha,
                "engineering_input_sha256": eng_sha,
                "asset_count": len(doc.geometry.assets),
                "saved_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            }
            _write_jcs_file(stage_dir / "manifest.v2.json", json.dumps(manifest, indent=2) + "\n")
            if fault_stage == "after_manifest_before_commit":
                raise ProjectWorkflowError("recovery_fault", "Simulated fault after manifest before generation commit")

            if gen_dir.exists():
                raise ProjectWorkflowError("recovery_conflict", f"Generation directory collision on {gen_name}")
            if fault_stage == "at_commit":
                raise ProjectWorkflowError("recovery_fault", "Simulated fault at committed generation pointer")
            _publish_record(stage_dir, gen_dir)
        except Exception:
            shutil.rmtree(stage_dir, ignore_errors=True)
            raise

        committed_payload = {
            "document_version": DOCUMENT_V2_VERSION,
            "generation": next_gen,
            "generation_dir": gen_name,
            "session_id": session_id or "",
            "project_id": pid,
            "revision_id": doc.metadata.revision_id,
            "document_revision": doc.metadata.document_revision,
            "document_sha256": doc_sha,
            "engineering_input_sha256": eng_sha,
        }
        _write_jcs_file(recovery_root / "committed.v2.json", json.dumps(committed_payload, indent=2) + "\n")

        # Keep the committed generation plus the previous generation cleanly, prune older ones
        for entry in sorted(recovery_root.iterdir()):
            if entry.is_dir() and entry.name.startswith("gen_"):
                try:
                    gnum = int(entry.name.split("_", 1)[1])
                except ValueError:
                    continue
                if gnum != cur_gen and gnum != next_gen and next_gen > 2 and gnum < next_gen - 1:
                    shutil.rmtree(entry, ignore_errors=True)

        _record_target_pointer(project_path.parent, project_path, pid)
        return gen_dir / "snapshot.v2.json"


def save_and_version_document_v2(
    doc: EngineeringDocumentV2,
    source_root: Path,
    destination: Path,
    *,
    create_version: bool = True,
    note: str = "",
    session_id: str | None = None,
    expected_base_generation: int | None = None,
    expected_target_sha256: str | None = None,
    recovery_fault_stage: str | None = None,
) -> dict[str, Any]:
    _verify_assets_classified(doc, source_root)
    doc.reconcile_evidence_staleness()
    pid = doc.metadata.project_id.lower()
    # Guard immutable historical version snapshots from being overwritten by a normal save
    if f"/{VERSIONS_DIR}/{pid}/" in destination.resolve().as_posix().lower() or (destination.parent.parent.name == pid and destination.parent.parent.parent.name == VERSIONS_DIR):
        raise ProjectWorkflowError("immutable_version_target", "Cannot overwrite immutable historical version snapshot")
    destination.parent.mkdir(parents=True, exist_ok=True)
    with _project_write_lock(destination.parent / f".aerolab-{pid}.lock"):
        recovery_root = destination.parent / RECOVERY_DIR / pid
        committed_ptr = _read_committed_v2_pointer(recovery_root, pid) if (recovery_root / "committed.v2.json").is_file() else None
        if committed_ptr is not None and expected_base_generation is not None:
            cur_gen = int(committed_ptr.get("generation", 0))
            if cur_gen != expected_base_generation:
                raise ProjectWorkflowError(
                    "writer_conflict",
                    f"Stale-session conflict on project {pid}: committed generation {cur_gen} != expected {expected_base_generation}",
                )
        if expected_target_sha256 is not None and destination.is_file():
            disk_doc = inspect_and_validate_document_v2(destination.read_text(encoding="utf-8"), None)
            if disk_doc.fingerprint() != expected_target_sha256:
                raise ProjectWorkflowError(
                    "writer_conflict",
                    f"Stale-session primary file conflict on {destination.name}: on-disk document changed since loaded",
                )
        _copy_v2_assets(doc, source_root, destination)
        _write_jcs_file(destination, json.dumps(doc.model_dump(mode="json"), indent=2) + "\n")
        recovery_path = write_recovery_snapshot_v2(
            doc,
            destination,
            source_root,
            session_id=session_id,
            expected_base_generation=expected_base_generation,
            fault_stage=recovery_fault_stage,
        )

        version_entry = None
        if create_version:
            versions_root = destination.parent / VERSIONS_DIR / pid
            versions_root.mkdir(parents=True, exist_ok=True)
            index_path = versions_root / "index.v2.json"
            existing: list[dict[str, Any]] = []
            if index_path.is_file():
                try:
                    loaded = strict_json_loads(index_path.read_text(encoding="utf-8"))
                except (json.JSONDecodeError, ValueError) as exc:
                    raise ProjectWorkflowError("corrupt_version_index", f"Version index is corrupted: {exc}") from exc
                if not isinstance(loaded, dict) or not isinstance(loaded.get("versions"), list):
                    raise ProjectWorkflowError("corrupt_version_index", "Version index has invalid structure")
                existing = list(loaded["versions"])
            next_num = max((int(item.get("version", 0)) for item in existing), default=0) + 1
            fp = doc.fingerprint()
            rel_dir = f"v{next_num:04d}_{fp[:12]}"
            version_dir = versions_root / rel_dir
            version_dir.mkdir(parents=True, exist_ok=True)
            version_file = version_dir / "project.v2.json"
            _copy_v2_assets(doc, source_root, version_file)
            _write_jcs_file(version_file, json.dumps(doc.model_dump(mode="json"), indent=2) + "\n")
            version_entry = {
                "version": next_num,
                "id": rel_dir,
                "project_id": pid,
                "revision_id": doc.metadata.revision_id,
                "document_revision": doc.metadata.document_revision,
                "path": f"{VERSIONS_DIR}/{pid}/{rel_dir}/project.v2.json",
                "document_sha256": fp,
                "engineering_input_sha256": doc.engineering_input_sha256(),
                "parent_sha256": existing[-1]["document_sha256"] if existing else None,
                "saved_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
                "note": note,
            }
            existing.append(version_entry)
            write_result(index_path, {"project_id": pid, "project_name": doc.metadata.name, "versions": existing})

        committed = _read_committed_v2_pointer(destination.parent / RECOVERY_DIR / pid, pid)
        return {
            "document": doc.model_dump(mode="json"),
            "project_id": doc.metadata.project_id,
            "document_sha256": doc.fingerprint(),
            "engineering_input_sha256": doc.engineering_input_sha256(),
            "recovery_path": str(recovery_path),
            "recovery_generation": committed.get("generation") if committed else None,
            "version": version_entry,
        }


def list_document_versions_v2(project_path: Path) -> dict[str, Any]:
    root = project_path if project_path.is_dir() else project_path.parent
    pid = _resolve_project_id_for_path(root, project_path)
    if not pid:
        return {"versions": [], "recovery": None, "project_id": None}
    versions: list[dict[str, Any]] = []
    index_path = root / VERSIONS_DIR / pid / "index.v2.json"
    if index_path.is_file():
        data = strict_json_loads(index_path.read_text(encoding="utf-8"))
        versions = list(data.get("versions", []))
    recovery_root = root / RECOVERY_DIR / pid
    recovery = None
    committed_path = recovery_root / "committed.v2.json"
    if committed_path.is_file():
        committed = strict_json_loads(committed_path.read_text(encoding="utf-8"))
        gen_dir = recovery_root / str(committed.get("generation_dir", ""))
        man_path = gen_dir / "manifest.v2.json"
        if man_path.is_file() and (gen_dir / "snapshot.v2.json").is_file():
            recovery = strict_json_loads(man_path.read_text(encoding="utf-8"))
    else:
        rec_manifest = recovery_root / "manifest.v2.json"
        if rec_manifest.is_file() and (recovery_root / "last-valid.v2.json").is_file():
            recovery = strict_json_loads(rec_manifest.read_text(encoding="utf-8"))
    return {"versions": versions, "recovery": recovery, "project_id": pid}


def recover_last_valid_document_v2(project_path: Path, restore_to: Path | None = None) -> dict[str, Any]:
    root = project_path if project_path.is_dir() else project_path.parent
    pid = _resolve_project_id_for_path(root, project_path)
    if not pid:
        raise ProjectWorkflowError("missing_recovery", "No project-scoped v2 recovery snapshot found", recoverable=False)
    recovery_root = root / RECOVERY_DIR / pid
    committed_path = recovery_root / "committed.v2.json"
    if committed_path.is_file():
        committed = _read_committed_v2_pointer(recovery_root, pid)
        assert committed is not None
        gen_dir_name = committed.get("generation_dir")
        if not isinstance(gen_dir_name, str) or not gen_dir_name:
            raise ProjectWorkflowError("corrupt_recovery", "Committed recovery pointer missing generation_dir", recoverable=False)
        gen_dir = recovery_root / gen_dir_name
        doc, manifest = _verify_recovery_manifest_and_doc(
            gen_dir / "manifest.v2.json",
            gen_dir / "snapshot.v2.json",
            gen_dir,
            pid,
            committed_meta=committed,
        )
        asset_src_root = gen_dir
    else:
        # Legacy single-generation recovery still MUST pass strict manifest verification
        legacy_snap = recovery_root / "last-valid.v2.json"
        legacy_man = recovery_root / "manifest.v2.json"
        if not legacy_snap.is_file() and not legacy_man.is_file():
            raise ProjectWorkflowError("missing_recovery", "No v2 recovery snapshot exists", recoverable=False)
        doc, manifest = _verify_recovery_manifest_and_doc(
            legacy_man,
            legacy_snap,
            recovery_root,
            pid,
            committed_meta=None,
        )
        asset_src_root = recovery_root

    if restore_to is not None:
        restore_to.parent.mkdir(parents=True, exist_ok=True)
        _copy_v2_assets(doc, asset_src_root, restore_to)
        _write_jcs_file(restore_to, json.dumps(doc.model_dump(mode="json"), indent=2) + "\n")
    return {
        "recovered": True,
        "document": doc.model_dump(mode="json"),
        "manifest": manifest,
        "document_sha256": doc.fingerprint(),
        "engineering_input_sha256": doc.engineering_input_sha256(),
        "restored_to": str(restore_to) if restore_to else None,
    }


def fork_project_document_file(
    source_path: Path,
    destination_path: Path,
    *,
    asset_root: Path | None = None,
    new_name: str | None = None,
) -> dict[str, Any]:
    doc = inspect_and_validate_document_v2(source_path.read_text(encoding="utf-8"), asset_root)
    forked = fork_document(doc, new_name=new_name)
    return save_and_version_document_v2(
        forked,
        asset_root or source_root_for(source_path),
        destination_path,
        create_version=True,
        note="Forked independent project",
    )


def source_root_for(path: Path) -> Path:
    return path if path.is_dir() else path.parent
