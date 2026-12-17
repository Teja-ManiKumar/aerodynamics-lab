"""CLI entry point to stage a standalone offline Aerodynamics Lab package & reproducible installer archive."""

from __future__ import annotations

import argparse
from hashlib import file_digest
import json
import os
from pathlib import Path
import shutil
import sys
import zipfile

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "packages"), str(ROOT / "packages/shared-schemas"), str(ROOT / "apps/api")]

from desktop_worker.windows_packaging import (  # noqa: E402
    stage_portable_python_runtime,
    stage_standalone_package,
    verify_bundled_runtime_capabilities,
    verify_staged_package_integrity,
)


def create_reproducible_installer_archive(package_dir: Path, archive_path: Path) -> dict[str, object]:
    """Pack a staged standalone desktop package into a deterministic, timestamp-normalized ZIP archive."""
    archive_path.parent.mkdir(parents=True, exist_ok=True)
    fixed_date = (2026, 11, 27, 0, 0, 0)
    files = sorted(p for p in package_dir.rglob("*") if p.is_file())
    with zipfile.ZipFile(archive_path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for file_path in files:
            rel = file_path.relative_to(package_dir).as_posix()
            info = zipfile.ZipInfo(filename=rel, date_time=fixed_date)
            info.external_attr = 0o644 << 16
            info.compress_type = zipfile.ZIP_DEFLATED
            info.file_size = file_path.stat().st_size
            with file_path.open("rb") as src, zf.open(info, "w") as dst:
                shutil.copyfileobj(src, dst, length=1024 * 1024)
    with archive_path.open("rb") as archive:
        digest = file_digest(archive, "sha256").hexdigest()
    return {
        "archive_path": str(archive_path),
        "archive_sha256": digest,
        "file_count": len(files),
        "size_bytes": os.path.getsize(archive_path),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target_dir", type=Path)
    parser.add_argument("--zip", dest="zip_path", type=Path, help="Optional reproducible standalone ZIP archive path")
    parser.add_argument("--bundle-cad-runtime", action="store_true", help="Bundle relocatable standalone python_runtime from local CAD env")
    parser.add_argument("--python-runtime", type=Path, help="Explicit standalone python_runtime directory to bundle")
    parser.add_argument("--cad-venv", type=Path, help="Optional source venv to stage relocatable runtime when --bundle-cad-runtime is set")
    parser.add_argument("--verify-runtime", action="store_true", help="Execute capability probe on bundled python_runtime before finalizing manifest")
    parser.add_argument("--source-commit", help="Expected full source revision, checked against Git when available")
    parser.add_argument("--native-executable", type=Path, help="Use this precise native build without discovery")
    parser.add_argument("--release-id", help="Version label for the package manifest")
    args = parser.parse_args()

    rt_dir = args.python_runtime
    if args.bundle_cad_runtime and rt_dir is None:
        staged_rt = Path(args.target_dir).resolve() / "python_runtime"
        stage_portable_python_runtime(staged_rt, venv_root=args.cad_venv)
        rt_dir = staged_rt

    summary = stage_standalone_package(
        args.target_dir,
        repo_root=ROOT,
        python_runtime_dir=rt_dir,
        verify_runtime=bool(args.verify_runtime),
        source_commit=args.source_commit,
        native_executable=args.native_executable,
        release_id=args.release_id,
    )
    summary["integrity_verification"] = verify_staged_package_integrity(
        args.target_dir,
        require_runnable=bool(summary.get("native_binary_bundled")),
        require_python_runtime=bool(args.bundle_cad_runtime or args.python_runtime),
        verify_runtime=bool(args.verify_runtime),
    )
    if args.zip_path is not None and summary["integrity_verification"]["integrity_ok"]:
        summary["installer_archive"] = create_reproducible_installer_archive(Path(args.target_dir), args.zip_path)
    print(json.dumps(summary, indent=2))
    return 0 if summary["integrity_verification"]["integrity_ok"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
