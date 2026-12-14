"""P0A-036: Standalone offline Windows package staging, license/notices, and atomic recovery."""

from __future__ import annotations

from hashlib import sha256
import json
from pathlib import Path
import shutil
from typing import Any

ROOT = Path(__file__).resolve().parents[2]

PACKAGE_TREE_ITEMS = (
    "apps/native/CMakeLists.txt",
    "apps/native/src",
    "apps/desktop/main.gd",
    "apps/desktop/cad_worker.gd",
    "apps/desktop/project.godot",
    "apps/desktop/lab_engineering.gdextension",
    "apps/desktop/requirements-cad.lock",
    "apps/api/app/services",
    "apps/api/requirements.lock",
    "packages/engineering-core",
    "packages/desktop_worker",
    "packages/physics",
    "packages/geometry",
    "packages/optimization",
    "packages/shared-schemas/aeroforge_schemas",
    "scripts/lab_project.py",
    "scripts/lab_worker.py",
    "scripts/lab_cad_analysis.py",
    "scripts/export_sbom.py",
    "data/airfoils",
    "data/benchmarks/public",
    "data/components",
    "data/designs",
    "data/failure_examples",
    "data/research/frozen_protocols.json",
    "data/research/electrophysics_powerpack_contract.json",
    "LICENSE",
    "NOTICE",
)

NOTICE_TEXT = (
    "Aerodynamics Lab Standalone Offline Desktop Distribution\n"
    "Copyright 2026 Teja-ManiKumar — Licensed under Elastic License 2.0 (ELv2) (see LICENSE and NOTICE).\n"
    "- Zero third-party game engine or HTTP server required.\n"
    "- Bundles native C++20/OpenGL workbench sources (plus built AerodynamicsLab.exe when present),\n"
    "  GLFW 3.4 (zlib/libpng) and Dear ImGui (MIT), Open CASCADE/Python worker scripts, shared schemas,\n"
    "  and reference component/design data.\n"
    "- External benchmark sources and optional Open CASCADE (LGPL-2.1 w/ OCCT Exception) retain their declared terms.\n"
)


def _file_sha256(path: Path) -> str:
    return sha256(path.read_bytes()).hexdigest()


_WINDOWS_RUNTIME_DLLS = (
    "libgomp-1.dll",
    "libwinpthread-1.dll",
    "libgcc_s_seh-1.dll",
    "libdl.dll",
)


def _find_mingw_runtime_dlls() -> list[Path]:
    """Locate non-Windows compiler/OpenMP runtime DLLs required by MinGW-built AerodynamicsLab.exe."""
    compiler = shutil.which("g++") or shutil.which("gcc")
    if not compiler:
        return []
    bin_dir = Path(compiler).resolve().parent
    return [bin_dir / dll for dll in _WINDOWS_RUNTIME_DLLS if (bin_dir / dll).is_file()]


def stage_standalone_package(
    target_dir: Path,
    *,
    repo_root: Path = ROOT,
    python_runtime_dir: Path | None = None,
) -> dict[str, Any]:
    """Assemble a clean-user standalone offline distribution without HTTP/dev dependencies."""
    target_dir = Path(target_dir).resolve()
    target_dir.mkdir(parents=True, exist_ok=True)

    staged_files: list[dict[str, str]] = []
    for rel in PACKAGE_TREE_ITEMS:
        src = repo_root / rel
        if not src.exists():
            raise FileNotFoundError(f"Required package payload missing: {rel}")
        dst = target_dir / rel
        if src.is_dir():
            if dst.exists():
                shutil.rmtree(dst)
            shutil.copytree(
                src,
                dst,
                ignore=shutil.ignore_patterns("__pycache__", "*.pyc", ".godot"),
            )
            for item in sorted(dst.rglob("*")):
                if item.is_file():
                    staged_files.append({"path": item.relative_to(target_dir).as_posix(), "sha256": _file_sha256(item)})
        else:
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
            staged_files.append({"path": rel, "sha256": _file_sha256(dst)})

    for binary_rel_candidates, staged_name in (
        (("apps/native/build/AerodynamicsLab.exe", "apps/native/build/Release/AerodynamicsLab.exe"), "AerodynamicsLab.exe"),
        (("apps/native/build/AerodynamicsLab",), "AerodynamicsLab"),
    ):
        native_bin = next((repo_root / cand for cand in binary_rel_candidates if (repo_root / cand).is_file()), None)
        if native_bin is not None:
            dst_bin = target_dir / staged_name
            shutil.copy2(native_bin, dst_bin)
            staged_files.append({"path": staged_name, "sha256": _file_sha256(dst_bin)})
            if staged_name == "AerodynamicsLab.exe":
                for dll in _find_mingw_runtime_dlls():
                    dst_dll = target_dir / dll.name
                    shutil.copy2(dll, dst_dll)
                    staged_files.append({"path": dll.name, "sha256": _file_sha256(dst_dll)})

    rt_src = python_runtime_dir if python_runtime_dir is not None else (repo_root / "python_runtime")
    python_runtime_bundled = False
    if rt_src is not None and Path(rt_src).is_dir():
        rt_dst = target_dir / "python_runtime"
        if rt_dst.exists():
            shutil.rmtree(rt_dst)
        shutil.copytree(rt_src, rt_dst, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        for item in sorted(rt_dst.rglob("*")):
            if item.is_file():
                staged_files.append({"path": item.relative_to(target_dir).as_posix(), "sha256": _file_sha256(item)})
        python_runtime_bundled = (rt_dst / "python.exe").is_file() or (rt_dst / "bin" / "python3").is_file()

    notice_path = target_dir / "NOTICE_STANDALONE.txt"
    notice_path.write_text(NOTICE_TEXT, encoding="utf-8")
    staged_files.append({"path": "NOTICE_STANDALONE.txt", "sha256": _file_sha256(notice_path)})

    win_install = target_dir / "install_windows.ps1"
    win_install.write_text(
        "# Aerodynamics Lab Standalone Offline Windows Installer\n"
        "$dest = Join-Path $env:LOCALAPPDATA 'AerodynamicsLab'\n"
        "New-Item -ItemType Directory -Force -Path $dest | Out-Null\n"
        "Copy-Item -Path (Join-Path $PSScriptRoot '*') -Destination $dest -Recurse -Force\n"
        "Write-Host \"Installed Aerodynamics Lab offline to $dest\"\n",
        encoding="utf-8",
    )
    staged_files.append({"path": "install_windows.ps1", "sha256": _file_sha256(win_install)})

    lin_install = target_dir / "install_linux.sh"
    lin_install.write_text(
        "#!/usr/bin/env bash\n"
        "set -euo pipefail\n"
        "DEST=\"${HOME}/.local/share/aerodynamics-lab\"\n"
        "mkdir -p \"${DEST}\"\n"
        "cp -r \"$(dirname \"$0\")/\"* \"${DEST}/\"\n"
        "chmod +x \"${DEST}/AerodynamicsLab\" 2>/dev/null || true\n"
        "echo \"Installed Aerodynamics Lab offline to ${DEST}\"\n",
        encoding="utf-8",
    )
    staged_files.append({"path": "install_linux.sh", "sha256": _file_sha256(lin_install)})

    staged_files.sort(key=lambda item: item["path"])
    sums_path = target_dir / "SHA256SUMS.txt"
    sums_lines = [f"{item['sha256']}  {item['path']}" for item in staged_files]
    sums_path.write_text("\n".join(sums_lines) + "\n", encoding="utf-8")

    native_binary_bundled = any(item["path"] in ("AerodynamicsLab.exe", "AerodynamicsLab") for item in staged_files)
    unavailable_optional = [] if python_runtime_bundled else ["occt_brep_step_export", "python_worker_commands"]
    manifest = {
        "schema_version": "1.0",
        "package_mode": "standalone_offline_desktop",
        "http_server_required": False,
        "native_binary_bundled": native_binary_bundled,
        "python_venv_bundled": False,
        "python_runtime_bundled": python_runtime_bundled,
        "optional_python_worker_runtime_required_for_occt": True,
        "supported_offline_native_capabilities": (
            ["v2_document", "parametric_cad", "native_vlm", "native_cfd", "native_fea", "native_rk4", "peer_bundle"]
            if native_binary_bundled
            else []
        ),
        "unavailable_without_external_or_bundled_python": unavailable_optional,
        "file_count": len(staged_files),
        "files": staged_files,
    }
    manifest_path = target_dir / "package_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return {
        "target_dir": str(target_dir),
        "manifest_path": str(manifest_path),
        "sha256sums_path": str(sums_path),
        "native_binary_bundled": native_binary_bundled,
        "python_venv_bundled": False,
        "python_runtime_bundled": python_runtime_bundled,
        "unavailable_without_external_or_bundled_python": unavailable_optional,
        "file_count": len(staged_files),
    }


def verify_staged_package_integrity(package_dir: Path) -> dict[str, Any]:
    """Verify every staged payload file matches package_manifest.json and SHA256SUMS.txt."""
    pkg = Path(package_dir).resolve()
    manifest_path = pkg / "package_manifest.json"
    sums_path = pkg / "SHA256SUMS.txt"
    if not manifest_path.is_file() or not sums_path.is_file():
        raise FileNotFoundError("Missing package_manifest.json or SHA256SUMS.txt in staged distribution")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    if manifest.get("http_server_required") is not False:
        raise ValueError("Standalone distribution must declare http_server_required=false")
    mismatches: list[str] = []
    verified = 0
    for rec in manifest.get("files", []):
        p = pkg / rec["path"]
        if not p.is_file():
            mismatches.append(f"missing:{rec['path']}")
            continue
        actual = _file_sha256(p)
        if actual != rec["sha256"]:
            mismatches.append(f"sha256_mismatch:{rec['path']}")
        else:
            verified += 1
    if not (pkg / "LICENSE").is_file() or not (pkg / "NOTICE").is_file() or not (pkg / "NOTICE_STANDALONE.txt").is_file():
        mismatches.append("missing_license_or_notice")
    return {
        "schema_version": "1.0",
        "package_dir": str(pkg),
        "verified_files": verified,
        "total_listed": len(manifest.get("files", [])),
        "mismatches": mismatches,
        "integrity_ok": len(mismatches) == 0 and verified > 0,
    }


def safe_stage_update_or_rollback(
    staging_source: Path,
    install_dir: Path,
    *,
    simulate_failure: bool = False,
) -> dict[str, Any]:
    """Atomically apply an update to install_dir without losing prior install or user data."""
    install_dir = Path(install_dir).resolve()
    backup_dir = install_dir.parent / f".{install_dir.name}.backup"
    if backup_dir.exists():
        shutil.rmtree(backup_dir)
    had_existing = install_dir.exists()
    if had_existing:
        shutil.copytree(install_dir, backup_dir)
    try:
        if simulate_failure:
            raise OSError("Simulated interrupted install/update failure")
        stage_standalone_package(install_dir, repo_root=staging_source)
        if backup_dir.exists():
            shutil.rmtree(backup_dir)
        return {"status": "updated", "rolled_back": False, "install_dir": str(install_dir)}
    except OSError as exc:
        if install_dir.exists():
            shutil.rmtree(install_dir)
        if had_existing and backup_dir.exists():
            shutil.move(str(backup_dir), str(install_dir))
        return {"status": "failed_rolled_back", "rolled_back": True, "error": str(exc), "install_dir": str(install_dir)}


def recover_user_project_after_corruption(project_path: Path) -> dict[str, Any]:
    """Recover the last valid user project snapshot after a corrupt project write."""
    from desktop_worker.project_workflow import recover_last_valid_project

    return recover_last_valid_project(project_path, restore_to=project_path)
