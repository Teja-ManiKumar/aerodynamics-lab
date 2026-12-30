"""Stage standalone offline Linux (.AppDir / .deb control / .tar.gz) & macOS (.app / .dmg staging) bundles."""

from __future__ import annotations

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import sys
import tarfile

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "packages"), str(ROOT / "packages/shared-schemas"), str(ROOT / "apps/api"), str(ROOT / "scripts")]

from desktop_worker.windows_packaging import OFFLINE_SERVICE_TREE_ITEMS, _inspect_binary_arch  # noqa: E402
from export_sbom import build_sbom  # noqa: E402


LINUX_DESKTOP_ENTRY = """[Desktop Entry]
Type=Application
Name=Aerodynamics Lab
Comment=Standalone Offline C++20/OpenGL Aerospace CAD, CFD, FEA & 6-DoF Workbench
Exec=AerodynamicsLab
Icon=aerodynamics-lab
Categories=Science;Engineering;
Terminal=false
"""

LINUX_APPRUN = """#!/bin/sh
HERE="$(dirname "$(readlink -f "$0")")"
export LD_LIBRARY_PATH="$HERE/usr/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$HERE/usr/bin/AerodynamicsLab" "$@"
"""


def _copy_if_exists(src: Path, dst: Path) -> bool:
    if src.is_file():
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        return True
    return False


def _copy_unix_resource_tree(repo_root: Path, dest_dir: Path) -> None:
    """Copy offline scripts, Python/engineering packages, data catalogues, and notices into a bundle resource dir."""
    for doc_name in ("LICENSE", "NOTICE", "README.md", "docs/CAPABILITY_MATRIX.md"):
        _copy_if_exists(repo_root / doc_name, dest_dir / Path(doc_name).name)
    for pack in ("packages", "data", "scripts", "examples/bundles"):
        src_p = repo_root / pack
        if src_p.is_dir():
            shutil.copytree(
                src_p,
                dest_dir / pack,
                dirs_exist_ok=True,
                ignore=shutil.ignore_patterns(
                    "__pycache__", "*.pyc", "build", "build*", ".git",
                    "*.obj", "*.o", "*.a", "*.pdb", "*.exe", "*.zip", "*.tar.gz",
                    "raw", "external", "local", "cache",
                ),
            )
    if (repo_root / "scripts/lab_project.py").is_file():
        for item in OFFLINE_SERVICE_TREE_ITEMS:
            source = repo_root / item
            destination = dest_dir / item
            if source.is_dir():
                shutil.copytree(source, destination, dirs_exist_ok=True,
                                ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
            elif not _copy_if_exists(source, destination):
                raise FileNotFoundError(f"Required offline service payload missing: {item}")
    if (repo_root / "python_runtime").is_dir():
        shutil.copytree(
            repo_root / "python_runtime",
            dest_dir / "python_runtime",
            dirs_exist_ok=True,
            ignore=shutil.ignore_patterns("__pycache__", "*.pyc"),
        )


def _require_clean_bundle(path: Path) -> None:
    if path.is_symlink() or (path.exists() and (not path.is_dir() or any(path.iterdir()))):
        raise FileExistsError(f"Bundle destination is not empty or is a link: {path}")


def stage_linux_appdir(
    target_dir: Path,
    *,
    repo_root: Path = ROOT,
    version: str = "0.2.0",
    tar_path: Path | None = None,
) -> dict[str, object]:
    """Stage a reproducible Linux AppDir + Debian control metadata + optional tar.gz archive."""
    appdir = target_dir / "AerodynamicsLab.AppDir"
    _require_clean_bundle(appdir)
    bin_dir = appdir / "usr" / "bin"
    lib_dir = appdir / "usr" / "lib"
    share_dir = appdir / "usr" / "share" / "aerodynamics-lab"
    deb_meta = appdir / "DEBIAN"
    for d in (bin_dir, lib_dir, share_dir, deb_meta):
        d.mkdir(parents=True, exist_ok=True)

    (appdir / "aerodynamics-lab.desktop").write_text(LINUX_DESKTOP_ENTRY, encoding="utf-8")
    (appdir / "AppRun").write_text(LINUX_APPRUN, encoding="utf-8")

    # Copy native Linux ELF artifacts if present from a Linux build; otherwise create packaging placeholder check note
    copied_bins: list[str] = []
    for cand in (
        repo_root / "apps" / "native" / "build" / "AerodynamicsLab",
        repo_root / "apps" / "native" / "build" / "Release" / "AerodynamicsLab",
    ):
        if _copy_if_exists(cand, bin_dir / "AerodynamicsLab"):
            copied_bins.append(cand.name)
            break
    for lib_cand in (
        repo_root / "apps" / "native" / "build" / "engineering-core" / "liblab_core.so",
        repo_root / "packages" / "engineering-core" / "build" / "liblab_core.so",
    ):
        if _copy_if_exists(lib_cand, lib_dir / "liblab_core.so"):
            copied_bins.append(lib_cand.name)

    _copy_unix_resource_tree(repo_root, share_dir)

    bin_exe = bin_dir / "AerodynamicsLab"
    bin_info = _inspect_binary_arch(bin_exe)
    deb_arch = None
    if bin_info["format"] == "ELF":
        deb_arch = {"x86_64": "amd64", "arm64": "arm64", "x86": "i386"}.get(bin_info["arch"])
    deb_ctrl = (
        "Package: aerodynamics-lab\n"
        f"Version: {version}\n"
        "Section: science\n"
        "Priority: optional\n"
        f"Architecture: {deb_arch or 'unknown'}\n"
        "Maintainer: Aerodynamics Lab Maintainers\n"
        "Description: Standalone offline C++20/OpenGL CAD, CFD, FEA & 6-DoF simulator\n"
    )
    (deb_meta / "control").write_text(deb_ctrl, encoding="utf-8")
    if bin_exe.is_file():
        bin_exe.chmod(0o755)
    (appdir / "AppRun").chmod(0o755)
    sbom = build_sbom(repo_root, package_dir=appdir)
    (share_dir / "SBOM_CycloneDX.json").write_text(json.dumps(sbom, indent=2) + "\n", encoding="utf-8")

    result: dict[str, object] = {
        "platform": "linux",
        "arch": bin_info.get("arch", "unknown"),
        "appdir": str(appdir),
        "deb_control": str(deb_meta / "control"),
        "native_binaries_included": copied_bins,
        "runnable_binary_bundled": deb_arch is not None,
        "executable_permissions_ok": bool(bin_exe.is_file() and os.access(bin_exe, os.X_OK)),
        "signature_status": "unsigned",
        "platform_runtime_qualification": "STAGED / PLATFORM_RUNTIME_QUALIFICATION_OPEN",
        "artifact_classification": "appdir_staging_bundle_not_compiled_appimage_or_installed_deb",
        "sbom_sha256": sbom["sbom_sha256"],
    }
    if tar_path is not None:
        tar_path.parent.mkdir(parents=True, exist_ok=True)
        files = sorted(p for p in appdir.rglob("*") if p.is_file())
        with tarfile.open(tar_path, "w:gz") as tf:
            for fp in files:
                rel = fp.relative_to(target_dir).as_posix()
                ti = tf.gettarinfo(fp, arcname=rel)
                ti.mtime = 1796000000
                ti.uid = ti.gid = 0
                ti.uname = ti.gname = "root"
                with fp.open("rb") as fh:
                    tf.addfile(ti, fh)
        result["archive_path"] = str(tar_path)
        result["archive_sha256"] = sha256(tar_path.read_bytes()).hexdigest()
        result["archive_bytes"] = os.path.getsize(tar_path)
    return result


def stage_macos_app_bundle(
    target_dir: Path,
    *,
    repo_root: Path = ROOT,
    version: str = "0.2.0",
) -> dict[str, object]:
    """Stage a standalone macOS AerodynamicsLab.app bundle + Info.plist + dmg staging manifest."""
    bundle = target_dir / "AerodynamicsLab.app"
    _require_clean_bundle(bundle)
    contents = bundle / "Contents"
    macos_dir = contents / "MacOS"
    res_dir = contents / "Resources"
    for d in (macos_dir, res_dir):
        d.mkdir(parents=True, exist_ok=True)

    plist = f"""<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleExecutable</key><string>AerodynamicsLab</string>
    <key>CFBundleIdentifier</key><string>org.aerodynamicslab.desktop</string>
    <key>CFBundleName</key><string>Aerodynamics Lab</string>
    <key>CFBundlePackageType</key><string>APPL</string>
    <key>CFBundleShortVersionString</key><string>{version}</string>
    <key>NSHighResolutionCapable</key><true/>
</dict>
</plist>
"""
    (contents / "Info.plist").write_text(plist, encoding="utf-8")

    copied_bins: list[str] = []
    for cand in (
        repo_root / "apps" / "native" / "build" / "AerodynamicsLab",
        repo_root / "apps" / "native" / "build" / "AerodynamicsLab.app" / "Contents" / "MacOS" / "AerodynamicsLab",
    ):
        if _copy_if_exists(cand, macos_dir / "AerodynamicsLab"):
            copied_bins.append(cand.name)
            break

    _copy_unix_resource_tree(repo_root, res_dir)

    mac_exe = macos_dir / "AerodynamicsLab"
    mac_info = _inspect_binary_arch(mac_exe)
    if mac_exe.is_file():
        mac_exe.chmod(0o755)
    sbom = build_sbom(repo_root, package_dir=bundle)
    (res_dir / "SBOM_CycloneDX.json").write_text(json.dumps(sbom, indent=2) + "\n", encoding="utf-8")

    dmg_recipe = {
        "volname": f"AerodynamicsLab-{version}",
        "bundle": "AerodynamicsLab.app",
        "command": f"hdiutil create -volname AerodynamicsLab-{version} -srcfolder AerodynamicsLab.app -ov -format UDZO AerodynamicsLab-macos.dmg",
        "sbom_sha256": sbom["sbom_sha256"],
        "signature_status": "unsigned",
        "notarization_status": "not_notarized",
    }
    (target_dir / "dmg_manifest.json").write_text(json.dumps(dmg_recipe, indent=2) + "\n", encoding="utf-8")
    return {
        "platform": "macos",
        "arch": mac_info.get("arch", "unknown"),
        "bundle": str(bundle),
        "info_plist": str(contents / "Info.plist"),
        "dmg_manifest": str(target_dir / "dmg_manifest.json"),
        "native_binaries_included": copied_bins,
        "runnable_binary_bundled": (
            mac_info["format"] in {"Mach-O", "Mach-O-Fat"}
            and mac_info["arch"] in {"x86_64", "arm64", "universal2"}
        ),
        "executable_permissions_ok": bool(mac_exe.is_file() and os.access(mac_exe, os.X_OK)),
        "signature_status": "unsigned",
        "platform_runtime_qualification": "STAGED / PLATFORM_RUNTIME_QUALIFICATION_OPEN",
        "artifact_classification": "unsigned_macos_app_bundle_and_dmg_recipe",
        "sbom_sha256": sbom["sbom_sha256"],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target_dir", type=Path)
    parser.add_argument("--platform", choices=("linux", "macos", "both"), default="both")
    parser.add_argument("--version", default="0.2.0")
    parser.add_argument("--tar", type=Path, default=None)
    args = parser.parse_args()

    out: dict[str, object] = {}
    if args.platform in ("linux", "both"):
        tar_dest = args.tar if args.tar is not None else (args.target_dir / f"AerodynamicsLab-linux-x64-{args.version}.tar.gz")
        out["linux"] = stage_linux_appdir(
            args.target_dir / "linux",
            version=args.version,
            tar_path=tar_dest,
        )
    if args.platform in ("macos", "both"):
        out["macos"] = stage_macos_app_bundle(args.target_dir / "macos", version=args.version)
    print(json.dumps(out, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
