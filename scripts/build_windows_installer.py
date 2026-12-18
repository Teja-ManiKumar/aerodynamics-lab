"""Build a reproducible standalone Windows release directory, Inno Setup installer script, and checksummed ZIP."""

from __future__ import annotations

import argparse
from hashlib import sha256
import json
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "packages"), str(ROOT / "packages/shared-schemas"), str(ROOT / "apps/api")]

from desktop_worker.windows_packaging import (  # noqa: E402
    verify_staged_package_integrity,
    stage_portable_python_runtime,
    stage_standalone_package,
)
from export_sbom import build_sbom  # noqa: E402
from package_windows_app import create_reproducible_installer_archive  # noqa: E402

INNO_TEMPLATE = """[Setup]
AppName=Aerodynamics Lab
AppVersion=1.0.0
AppPublisher=Teja-ManiKumar
DefaultDirName={autopf}\\AerodynamicsLab
DefaultGroupName=Aerodynamics Lab
OutputBaseFilename=AerodynamicsLab-Setup-1.0.0-win64
Compression=lzma2
SolidCompression=yes
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible

[Files]
Source: "*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs

[Icons]
Name: "{group}\\Aerodynamics Lab"; Filename: "{app}\\bin\\AerodynamicsLab.exe"
Name: "{autodesktop}\\Aerodynamics Lab"; Filename: "{app}\\bin\\AerodynamicsLab.exe"

[Run]
Filename: "{app}\\bin\\AerodynamicsLab.exe"; Description: "Launch Aerodynamics Lab"; Flags: nowait postinstall skipifsilent
"""

PS_INSTALLER = r"""param(
    [string]$InstallDir = "$env:LOCALAPPDATA\Programs\AerodynamicsLab"
)
$ErrorActionPreference = "Stop"
New-Item -ItemType Directory -Force -Path $InstallDir | Out-Null
$SourceRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
Copy-Item -Path (Join-Path $SourceRoot "*") -Destination $InstallDir -Recurse -Force
$exe = Join-Path $InstallDir "bin\AerodynamicsLab.exe"
if (Test-Path $exe) {
    $ws = New-Object -ComObject WScript.Shell
    $sc = $ws.CreateShortcut((Join-Path ([Environment]::GetFolderPath("Desktop")) "Aerodynamics Lab.lnk"))
    $sc.TargetPath = $exe
    $sc.WorkingDirectory = $InstallDir
    $sc.Save()
    Write-Output "Installed Aerodynamics Lab + Desktop shortcut to $InstallDir"
} else {
    Write-Output "Staged payload installed to $InstallDir (build apps/native/build/AerodynamicsLab.exe to populate bin/)."
}
"""


def build_release_bundle(
    output_dir: Path,
    *,
    zip_path: Path | None = None,
    python_runtime_dir: Path | None = None,
    bundle_cad_runtime: bool = False,
    native_executable: Path | None = None,
) -> dict[str, object]:
    """Stage full offline payload + native .exe (if built) + installer scripts + SHA256SUMS + SBOM."""
    rt_dir = python_runtime_dir
    if bundle_cad_runtime and rt_dir is None:
        staged_rt = Path(output_dir).resolve() / "python_runtime"
        stage_portable_python_runtime(staged_rt)
        rt_dir = staged_rt
    summary = stage_standalone_package(
        output_dir, repo_root=ROOT, python_runtime_dir=rt_dir, bundle_sbom=False,
        native_executable=native_executable,
    )
    bin_dir = output_dir / "bin"
    bin_dir.mkdir(parents=True, exist_ok=True)
    # Shortcuts and the root launcher must use the same staged bytes,
    # even when another build exists in the conventional output directory.
    staged_exe = output_dir / "AerodynamicsLab.exe"
    if summary["native_binary_bundled"] and staged_exe.is_file():
        shutil.copy2(staged_exe, bin_dir / staged_exe.name)
        for dll in output_dir.glob("*.dll"):
            shutil.copy2(dll, bin_dir / dll.name)

    (output_dir / "AerodynamicsLab.iss").write_text(INNO_TEMPLATE, encoding="utf-8")
    (output_dir / "Install-AerodynamicsLab.ps1").write_text(PS_INSTALLER, encoding="utf-8")
    notice_text = (ROOT / "NOTICE").read_text(encoding="utf-8") if (ROOT / "NOTICE").is_file() else ""
    (output_dir / "LICENSES_AND_NOTICES.txt").write_text(
        notice_text
        + ("\n" + "=" * 80 + "\n\n" if notice_text else "")
        + (ROOT / "LICENSE").read_text(encoding="utf-8")
        + "\nSee data/registry.json and docs/SOURCES.md for dataset license scopes.\n",
        encoding="utf-8",
    )

    sbom = build_sbom(ROOT, package_dir=output_dir)
    (output_dir / "SBOM_CycloneDX.json").write_text(json.dumps(sbom, indent=2) + "\n", encoding="utf-8")

    # Deterministic SHA256SUMS and manifest synchronization across all staged files
    staged_files: list[dict[str, str]] = []
    for p in sorted(output_dir.rglob("*")):
        if p.is_file() and p.name not in ("SHA256SUMS.txt", "package_manifest.json"):
            staged_files.append({"path": p.relative_to(output_dir).as_posix(), "sha256": sha256(p.read_bytes()).hexdigest()})
    staged_files.sort(key=lambda item: item["path"])
    checksum_lines = [f"{item['sha256']}  {item['path']}" for item in staged_files]
    (output_dir / "SHA256SUMS.txt").write_text("\n".join(checksum_lines) + "\n", encoding="utf-8")

    manifest_path = output_dir / "package_manifest.json"
    manifest_data = json.loads(manifest_path.read_text(encoding="utf-8"))
    manifest_data["files"] = staged_files
    manifest_data["file_count"] = len(staged_files)
    manifest_data["sbom_path"] = "SBOM_CycloneDX.json"
    manifest_data["sbom_sha256"] = sbom["sbom_sha256"]
    manifest_path.write_text(json.dumps(manifest_data, indent=2) + "\n", encoding="utf-8")

    if native_executable is not None:
        report = verify_staged_package_integrity(
            output_dir, require_runnable=True, expected_platform="windows",
            require_python_runtime=bool(bundle_cad_runtime or python_runtime_dir),
        )
        if not report["integrity_ok"] or not (bin_dir / "AerodynamicsLab.exe").is_file():
            raise ValueError(f"Windows installer payload failed verification: {report['mismatches']}")

    result: dict[str, object] = {
        "distribution_kind": summary["distribution_kind"],
        "native_executable_sha256": manifest_data["native_executable_sha256"],
        "schema_version": "1.0",
        "release_dir": str(output_dir),
        "native_exe_included": (bin_dir / "AerodynamicsLab.exe").is_file(),
        "inno_script": str(output_dir / "AerodynamicsLab.iss"),
        "ps_installer": str(output_dir / "Install-AerodynamicsLab.ps1"),
        "checksum_files_count": len(checksum_lines),
        "sbom_sha256": sbom["sbom_sha256"],
        "base_manifest_files": len(staged_files),
    }
    if zip_path is not None:
        result["installer_archive"] = create_reproducible_installer_archive(output_dir, zip_path)
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output_dir", type=Path)
    parser.add_argument("--native-executable", type=Path, required=True, help="Windows executable from this build")
    parser.add_argument("--zip", dest="zip_path", type=Path)
    parser.add_argument("--bundle-cad-runtime", action="store_true")
    parser.add_argument("--python-runtime", type=Path, default=None)
    args = parser.parse_args()
    print(
        json.dumps(
            build_release_bundle(
                args.output_dir,
                zip_path=args.zip_path,
                native_executable=args.native_executable,
                python_runtime_dir=args.python_runtime,
                bundle_cad_runtime=args.bundle_cad_runtime,
            ),
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
