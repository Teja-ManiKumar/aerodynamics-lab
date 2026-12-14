"""P0A-036: Standalone offline Windows package staging, license/notices, and atomic recovery."""

from __future__ import annotations

from hashlib import sha256
import json
import os
from pathlib import Path
import platform
import re
import shutil
import struct
import subprocess
import sys
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
_SHA256_RE = re.compile(r"^[0-9a-f]{64}$")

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
    "- Bundles native C++20/OpenGL workbench sources (plus built AerodynamicsLab executable & runtime libs),\n"
    "  GLFW 3.4 (zlib/libpng) and Dear ImGui (MIT), Open CASCADE/Python worker scripts, shared schemas,\n"
    "  and reference component/design data.\n"
    "- External benchmark sources and optional Open CASCADE (LGPL-2.1 w/ OCCT Exception) retain their declared terms.\n"
)


def _file_sha256(path: Path) -> str:
    return sha256(path.read_bytes()).hexdigest()


def _norm_host_arch() -> str:
    m = platform.machine().lower()
    if m in ("amd64", "x86_64", "x64"):
        return "x86_64"
    if m in ("arm64", "aarch64"):
        return "arm64"
    return m or "unknown"


def _inspect_binary_arch(path: Path) -> dict[str, Any]:
    """Inspect PE, ELF, or Mach-O headers to establish target format and CPU architecture."""
    if not path.is_file():
        return {"valid": False, "format": "missing", "arch": "unknown"}
    data = path.read_bytes()[:4096]
    if len(data) >= 64 and data[:2] == b"MZ":
        e_lfanew = struct.unpack_from("<I", data, 0x3C)[0]
        if e_lfanew + 6 <= len(data) and data[e_lfanew : e_lfanew + 4] == b"PE\x00\x00":
            mach = struct.unpack_from("<H", data, e_lfanew + 4)[0]
            arch = {0x8664: "x86_64", 0xAA64: "arm64", 0x014C: "x86"}.get(mach, f"pe_0x{mach:x}")
            return {"valid": True, "format": "PE", "arch": arch}
    if len(data) >= 20 and data[:4] == b"\x7fELF":
        endian = "<" if data[5] == 1 else ">"
        e_machine = struct.unpack_from(f"{endian}H", data, 18)[0]
        arch = {62: "x86_64", 183: "arm64", 3: "x86"}.get(e_machine, f"elf_{e_machine}")
        return {"valid": True, "format": "ELF", "arch": arch}
    if len(data) >= 12:
        magic_le = struct.unpack_from("<I", data, 0)[0]
        magic_be = struct.unpack_from(">I", data, 0)[0]
        if magic_le in (0xFEEDFACF, 0xFEEDFACE):
            cpu = struct.unpack_from("<I", data, 4)[0]
            arch = {0x01000007: "x86_64", 0x0100000C: "arm64"}.get(cpu, f"macho_0x{cpu:x}")
            return {"valid": True, "format": "Mach-O", "arch": arch}
        if magic_be in (0xFEEDFACF, 0xFEEDFACE):
            cpu = struct.unpack_from(">I", data, 4)[0]
            arch = {0x01000007: "x86_64", 0x0100000C: "arm64"}.get(cpu, f"macho_0x{cpu:x}")
            return {"valid": True, "format": "Mach-O", "arch": arch}
        if magic_be == 0xCAFEBABE:
            nfat = struct.unpack_from(">I", data, 4)[0]
            cpus: set[int] = set()
            for idx in range(min(nfat, 8)):
                if 8 + (idx + 1) * 20 <= len(data):
                    cpus.add(struct.unpack_from(">I", data, 8 + idx * 20)[0])
            if {0x01000007, 0x0100000C}.issubset(cpus):
                return {"valid": True, "format": "Mach-O-Fat", "arch": "universal2"}
            return {"valid": True, "format": "Mach-O-Fat", "arch": "unknown"}
    return {"valid": False, "format": "unknown", "arch": "unknown"}


def _is_safe_rel_posix_path(rel_path: str) -> bool:
    if not rel_path or "\\" in rel_path or rel_path.startswith("/"):
        return False
    if len(rel_path) >= 2 and rel_path[1] == ":":
        return False
    parts = rel_path.split("/")
    return all(part not in ("", ".", "..") for part in parts)


def _assert_no_symlinks(root_dir: Path, path: Path) -> bool:
    cur = root_dir
    for part in path.relative_to(root_dir).parts:
        cur = cur / part
        if cur.is_symlink() or os.path.islink(cur):
            return False
    return True


def _load_build_sbom():
    scripts_dir = str(ROOT / "scripts")
    if scripts_dir not in sys.path:
        sys.path.insert(0, scripts_dir)
    from export_sbom import build_sbom  # noqa: WPS433

    return build_sbom


def stage_portable_python_runtime(
    target_runtime_dir: Path,
    *,
    venv_root: Path | None = None,
) -> dict[str, Any]:
    """Assemble a relocatable standalone CPython + locked scientific/OCCT site-packages directory."""
    target_runtime_dir = Path(target_runtime_dir).resolve()
    env_dir = Path(venv_root).resolve() if venv_root is not None else (ROOT / ".local" / "cad-venv")
    if os.name == "nt":
        py_exe = env_dir / "Scripts" / "python.exe"
        site_src = env_dir / "Lib" / "site-packages"
    else:
        py_exe = env_dir / "bin" / "python"
        if not py_exe.is_file():
            py_exe = env_dir / "bin" / "python3"
        site_src = next((p for p in (env_dir / "lib").glob("python*/site-packages") if p.is_dir()), env_dir / "lib" / "site-packages")

    if not py_exe.is_file() or not site_src.is_dir():
        raise FileNotFoundError(f"Source CAD Python environment not found at {env_dir}")

    # Resolve base CPython distribution root (outside venv shims) via pyvenv.cfg or base_prefix
    base_root: Path | None = None
    cfg = env_dir / "pyvenv.cfg"
    if cfg.is_file():
        for line in cfg.read_text(encoding="utf-8", errors="replace").splitlines():
            k, sep, v = line.partition("=")
            if sep and k.strip().lower() == "home":
                cand = Path(v.strip())
                if os.name == "nt" and (cand / "python.exe").is_file():
                    base_root = cand
                elif os.name != "nt" and cand.name == "bin" and (cand.parent / "lib").is_dir():
                    base_root = cand.parent
                break
    if base_root is None:
        base_root = Path(getattr(sys, "_base_executable", sys.executable)).resolve().parent
        if os.name != "nt" and base_root.name == "bin":
            base_root = base_root.parent

    if target_runtime_dir.exists():
        shutil.rmtree(target_runtime_dir)
    target_runtime_dir.mkdir(parents=True, exist_ok=True)

    # Copy base interpreter binaries & stdlib cleanly without site-packages/test/pycache
    shutil.copytree(
        base_root,
        target_runtime_dir,
        dirs_exist_ok=True,
        ignore=shutil.ignore_patterns(
            "__pycache__",
            "*.pyc",
            "*.pyo",
            "site-packages",
            "test",
            "tests",
            "Scripts",
            "include",
            "tcl",
            "Doc",
            "share",
            "pyvenv.cfg",
        ),
    )
    if (target_runtime_dir / "pyvenv.cfg").exists():
        (target_runtime_dir / "pyvenv.cfg").unlink()

    site_dst = (
        target_runtime_dir / "Lib" / "site-packages"
        if os.name == "nt"
        else target_runtime_dir / "lib" / f"python{sys.version_info.major}.{sys.version_info.minor}" / "site-packages"
    )
    site_dst.mkdir(parents=True, exist_ok=True)
    shutil.copytree(
        site_src,
        site_dst,
        dirs_exist_ok=True,
        ignore=shutil.ignore_patterns(
            "__pycache__",
            "*.pyc",
            "*.pyo",
            "pip",
            "pip-*",
            "setuptools",
            "setuptools-*",
            "wheel",
            "wheel-*",
            "_virtualenv*",
            "*.pth",
        ),
    )

    interp = (
        target_runtime_dir / "python.exe"
        if os.name == "nt"
        else next(
            (p for p in (target_runtime_dir / "bin" / "python3", target_runtime_dir / "bin" / "python") if p.is_file()),
            target_runtime_dir / "bin" / "python3",
        )
    )
    if not interp.is_file():
        raise FileNotFoundError(f"Bundled interpreter missing after staging: {interp}")
    return {
        "runtime_dir": str(target_runtime_dir),
        "interpreter": str(interp),
        "base_python_source": str(base_root),
        "site_packages_source": str(site_src),
    }


def _find_bundled_interpreter(pkg: Path) -> Path | None:
    for cand in (
        pkg / "python_runtime" / "python.exe",
        pkg / "python_runtime" / "bin" / "python3",
        pkg / "python_runtime" / "bin" / "python",
    ):
        if cand.is_file():
            return cand
    return None


def verify_bundled_runtime_capabilities(package_dir: Path, *, timeout_s: float = 45.0) -> dict[str, Any]:
    """Verify bundled runtime execution, OCCT/scientific extensions, and real B-Rep/STEP workflow."""
    pkg = Path(package_dir).resolve()
    interp = _find_bundled_interpreter(pkg)
    if interp is None:
        return {
            "status": "runtime_absent",
            "runtime_verified": False,
            "capability_verified": False,
            "exact_cad_available": False,
            "verified_capabilities": [],
            "missing_dependencies": ["python_runtime_interpreter"],
            "error": "No bundled python_runtime interpreter found inside distribution",
        }

    if not _assert_no_symlinks(pkg, interp):
        return {
            "status": "runtime_incompatible",
            "runtime_verified": False,
            "capability_verified": False,
            "exact_cad_available": False,
            "verified_capabilities": [],
            "missing_dependencies": [],
            "error": "Bundled interpreter path traverses a symlink",
        }

    # Build minimal isolated environment without dev venv or PYTHONPATH contamination
    clean_env: dict[str, str] = {}
    for key in ("SYSTEMROOT", "WINDIR", "TEMP", "TMP", "COMSPEC", "OS", "NUMBER_OF_PROCESSORS", "PROCESSOR_ARCHITECTURE", "HOME", "USERPROFILE", "LOCALAPPDATA", "APPDATA", "XDG_CONFIG_HOME", "XDG_CACHE_HOME"):
        if key in os.environ:
            clean_env[key] = os.environ[key]
    clean_env["PYTHONNOUSERSITE"] = "1"
    clean_env["PYTHONDONTWRITEBYTECODE"] = "1"
    sys_root = os.environ.get("SYSTEMROOT", r"C:\Windows")
    clean_env["PATH"] = (
        f"{interp.parent}{os.pathsep}{sys_root}\\System32"
        if os.name == "nt"
        else f"{interp.parent}{os.pathsep}/usr/bin:/bin"
    )

    import tempfile

    with tempfile.TemporaryDirectory(prefix="aerolab_rt_probe_") as tmp_s:
        work = Path(tmp_s)
        probe_code = (
            "import json, sys\n"
            "res = {'prefix': sys.prefix, 'executable': sys.executable, 'imports': {}, 'missing': []}\n"
            "for mod in ('numpy', 'scipy', 'pydantic', 'yaml', 'ezdxf', 'OCP.BRepPrimAPI', 'cadquery'):\n"
            "    try:\n"
            "        m = __import__(mod, fromlist=['*'])\n"
            "        res['imports'][mod] = getattr(m, '__file__', 'builtin')\n"
            "    except Exception as exc:\n"
            "        res['missing'].append(f'{mod}:{type(exc).__name__}')\n"
            "print(json.dumps(res))\n"
        )
        try:
            proc = subprocess.run(
                [str(interp), "-s", "-c", probe_code],
                cwd=work,
                env=clean_env,
                capture_output=True,
                text=True,
                timeout=timeout_s,
                check=False,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            return {
                "status": "runtime_incompatible",
                "runtime_verified": False,
                "capability_verified": False,
                "exact_cad_available": False,
                "verified_capabilities": [],
                "missing_dependencies": [],
                "error": f"Bundled interpreter failed to launch ({type(exc).__name__}): {exc}",
            }
        if proc.returncode != 0:
            return {
                "status": "runtime_incompatible",
                "runtime_verified": False,
                "capability_verified": False,
                "exact_cad_available": False,
                "verified_capabilities": [],
                "missing_dependencies": [],
                "error": f"Bundled interpreter failed ({proc.returncode}): {proc.stderr[:300]}",
            }
        try:
            probe = json.loads(proc.stdout.strip().splitlines()[-1])
        except Exception as exc:
            return {
                "status": "runtime_incompatible",
                "runtime_verified": False,
                "capability_verified": False,
                "exact_cad_available": False,
                "verified_capabilities": [],
                "missing_dependencies": [],
                "error": f"Malformed probe output: {exc}",
            }

        rt_root_str = str((pkg / "python_runtime").resolve()).casefold()
        prefix_str = str(Path(probe["prefix"]).resolve()).casefold()
        if not prefix_str.startswith(rt_root_str):
            return {
                "status": "runtime_incompatible",
                "runtime_verified": False,
                "capability_verified": False,
                "exact_cad_available": False,
                "verified_capabilities": [],
                "missing_dependencies": [],
                "error": f"Interpreter prefix '{probe['prefix']}' resolved outside bundled runtime",
            }

        missing = list(probe.get("missing") or [])
        if missing:
            return {
                "status": "dependency_unavailable",
                "runtime_verified": True,
                "capability_verified": False,
                "exact_cad_available": False,
                "verified_capabilities": [],
                "missing_dependencies": missing,
                "error": f"Missing required runtime modules: {', '.join(missing)}",
            }

        # Execute an actual supported B-Rep + STEP production operation from the bundled scripts tree
        lab_script = pkg / "scripts" / "lab_project.py"
        if not lab_script.is_file():
            return {
                "status": "dependency_unavailable",
                "runtime_verified": True,
                "capability_verified": False,
                "exact_cad_available": False,
                "verified_capabilities": [],
                "missing_dependencies": ["scripts/lab_project.py"],
                "error": "Missing scripts/lab_project.py in staged distribution",
            }

        in_json = work / "cad_in.json"
        out_json = work / "cad_out.json"
        step_dir = work / "cad_exports"
        step_dir.mkdir(parents=True, exist_ok=True)
        in_json.write_text(
            json.dumps(
                {
                    "part_name": "StandaloneRuntimeProbeBox",
                    "sketch_kind": "rounded_plate",
                    "width_m": 0.2,
                    "length_m": 0.3,
                    "thickness_m": 0.04,
                    "hole_radius_m": 0.01,
                    "density_kg_m3": 2700.0,
                    "density_source": "SYNTHETIC_RUNTIME_PROBE",
                    "export_dir": str(step_dir),
                }
            ),
            encoding="utf-8",
        )
        try:
            run_cad = subprocess.run(
                [str(interp), "-s", str(lab_script), "build-custom-part", str(in_json), str(out_json)],
                cwd=work,
                env=clean_env,
                capture_output=True,
                text=True,
                timeout=timeout_s,
                check=False,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            return {
                "status": "dependency_unavailable",
                "runtime_verified": True,
                "capability_verified": False,
                "exact_cad_available": False,
                "verified_capabilities": [],
                "missing_dependencies": ["freeform_cad_execution"],
                "error": f"build-custom-part subprocess launch failed ({type(exc).__name__}): {exc}",
            }
        if run_cad.returncode != 0 or not out_json.is_file():
            return {
                "status": "dependency_unavailable",
                "runtime_verified": True,
                "capability_verified": False,
                "exact_cad_available": False,
                "verified_capabilities": [],
                "missing_dependencies": ["freeform_cad_execution"],
                "error": f"build-custom-part exited {run_cad.returncode}: {run_cad.stderr[:300]}",
            }
        cad_res = json.loads(out_json.read_text(encoding="utf-8"))
        step_raw = (cad_res.get("exports") or {}).get("step") or cad_res.get("step_path") or ""
        step_path = Path(step_raw)
        if (
            cad_res.get("geometry_backend") != "cadquery_occt"
            or not cad_res.get("occt_exact_brep")
            or not step_path.is_file()
            or "ISO-10303-21" not in step_path.read_text(encoding="utf-8", errors="replace")[:128]
        ):
            return {
                "status": "dependency_unavailable",
                "runtime_verified": True,
                "capability_verified": False,
                "exact_cad_available": False,
                "verified_capabilities": [],
                "missing_dependencies": ["valid_step_ap214_output"],
                "error": "build-custom-part did not produce a verified cadquery_occt ISO-10303-21 STEP artifact",
            }

        return {
            "status": "capability_verified",
            "runtime_verified": True,
            "capability_verified": True,
            "exact_cad_available": True,
            "verified_capabilities": [
                "exact_occt_brep",
                "step_export",
                "python_scientific_worker",
            ],
            "missing_dependencies": [],
            "interpreter": str(interp),
            "step_probe_bytes": step_path.stat().st_size,
        }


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
    bundle_sbom: bool = True,
    target_platform: str | None = None,
    target_arch: str | None = None,
) -> dict[str, Any]:
    """Assemble a standalone offline distribution without HTTP or dev-checkout dependencies."""
    target_dir = Path(target_dir).resolve()
    target_dir.mkdir(parents=True, exist_ok=True)

    staged_files: list[dict[str, str]] = []
    for rel in PACKAGE_TREE_ITEMS:
        src = repo_root / rel
        if not src.exists():
            raise FileNotFoundError(f"Required package payload missing: {rel}")
        if src.is_symlink() or os.path.islink(src):
            raise ValueError(f"Refusing symlink in package payload: {rel}")
        dst = target_dir / rel
        if src.is_dir():
            if dst.exists():
                shutil.rmtree(dst)
            shutil.copytree(
                src,
                dst,
                ignore=shutil.ignore_patterns("__pycache__", "*.pyc", ".godot"),
                symlinks=False,
            )
            for item in sorted(dst.rglob("*")):
                if item.is_file():
                    if not _assert_no_symlinks(target_dir, item):
                        raise ValueError(f"Refusing symlink inside staged payload: {item}")
                    staged_files.append({"path": item.relative_to(target_dir).as_posix(), "sha256": _file_sha256(item)})
        else:
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
            staged_files.append({"path": rel, "sha256": _file_sha256(dst)})

    staged_binary_rel: str | None = None
    binary_arch_info: dict[str, Any] = {"valid": False, "format": "missing", "arch": "unknown"}
    for binary_rel_candidates, staged_name in (
        (("apps/native/build/AerodynamicsLab.exe", "apps/native/build/Release/AerodynamicsLab.exe"), "AerodynamicsLab.exe"),
        (("apps/native/build/AerodynamicsLab",), "AerodynamicsLab"),
    ):
        native_bin = next((repo_root / cand for cand in binary_rel_candidates if (repo_root / cand).is_file()), None)
        if native_bin is not None:
            dst_bin = target_dir / staged_name
            shutil.copy2(native_bin, dst_bin)
            staged_files.append({"path": staged_name, "sha256": _file_sha256(dst_bin)})
            staged_binary_rel = staged_name
            binary_arch_info = _inspect_binary_arch(dst_bin)
            if staged_name == "AerodynamicsLab.exe":
                for dll in _find_mingw_runtime_dlls():
                    dst_dll = target_dir / dll.name
                    shutil.copy2(dll, dst_dll)
                    staged_files.append({"path": dll.name, "sha256": _file_sha256(dst_dll)})
            break

    rt_src = python_runtime_dir if python_runtime_dir is not None else (repo_root / "python_runtime")
    python_runtime_bundled = False
    if rt_src is not None and Path(rt_src).is_dir():
        rt_dst = target_dir / "python_runtime"
        if Path(rt_src).resolve() != rt_dst.resolve():
            if rt_dst.exists():
                shutil.rmtree(rt_dst)
            shutil.copytree(rt_src, rt_dst, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"), symlinks=False)
        for item in sorted(rt_dst.rglob("*")):
            if item.is_file():
                staged_files.append({"path": item.relative_to(target_dir).as_posix(), "sha256": _file_sha256(item)})
        python_runtime_bundled = _find_bundled_interpreter(target_dir) is not None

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

    sbom_sha256 = None
    if bundle_sbom:
        build_sbom = _load_build_sbom()
        sbom = build_sbom(repo_root, package_dir=target_dir)
        sbom_path = target_dir / "SBOM_CycloneDX.json"
        sbom_path.write_text(json.dumps(sbom, indent=2) + "\n", encoding="utf-8")
        sbom_sha256 = sbom.get("sbom_sha256")
        staged_files.append({"path": "SBOM_CycloneDX.json", "sha256": _file_sha256(sbom_path)})

    staged_files.sort(key=lambda item: item["path"])
    sums_path = target_dir / "SHA256SUMS.txt"
    sums_lines = [f"{item['sha256']}  {item['path']}" for item in staged_files]
    sums_path.write_text("\n".join(sums_lines) + "\n", encoding="utf-8")

    native_binary_bundled = staged_binary_rel is not None
    eff_platform = target_platform or (
        "windows"
        if staged_binary_rel == "AerodynamicsLab.exe"
        else ("linux" if sys.platform.startswith("linux") else ("macos" if sys.platform == "darwin" else "windows"))
    )
    eff_arch = target_arch or (binary_arch_info["arch"] if binary_arch_info.get("valid") else _norm_host_arch())
    has_occt_bundled = python_runtime_bundled and bool(
        list((target_dir / "python_runtime").rglob("OCP*")) or list((target_dir / "python_runtime").rglob("cadquery*"))
    )
    unavailable_optional = [] if has_occt_bundled else ["occt_brep_step_export", "python_worker_commands"]
    supported_native = (
        ["v2_document", "parametric_cad", "native_vlm", "native_cfd", "native_fea", "native_rk4", "peer_bundle"]
        if native_binary_bundled
        else []
    )
    supported_py = ["exact_occt_brep", "step_export", "python_scientific_worker"] if has_occt_bundled else []

    manifest = {
        "schema_version": "1.0",
        "package_mode": "standalone_offline_desktop",
        "distribution_kind": "runnable_release_candidate" if native_binary_bundled else "source_payload_stage",
        "target_platform": eff_platform,
        "target_arch": eff_arch,
        "http_server_required": False,
        "native_binary_bundled": native_binary_bundled,
        "native_executable_path": staged_binary_rel,
        "native_binary_format": binary_arch_info.get("format"),
        "python_venv_bundled": False,
        "python_runtime_bundled": python_runtime_bundled,
        "optional_python_worker_runtime_required_for_occt": True,
        "supported_offline_native_capabilities": supported_native,
        "supported_bundled_python_capabilities": supported_py,
        "unavailable_without_external_or_bundled_python": unavailable_optional,
        "sbom_path": "SBOM_CycloneDX.json" if bundle_sbom else None,
        "sbom_sha256": sbom_sha256,
        "signature_status": "unsigned",
        "file_count": len(staged_files),
        "files": staged_files,
    }
    manifest_path = target_dir / "package_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return {
        "target_dir": str(target_dir),
        "manifest_path": str(manifest_path),
        "sha256sums_path": str(sums_path),
        "sbom_path": str(target_dir / "SBOM_CycloneDX.json") if bundle_sbom else None,
        "sbom_sha256": sbom_sha256,
        "distribution_kind": manifest["distribution_kind"],
        "target_platform": eff_platform,
        "target_arch": eff_arch,
        "native_binary_bundled": native_binary_bundled,
        "python_venv_bundled": False,
        "python_runtime_bundled": python_runtime_bundled,
        "unavailable_without_external_or_bundled_python": unavailable_optional,
        "file_count": len(staged_files),
    }


def verify_staged_package_integrity(
    package_dir: Path,
    *,
    require_runnable: bool = False,
    expected_platform: str | None = None,
    expected_arch: str | None = None,
    require_python_runtime: bool = False,
    verify_runtime: bool = False,
) -> dict[str, Any]:
    """Strictly verify package_manifest.json, SHA256SUMS.txt parity, paths, binary arch & capabilities."""
    pkg = Path(package_dir).resolve()
    manifest_path = pkg / "package_manifest.json"
    sums_path = pkg / "SHA256SUMS.txt"
    if not manifest_path.is_file() or not sums_path.is_file():
        raise FileNotFoundError("Missing package_manifest.json or SHA256SUMS.txt in staged distribution")

    mismatches: list[str] = []
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (json.JSONDecodeError, UnicodeDecodeError) as exc:
        return {
            "schema_version": "1.0",
            "package_dir": str(pkg),
            "verified_files": 0,
            "total_listed": 0,
            "mismatches": [f"malformed_manifest:{exc}"],
            "integrity_ok": False,
        }
    if not isinstance(manifest, dict):
        return {
            "schema_version": "1.0",
            "package_dir": str(pkg),
            "verified_files": 0,
            "total_listed": 0,
            "mismatches": ["malformed_manifest_not_object"],
            "integrity_ok": False,
        }
    if manifest.get("http_server_required") is not False:
        raise ValueError("Standalone distribution must declare http_server_required=false")

    # Validate required manifest metadata fields & declared platform/arch
    for req_key in ("schema_version", "package_mode", "file_count", "files"):
        if req_key not in manifest:
            mismatches.append(f"missing_manifest_field:{req_key}")
    if expected_platform and manifest.get("target_platform") != expected_platform:
        mismatches.append(f"platform_mismatch:{manifest.get('target_platform')}!={expected_platform}")
    if expected_arch and manifest.get("target_arch") != expected_arch:
        mismatches.append(f"arch_mismatch:{manifest.get('target_arch')}!={expected_arch}")

    files_raw = manifest.get("files")
    if not isinstance(files_raw, list):
        mismatches.append("malformed_manifest_files_not_list")
        files_raw = []
    if manifest.get("file_count") != len(files_raw):
        mismatches.append(f"file_count_mismatch:{manifest.get('file_count')}!={len(files_raw)}")

    # Parse and verify SHA256SUMS.txt completely
    sums_map: dict[str, str] = {}
    for line_no, raw_line in enumerate(sums_path.read_text(encoding="utf-8", errors="replace").splitlines(), start=1):
        if not raw_line.strip():
            continue
        if "  " not in raw_line:
            mismatches.append(f"malformed_checksum_line:{line_no}")
            continue
        digest_str, rel_str = raw_line.split("  ", 1)
        if not _SHA256_RE.fullmatch(digest_str):
            mismatches.append(f"malformed_checksum_digest:{rel_str}")
            continue
        if not _is_safe_rel_posix_path(rel_str):
            mismatches.append(f"unsafe_checksum_path:{rel_str}")
            continue
        if rel_str in sums_map:
            mismatches.append(f"duplicate_checksum_path:{rel_str}")
            continue
        sums_map[rel_str] = digest_str

    manifest_map: dict[str, str] = {}
    verified = 0
    for rec in files_raw:
        if not isinstance(rec, dict) or not isinstance(rec.get("path"), str) or not isinstance(rec.get("sha256"), str):
            mismatches.append("malformed_manifest_file_entry")
            continue
        rel = rec["path"]
        rec_sha = rec["sha256"]
        if not _is_safe_rel_posix_path(rel):
            mismatches.append(f"path_traversal_or_unsafe:{rel}")
            continue
        if not _SHA256_RE.fullmatch(rec_sha):
            mismatches.append(f"malformed_manifest_sha256:{rel}")
            continue
        if rel in manifest_map:
            mismatches.append(f"duplicate_manifest_path:{rel}")
            continue
        manifest_map[rel] = rec_sha

        p = pkg / rel
        if p.is_symlink() or os.path.islink(p):
            mismatches.append(f"symlink_refused:{rel}")
            continue
        try:
            p_res = p.resolve()
            if not str(p_res).startswith(str(pkg)):
                mismatches.append(f"path_escape_outside_root:{rel}")
                continue
        except OSError:
            mismatches.append(f"unresolvable_path:{rel}")
            continue
        if not p.is_file():
            mismatches.append(f"missing:{rel}")
            continue
        if not _assert_no_symlinks(pkg, p):
            mismatches.append(f"symlink_parent_refused:{rel}")
            continue
        if rel not in sums_map:
            mismatches.append(f"missing_checksum_entry:{rel}")
        elif sums_map[rel] != rec_sha:
            mismatches.append(f"manifest_checksum_disagreement:{rel}")
        actual = _file_sha256(p)
        if actual != rec_sha:
            mismatches.append(f"sha256_mismatch:{rel}")
        elif rel in sums_map and sums_map[rel] == actual:
            verified += 1

    for extra_rel in sorted(set(sums_map) - set(manifest_map)):
        mismatches.append(f"extra_unlisted_checksum_entry:{extra_rel}")

    for lic_rel in ("LICENSE", "NOTICE", "NOTICE_STANDALONE.txt"):
        if not (pkg / lic_rel).is_file() or lic_rel not in manifest_map:
            mismatches.append(f"missing_license_or_notice:{lic_rel}")

    if manifest.get("sbom_path") and manifest.get("sbom_path") not in manifest_map:
        mismatches.append(f"sbom_not_in_manifest:{manifest.get('sbom_path')}")

    # Executable, runtime, and capability consistency checks
    exe_rel = manifest.get("native_executable_path")
    has_exe = bool(exe_rel and isinstance(exe_rel, str) and (pkg / exe_rel).is_file())
    if require_runnable and (not manifest.get("native_binary_bundled") or not has_exe):
        mismatches.append("missing_required_native_executable")
    if has_exe:
        b_info = _inspect_binary_arch(pkg / exe_rel)
        if not b_info.get("valid"):
            mismatches.append(f"invalid_native_executable_header:{exe_rel}")
        elif expected_arch and b_info.get("arch") != expected_arch:
            mismatches.append(f"executable_arch_mismatch:{b_info.get('arch')}!={expected_arch}")
        elif manifest.get("target_arch") and b_info.get("arch") != manifest.get("target_arch"):
            mismatches.append(f"manifest_vs_executable_arch_mismatch:{manifest.get('target_arch')}!={b_info.get('arch')}")

    if manifest.get("supported_offline_native_capabilities") and not has_exe:
        mismatches.append("invalid_capability_claim_without_executable")

    interp = _find_bundled_interpreter(pkg)
    if require_python_runtime and interp is None:
        mismatches.append("missing_required_python_runtime")
    if manifest.get("supported_bundled_python_capabilities") and interp is None:
        mismatches.append("invalid_python_capability_claim_without_runtime")

    runtime_report: dict[str, Any] | None = None
    if verify_runtime:
        runtime_report = verify_bundled_runtime_capabilities(pkg)
        if not runtime_report.get("capability_verified"):
            mismatches.append(f"runtime_capability_failed:{runtime_report.get('status')}")

    return {
        "schema_version": "1.0",
        "package_dir": str(pkg),
        "distribution_kind": manifest.get("distribution_kind"),
        "verified_files": verified,
        "total_listed": len(files_raw),
        "mismatches": mismatches,
        "runtime_verification": runtime_report,
        "integrity_ok": len(mismatches) == 0 and verified > 0,
    }


def safe_stage_update_or_rollback(
    staging_source: Path,
    install_dir: Path,
    *,
    simulate_failure: bool = False,
    simulate_corrupt: bool = False,
    simulate_running_lock: bool = False,
    min_free_bytes: int = 32 * 1024 * 1024,
) -> dict[str, Any]:
    """Stage & verify an offline update outside install_dir, swap via backup, and roll back on failure."""
    install_dir = Path(install_dir).resolve()
    install_dir.parent.mkdir(parents=True, exist_ok=True)
    lock_path = install_dir.parent / f".{install_dir.name}.update.lock"
    staging_dir = install_dir.parent / f".{install_dir.name}.staging"
    backup_dir = install_dir.parent / f".{install_dir.name}.backup"

    if lock_path.exists():
        return {
            "status": "rejected_concurrent_update",
            "rolled_back": False,
            "error": f"Concurrent update lock active: {lock_path}",
            "update_semantics": "staged_directory_swap_with_backup_rollback",
            "install_dir": str(install_dir),
        }
    if simulate_running_lock:
        return {
            "status": "rejected_application_running",
            "rolled_back": False,
            "error": "Target application executable is currently running",
            "update_semantics": "staged_directory_swap_with_backup_rollback",
            "install_dir": str(install_dir),
        }

    if shutil.disk_usage(install_dir.parent).free < min_free_bytes:
        return {
            "status": "rejected_insufficient_disk_space",
            "rolled_back": False,
            "error": f"Free disk space below required {min_free_bytes} bytes",
            "update_semantics": "staged_directory_swap_with_backup_rollback",
            "install_dir": str(install_dir),
        }

    lock_path.write_text(f"pid={os.getpid()}\n", encoding="utf-8")
    try:
        for tmp_d in (staging_dir, backup_dir):
            if tmp_d.exists():
                shutil.rmtree(tmp_d)

        # 1. Stage candidate completely in separate directory and verify BEFORE modifying install_dir
        stage_standalone_package(staging_dir, repo_root=staging_source)
        if simulate_corrupt:
            (staging_dir / "NOTICE_STANDALONE.txt").write_text("CORRUPTED_CANDIDATE", encoding="utf-8")
        pre_chk = verify_staged_package_integrity(staging_dir)
        if not pre_chk["integrity_ok"]:
            shutil.rmtree(staging_dir, ignore_errors=True)
            return {
                "status": "rejected_corrupt_candidate",
                "rolled_back": False,
                "error": f"Candidate integrity verification failed: {pre_chk['mismatches']}",
                "update_semantics": "staged_directory_swap_with_backup_rollback",
                "install_dir": str(install_dir),
            }

        # 2. Preserve existing installation into backup before publication swap
        had_existing = install_dir.exists()
        if had_existing:
            shutil.move(str(install_dir), str(backup_dir))
        try:
            if simulate_failure:
                raise OSError("Simulated interrupted install/update failure")
            shutil.move(str(staging_dir), str(install_dir))
            post_chk = verify_staged_package_integrity(install_dir)
            if not post_chk["integrity_ok"]:
                raise OSError(f"Post-publication integrity check failed: {post_chk['mismatches']}")
            if backup_dir.exists():
                shutil.rmtree(backup_dir)
            return {
                "status": "updated",
                "rolled_back": False,
                "verified_files": post_chk["verified_files"],
                "update_semantics": "staged_directory_swap_with_backup_rollback",
                "install_dir": str(install_dir),
            }
        except OSError as exc:
            if install_dir.exists():
                shutil.rmtree(install_dir, ignore_errors=True)
            if had_existing and backup_dir.exists():
                shutil.move(str(backup_dir), str(install_dir))
            shutil.rmtree(staging_dir, ignore_errors=True)
            return {
                "status": "failed_rolled_back",
                "rolled_back": had_existing,
                "error": str(exc),
                "update_semantics": "staged_directory_swap_with_backup_rollback",
                "install_dir": str(install_dir),
            }
    finally:
        if lock_path.exists():
            lock_path.unlink()


def recover_user_project_after_corruption(project_path: Path) -> dict[str, Any]:
    """Recover the last valid user project snapshot after a corrupt project write."""
    from desktop_worker.project_workflow import recover_last_valid_project

    return recover_last_valid_project(project_path, restore_to=project_path)
