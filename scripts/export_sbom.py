"""Generate deterministic CycloneDX-style SBOM & license inventory from pinned lockfiles (P0D-025)."""

from __future__ import annotations

import argparse
from hashlib import sha256
import json
from pathlib import Path
import re
from typing import Any

ROOT = Path(__file__).resolve().parents[1]


def _parse_pip_lock(lock_path: Path, group: str, *, include_markers: bool = False) -> list[dict[str, Any]]:
    components = []
    if not lock_path.is_file():
        return components
    pattern = re.compile(r"^([A-Za-z0-9_.-]+)==([A-Za-z0-9_.+-]+)")
    for raw_line in lock_path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#") or line.startswith("-"):
            continue
        m = pattern.match(line)
        if m:
            component = {"name": m.group(1), "version": m.group(2), "ecosystem": "pypi", "lock_group": group}
            if include_markers and ";" in line:
                component["marker"] = line.split(";", 1)[1].rstrip("\\").strip()
            components.append(component)
    return components


def _parse_npm_lock(lock_path: Path) -> list[dict[str, Any]]:
    components = []
    if not lock_path.is_file():
        return components
    data = json.loads(lock_path.read_text(encoding="utf-8"))
    packages = data.get("packages") or {}
    for pkg_path, info in sorted(packages.items()):
        if not pkg_path or not isinstance(info, dict):
            continue
        name = pkg_path.split("node_modules/")[-1]
        version = info.get("version")
        if version:
            components.append(
                {
                    "name": name,
                    "version": str(version),
                    "ecosystem": "npm",
                    "license": info.get("license", "UNKNOWN"),
                    "dev": bool(info.get("dev", False)),
                }
            )
    return components


def _scan_bundled_python_site_packages(package_dir: Path, resources: Path) -> tuple[list[dict[str, Any]], list[str]]:
    """Inspect actual installed distributions and compiled extensions inside bundled python_runtime."""
    dists: list[dict[str, Any]] = []
    exts: list[str] = []
    rt_dir = resources / "python_runtime"
    if not rt_dir.is_dir():
        return dists, exts
    for dist_info in sorted(rt_dir.rglob("*.dist-info")):
        meta_path = dist_info / "METADATA"
        if not meta_path.is_file():
            continue
        name = ""
        version = ""
        license_id = "UNKNOWN"
        for line in meta_path.read_text(encoding="utf-8", errors="replace").splitlines():
            if line == "":
                break
            k, sep, v = line.partition(":")
            if not sep:
                continue
            key_l = k.strip().lower()
            val = v.strip()
            if key_l == "name" and not name:
                name = val
            elif key_l == "version" and not version:
                version = val
            elif key_l == "license" and val and val.upper() != "UNKNOWN":
                license_id = val
            elif key_l == "license-expression" and val:
                license_id = val
        if name:
            dists.append(
                {
                    "name": name,
                    "version": version or "UNKNOWN",
                    "ecosystem": "pypi-bundled",
                    "metadata_path": meta_path.relative_to(package_dir).as_posix(),
                    "direct_install": dist_info.parent.name.lower() in {"site-packages", "dist-packages"},
                    "license": license_id,
                    "lock_group": "bundled_python_runtime",
                }
            )
    for item in sorted(rt_dir.rglob("*")):
        if _is_library(item) and item.is_file():
            exts.append(item.relative_to(package_dir).as_posix())
    return dists, exts


def _is_library(path: Path) -> bool:
    return path.suffix.lower() in (".pyd", ".so", ".dll", ".dylib") or ".so." in path.name.lower()


def _worker_target(package_dir: Path, resources: Path) -> dict[str, str]:
    """Resolve the selectors used in the universal CAD lock from the staged runtime."""
    runtime = resources / "python_runtime"
    platform = "win32"
    if resources != package_dir:
        platform = "darwin" if resources.name == "Resources" else "linux"
    versions = set()
    for path in runtime.glob("lib/python[0-9]*"):
        if path.is_dir() and re.fullmatch(r"python\d+\.\d+", path.name):
            versions.add(path.name.removeprefix("python"))
    for path in runtime.glob("python3*.dll"):
        match = re.fullmatch(r"python3(\d+)\.dll", path.name, flags=re.I)
        if match:
            versions.add(f"3.{match[1]}")
    target = {"sys_platform": platform, "platform_python_implementation": "CPython"}
    if len(versions) == 1:
        target["python_version"] = versions.pop()
        # The CAD lock uses minor-version boundaries. Compare at the lower
        # boundary without taking the build host's patch version.
        target["python_full_version"] = target["python_version"] + ".0"
    return target


def build_sbom(repo_root: Path = ROOT, *, package_dir: Path | None = None) -> dict[str, Any]:
    api_deps = _parse_pip_lock(repo_root / "apps/api/requirements.lock", "backend_api_worker")
    cad_deps = _parse_pip_lock(
        repo_root / "apps/desktop/requirements-cad.lock", "cad_worker", include_markers=package_dir is not None
    )
    web_deps = _parse_npm_lock(repo_root / "apps/web/package-lock.json")

    native_deps = [
        {"name": "glfw", "version": "3.4", "ecosystem": "c_cpp", "license": "Zlib", "lock_group": "native_workbench"},
        {"name": "dear-imgui", "version": "1.91-docking", "ecosystem": "c_cpp", "license": "MIT", "lock_group": "native_workbench"},
        {"name": "openmp", "version": "4.5", "ecosystem": "c_cpp", "license": "CompilerRuntime", "lock_group": "native_workbench"},
        {"name": "occt-cadquery", "version": "7.9.3", "ecosystem": "c++/python-cad", "license": "LGPL-2.1", "lock_group": "cad_worker"},
    ]

    artifacts_sha256: dict[str, str] = {}
    bundled_runtime_dlls: list[str] = []
    if package_dir is not None:
        resources = package_dir
        # The Windows installer shortcuts launch the copy under bin/.
        binary_dirs = [package_dir, package_dir / "bin"]
        if (package_dir / "usr/share/aerodynamics-lab").is_dir():
            resources = package_dir / "usr/share/aerodynamics-lab"
            binary_dirs = [package_dir / "usr/bin", package_dir / "usr/lib"]
        elif (package_dir / "Contents/Resources").is_dir():
            resources = package_dir / "Contents/Resources"
            binary_dirs = [package_dir / "Contents/MacOS", package_dir / "Contents/Frameworks"]
        for directory in binary_dirs:
            if not directory.is_dir():
                continue
            for cand in sorted(directory.iterdir()):
                is_library = _is_library(cand)
                if not is_library and cand.name not in ("AerodynamicsLab.exe", "AerodynamicsLab"):
                    continue
                if not cand.is_file():
                    continue
                rel = cand.relative_to(package_dir).as_posix()
                artifacts_sha256[rel] = sha256(cand.read_bytes()).hexdigest()
                if is_library:
                    bundled_runtime_dlls.append(rel)
        bundled_py_dists, bundled_extensions = _scan_bundled_python_site_packages(package_dir, resources)
        notices = [
            file.relative_to(package_dir).as_posix()
            for name in ("LICENSE", "NOTICE", "NOTICE_STANDALONE.txt", "apps/desktop/bin/godot-cpp-LICENSE.txt")
            if (file := resources / name).is_file()
        ]
    else:
        resources = repo_root
        bundled_py_dists, bundled_extensions = [], []
        notices = ["LICENSE"]
        if (repo_root / "NOTICE").is_file():
            notices.append("NOTICE")
        if (repo_root / "apps/desktop/bin/godot-cpp-LICENSE.txt").is_file():
            notices.append("apps/desktop/bin/godot-cpp-LICENSE.txt")
        exe_p = repo_root / "apps" / "native" / "build" / "AerodynamicsLab.exe"
        lib_p = repo_root / "apps" / "native" / "build" / "engineering_core_build" / "liblab_core.a"
        for bin_p in (exe_p, lib_p):
            if bin_p.is_file():
                artifacts_sha256[bin_p.relative_to(repo_root).as_posix()] = sha256(bin_p.read_bytes()).hexdigest()

    license_file = resources / "LICENSE"
    applicable = cad_deps
    unresolved = []
    if package_dir is not None:
        from packaging.markers import Marker

        target = _worker_target(package_dir, resources)
        applicable = []
        for dep in cad_deps:
            marker = dep.get("marker")
            if marker and "python_version" not in target and re.search(r"\bpython_(full_)?version\b", marker):
                unresolved.append(dep["name"])
                continue
            if not marker or Marker(marker).evaluate(environment=target):
                applicable.append(dep)
    lock_versions = {re.sub(r"[-_.]+", "-", d["name"].lower()): d["version"] for d in applicable}
    # Keep vendored components in the inventory. Only direct installations can
    # satisfy the worker lock. A nested setuptools copy must never shadow it.
    direct = [d for d in bundled_py_dists if d["direct_install"]]
    bundled_versions = {
        (re.sub(r"[-_.]+", "-", d["name"].lower()), d["version"]) for d in direct
    }
    bundled_names = {name for name, _ in bundled_versions}
    declared_only = sorted(lock_versions.keys() - bundled_names)
    extra_bundled = sorted(bundled_names - lock_versions.keys())
    version_differences = [
        {"name": name, "locked": lock_versions[name], "bundled": version}
        for name, version in sorted(bundled_versions)
        if name in lock_versions and lock_versions[name] != version
    ]

    all_components = native_deps + api_deps + cad_deps + web_deps + bundled_py_dists
    doc = {
        "bomFormat": "CycloneDX-Subset",
        "inventory_format_note": "Custom CycloneDX-style JSON inventory reconciled against lockfiles and staged bundle; not externally CycloneDX-schema-certified.",
        "license_policy": "Preserve UNKNOWN until verified; never invent SPDX license identifiers.",
        "specVersion": "1.5",
        "spdxVersion": "SPDX-2.3",
        "project": "Aerodynamics Lab",
        "copyright": "Copyright 2026 Teja-ManiKumar",
        "project_license": "Elastic-2.0",
        "license_sha256": sha256(license_file.read_bytes()).hexdigest() if license_file.is_file() else None,
        "notice_files": notices,
        "built_artifact_sha256": artifacts_sha256,
        "bundled_runtime_dlls": bundled_runtime_dlls,
        "bundled_compiled_extensions_count": len(bundled_extensions),
        "bundled_compiled_extensions_sample": bundled_extensions[:40],
        "reconciliation": {
            "package_inspected": package_dir is not None,
            "bundled_python_distributions_count": len(bundled_py_dists),
            **({
                "direct_python_distributions_count": len(direct),
                "unresolved_cad_lock_selectors": sorted(set(unresolved)),
            } if package_dir is not None else {}),
            "declared_cad_lock_missing_from_bundle": declared_only,
            "bundled_not_in_cad_lock": extra_bundled,
            "bundled_cad_version_differences": version_differences,
            "build_and_web_only_groups": ["backend_api_worker", "npm"],
        },
        "counts": {
            "total": len(all_components),
            "c_cpp_native": len(native_deps),
            "pypi_backend": len(api_deps),
            "pypi_cad": len(cad_deps),
            "npm_web": len(web_deps),
            "pypi_bundled_runtime": len(bundled_py_dists),
            "cpp_native": 4,
        },
        "components": all_components,
    }
    doc["sbom_sha256"] = sha256(json.dumps(doc, sort_keys=True, separators=(",", ":")).encode("utf-8")).hexdigest()
    return doc


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="Optional JSON output path")
    args = parser.parse_args()
    sbom = build_sbom(ROOT)
    text = json.dumps(sbom, indent=2) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding="utf-8")
    else:
        print(json.dumps(sbom["counts"], indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
