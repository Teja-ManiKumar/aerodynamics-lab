"""A release label cannot substitute for the source tree or the built executable."""

from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import subprocess

import pytest

from desktop_worker import windows_packaging as packaging


def test_wrong_source_label_refused_before_staging(tmp_path, monkeypatch):
    monkeypatch.setattr(packaging, "_resolve_git_commit", lambda _: "1" * 40)
    target = tmp_path / "candidate"
    with pytest.raises(ValueError, match="source commit"):
        packaging.stage_standalone_package(target, source_commit="2" * 40)
    assert not target.exists()


def test_explicit_binary_cannot_fall_back_to_default_build(tmp_path):
    with pytest.raises(FileNotFoundError):
        packaging.stage_standalone_package(tmp_path / "out", native_executable=tmp_path / "absent.exe")


def test_isolated_staging_cannot_overlap_payload(tmp_path):
    with pytest.raises(ValueError, match="overlaps"):
        packaging.stage_standalone_package(tmp_path / "packages/physics/subdirectory", repo_root=tmp_path)


def test_staging_uses_selected_binary_and_records_hash(tmp_path, monkeypatch):
    monkeypatch.setattr(packaging, "_source_dirty", lambda _: True)
    binary = tmp_path / "AerodynamicsLab.exe"
    binary.write_bytes(b"not a runnable executable")
    stage = tmp_path / "out"
    packaging.stage_standalone_package(stage, native_executable=binary, release_id="probe")
    manifest = json.loads((stage / "package_manifest.json").read_text(encoding="utf-8"))
    assert manifest["release_id"] == "probe"
    assert manifest["source_worktree_dirty"] is True
    assert (stage / binary.name).read_bytes() == binary.read_bytes()
    assert manifest["native_executable_sha256"] == sha256(binary.read_bytes()).hexdigest()
    assert not packaging.verify_staged_package_integrity(stage, require_runnable=True)["integrity_ok"]


def _header_fixture(path):
    # Enough bytes for the architecture parser. Never run this fixture.
    payload = bytearray(256)
    payload[:2] = b"MZ"
    payload[60:64] = (128).to_bytes(4, "little")
    payload[128:134] = b"PE\0\0\x64\x86"
    path.write_bytes(payload)


def test_unselected_build_tree_binary_cannot_claim_release_provenance(tmp_path, monkeypatch):
    repo = tmp_path / "checkout"
    installer = Path("scripts/install_windows_offline.ps1")
    (repo / installer.parent).mkdir(parents=True)
    (repo / installer).write_bytes((packaging.ROOT / installer).read_bytes())
    prior = repo / "apps/native/build/AerodynamicsLab.exe"
    prior.parent.mkdir(parents=True)
    _header_fixture(prior)
    monkeypatch.setattr(packaging, "PACKAGE_TREE_ITEMS", ())
    monkeypatch.setattr(packaging, "_resolve_git_commit", lambda _: "1" * 40)
    stage = tmp_path / "stage"
    packaging.stage_standalone_package(stage, repo_root=repo, bundle_sbom=False)
    manifest = json.loads((stage / "package_manifest.json").read_bytes())
    assert manifest["native_binary_bundled"]
    assert manifest["distribution_kind"] == "unverified_native_stage"
    assert manifest["supported_offline_native_capabilities"] == []
    with pytest.raises(ValueError, match="explicit native executable"):
        packaging.stage_standalone_package(tmp_path / "named", repo_root=repo, release_id="trial")


def test_installer_keeps_shortcut_target_identical_to_selected_binary(tmp_path):
    from scripts.build_windows_installer import build_release_bundle

    selected = tmp_path / "selected.exe"
    _header_fixture(selected)
    stage = tmp_path / "installer"
    result = build_release_bundle(stage, native_executable=selected)
    manifest = json.loads((stage / "package_manifest.json").read_bytes())
    assert result["native_exe_included"]
    assert manifest["native_executable_sha256"] == sha256(selected.read_bytes()).hexdigest()
    assert (stage / "bin/AerodynamicsLab.exe").read_bytes() == selected.read_bytes()
    assert (stage / "AerodynamicsLab.exe").read_bytes() == selected.read_bytes()
    sbom = json.loads((stage / "SBOM_CycloneDX.json").read_bytes())
    for path in ("AerodynamicsLab.exe", "bin/AerodynamicsLab.exe"):
        assert sbom["built_artifact_sha256"][path] == manifest["native_executable_sha256"]
    assert packaging.verify_staged_package_integrity(stage, require_runnable=True)["integrity_ok"]


def test_installer_does_not_archive_a_missing_explicit_binary(tmp_path):
    from scripts.build_windows_installer import build_release_bundle

    output = tmp_path / "bundle.zip"
    with pytest.raises(FileNotFoundError):
        build_release_bundle(tmp_path / "stage", native_executable=tmp_path / "missing.exe", zip_path=output)
    assert not output.exists()


@pytest.mark.skipif(os.name != "nt", reason="Windows package installer")
def test_packaged_installer_preserves_existing_release_and_rejects_damaged_copy(tmp_path):
    from scripts.build_windows_installer import build_release_bundle

    shell = shutil.which("powershell.exe")
    if shell is None:
        pytest.skip("Windows PowerShell unavailable")
    binary = tmp_path / "selected.exe"
    _header_fixture(binary)
    package = tmp_path / "extracted release"
    build_release_bundle(package, native_executable=binary)
    profile = tmp_path / "profile"
    user_state = profile / "AerodynamicsLab"
    user_state.mkdir(parents=True)
    project = user_state / "existing-project.json"
    project.write_bytes(b"saved project")
    environment = dict(os.environ, LOCALAPPDATA=str(profile))

    def install(script, *args):
        return subprocess.run(
            [shell, "-NoProfile", "-NonInteractive", "-File", str(package / script), *args],
            cwd=tmp_path, env=environment, capture_output=True, text=True, timeout=90,
        )

    release_root = profile / "Programs" / "AerodynamicsLab"
    installed = install("Install-AerodynamicsLab.ps1", "-SkipShortcut")
    assert installed.returncode == 0, installed.stderr
    (version,) = release_root.iterdir()
    assert packaging.verify_staged_package_integrity(version, require_runnable=True)["integrity_ok"]
    assert project.read_bytes() == b"saved project"

    # A real open handle on the old binary must leave the installed version alone.
    with (version / "AerodynamicsLab.exe").open("rb") as old_binary:
        duplicate = install("install_windows.ps1")
        assert duplicate.returncode != 0
        assert "Choose a new installation directory" in duplicate.stderr
        assert old_binary.read() == binary.read_bytes()
        side_by_side = tmp_path / "second release Ω"
        parallel = install("install_windows.ps1", "-InstallDir", str(side_by_side))
        assert parallel.returncode == 0, parallel.stderr
    assert packaging.verify_staged_package_integrity(side_by_side, require_runnable=True)["integrity_ok"]

    (package / "NOTICE_STANDALONE.txt").write_bytes(b"altered notice")
    refused = tmp_path / "refused"
    damaged = install("install_windows.ps1", "-InstallDir", str(refused))
    assert damaged.returncode != 0
    assert "Package checksum mismatch: NOTICE_STANDALONE.txt" in damaged.stderr
    assert "Installed Aerodynamics Lab" not in damaged.stdout
    assert not refused.exists()
    assert not list(tmp_path.glob(".aerolab-install-*"))
    assert list(release_root.iterdir()) == [version]
    assert project.read_bytes() == b"saved project"
