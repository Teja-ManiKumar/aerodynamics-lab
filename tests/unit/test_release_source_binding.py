"""A release label cannot substitute for the source tree or the built executable."""

from hashlib import sha256
import json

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
