import errno
import math
import os
from pathlib import Path

import pytest

from desktop_worker.resources import (GIB, MIB, ResourceBudget, admission, capacity_snapshot,
                                      runtime_failure, workspace_size)


def capacity(total=8 * GIB, available=4 * GIB, disk=8 * GIB):
    return {"total_bytes": total, "available_bytes": available, "disk_free_bytes": disk}


def test_admission_preserves_requested_allowances_and_reserves_headroom():
    request = ResourceBudget()
    result = admission(request, capacity(), wall_limit_s=30)
    assert result["status"] == "admitted"
    assert result["requested"] == request.document()
    assert result["effective"]["memory_bytes"] == GIB
    assert result["effective"]["wall_time_s"] == 30
    assert result["reserve_bytes"] == GIB
    assert result["effective"]["os_hard_memory_cap"] is False
    assert admission(request, capacity(available=GIB))["reasons"] == ["insufficient_memory_headroom"]
    assert admission(request, capacity(disk=128 * MIB))["reasons"] == ["insufficient_workspace_headroom"]
    # Warm engines have already consumed resident memory; only the allowance's growth is new.
    assert admission(request, capacity(available=GIB + 256 * MIB), resident_bytes=800 * MIB)["status"] == "admitted"


@pytest.mark.parametrize("change", [{"memory_bytes": True}, {"workspace_bytes": 0},
    {"wall_time_s": math.nan}, {"wall_time_s": math.inf}, {"wall_time_s": True},
    {"execution": "remote"}, {"contract_version": "unknown"}])
def test_invalid_or_unsupported_budget_is_refused(change):
    with pytest.raises((ValueError, TypeError)):
        ResourceBudget.from_dict({**ResourceBudget().document(), **change})


def test_runtime_budget_and_pressure_failures_are_explicit():
    request = ResourceBudget()
    assert runtime_failure(request, capacity(), GIB + 1, 0) == "memory_budget_exceeded"
    assert runtime_failure(request, capacity(), 0, 256 * MIB + 1) == "workspace_budget_exceeded"
    assert runtime_failure(request, capacity(available=512 * MIB), 0, 0) == "memory_headroom_exhausted"
    assert runtime_failure(request, capacity(disk=32 * MIB), 0, 0) == "workspace_headroom_exhausted"


def test_real_capacity_and_controlled_workspace_observation(tmp_path):
    observed = capacity_snapshot(tmp_path)
    assert observed["total_bytes"] >= observed["available_bytes"] > 0
    assert observed["disk_free_bytes"] > 0
    (tmp_path / "bytes.bin").write_bytes(b"abc")
    assert workspace_size(tmp_path) == 3


def test_workspace_scan_keeps_counting_when_cad_scratch_disappears(tmp_path, monkeypatch):
    session = tmp_path / "session"
    temporary_solid = session / "scratch" / "lab-solid-fixture"
    temporary_solid.mkdir(parents=True)
    (temporary_solid / "solid.step").write_bytes(b"temporary")
    (session / "record.json").write_bytes(b"abc")
    committed = session / "committed"
    committed.mkdir()
    (committed / "asset.step").write_bytes(b"12345")

    real_scandir = os.scandir
    removed_paths = []

    def scandir_during_cleanup(path):
        if Path(path) == temporary_solid:
            # Simulate removal after enumeration, before opening the directory.
            # Renaming a real directory here is susceptible to Windows file locks.
            removed_paths.append(Path(path))
            raise FileNotFoundError(errno.ENOENT, "CAD scratch removed", path)
        return real_scandir(path)

    monkeypatch.setattr(os, "scandir", scandir_during_cleanup)

    assert workspace_size(session) == 8
    assert removed_paths == [temporary_solid]


def test_workspace_scan_refuses_missing_root(tmp_path):
    with pytest.raises(FileNotFoundError):
        workspace_size(tmp_path / "missing-session")


def test_workspace_scan_refuses_unreadable_child(tmp_path, monkeypatch):
    inaccessible = tmp_path / "inaccessible"
    inaccessible.mkdir()
    real_scandir = os.scandir

    def scandir_with_denied_child(path):
        if Path(path) == inaccessible:
            raise PermissionError("inaccessible fixture directory")
        return real_scandir(path)

    monkeypatch.setattr(os, "scandir", scandir_with_denied_child)
    with pytest.raises(PermissionError, match="inaccessible fixture directory"):
        workspace_size(tmp_path)


def test_16gb_host_uses_available_memory_and_still_refuses_low_headroom():
    """Standby pages are usable; free-only memory is not the admission metric."""
    request = ResourceBudget()
    plentiful = {**capacity(total=16 * GIB, available=4 * GIB), "free_zero_bytes": 16 * MIB}
    assert admission(request, plentiful)["status"] == "admitted"
    scarce = {**plentiful, "available_bytes": 2 * GIB}
    decision = admission(request, scarce)
    assert decision["status"] == "refused"
    assert decision["reasons"] == ["insufficient_memory_headroom"]
    assert decision["reserve_bytes"] == 2 * GIB
    assert decision["requested"] == request.document()
    assert runtime_failure(request, scarce, GIB + 1, 0) == "memory_budget_exceeded"
