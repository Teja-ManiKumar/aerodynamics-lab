"""Red-green hardening & invariant tests for IPC JSON, SVG escaping, vault durability, and error honesty."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
for p in (REPO_ROOT / "packages", REPO_ROOT / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from desktop_worker.io import read_strict_json  # noqa: E402
from desktop_worker.plm_vault import PlmEngineeringVault  # noqa: E402
from physics.bridges.opensource_ecosystem import (  # noqa: E402
    parse_betaflight_blackbox_csv,
    parse_px4_log_csv,
    parse_xfoil_polar,
)


@pytest.mark.parametrize("bad", ['{"x": NaN}', '{"x": Infinity}', '{"x": -Infinity}', '{"x": [1e999]}'])
def test_read_strict_json_rejects_nonfinite_constants(bad: str) -> None:
    with pytest.raises(ValueError, match="non-finite|Non-finite|finite"):
        read_strict_json(bad)


def test_read_strict_json_accepts_valid_object() -> None:
    assert read_strict_json('{"ok": true, "v": 1.5}') == {"ok": True, "v": 1.5}


def test_lab_project_y145_svg_escapes_title_and_label(tmp_path: Path) -> None:
    inp = tmp_path / "in.json"
    out = tmp_path / "out.json"
    svg = tmp_path / "sheet.svg"
    inp.write_text(
        json.dumps(
            {
                "output_svg": str(svg),
                "title": 'A & B "<script>alert(1)</script>',
                "annotations": [{"x": 100, "y": 100, "label": 'D1 & "raw" <tag>'}],
            }
        ),
        encoding="utf-8",
    )
    proc = subprocess.run(
        [sys.executable, str(REPO_ROOT / "scripts" / "lab_project.py"), "export-y145-svg", str(inp), str(out)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, proc.stderr
    content = svg.read_text(encoding="utf-8")
    assert "<script>" not in content
    assert "&lt;script&gt;" in content
    assert "A &amp; B &quot;" in content
    assert "D1 &amp; &quot;raw&quot;" in content


def test_lab_project_python_session_system_exit_not_marked_recoverable(tmp_path: Path) -> None:
    inp = tmp_path / "in.json"
    out = tmp_path / "out.json"
    err = tmp_path / "err.json"
    inp.write_text(json.dumps({"code": "raise SystemExit(7)"}), encoding="utf-8")
    proc = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / "scripts" / "lab_project.py"),
            "run-python-session",
            str(inp),
            str(out),
            "--error-output",
            str(err),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 2
    payload = json.loads(err.read_text(encoding="utf-8"))
    assert payload["recoverable"] is False


def test_lab_project_rejects_nan_in_import_legacy(tmp_path: Path) -> None:
    inp = tmp_path / "legacy.json"
    out = tmp_path / "out.json"
    err = tmp_path / "err.json"
    inp.write_text('{"name": "bad", "mass_kg": NaN}', encoding="utf-8")
    proc = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / "scripts" / "lab_project.py"),
            "import-legacy",
            str(inp),
            str(out),
            "--error-output",
            str(err),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 2
    assert "finite" in err.read_text(encoding="utf-8").lower()


def test_plm_vault_save_fsyncs_and_rejects_nan(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    import os

    synced: list[int] = []
    real_fsync = os.fsync

    def spy_fsync(fd: int) -> None:
        synced.append(fd)
        real_fsync(fd)

    monkeypatch.setattr(os, "fsync", spy_fsync)
    vault = PlmEngineeringVault(tmp_path / "vault")
    assert len(synced) >= 1
    assert vault.db_path.is_file()
    original = vault.db_path.read_bytes()
    vault.db["bad"] = float("nan")
    with pytest.raises(ValueError, match="Out of range float|JSON"):
        vault._save()
    assert vault.db_path.read_bytes() == original


def test_opensource_parsers_include_error_reason_on_failure() -> None:
    polar = parse_xfoil_polar("alpha CL CD\n0.0 0.5 0.0\n")
    assert polar["valid"] is False
    assert isinstance(polar.get("error"), str) and polar["error"]

    px4 = parse_px4_log_csv("bad,csv\n1,nan\n")
    assert px4["valid"] is False
    assert isinstance(px4.get("error"), str) and px4["error"]

    bb = parse_betaflight_blackbox_csv("time,vbatLatest (V)\n0,-1\n1,-2\n")
    assert bb["valid"] is False
    assert isinstance(bb.get("error"), str) and bb["error"]
