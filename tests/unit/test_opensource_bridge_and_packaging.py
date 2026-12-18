"""Tests for Open-Source Bridges (OpenVSP/XFOIL/ArduPilot/PX4/Betaflight/ParaView), GUI worker hooks & Unix packaging."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "packages"), str(ROOT / "scripts")]

from physics.bridges.opensource_ecosystem import (  # noqa: E402
    export_openvsp_vsp3,
    export_paraview_pvd,
    format_xfoil_polar,
    parse_ardupilot_param,
    parse_betaflight_blackbox_csv,
    parse_openvsp_vsp3,
    parse_px4_log_csv,
    parse_xfoil_polar,
)
from package_unix_app import stage_linux_appdir, stage_macos_app_bundle  # noqa: E402


def test_openvsp_vsp3_roundtrip() -> None:
    xml_txt = export_openvsp_vsp3(
        {
            "name": "AuditWing",
            "wingspan_m": 2.4,
            "root_chord_m": 0.30,
            "tip_chord_m": 0.15,
            "sweep_deg": 18.0,
            "fuselage_length_m": 1.4,
            "prop_diameter_m": 0.42,
            "prop_blades": 3,
        }
    )
    parsed = parse_openvsp_vsp3(xml_txt)
    assert parsed["valid"] is True
    assert parsed["component_count"] == 3
    assert abs(parsed["wing_span_m"] - 2.4) < 1e-5
    assert abs(parsed["wing_area_m2"] - 0.54) < 1e-4
    assert abs(parsed["prop_diameter_m"] - 0.42) < 1e-5


def test_xfoil_polar_and_flight_logs() -> None:
    pol = format_xfoil_polar(
        "NACA 2412",
        1.5e6,
        0.15,
        [
            {"alpha_deg": -2.0, "cl": 0.02, "cd": 0.0055, "cm": -0.04},
            {"alpha_deg": 4.0, "cl": 0.65, "cd": 0.0072, "cm": -0.05},
            {"alpha_deg": 12.0, "cl": 1.42, "cd": 0.0240, "cm": -0.03},
        ],
    )
    res_pol = parse_xfoil_polar(pol)
    assert res_pol["valid"] is True
    assert res_pol["points"] == 3
    assert abs(res_pol["cl_max"] - 1.42) < 1e-4
    assert abs(res_pol["cd_min"] - 0.0055) < 1e-5
    assert res_pol["ld_max"] > 85.0

    apm = parse_ardupilot_param(
        "# ArduCopter Params\nATC_RAT_RLL_P,0.135\nATC_RAT_RLL_I,0.135\nATC_RAT_RLL_D,0.0036\n"
    )
    assert apm["valid"] is True
    assert abs(apm["roll_rate_pid"]["P"] - 0.135) < 1e-6

    px4 = parse_px4_log_csv("timestamp,alt,vx\n1000000,12.5,4.2\n2500000,18.0,6.5\n")
    assert px4["valid"] is True
    assert abs(px4["duration_s"] - 1.5) < 1e-4
    assert abs(px4["max_altitude_m"] - 18.0) < 1e-4

    bb = parse_betaflight_blackbox_csv(
        '"loopIteration","time (us)","gyroADC[0]","gyroADC[1]","gyroADC[2]","motor[0]","vbatLatest (V)"\n'
        '0,1000,12.0,-4.0,1.0,1250,22.4\n'
        '1,1500,18.0,6.0,-2.0,1480,22.1\n'
    )
    assert bb["valid"] is True
    assert abs(bb["loop_rate_hz"] - 2000.0) < 1e-1
    assert abs(bb["vbat_min_v"] - 22.1) < 1e-2


def test_paraview_pvd_and_worker_cli(tmp_path: Path) -> None:
    pvd_file = tmp_path / "sim_out.pvd"
    pvd_txt = export_paraview_pvd([(0.0, "f0.vtu"), (0.1, "f1.vtu")], pvd_file)
    assert 'type="Collection"' in pvd_txt
    assert pvd_file.is_file()

    in_f = tmp_path / "py_in.json"
    out_f = tmp_path / "py_out.json"
    in_f.write_text(json.dumps({"code": "print('HELLO_AEROLAB', round(units.mpa_to_ksi(100.0), 2))"}), encoding="utf-8")
    proc = subprocess.run(
        [sys.executable, str(ROOT / "scripts" / "lab_project.py"), "run-python-session", str(in_f), str(out_f)],
        cwd=str(ROOT),
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert proc.returncode == 0, proc.stderr
    out_data = json.loads(out_f.read_text(encoding="utf-8"))
    assert out_data["status"] == "OK"
    assert "HELLO_AEROLAB 14.5" in out_data["stdout"]

    svg_in = tmp_path / "svg_in.json"
    svg_out = tmp_path / "svg_out.json"
    svg_dst = tmp_path / "sheet.svg"
    svg_in.write_text(
        json.dumps({"title": "Y14.5 Test", "output_svg": str(svg_dst), "annotations": [{"label": "DATUM A", "x": 200, "y": 200}]}),
        encoding="utf-8",
    )
    proc_svg = subprocess.run(
        [sys.executable, str(ROOT / "scripts" / "lab_project.py"), "export-y145-svg", str(svg_in), str(svg_out)],
        cwd=str(ROOT),
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert proc_svg.returncode == 0, proc_svg.stderr
    assert svg_dst.is_file() and "<svg" in svg_dst.read_text(encoding="utf-8")


def test_unix_packaging_recipes(tmp_path: Path) -> None:
    lin = stage_linux_appdir(tmp_path / "linux", tar_path=tmp_path / "aerolab-linux.tar.gz")
    assert Path(lin["deb_control"]).is_file()
    assert Path(lin["archive_path"]).is_file()
    assert len(str(lin["archive_sha256"])) == 64

    mac = stage_macos_app_bundle(tmp_path / "macos")
    assert Path(mac["info_plist"]).is_file()
    assert Path(mac["dmg_manifest"]).is_file()


def test_offline_session_package_and_per_job_workspace(tmp_path: Path) -> None:
    from desktop_worker.windows_packaging import PACKAGE_TREE_ITEMS

    assert "packages/aerolab" in PACKAGE_TREE_ITEMS
    script = ROOT / "scripts/lab_project.py"
    job = tmp_path / "job Ω"
    job.mkdir()
    outputs = []
    for i, code in enumerate((
        "print(session.workspace_dir)",
        "print(session.workspace_dir)",
        "1 / 0",
        "broken(",
        None,
    )):
        req, result, error, done = (job / f"{name}{i}.json" for name in ("in", "out", "error", "done"))
        req.write_text(json.dumps({"code": code}), encoding="utf-8")
        proc = subprocess.run(
            [sys.executable, str(script), "run-python-session", str(req), str(result),
             "--error-output", str(error), "--completion-output", str(done)],
            cwd=tmp_path, capture_output=True, timeout=60,
        )
        if i < 2:
            assert proc.returncode == 0 and done.is_file() and not error.exists(), proc.stderr
            workspace = Path(json.loads(result.read_text(encoding="utf-8"))["stdout"].strip())
            assert workspace.is_dir() and workspace.parent == job.resolve()
            outputs.append(workspace)
        else:
            assert proc.returncode == 2 and not result.exists() and not done.exists(), proc.stderr
            assert json.loads(error.read_text(encoding="utf-8"))["status"] == "failed"
    assert outputs[0] != outputs[1]
