"""Tests for Open-Source Bridges (OpenVSP/XFOIL/ArduPilot/PX4/Betaflight/ParaView), GUI worker hooks & Unix packaging."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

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
from package_unix_app import LINUX_APPRUN, stage_linux_appdir, stage_macos_app_bundle  # noqa: E402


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


def test_polar_measurements_and_signed_extrema() -> None:
    rows = [{"alpha_deg": 1, "cl": -.3, "cd": .01, "cm": -.04},
            {"alpha_deg": 2, "cl": -.2, "cd": .01, "cm": -.03}]
    result = parse_xfoil_polar(format_xfoil_polar("Wing", 1500000, .1, rows))
    assert result["valid"] and result["rows"] == rows
    assert result["ld_max"] == -20 and result["reynolds"] == 1500000
    assert result["alpha_at_cl_max_deg"] == 2 and result["alpha_stall_deg"] is None
    assert parse_xfoil_polar("Mach = 0.12 Re = 1.5 e 6 Ncrit = 9\n1 1 .01 .004 0")["reynolds"] == 1500000
    for bad in ("0", "-1", "nan", "inf", "2bad"):
        assert not parse_xfoil_polar("1 1 .01 0 0\n2 1 " + bad + " 0 0")["valid"]


def test_explicit_log_clock_and_unavailable_channels() -> None:
    assert parse_px4_log_csv("timestamp,alt\n1000,1\n1500,2")["duration_s"] == .0005
    assert parse_px4_log_csv("time_s,alt\n125000,1\n145000,3")["duration_s"] == 20000
    log = parse_px4_log_csv("TimeUS,z\n6000,-3\n8000,-5")
    assert log["duration_s"] == .002 and log["max_altitude_m"] is None
    for invalid in ("timestamp,time_s\n1,1\n2,2", "time_s,alt\n1,1\n1,2",
                    "timestamp,alt\n1000,1\n800,2", "time_s,alt\n0,2\n800bad,1"):
        assert not parse_px4_log_csv(invalid)["valid"]
    assert not parse_betaflight_blackbox_csv("nonsense\n1\n2")["valid"]
    bb = parse_betaflight_blackbox_csv("loopIteration,time (us),gyroADC[0]\n1,800,-4\n2,1300,4")
    assert bb["loop_rate_hz"] == 2000 and bb["gyro_rms_dps"] == 4 and bb["vbat_min_v"] is None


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


@pytest.mark.skipif(sys.platform != "linux", reason="Linux AppDir launcher")
@pytest.mark.parametrize("inherited", [None, "", "/opt/existing/lib"])
def test_linux_launcher_uses_bundle_library_directory(tmp_path: Path, inherited: str | None) -> None:
    appdir = tmp_path / "Aerodynamics Lab.AppDir"
    entry = appdir / "AppRun"
    executable = appdir / "usr/bin/AerodynamicsLab"
    executable.parent.mkdir(parents=True)
    entry.write_text(LINUX_APPRUN, encoding="utf-8")
    executable.write_text("#!/bin/sh\nprintf '%s\\n' \"$LD_LIBRARY_PATH\"\n", encoding="utf-8")
    entry.chmod(0o755)
    executable.chmod(0o755)
    env = os.environ.copy()
    env.pop("LD_LIBRARY_PATH", None)
    if inherited is not None:
        env["LD_LIBRARY_PATH"] = inherited
    run = subprocess.run(
        [str(entry)], cwd=tmp_path, env=env, capture_output=True, text=True, check=True, timeout=15,
    )
    expected = str(appdir / "usr/lib")
    if inherited:
        expected = f"{expected}:{inherited}"
    assert run.stdout.strip() == expected


def test_unix_packaging_recipes(tmp_path: Path) -> None:
    lin = stage_linux_appdir(tmp_path / "linux", tar_path=tmp_path / "aerolab-linux.tar.gz")
    assert Path(lin["deb_control"]).is_file()
    assert Path(lin["archive_path"]).is_file()
    assert len(str(lin["archive_sha256"])) == 64

    mac = stage_macos_app_bundle(tmp_path / "macos")
    assert Path(mac["info_plist"]).is_file()
    assert Path(mac["dmg_manifest"]).is_file()
    for resources in (
        tmp_path / "linux/AerodynamicsLab.AppDir/usr/share/aerodynamics-lab",
        tmp_path / "macos/AerodynamicsLab.app/Contents/Resources",
    ):
        catalog = json.loads((resources / "data/community_hub_index.json").read_text(encoding="utf-8"))
        assert catalog["packs"]
        for pack in catalog["packs"]:
            bundle = Path("examples/bundles") / (pack["id"] + ".aerobundle")
            assert (resources / bundle).read_bytes() == (ROOT / bundle).read_bytes()

    request = tmp_path / "worker-input.json"
    request.write_text(json.dumps({"name": "Relocated offline project"}), encoding="utf-8")
    for system, resources in (
        ("linux", Path(lin["appdir"]) / "usr" / "share" / "aerodynamics-lab"),
        ("macos", Path(mac["bundle"]) / "Contents" / "Resources"),
    ):
        result = tmp_path / f"{system}-project.json"
        run = subprocess.run(
            [sys.executable, "-I", "-B", str(resources / "scripts" / "lab_project.py"),
             "create", str(request), str(result)],
            cwd=tmp_path, capture_output=True, text=True, timeout=60,
        )
        assert run.returncode == 0, run.stderr
        assert json.loads(result.read_bytes())["name"] == "Relocated offline project"
        assert (resources / "apps/api/requirements.lock").is_file()
        assert not (resources / "apps/api/app/main.py").exists()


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


def test_paraview_roundtrip_small_times_and_xml_attributes(tmp_path: Path) -> None:
    import xml.etree.ElementTree as ET

    import pytest

    frames = [(1e-8, 'mesh & "α" <1>.vts'), (2e-8, "b.vts")]
    target = tmp_path / "field.pvd"
    xml = export_paraview_pvd(frames, target)
    records = ET.fromstring(xml).findall(".//DataSet")
    assert [(float(r.attrib["timestep"]), r.attrib["file"]) for r in records] == frames
    for bad in [(float("inf"), "a"), (float("nan"), "b"), (0.0, "bad\x01"), (0.0, "")]:
        with pytest.raises(ValueError):
            export_paraview_pvd([bad], target)
        assert target.read_text(encoding="utf-8") == xml
