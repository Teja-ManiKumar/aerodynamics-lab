"""Comprehensive end-to-end software verification across all CLI exporters, solvers, PDM locks & packaging."""

from __future__ import annotations

import importlib.util
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

from desktop_worker.windows_packaging import verify_staged_package_integrity

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "packages"), str(ROOT / "packages/shared-schemas"), str(ROOT / "apps/api")]

from build_windows_installer import build_release_bundle  # noqa: E402


def _resolve_worker_python() -> str:
    for cand in (
        ROOT / ".local" / "cad-venv" / "Scripts" / "python.exe",
        ROOT / ".local" / "cad-venv" / "bin" / "python",
    ):
        if cand.is_file():
            return str(cand)
    return sys.executable


def _run_cli(cmd: str, payload: dict, tmp_path: Path, stem: str, *, allow_fail: bool = False) -> tuple[int, dict, str]:
    in_path = tmp_path / f"{stem}_in.json"
    out_path = tmp_path / f"{stem}_out.json"
    in_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    env = dict(os.environ)
    env["PYTHONPATH"] = os.pathsep.join(
        [str(ROOT / "packages"), str(ROOT / "packages/shared-schemas"), str(ROOT / "apps/api")]
    )
    proc = subprocess.run(
        [_resolve_worker_python(), str(ROOT / "scripts" / "lab_project.py"), cmd, str(in_path), str(out_path)],
        cwd=str(ROOT),
        env=env,
        capture_output=True,
        text=True,
        timeout=90,
    )
    if not allow_fail:
        assert proc.returncode == 0, f"{cmd} failed (rc={proc.returncode}):\nSTDOUT:{proc.stdout}\nSTDERR:{proc.stderr}"
        assert out_path.is_file() and out_path.stat().st_size > 2
        return proc.returncode, json.loads(out_path.read_text(encoding="utf-8")), proc.stderr
    return proc.returncode, {}, proc.stderr


def _worker_has_cadquery() -> bool:
    py = _resolve_worker_python()
    if py == sys.executable:
        return importlib.util.find_spec("cadquery") is not None
    proc = subprocess.run([py, "-c", "import cadquery"], capture_output=True, text=True, timeout=30)
    return proc.returncode == 0


def test_all_cli_exporters_and_solvers_end_to_end(tmp_path: Path) -> None:
    exp_dir = tmp_path / "exports"
    exp_dir.mkdir(parents=True, exist_ok=True)

    # 0. Fail-closed provenance check: missing density_source MUST refuse cleanly
    rc_bad, _, err_bad = _run_cli(
        "build-custom-part",
        {"part_name": "unproven_part", "sketch_kind": "rounded_plate"},
        tmp_path,
        "part_refused",
        allow_fail=True,
    )
    assert rc_bad != 0 and "density_source" in err_bad

    # 1. CAD, Assembly STEP, EWIS Harness, ECAD-MCAD, Engineering Drawings, Sheet Metal & 5-Axis CAM
    _, part_out, _ = _run_cli(
        "build-custom-part",
        {
            "part_name": "wing_rib_01",
            "sketch_kind": "airfoil_section",
            "width_m": 0.05,
            "length_m": 0.24,
            "thickness_m": 0.015,
            "density_kg_m3": 2700.0,
            "density_source": "ASM_Al6061_T6_datasheet",
            "export_dir": str(exp_dir / "part"),
        },
        tmp_path,
        "part",
    )
    assert isinstance(part_out, dict)

    has_cad = _worker_has_cadquery()
    if has_cad:
        _, asm_out, _ = _run_cli(
            "assembly-step",
            {"wingspan_m": 1.65, "root_chord_m": 0.28, "export_step_path": str(exp_dir / "asm" / "assembly_xcaf.step")},
            tmp_path,
            "asm",
        )
        assert (exp_dir / "asm" / "assembly_xcaf.step").is_file()
        assert asm_out

    _, ewis_out, _ = _run_cli(
        "ewis-harness",
        {
            "nodes": [
                {"id": "BATT", "pos_m": [-0.10, 0.0, 0.02]},
                {"id": "ESC_L", "pos_m": [0.18, 0.35, 0.05]},
            ],
            "wires": [
                {"id": "W1", "from_node": "BATT", "to_node": "ESC_L", "awg": 12, "signal_class": "POWER_HV", "current_a": 28.0}
            ],
            "export_dir": str(exp_dir / "ewis"),
            "export_3d_step": has_cad,
        },
        tmp_path,
        "ewis",
    )
    assert (exp_dir / "ewis" / "ewis_nailboard.svg").is_file()
    assert (exp_dir / "ewis" / "ewis_nailboard.dxf").is_file()
    if has_cad:
        assert (exp_dir / "ewis" / "ewis_bundle.step").is_file()
    assert "<svg" in (exp_dir / "ewis" / "ewis_nailboard.svg").read_text(encoding="utf-8", errors="ignore").lower()
    assert ewis_out

    if has_cad:
        _, ecad_out, _ = _run_cli(
            "ecad-mcad",
            {"board_name": "FlightCtrlV2", "export_dir": str(exp_dir / "ecad")},
            tmp_path,
            "ecad",
        )
        assert ecad_out

        _, dwg_out, _ = _run_cli(
            "drawing-mbd",
            {"wingspan_m": 1.65, "root_chord_m": 0.28, "export_dir": str(exp_dir / "dwg")},
            tmp_path,
            "dwg",
        )
        assert (exp_dir / "dwg" / "engineering_drawing.svg").is_file()
        assert (exp_dir / "dwg" / "engineering_drawing.dxf").is_file()
        assert (exp_dir / "dwg" / "engineering_drawing_mbd_pmi.json").is_file()
        assert dwg_out

    _, comp_out, _ = _run_cli(
        "composites-layup",
        {"Nx_n_m": 45000.0, "export_dir": str(exp_dir / "plies")},
        tmp_path,
        "plies",
    )
    assert (exp_dir / "plies" / "nested_ply_flat_patterns.dxf").is_file()
    assert comp_out["first_ply_reserve_factor"] > 0.0

    cam_path = exp_dir / "spar_5ax.nc"
    _, cam_out, _ = _run_cli(
        "cam-toolpath",
        {"strategy": "five_axis_swarf_ac", "output_path": str(cam_path)},
        tmp_path,
        "cam",
    )
    assert cam_path.is_file()
    gcode = cam_path.read_text(encoding="utf-8", errors="ignore")
    assert "G0" in gcode and ("G1" in gcode or "M30" in gcode)
    assert cam_out

    sheet_dxf = exp_dir / "bracket_flat.dxf"
    _run_cli(
        "sheet-flat-pattern",
        {"k_factor": 0.44, "bend_angle_deg": 90.0, "thickness_m": 0.002, "output_dxf": str(sheet_dxf)},
        tmp_path,
        "sheet",
    )
    assert sheet_dxf.is_file() and sheet_dxf.stat().st_size > 100

    # 2. High-Fidelity CFD, FEA, FSI, Flutter, VLM & Sizing Exporters (OpenFOAM, SU2, Nastran, CalculiX)
    cfd_dir = exp_dir / "cfd_decks"
    _, cfd_out, _ = _run_cli(
        "high-fidelity-cfd",
        {"mach": 0.35, "alpha_deg": 4.0, "export_dir": str(cfd_dir)},
        tmp_path,
        "cfd2d",
    )
    assert cfd_out
    assert any("controlDict" in p.name for p in cfd_dir.rglob("*"))
    assert any(p.suffix == ".cfg" for p in cfd_dir.rglob("*"))

    fea_dir = exp_dir / "fea_decks"
    _run_cli(
        "wingbox-fea",
        {"wingspan_m": 1.8, "root_chord_m": 0.30, "load_factor_g": 4.5, "export_dir": str(fea_dir)},
        tmp_path,
        "wingbox",
    )
    assert any(p.suffix == ".bdf" for p in fea_dir.rglob("*"))
    assert any(p.suffix == ".inp" for p in fea_dir.rglob("*"))

    _run_cli("aero-vlm-trim", {"wingspan_m": 2.1, "airspeed_m_s": 26.0, "mass_kg": 4.0}, tmp_path, "vlm")
    _run_cli("conceptual-sizing", {"wingspan_m": 2.2, "payload_kg": 0.8}, tmp_path, "sizing")
    _run_cli("modal-buckling-flutter", {"wingspan_m": 1.8, "airspeed_m_s": 42.0}, tmp_path, "flutter")
    _run_cli("two-way-fsi", {"wingspan_m": 1.8, "airspeed_m_s": 32.0}, tmp_path, "fsi")
    _run_cli("gnc-trim-lqr", {"wingspan_m": 1.8, "airspeed_m_s": 24.0, "mass_kg": 3.5}, tmp_path, "lqr")
    _run_cli("gnc-tecs-l1-sim", {"wingspan_m": 1.8, "target_airspeed_m_s": 25.0}, tmp_path, "tecs")
    _run_cli("gnc-hil-cosim", {"firmware_kind": "px4", "duration_s": 1.5}, tmp_path, "hil")
    _run_cli("afc-x65-solve", {"airspeed_m_s": 45.0, "afc_slots": 12}, tmp_path, "afc")
    _run_cli("invent-vehicle-sim", {"preset": "x65_flapless_crane", "duration_s": 1.5}, tmp_path, "invent")
    _run_cli("class-a-surface", {"length_m": 1.2, "width_m": 0.44, "export_dir": str(exp_dir / "class_a")}, tmp_path, "class_a")
    _run_cli("viscous-3d-cfd", {"airspeed_m_s": 40.0, "alpha_deg": 4.0, "closure": "RANS_KW_SST"}, tmp_path, "v3d")
    _run_cli("nonlinear-fea", {"mode": "progressive_composite_cdm", "aero_lift_n": 300.0}, tmp_path, "nlfea")


def test_pdm_lock_conflict_and_package_tamper_negative_paths(tmp_path: Path) -> None:
    from desktop_worker.plm_vault import run_plm_vault_action

    vdir = tmp_path / "vault_neg"
    run_plm_vault_action({"action": "inspect", "user": "alice", "mass_kg": 3.0}, vdir)
    run_plm_vault_action({"action": "checkout", "user": "alice"}, vdir)

    # Another engineer checking out an already-locked item MUST fail / reject overwrite
    conflict_raised = False
    try:
        r_conflict = run_plm_vault_action({"action": "checkout", "user": "bob"}, vdir)
        conflict_raised = (r_conflict.get("checked_out_by") == "alice")
    except Exception:
        conflict_raised = True
    assert conflict_raised, "PDM checkout lock must prevent second user from hijacking lock"

    # Offline release packaging + tamper detection check
    stage_dir = tmp_path / "staged_app"
    zip_path = tmp_path / "release.zip"
    bundle = build_release_bundle(stage_dir, zip_path=zip_path)
    expected_native = any(
        (ROOT / "apps" / "native" / "build" / name).is_file()
        for name in ("AerodynamicsLab", "AerodynamicsLab.exe")
    )
    assert bundle["native_exe_included"] is expected_native
    ok_res = verify_staged_package_integrity(stage_dir)
    assert ok_res["integrity_ok"] is True and ok_res["mismatches"] == []

    # Mutate one staged file byte and confirm integrity audit fails cleanly
    target_manifest_file = next(
        p for p in (stage_dir / "packages").rglob("*.py") if p.is_file()
    )
    target_manifest_file.write_bytes(target_manifest_file.read_bytes() + b"\n# tampered\n")
    tamper_res = verify_staged_package_integrity(stage_dir)
    assert tamper_res["integrity_ok"] is False and len(tamper_res["mismatches"]) >= 1
    shutil.rmtree(stage_dir, ignore_errors=True)
