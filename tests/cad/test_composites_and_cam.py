"""Verification suite for Section 3: CLT Composites, Hashin/Tsai-Wu, Sandwich, Draping DXF, DFM & 3/5-Axis CAM."""

from __future__ import annotations

import json
import math
import re
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "packages"))

from geometry.cam_manufacturing import (
    analyze_dfm_manufacturability,
    evaluate_machining_physics,
    generate_cam_toolpath_and_gcode,
)
from geometry.composites_layup import (
    compute_ply_draping_and_flat_patterns,
    evaluate_composite_laminate,
)


@pytest.mark.parametrize("angle", [0.0, 27.0, 45.0, -45.0, 90.0])
def test_clt_single_ply_off_axis_moduli_match_rotated_compliance(angle: float) -> None:
    # Nominal catalog inputs. For a uniform single ply, A=tQbar and
    # D=t**3 Qbar/12. Evaluate the plane-stress engineering compliance
    # under rotated uniaxial stress and pure engineering shear.
    e1, e2, g12, nu12 = 135e9, 9.2e9, 5.1e9, 0.30
    t = 0.00015
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    mixed = c**2 * s**2
    s11, s22, s12, s66 = 1/e1, 1/e2, -nu12/e1, 1/g12
    ex = 1 / (s11*c**4 + s22*s**4 + (2*s12 + s66)*mixed)
    gxy = 1 / (4*(s11 + s22 - 2*s12)*mixed + s66*(c**2 - s**2)**2)
    q11, q22, q12 = (v / (1 - nu12**2 * e2/e1) for v in (e1, e2, nu12*e2))
    q_global_xx = q11*c**4 + q22*s**4 + 2*(q12 + 2*g12)*mixed

    result = evaluate_composite_laminate({
        "plies": [{"material": "T700_EPOXY_UD", "angle_deg": angle}],
        "delta_temp_c": -120.0,
    })
    assert result["Ex_gpa"] == pytest.approx(ex * 1e-9, abs=0.005, rel=0)
    assert result["Gxy_gpa"] == pytest.approx(gxy * 1e-9, abs=0.005, rel=0)
    assert result["A11_n_m"] == pytest.approx(q_global_xx * t, abs=0.05, rel=0)
    assert result["D11_nm"] == pytest.approx(q_global_xx * t**3 / 12, abs=0.0005, rel=0)
    assert result["cure_warp_kappa_1_m"] == [0.0, 0.0, 0.0]


@pytest.mark.parametrize(
    ("transverse_stress_mpa", "strength_mpa", "passes"),
    [(40.0, 62.0, True), (-170.0, 240.0, False), (-230.0, 240.0, False)],
)
def test_clt_uniaxial_transverse_reserve_is_exact_on_the_load_ray(
    transverse_stress_mpa: float, strength_mpa: float, passes: bool
) -> None:
    result = evaluate_composite_laminate({
        "plies": [{"material": "T700_EPOXY_UD", "angle_deg": 0.0}],
        "Ny_n_m": (transverse_stress_mpa * 1e6) * 0.00015,
        "delta_temp_c": 0.0,
    })
    # At a uniaxial tensile or compressive material strength the active
    # criteria reach unity. Reserve is the positive load multiplier to it.
    reserve = strength_mpa / abs(transverse_stress_mpa)
    assert result["first_ply_reserve_factor"] == pytest.approx(reserve, abs=0.0005, rel=0)
    assert result["laminate_safe"] is passes


def test_clt_quasi_isotropic_unsymmetric_warp_and_sandwich_core() -> None:
    # 1. Symmetric quasi-isotropic [0/45/-45/90]s CFRP under axial load
    res = evaluate_composite_laminate({"Nx_n_m": 120000.0, "Mx_nm_m": 12.0})
    assert res["layup_rules"]["symmetric"] is True
    assert res["layup_rules"]["balanced_pm45"] is True
    assert res["layup_rules"]["grouping_ok_le4"] is True
    assert res["coupling_norm_B"] < 1e-3
    assert 45.0 < res["Ex_gpa"] < 65.0
    assert abs(res["Ex_gpa"] - res["Ey_gpa"]) < 2.0
    assert res["first_ply_reserve_factor"] > 1.5
    assert res["laminate_safe"] is True

    # 2. Unsymmetric [0/0/90/90] laminate develops non-zero [B] & cure cool-down curvature
    unsym = evaluate_composite_laminate({
        "plies": [
            {"material": "T700_EPOXY_UD", "angle_deg": 0.0},
            {"material": "T700_EPOXY_UD", "angle_deg": 0.0},
            {"material": "T700_EPOXY_UD", "angle_deg": 90.0},
            {"material": "T700_EPOXY_UD", "angle_deg": 90.0},
        ],
        "delta_temp_c": -155.0,
    })
    assert unsym["layup_rules"]["symmetric"] is False
    assert unsym["coupling_norm_B"] > 100.0
    assert abs(unsym["cure_warp_kappa_1_m"][0]) > 0.1

    # 3. Overloaded thin laminate triggers Tsai-Wu / Hashin failure
    overloaded = evaluate_composite_laminate({"Nx_n_m": 1.6e6})
    assert overloaded["max_tsai_wu_fi"] > 1.0 or overloaded["max_hashin_fi"] > 1.0
    assert overloaded["first_ply_reserve_factor"] < 1.0
    assert overloaded["laminate_safe"] is False

    # 4. Nomex Honeycomb Sandwich Panel: high D11 bending stiffness + core shear / wrinkling check
    sandwich = evaluate_composite_laminate({
        "plies": [
            {"material": "T700_EPOXY_UD", "angle_deg": 0.0},
            {"material": "T700_EPOXY_UD", "angle_deg": 90.0},
            {"material": "NOMEX_HRH10_CORE", "angle_deg": 0.0, "thickness_mm": 6.0},
            {"material": "T700_EPOXY_UD", "angle_deg": 90.0},
            {"material": "T700_EPOXY_UD", "angle_deg": 0.0},
        ],
        "Nx_n_m": 40000.0,
        "Vx_n_m": 3200.0,
    })
    assert sandwich["D11_nm"] > res["D11_nm"] * 10.0
    assert sandwich["core_shear_fos"] > 1.5
    assert sandwich["facesheet_wrinkling_fos"] > 1.5


def test_fiber_draping_wrinkle_check_and_nested_ply_dxf(tmp_path: Path) -> None:
    ezdxf = pytest.importorskip("ezdxf")

    ok_drape = compute_ply_draping_and_flat_patterns({
        "material": "T300_3K_TWILL",
        "span_m": 0.70,
        "chord_m": 0.25,
        "max_camber_m": 0.015,
        "ply_angles_deg": [0.0, 45.0, -45.0, 90.0],
    }, out_dir=tmp_path / "ply_kit")
    assert ok_drape["wrinkle_risk"] is False
    assert Path(ok_drape["nested_dxf_path"]).exists()
    doc = ezdxf.readfile(ok_drape["nested_dxf_path"])
    layer_names = {ly.dxf.name for ly in doc.layers}
    assert {"PLY_01_0DEG", "PLY_02_45DEG", "PLY_03_-45DEG", "PLY_04_90DEG"}.issubset(layer_names)

    severe_drape = compute_ply_draping_and_flat_patterns({
        "material": "T700_EPOXY_UD",
        "span_m": 0.14,
        "chord_m": 0.14,
        "max_camber_m": 0.060,
    })
    assert severe_drape["wrinkle_risk"] is True
    assert severe_drape["max_drape_shear_deg"] > severe_drape["locking_angle_deg"]


def test_dfm_audit_machining_physics_and_3_5_axis_cam(tmp_path: Path) -> None:
    # 1. DFM rules catch corner trap, deep pocket L/D, thin wall, low draft & steep overhang
    dfm_good = analyze_dfm_manufacturability({
        "tool_diameter_mm": 6.0, "min_internal_radius_mm": 3.5, "pocket_depth_mm": 12.0,
        "min_wall_thickness_mm": 2.0, "mold_draft_deg": 2.0, "additive_overhang_deg": 30.0,
    })
    assert dfm_good["dfm_passed"] is True

    dfm_bad = analyze_dfm_manufacturability({
        "tool_diameter_mm": 8.0, "min_internal_radius_mm": 2.0, "pocket_depth_mm": 40.0,
        "min_wall_thickness_mm": 0.8, "mold_draft_deg": 0.2, "additive_overhang_deg": 60.0,
    })
    assert dfm_bad["dfm_passed"] is False
    assert dfm_bad["finding_count"] == 5

    # 2. Cutting physics: Titanium requires much higher cutting force at given chip load than Al 6061
    al = evaluate_machining_physics({"stock_material": "AL_6061_T6", "tool_diameter_mm": 6.0})
    ti = evaluate_machining_physics({"stock_material": "TI_6AL_4V", "tool_diameter_mm": 6.0})
    assert al["mrr_cm3_min"] > 0.0 and al["tool_deflection_um"] > 0.0
    assert ti["spindle_rpm"] < al["spindle_rpm"]

    # 3. 3-axis adaptive helical + peck drill vs G41 contour vs 5-axis swarf + clamp collision check
    nc_adapt = tmp_path / "adapt.nc"
    g_adapt = generate_cam_toolpath_and_gcode({
        "part_name": "SparPocket",
        "strategy": "adaptive_pocket_3axis",
        "chord_mm": 120.0,
        "span_mm": 70.0,
        "cut_depth_mm": 6.0,
        "holes": [{"x_mm": 15.0, "y_mm": 15.0, "depth_mm": 8.0}],
    }, output_path=nc_adapt)
    txt_a = nc_adapt.read_text(encoding="utf-8")
    assert "G02" in txt_a and "Helical Ramp Entry" in txt_a and "G83" in txt_a
    assert g_adapt["collision_free"] is True

    nc_g41 = tmp_path / "contour.nc"
    generate_cam_toolpath_and_gcode({"strategy": "contour_2_5d_g41", "chord_mm": 80.0, "span_mm": 50.0}, output_path=nc_g41)
    assert "G41 D01" in nc_g41.read_text(encoding="utf-8")

    nc_5ax = tmp_path / "swarf_5ax.nc"
    g_5ax = generate_cam_toolpath_and_gcode({
        "strategy": "five_axis_swarf_ac",
        "fixture_clamps": [{"x_mm": 60.0, "y_mm": 35.0, "radius_mm": 18.0, "height_mm": 15.0}],
    }, output_path=nc_5ax)
    assert g_5ax["collision_free"] is False
    assert g_5ax["export_status"] == "REFUSED_CLAMP_CONFLICT"
    assert not nc_5ax.exists() and g_5ax["output_path"] is None
    # Exercise file generation separately with no reported clamp conflict.
    example = generate_cam_toolpath_and_gcode({"strategy": "five_axis_swarf_ac"}, output_path=nc_5ax)
    assert example["machine_clearance_verified"] is False
    txt_5 = nc_5ax.read_text(encoding="utf-8")
    assert g_5ax["axis_mode"] == "5-Axis (X,Y,Z,A,C)"
    assert "G43.4" in txt_5 and " A" in txt_5 and " C" in txt_5
    assert "SIMULATION EXAMPLE ONLY" in txt_5

    # Counterexample regression: G83 peck drilling straight into a fixture clamp must flag collision
    g_drill_hit = generate_cam_toolpath_and_gcode({
        "strategy": "contour_2_5d_g41",
        "chord_mm": 120.0,
        "span_mm": 80.0,
        "holes": [{"x_mm": 70.0, "y_mm": 45.0, "depth_mm": 10.0}],
        "fixture_clamps": [{"x_mm": 70.0, "y_mm": 45.0, "radius_mm": 12.0, "height_mm": 15.0}],
    })
    assert g_drill_hit["collision_free"] is False
    assert len(g_drill_hit["collision_alerts"]) >= 1


def test_cli_composites_and_cam_roundtrip(tmp_path: Path) -> None:
    clt_in = tmp_path / "clt_in.json"
    clt_out = tmp_path / "clt_out.json"
    clt_in.write_text(json.dumps({"Nx_n_m": 60000.0, "export_dir": str(tmp_path / "plys")}), encoding="utf-8")
    p1 = subprocess.run([sys.executable, str(ROOT / "scripts/lab_project.py"), "composites-layup", str(clt_in), str(clt_out)], capture_output=True, text=True)
    assert p1.returncode == 0, p1.stderr
    c_res = json.loads(clt_out.read_text(encoding="utf-8"))
    assert c_res["laminate_safe"] is True and Path(c_res["draping"]["nested_dxf_path"]).exists()

    cam_in = tmp_path / "cam_in.json"
    cam_out = tmp_path / "cam_out.json"
    cam_in.write_text(json.dumps({"strategy": "five_axis_swarf_ac", "output_path": str(tmp_path / "cli_5ax.nc")}), encoding="utf-8")
    p2 = subprocess.run([sys.executable, str(ROOT / "scripts/lab_project.py"), "cam-toolpath", str(cam_in), str(cam_out)], capture_output=True, text=True)
    assert p2.returncode == 0, p2.stderr
    m_res = json.loads(cam_out.read_text(encoding="utf-8"))
    assert m_res["axis_mode"] == "5-Axis (X,Y,Z,A,C)" and Path(m_res["output_path"]).exists()


@pytest.mark.parametrize("span,chord", [(70.0, 120.0), (120.0, 70.0)])
def test_cam_rectangular_example_extent_and_engagement(tmp_path: Path, span: float, chord: float) -> None:
    nc = tmp_path / "check.nc"
    output = generate_cam_toolpath_and_gcode({
        "part_name": "Example (A)", "chord_mm": chord, "span_mm": span,
        "tool_diameter_mm": 6.0, "spindle_rpm": 12000, "flutes": 3, "chipload_mm": 0.06,
    }, output_path=nc)
    text = nc.read_text(encoding="utf-8")
    assert "Example [A]" in text
    points = [(float(x), float(y)) for x, y in re.findall(r"^G01 X([0-9.-]+) Y([0-9.-]+)", text, re.M)]
    for axis, size in enumerate((chord, span)):
        extent = [point[axis] for point in points]
        assert (min(extent), max(extent)) == (3.0, size - 3.0)
    # 2 mm axial by 2.1 mm radial, 2160 mm/min. mm^3 to cm^3.
    assert output["machining_physics"]["mrr_cm3_min"] == 9.07
    assert not output["machine_clearance_verified"]


@pytest.mark.parametrize("invalid", [
    {"strategy": "unknown"}, {"part_name": "A\nB"}, {"cut_depth_mm": -1.0},
    {"safe_z_mm": float("nan")}, {"chord_mm": 1e15}, {"stepover_mm": 0},
    {"fixture_clamps": [{"x_mm": 0, "y_mm": 0, "radius_mm": -1}]},
])
def test_cam_preview_rejects_invalid_input_before_export(tmp_path: Path, invalid: dict) -> None:
    target = tmp_path / "example.nc"
    target.write_bytes(b"prior")
    with pytest.raises(ValueError):
        generate_cam_toolpath_and_gcode(invalid, output_path=target)
    assert target.read_bytes() == b"prior"


def test_cam_worker_refuses_clamp_conflict_and_preserves_prior_file(tmp_path: Path) -> None:
    target = tmp_path / "existing.nc"
    target.write_bytes(b"prior")
    request, response = tmp_path / "in.json", tmp_path / "out.json"
    request.write_text(json.dumps({"strategy": "five_axis_swarf_ac", "output_path": str(target),
                                   "fixture_clamps": [{"x_mm": 60, "y_mm": 35, "radius_mm": 18}]}))
    proc = subprocess.run([sys.executable, str(ROOT / "scripts/lab_project.py"), "cam-toolpath", str(request), str(response)],
                          text=True, capture_output=True)
    assert proc.returncode == 2 and "refused" in proc.stderr
    assert json.loads(response.read_text())["export_status"] == "REFUSED_CLAMP_CONFLICT"
    assert target.read_bytes() == b"prior"
