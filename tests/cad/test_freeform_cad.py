"""Tests for 2D constraint sketch solver & Open CASCADE freeform B-rep operations."""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys

import pytest

from geometry.freeform_cad import (
    FreeformFeatureBuildError,
    build_freeform_cad_model,
    normalize_workplane,
    solve_freeform_sketch,
)

ROOT = Path(__file__).resolve().parents[2]


def test_2d_constraint_solver_converges_closed_quad_with_zero_dof() -> None:
    sketch = {
        "entities": [
            {"id": "e0", "kind": "line", "p0": [0.002, 0.001], "p1": [0.095, 0.005]},
            {"id": "e1", "kind": "line", "p0": [0.092, 0.003], "p1": [0.098, 0.055]},
            {"id": "e2", "kind": "line", "p0": [0.096, 0.052], "p1": [0.004, 0.048]},
            {"id": "e3", "kind": "line", "p0": [0.001, 0.049], "p1": [0.000, 0.002]},
        ],
        "constraints": [
            {"kind": "fixed", "a": "e0", "pt_a": 0, "target_xy": [0.0, 0.0]},
            {"kind": "coincident", "a": "e0", "pt_a": 1, "b": "e1", "pt_b": 0},
            {"kind": "coincident", "a": "e1", "pt_a": 1, "b": "e2", "pt_b": 0},
            {"kind": "coincident", "a": "e2", "pt_a": 1, "b": "e3", "pt_b": 0},
            {"kind": "coincident", "a": "e3", "pt_a": 1, "b": "e0", "pt_b": 0},
            {"kind": "horizontal", "a": "e0"},
            {"kind": "perpendicular", "a": "e0", "b": "e1"},
            {"kind": "parallel", "a": "e0", "b": "e2"},
            {"kind": "perpendicular", "a": "e2", "b": "e3"},
            {"kind": "length", "a": "e0", "value": 0.120},
            {"kind": "length", "a": "e1", "value": 0.060},
        ],
    }
    solved = solve_freeform_sketch(sketch)
    assert solved["converged"] is True
    assert solved["status"] == "fully_constrained"
    assert solved["degrees_of_freedom"] == 0
    e0 = solved["entities"][0]
    e1 = solved["entities"][1]
    assert math.hypot(e0["p1"][0] - e0["p0"][0], e0["p1"][1] - e0["p0"][1]) == pytest.approx(0.120, abs=1e-6)
    assert math.hypot(e1["p1"][0] - e1["p0"][0], e1["p1"][1] - e1["p0"][1]) == pytest.approx(0.060, abs=1e-6)


def test_2d_constraint_solver_tangent_and_equal() -> None:
    sketch = {
        "entities": [
            {"id": "c0", "kind": "circle", "center": [0.02, 0.03], "radius": 0.012},
            {"id": "c1", "kind": "circle", "center": [0.06, 0.03], "radius": 0.020},
            {"id": "l0", "kind": "line", "p0": [0.0, 0.0], "p1": [0.08, 0.0]},
        ],
        "constraints": [
            {"kind": "fixed", "a": "l0", "pt_a": 0, "target_xy": [0.0, 0.0]},
            {"kind": "fixed", "a": "l0", "pt_a": 1, "target_xy": [0.08, 0.0]},
            {"kind": "radius", "a": "c0", "value": 0.015},
            {"kind": "equal", "a": "c0", "b": "c1"},
            {"kind": "tangent", "a": "l0", "b": "c0"},
        ],
    }
    solved = solve_freeform_sketch(sketch)
    assert solved["converged"] is True
    c0, c1 = solved["entities"][0], solved["entities"][1]
    assert c0["radius"] == pytest.approx(0.015, abs=1e-6)
    assert c1["radius"] == pytest.approx(0.015, abs=1e-6)
    assert abs(c0["center"][1]) == pytest.approx(0.015, abs=1e-6)


def test_occt_freeform_extrude_face_cut_fillet_shell_and_exports(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")
    spec = {
        "part_name": "Avionics Mount Block",
        "density_kg_m3": 2700.0,
        "density_source": "al_6061_t6_asm",
        "features": [
            {
                "op": "extrude_boss",
                "depth_m": 0.040,
                "workplane": {"preset": "XY"},
                "sketch": {
                    "entities": [{"id": "r0", "kind": "rect", "center": [0.0, 0.0], "width_m": 0.100, "height_m": 0.080}],
                    "constraints": [],
                },
            },
            {
                "op": "shell",
                "thickness_m": 0.004,
            },
            {
                "op": "extrude_cut",
                "depth_m": 0.020,
                "workplane": {"face_id": 0},
                "sketch": {
                    "entities": [{"id": "h0", "kind": "circle", "center": [0.0, 0.0], "radius": 0.012}],
                    "constraints": [],
                },
            },
            {
                "op": "fillet",
                "radius_m": 0.0015,
                "edge_indices": [0, 1],
            },
        ],
    }
    res = build_freeform_cad_model(spec, export_dir=tmp_path)
    assert res["occt_exact_brep"] is True
    assert res["is_valid"] is True
    assert res["solid_count"] == 1
    assert res["volume_m3"] > 1e-6
    # Shelled + pocketed block must have strictly smaller volume than solid 0.10*0.08*0.04 box (3.2e-4 m3)
    assert res["volume_m3"] < 3.2e-4
    assert res["face_count"] > 6
    assert res["triangle_count"] > 20
    assert Path(res["exports"]["step"]).is_file()
    assert Path(res["exports"]["stl"]).is_file()
    assert Path(res["exports"]["dxf"]).is_file()


@pytest.mark.parametrize("angle", [-40.0, 52.0])
def test_twisted_loft_rotates_sections_about_local_axis(tmp_path: Path, angle: float) -> None:
    cq = pytest.importorskip("cadquery")
    corners = [(-0.04, -0.004), (0.04, -0.004), (0.04, 0.004), (-0.04, 0.004)]
    feature = {
        "op": "twisted_loft",
        "angle_deg": angle,
        "loft_offset_m": 0.12,
        "loft_scale": 0.5,
        "sketch": {
            "workplane": {"origin_m": [0.05, -0.03, 0.02], "normal": [1, 0, 0], "u_axis": [0, 1, 0]},
            "entities": [
                {"kind": "line", "id": str(i), "p0": point, "p1": corners[(i + 1) % len(corners)]}
                for i, point in enumerate(corners)
            ],
        },
    }
    spec = {
        "part_name": "Twisted Section Fixture",
        "density_kg_m3": 1550.0,
        "density_source": "synthetic_fixture_density",
        "features": [feature],
    }
    res = build_freeform_cad_model(spec, export_dir=tmp_path)
    assert res["occt_exact_brep"] and res["is_valid"] and res["solid_count"] == 1
    (body,) = cq.importers.importStep(res["exports"]["step"]).solids().vals()
    for fraction in (0.25, 0.5, 0.75):
        theta = math.radians(angle * fraction)
        approach = 30.0 * (1 - 0.5 * fraction)
        x = 50.0 + 120.0 * fraction
        assert body.isInside((x, -30.0 + approach * math.cos(theta), 20.0 + approach * math.sin(theta)))
        assert not body.isInside((x, -30.0 + approach, 20.0))
    feature["angle_deg"] = 73.0
    with pytest.raises(FreeformFeatureBuildError, match="Twisted loft angle_deg"):
        build_freeform_cad_model(spec, export_dir=tmp_path)


def test_occt_freeform_revolve_loft_chamfer_and_spline(tmp_path: Path) -> None:
    cq = pytest.importorskip("cadquery")
    # 1. Spline loft between two airfoil-like sections
    loft_spec = {
        "part_name": "Spline Loft Fairing",
        "density_kg_m3": 1580.0,
        "density_source": "toray_cfrp",
        "features": [
            {
                "op": "loft",
                "loft_offset_m": 0.090,
                "loft_scale": 0.50,
                "sketch": {
                    "entities": [
                        {
                            "id": "sp0",
                            "kind": "spline",
                            "closed": True,
                            "points": [
                                [-0.04, 0.0],
                                [-0.01, 0.018],
                                [0.05, 0.006],
                                [-0.01, -0.014],
                            ],
                        }
                    ],
                    "constraints": [],
                },
            },
            {
                "op": "chamfer",
                "distance_m": 0.001,
                "edge_indices": [0],
            },
        ],
    }
    loft_res = build_freeform_cad_model(loft_spec, export_dir=tmp_path / "loft")
    assert loft_res["occt_exact_brep"] is True
    assert loft_res["volume_m3"] > 0.0
    exact = cq.importers.importStep(loft_res["exports"]["step"]).val()
    assert exact.isValid() and len(exact.Solids()) == 1

    # 2. Revolve + CLI invocation roundtrip
    rev_spec = {
        "part_name": "Nose Spinner",
        "density_kg_m3": 1200.0,
        "density_source": "abs_molded",
        "export_dir": str(tmp_path / "rev"),
        "features": [
            {
                "op": "revolve",
                "angle_deg": 360.0,
                "axis_origin_m": [0.0, 0.0],
                "axis_dir_2d": [1.0, 0.0],
                "workplane": {"preset": "XZ"},
                "sketch": {
                    "entities": [
                        {"id": "a", "kind": "line", "p0": [0.0, 0.002], "p1": [0.06, 0.002]},
                        {"id": "b", "kind": "line", "p0": [0.06, 0.002], "p1": [0.06, 0.025]},
                        {"id": "c", "kind": "line", "p0": [0.06, 0.025], "p1": [0.0, 0.002]},
                    ],
                    "constraints": [],
                },
            }
        ],
    }
    # A profile straddling the axis cannot produce this simple revolved solid.
    crossing = json.loads(json.dumps(rev_spec))
    crossing["features"][0]["axis_origin_m"] = [0.0, 0.010]
    with pytest.raises(ValueError, match="Revolve.*axis"):
        build_freeform_cad_model(crossing)
    in_p = tmp_path / "rev_in.json"
    out_p = tmp_path / "rev_out.json"
    in_p.write_text(json.dumps(rev_spec), encoding="utf-8")
    proc = subprocess.run([sys.executable, str(ROOT / "scripts/lab_project.py"), "freeform-cad", str(in_p), str(out_p)], capture_output=True, text=True)
    assert proc.returncode == 0, proc.stderr
    cli_out = json.loads(out_p.read_text(encoding="utf-8"))
    assert cli_out["occt_exact_brep"] is True
    assert cli_out["volume_m3"] > 0.0


def test_sketch_primitives_and_analytical_constraints() -> None:
    from geometry.freeform_cad import expand_entities_with_primitives

    # 1. Parametric primitives & pattern expansion
    raw = [
        {"id": "sl", "kind": "slot", "center": [0.0, 0.0], "length_m": 0.06, "width_m": 0.02},
        {"id": "hx", "kind": "polygon", "center": [0.1, 0.0], "radius_m": 0.015, "sides": 6},
        {"id": "c0", "kind": "circle", "center": [0.02, 0.01], "radius": 0.005},
        {"id": "cm", "kind": "mirror", "source_ids": ["c0"], "axis_p0": [0.0, -1.0], "axis_p1": [0.0, 1.0]},
        {"id": "lp", "kind": "linear_pattern", "source_ids": ["c0"], "count_x": 3, "count_y": 1, "dx_m": 0.02},
        {"id": "cp", "kind": "circular_pattern", "source_ids": ["c0"], "center": [0.0, 0.0], "count": 4},
        {"id": "of", "kind": "offset", "source_ids": ["c0"], "distance_m": 0.003},
    ]
    exp = expand_entities_with_primitives(raw)
    exp_by_id = {e["id"]: e for e in exp}
    assert {"sl_top", "sl_arc2", "sl_bot", "sl_arc1"}.issubset(exp_by_id)
    assert sum(1 for k in exp_by_id if k.startswith("hx_")) == 6
    assert abs(exp_by_id["cm_c0"]["center"][0] + 0.02) < 1e-9
    assert "lp_2_c0" in exp_by_id and abs(exp_by_id["lp_2_c0"]["center"][0] - 0.06) < 1e-9
    assert sum(1 for k in exp_by_id if k.startswith("cp_")) == 3
    assert abs(exp_by_id["of_c0"]["radius"] - 0.008) < 1e-9

    # 2. Analytical constraint solver: collinear, angle, midpoint, concentric, symmetric, curvature_g3
    sk = {
        "entities": [
            {"id": "ax", "kind": "line", "p0": [0.0, -0.05], "p1": [0.0, 0.05], "construction": True},
            {"id": "l0", "kind": "line", "p0": [0.01, 0.01], "p1": [0.04, 0.012]},
            {"id": "l1", "kind": "line", "p0": [0.05, 0.02], "p1": [0.08, 0.015]},
            {"id": "l2", "kind": "line", "p0": [0.01, 0.01], "p1": [0.03, 0.035]},
            {"id": "c1", "kind": "circle", "center": [0.02, 0.03], "radius": 0.008},
            {"id": "c2", "kind": "circle", "center": [0.026, 0.025], "radius": 0.004},
            {"id": "pm", "kind": "circle", "center": [0.018, 0.015], "radius": 0.002},
            {"id": "ps1", "kind": "circle", "center": [0.025, 0.04], "radius": 0.002},
            {"id": "ps2", "kind": "circle", "center": [-0.015, 0.035], "radius": 0.002},
            {
                "id": "sp",
                "kind": "spline",
                "closed": False,
                "points": [[0.0, 0.0], [0.01, 0.002], [0.02, 0.010], [0.03, 0.009]],
            },
        ],
        "constraints": [
            {"kind": "fixed", "a": "ax", "pt_a": 0, "target_xy": [0.0, -0.05]},
            {"kind": "fixed", "a": "ax", "pt_a": 1, "target_xy": [0.0, 0.05]},
            {"kind": "horizontal", "a": "l0"},
            {"kind": "fixed", "a": "l0", "pt_a": 0, "target_xy": [0.01, 0.01]},
            {"kind": "collinear", "a": "l0", "b": "l1"},
            {"kind": "angle", "a": "l0", "b": "l2", "value": 45.0},
            {"kind": "concentric", "a": "c1", "b": "c2"},
            {"kind": "midpoint", "a": "pm", "b": "l0"},
            {"kind": "symmetric", "a": "ps1", "b": "ps2", "axis": "ax"},
            {"kind": "curvature_g3", "a": "sp", "b": "l0"},
        ],
    }
    res = solve_freeform_sketch(sk)
    assert res["converged"] is True
    assert res["max_residual"] < 1e-6
    assert res["solver_mode"] == "analytical_jacobian_lm"
    solved = {e["id"]: e for e in res["entities"]}
    # Check collinear y matches l0.y
    assert abs(solved["l1"]["p0"][1] - solved["l0"]["p0"][1]) < 1e-6
    assert abs(solved["l1"]["p1"][1] - solved["l0"]["p0"][1]) < 1e-6
    # Check angle 45 deg between l0 and l2
    dx2 = solved["l2"]["p1"][0] - solved["l2"]["p0"][0]
    dy2 = solved["l2"]["p1"][1] - solved["l2"]["p0"][1]
    assert abs(math.degrees(math.atan2(dy2, dx2)) - 45.0) < 1e-4
    # Check concentric & midpoint & symmetric
    assert math.hypot(solved["c1"]["center"][0] - solved["c2"]["center"][0], solved["c1"]["center"][1] - solved["c2"]["center"][1]) < 1e-6
    mx = 0.5 * (solved["l0"]["p0"][0] + solved["l0"]["p1"][0])
    my = 0.5 * (solved["l0"]["p0"][1] + solved["l0"]["p1"][1])
    assert math.hypot(solved["pm"]["center"][0] - mx, solved["pm"]["center"][1] - my) < 1e-6
    assert abs(solved["ps1"]["center"][0] + solved["ps2"]["center"][0]) < 1e-6
    assert abs(solved["ps1"]["center"][1] - solved["ps2"]["center"][1]) < 1e-6

    # 3. Over-constrained detection
    over_sk = {
        "entities": [{"id": "b0", "kind": "line", "p0": [0.0, 0.0], "p1": [0.05, 0.0]}],
        "constraints": [
            {"kind": "fixed", "a": "b0", "pt_a": 0, "target_xy": [0.0, 0.0]},
            {"kind": "fixed", "a": "b0", "pt_a": 1, "target_xy": [0.05, 0.0]},
            {"kind": "length", "a": "b0", "value": 0.09},
        ],
    }
    over_res = solve_freeform_sketch(over_sk)
    assert over_res["status"] == "over_constrained"
    assert over_res["redundant_constraints"] >= 1


def test_persistent_topological_naming_and_reattachment() -> None:
    pytest.importorskip("cadquery")
    base_only = {
        "part_name": "Topo Block",
        "density_kg_m3": 2700.0,
        "density_source": "al_6061_t6_asm",
        "features": [
            {
                "op": "extrude_boss",
                "depth_m": 0.030,
                "workplane": {"preset": "XY"},
                "sketch": {"entities": [{"id": "r0", "kind": "rect", "center": [0.0, 0.0], "width_m": 0.08, "height_m": 0.06}]},
            }
        ],
    }
    r0 = build_freeform_cad_model(base_only)
    top_faces = [f for f in r0["tessellation"]["faces"] if f["normal"][2] > 0.99]
    assert len(top_faces) == 1
    top_topo_id = top_faces[0]["topo_id"]
    assert ":plane:top:" in top_topo_id

    # Change base block depth (0.030 -> 0.055) while hole feature references persistent face_topo_id
    cut_on_topo = {
        "part_name": "Topo Block Deeper",
        "density_kg_m3": 2700.0,
        "density_source": "al_6061_t6_asm",
        "features": [
            {
                "op": "extrude_boss",
                "depth_m": 0.055,
                "workplane": {"preset": "XY"},
                "sketch": {"entities": [{"id": "r0", "kind": "rect", "center": [0.0, 0.0], "width_m": 0.08, "height_m": 0.06}]},
            },
            {
                "op": "extrude_cut",
                "depth_m": 0.015,
                "workplane": {"face_topo_id": top_topo_id, "normal": [0.0, 0.0, 1.0]},
                "sketch": {"entities": [{"id": "h0", "kind": "circle", "center": [0.0, 0.0], "radius": 0.010}]},
            },
        ],
    }
    r1 = build_freeform_cad_model(cut_on_topo)
    assert r1["toponaming_report"][-1]["resolution"] == "EXACT_TOPO_MATCH"
    assert r1["brep_check_valid"] is True

    # Geometric reattachment fallback when historic tag ID changes
    cut_reattach = {
        "part_name": "Topo Reattach",
        "density_kg_m3": 2700.0,
        "density_source": "al_6061_t6_asm",
        "features": [
            cut_on_topo["features"][0],
            {
                "op": "extrude_cut",
                "depth_m": 0.015,
                "workplane": {"face_topo_id": "legacy_op:plane:top:#999", "normal": [0.0, 0.0, 1.0]},
                "sketch": {"entities": [{"id": "h0", "kind": "circle", "center": [0.0, 0.0], "radius": 0.010}]},
            },
        ],
    }
    r2 = build_freeform_cad_model(cut_reattach)
    assert r2["toponaming_report"][-1]["resolution"] == "REATTACHED_GEOMETRIC"

    # Strict topological failure on vanished/mismatched surface kind
    cut_lost = {
        "part_name": "Topo Strict Fail",
        "density_kg_m3": 2700.0,
        "density_source": "al_6061_t6_asm",
        "features": [
            cut_on_topo["features"][0],
            {
                "op": "extrude_cut",
                "depth_m": 0.010,
                "workplane": {"face_topo_id": "legacy_op:torus:top:#999", "normal": [0.0, 0.0, 1.0], "strict_topo": True},
                "sketch": {"entities": [{"id": "h0", "kind": "circle", "center": [0.0, 0.0], "radius": 0.008}]},
            },
        ],
    }
    with pytest.raises(ValueError, match="lost after upstream edit"):
        build_freeform_cad_model(cut_lost)


def test_class_a_aero_loft_sweep_subdiv_and_direct_push_pull(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")
    # 1. Aero loft (NACA sections + G2 smoothing + XCAF STEP metadata)
    aero_spec = {
        "part_name": "Aero Wing Fairing",
        "density_kg_m3": 1580.0,
        "density_source": "toray_t700_cfrp",
        "features": [
            {
                "op": "aero_loft",
                "aero_sections": [
                    {"airfoil_code": "2412", "chord_m": 0.24, "x_m": 0.0, "y_m": 0.0, "z_m": 0.0, "twist_deg": 0.0},
                    {"airfoil_code": "0012", "chord_m": 0.14, "x_m": 0.04, "y_m": 0.45, "z_m": 0.03, "twist_deg": -2.5},
                ],
            }
        ],
    }
    r_aero = build_freeform_cad_model(aero_spec, export_dir=tmp_path / "aero")
    assert r_aero["brep_check_valid"] is True and r_aero["volume_m3"] > 0.0
    step_txt = Path(r_aero["exports"]["step"]).read_text(encoding="utf-8", errors="ignore")
    assert "Aero Wing Fairing" in step_txt
    assert "Aerospace_Structural_Material" in step_txt

    # 2. Sweep along 3D spline path
    sweep_spec = {
        "part_name": "Pitot Mast Sweep",
        "density_kg_m3": 1580.0,
        "density_source": "toray_t700_cfrp",
        "features": [
            {
                "op": "sweep",
                "path_points_m": [[0.0, 0.0, 0.0], [0.03, 0.0, 0.05], [0.09, 0.01, 0.07]],
                "sketch": {"entities": [{"id": "c0", "kind": "circle", "center": [0.0, 0.0], "radius": 0.008}]},
            }
        ],
    }
    r_sweep = build_freeform_cad_model(sweep_spec)
    assert r_sweep["brep_check_valid"] is True and r_sweep["volume_m3"] > 0.0

    # 3. Catmull-Clark Subdivision shell to watertight B-Rep
    subdiv_spec = {
        "part_name": "Subdiv Fuselage Pod",
        "density_kg_m3": 1580.0,
        "density_source": "toray_t700_cfrp",
        "features": [{"op": "subdiv_shell", "length_m": 0.28, "width_m": 0.12, "height_m": 0.09, "subdiv_levels": 2}],
    }
    r_sub = build_freeform_cad_model(subdiv_spec)
    assert r_sub["brep_check_valid"] is True and r_sub["solid_count"] == 1
    assert r_sub["subdiv_mesh_stats"]["subdivided_quads"] == 6 * 16

    # 4. Sketchless direct push/pull on base block
    box_spec = {
        "part_name": "Direct Box Base",
        "density_kg_m3": 2700.0,
        "density_source": "al_6061_t6_asm",
        "features": [
            {
                "op": "extrude_boss",
                "depth_m": 0.020,
                "sketch": {"entities": [{"id": "r0", "kind": "rect", "center": [0.0, 0.0], "width_m": 0.05, "height_m": 0.05}]},
            }
        ],
    }
    r_box = build_freeform_cad_model(box_spec)
    top_f = max(r_box["tessellation"]["faces"], key=lambda f: f["center_m"][2])
    push_spec = {
        "part_name": "Direct Box Pulled",
        "density_kg_m3": 2700.0,
        "density_source": "al_6061_t6_asm",
        "features": [
            box_spec["features"][0],
            {
                "op": "direct_push_pull",
                "distance_m": 0.015,
                "workplane": {"face_topo_id": top_f["topo_id"], "normal": top_f["normal"]},
            },
        ],
    }
    r_pull = build_freeform_cad_model(push_spec)
    assert r_pull["brep_check_valid"] is True
    assert r_pull["volume_m3"] > r_box["volume_m3"] * 1.6


def test_sheet_metal_weldment_mirror_and_linear_pattern_3d(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")
    ezdxf = pytest.importorskip("ezdxf")

    # 1. Sheet-metal bend + K-factor flat pattern DXF
    sm_spec = {
        "part_name": "IMU Mounting Bracket",
        "density_kg_m3": 2700.0,
        "density_source": "al_6061_t6_asm",
        "features": [
            {
                "op": "sheet_metal_flange",
                "width_m": 0.090,
                "length_m": 0.050,
                "thickness_m": 0.002,
                "flange_length_m": 0.025,
                "bend_angle_deg": 90.0,
                "k_factor": 0.44,
            }
        ],
    }
    r_sm = build_freeform_cad_model(sm_spec, export_dir=tmp_path / "sm")
    assert r_sm["brep_check_valid"] is True
    fp_path = Path(r_sm["exports"]["flat_pattern_dxf"])
    assert fp_path.exists()
    dxf_doc = ezdxf.readfile(str(fp_path))
    assert len(list(dxf_doc.modelspace())) >= 5

    # 2. Weldment tube truss + cut list + 3D mirror + 3D linear pattern
    wf_spec = {
        "part_name": "Payload Bay Frame",
        "density_kg_m3": 2700.0,
        "density_source": "al_6061_t6_asm",
        "features": [
            {"op": "weldment_frame", "tube_od_m": 0.012},
            {"op": "mirror_solid", "plane": "XY", "merge": False},
            {"op": "linear_pattern_3d", "count": 2, "dx_m": 0.0, "dy_m": 0.0, "dz_m": 0.06},
        ],
    }
    r_wf = build_freeform_cad_model(wf_spec)
    assert r_wf["brep_check_valid"] is True
    assert len(r_wf["cut_list"]) == 4
    assert all(item["length_mm"] > 0.0 and item["mass_kg"] > 0.0 for item in r_wf["cut_list"])

    # 3. Variable-radius fillet + draft angle + guide-curve loft + STEP export
    adv_spec = {
        "part_name": "Drafted Variable-Fillet Pod",
        "density_kg_m3": 1580.0,
        "density_source": "cf_epoxy_ud_asm",
        "features": [
            {
                "op": "extrude_boss",
                "depth_m": 0.04,
                "sketch": {
                    "entities": [
                        {"id": "p0", "kind": "rect", "origin": [-0.03, -0.02], "width": 0.06, "height": 0.04}
                    ],
                    "constraints": [],
                },
            },
            {"op": "draft", "angle_deg": 4.0, "pull_direction": [0.0, 0.0, 1.0], "neutral_origin_m": [0.0, 0.0, 0.0]},
            {"op": "fillet", "radius_start_m": 0.002, "radius_end_m": 0.005, "edge_indices": [0]},
        ],
    }
    r_adv = build_freeform_cad_model(adv_spec, export_dir=tmp_path / "adv")
    assert r_adv["brep_check_valid"] is True
    assert any("draft:4.00deg" in s for s in r_adv["feature_history"])
    assert any("fillet_var:2.00->5.00mm" in s for s in r_adv["feature_history"])
    assert Path(r_adv["exports"]["step"]).exists()
    from geometry.freeform_cad import import_iges_shape
    iges_p = Path(r_adv["exports"]["iges"])
    assert iges_p.exists()
    iges_rt = import_iges_shape(iges_p)
    assert iges_rt["valid"] is True and iges_rt["volume_m3"] > 0.0

    guide_loft_spec = {
        "part_name": "Guide-Curve Loft Nacelle",
        "density_kg_m3": 1580.0,
        "density_source": "cf_epoxy_ud_asm",
        "features": [
            {
                "op": "loft",
                "stations": [
                    {
                        "workplane": {"origin_m": [0.0, 0.0, 0.0], "normal": [1.0, 0.0, 0.0]},
                        "entities": [{"id": "c0", "kind": "circle", "center": [0.0, 0.0], "radius": 0.025}],
                        "constraints": [],
                    },
                    {
                        "workplane": {"origin_m": [0.16, 0.0, 0.0], "normal": [1.0, 0.0, 0.0]},
                        "entities": [{"id": "c1", "kind": "circle", "center": [0.0, 0.0], "radius": 0.015}],
                        "constraints": [],
                    },
                ],
                "guide_points_m": [[0.0, 0.0, 0.0], [0.08, 0.01, 0.008], [0.16, 0.0, 0.0]],
                "guide_mid_scale": 1.25,
            }
        ],
    }
    r_gl = build_freeform_cad_model(guide_loft_spec, export_dir=tmp_path / "guide_loft")
    assert r_gl["brep_check_valid"] is True
    assert any("+guide" in s for s in r_gl["feature_history"])
    assert Path(r_gl["exports"]["step"]).exists()


def test_occt_class_a_sculpt_and_live_pmi(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")
    spec = {
        "part_name": "Sculpted Fairing Block",
        "density_kg_m3": 1580.0,
        "density_source": "cf_epoxy_ud_asm",
        "features": [
            {
                "op": "extrude_boss",
                "depth_m": 0.025,
                "workplane": {"preset": "XY"},
                "sketch": {"entities": [{"id": "base", "kind": "rect", "center": [0.0, 0.0], "width_m": 0.09, "height_m": 0.06}]},
            },
            {
                "op": "class_a_sculpt_face",
                "workplane": {"origin_m": [0.0, 0.0, 0.025], "normal": [0.0, 0.0, 1.0]},
                "bump_mm": 0.85,
            },
        ],
    }
    res = build_freeform_cad_model(spec, export_dir=tmp_path / "sculpt")
    assert res["brep_check_valid"] is True
    assert any("class_a_sculpt:+0.850mm" in s for s in res["feature_history"])
    assert len(res["pmi_fai_table"]) >= 3
    assert res["volume_m3"] > 0.09 * 0.06 * 0.025
    assert Path(res["exports"]["step"]).exists()


def test_occt_fillet_fallback_and_feature_rollback(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")
    spec = {
        "part_name": "Rollback Clamp Block",
        "density_kg_m3": 2700.0,
        "density_source": "al_6061_t6_asm",
        "features": [
            {
                "op": "extrude_boss",
                "depth_m": 0.012,
                "workplane": {"preset": "XY"},
                "sketch": {"entities": [{"id": "b", "kind": "rect", "center": [0.0, 0.0], "width_m": 0.06, "height_m": 0.04}]},
            },
            {
                "op": "fillet",
                "radius_m": 0.011, # too big for 12 mm plate without auto_clamp_fallback
                "auto_clamp_fallback": True,
            },
        ],
    }
    res = build_freeform_cad_model(spec, export_dir=tmp_path / "fb")
    assert res["brep_check_valid"] is True
    assert len(res["rollback_checkpoints"]) == 2
    assert any("fillet:" in s for s in res["feature_history"])

    # Rollback to feature index 0 removes the fillet feature cleanly
    rb_spec = dict(spec, rollback_to_feature_idx=0)
    res_rb = build_freeform_cad_model(rb_spec)
    assert len(res_rb["rollback_checkpoints"]) == 1
    assert abs(res_rb["volume_m3"] - 0.06 * 0.04 * 0.012) < 1e-9


def test_d03_slot_plate_and_s03_direct_push_pull_normal_inference(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")

    # D03: Stadium slot (0.453 x 0.145) must sweep outward semicircle ends to exact 453 mm overall span
    slot_spec = {
        "part_name": "Stadium Slot Plate",
        "density_kg_m3": 1580.0,
        "density_source": "builtin_material_library",
        "features": [
            {
                "op": "extrude_boss",
                "depth_m": 0.012,
                "workplane": {"preset": "XY"},
                "sketch": {
                    "entities": [
                        {
                            "id": "slot_profile",
                            "kind": "slot",
                            "center": [0.0, 0.0],
                            "length_m": 0.453,
                            "width_m": 0.145,
                            "angle_deg": 0.0,
                        }
                    ]
                },
            }
        ],
    }
    res_slot = build_freeform_cad_model(slot_spec, export_dir=tmp_path / "slot")
    assert res_slot["brep_check_valid"] is True
    dx = res_slot["bbox_max_m"][0] - res_slot["bbox_min_m"][0]
    dy = res_slot["bbox_max_m"][1] - res_slot["bbox_min_m"][1]
    assert abs(max(dx, dy) - 0.453) < 1e-3
    assert abs(min(dx, dy) - 0.145) < 1e-3

    # S03: direct_push_pull infers outward normal from face when normal is omitted, and rejects zero-delta
    box_spec = {
        "part_name": "Implicit PushPull Box",
        "density_kg_m3": 2700.0,
        "density_source": "al_6061_t6_asm",
        "features": [
            {
                "op": "extrude_boss",
                "depth_m": 0.020,
                "workplane": {"preset": "XY"},
                "sketch": {"entities": [{"id": "b", "kind": "rect", "center": [0.0, 0.0], "width_m": 0.12, "height_m": 0.12}]},
            }
        ],
    }
    r_box = build_freeform_cad_model(box_spec)
    top_f = max(r_box["tessellation"]["faces"], key=lambda f: f["center_m"][2])
    r_pull = build_freeform_cad_model({
        **box_spec,
        "features": [
            box_spec["features"][0],
            {"op": "direct_push_pull", "distance_m": 0.010, "workplane": {"face_topo_id": top_f["topo_id"]}},
        ],
    })
    assert r_pull["brep_check_valid"] is True
    assert abs(r_pull["volume_m3"] - 0.12 * 0.12 * 0.030) < 1e-6

    with pytest.raises(ValueError):
        build_freeform_cad_model({
            **box_spec,
            "features": [
                box_spec["features"][0],
                {"op": "direct_push_pull", "distance_m": 0.0, "workplane": {"face_topo_id": top_f["topo_id"]}},
            ],
        })

    # S03 extra: explicit tangent/bad direction with face_topo_id must be rejected cleanly
    with pytest.raises(ValueError, match="tangent"):
        build_freeform_cad_model({
            **box_spec,
            "features": [
                box_spec["features"][0],
                {
                    "op": "direct_push_pull",
                    "distance_m": 0.010,
                    "workplane": {"face_topo_id": top_f["topo_id"], "normal": [1.0, 0.0, 0.0]},
                },
            ],
        })
    with pytest.raises(ValueError, match="face_id or face_topo_id"):
        build_freeform_cad_model({
            **box_spec,
            "features": [
                box_spec["features"][0],
                {
                    "op": "direct_push_pull",
                    "distance_m": 0.010,
                    "workplane": {"normal": [0.0, 0.0, 1.0]},
                },
            ],
        })


def test_f1_ui08_stage_error_and_ui09_xy_workplane_parity(tmp_path: Path) -> None:
    _o, u, v, n = normalize_workplane({"normal": [0.0, 0.0, 1.0]})
    assert u.tolist() == pytest.approx([1.0, 0.0, 0.0])
    assert v.tolist() == pytest.approx([0.0, 1.0, 0.0])
    assert n.tolist() == pytest.approx([0.0, 0.0, 1.0])
    pytest.importorskip("cadquery")
    res = build_freeform_cad_model(
        {
            "part_name": "Ui09Plate",
            "density_kg_m3": 1000.0,
            "density_source": "analytical_verification_fixture",
            "features": [
                {
                    "id": "plate",
                    "op": "extrude_boss",
                    "depth_m": 0.050,
                    "sketch": {
                        "workplane": {"kind": "XY", "normal": [0.0, 0.0, 1.0]},
                        "entities": [
                            {"id": "e1", "kind": "line", "p0": [0.0, 0.0], "p1": [0.200, 0.0]},
                            {"id": "e2", "kind": "line", "p0": [0.200, 0.0], "p1": [0.200, 0.100]},
                            {"id": "e3", "kind": "line", "p0": [0.200, 0.100], "p1": [0.0, 0.100]},
                            {"id": "e4", "kind": "line", "p0": [0.0, 0.100], "p1": [0.0, 0.0]},
                        ],
                        "constraints": [],
                    },
                }
            ],
        },
        export_dir=tmp_path / "exports",
    )
    assert res["mass_kg"] == pytest.approx(1.0, rel=1e-9)
    with pytest.raises(FreeformFeatureBuildError) as exc_info:
        build_freeform_cad_model(
            {
                "part_name": "BrokenWire",
                "density_kg_m3": 1550.0,
                "density_source": "material_catalog:cfrp_quasi_iso",
                "features": [
                    {
                        "id": "open_wire_feat",
                        "op": "extrude_boss",
                        "depth_m": 0.02,
                        "sketch": {
                            "entities": [
                                {"id": "l1", "kind": "line", "p0": [0.0, 0.0], "p1": [0.05, 0.0]},
                                {"id": "l2", "kind": "line", "p0": [0.08, 0.02], "p1": [0.10, 0.06]},
                            ],
                            "constraints": [],
                        },
                    }
                ],
            },
            export_dir=tmp_path / "err_exports",
        )
    assert exc_info.value.feature_id == "open_wire_feat"
    assert exc_info.value.stage == "wire_assembly"




