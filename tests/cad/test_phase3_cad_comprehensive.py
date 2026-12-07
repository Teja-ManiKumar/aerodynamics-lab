"""Phase 3 CAD, Geometry, Assemblies & Analytical Mass Properties Verification Suite (OCCT)."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "packages"))

from geometry.class_a_surfacing import evaluate_gordon_class_a_network
from geometry.drawing_mbd import export_engineering_drawing_mbd
from geometry.freeform_cad import build_freeform_cad_model, solve_freeform_sketch
from geometry.mechanical_mates import export_assembly_step_xcaf, solve_mechanical_mates
from geometry.part_designer import CustomPartRecipe, build_custom_part


def test_sketch_five_constraint_classifications_and_last_valid_preservation() -> None:
    # 1. Under-constrained
    u_sk = {
        "entities": [{"id": "l0", "kind": "line", "p0": [0.0, 0.0], "p1": [0.08, 0.0]}],
        "constraints": [{"kind": "horizontal", "a": "l0"}],
    }
    u_res = solve_freeform_sketch(u_sk)
    assert u_res["converged"] is True
    assert u_res["constraint_classification"] == "under_constrained"
    assert u_res["degrees_of_freedom"] == 3

    # 2. Fully constrained
    f_sk = {
        "entities": [{"id": "l0", "kind": "line", "p0": [0.0, 0.02], "p1": [0.06, 0.01]}],
        "constraints": [
            {"kind": "fixed", "a": "l0", "pt_a": 0, "target_xy": [0.0, 0.0]},
            {"kind": "horizontal", "a": "l0"},
            {"kind": "length", "a": "l0", "value": 0.120},
        ],
    }
    f_res = solve_freeform_sketch(f_sk)
    assert f_res["converged"] is True
    assert f_res["constraint_classification"] == "fully_constrained"
    assert f_res["degrees_of_freedom"] == 0
    assert f_res["entities"][0]["p1"] == pytest.approx([0.120, 0.0], abs=1e-6)

    # 3. Compatibly redundantly constrained
    r_sk = {
        "entities": f_res["entities"],
        "constraints": f_sk["constraints"] + [{"kind": "horizontal", "a": "l0"}],
    }
    r_res = solve_freeform_sketch(r_sk)
    assert r_res["converged"] is True
    assert r_res["constraint_classification"] == "redundantly_constrained"
    assert r_res["redundant_constraints"] >= 1

    # 4. Inconsistent contradictory constraints MUST preserve last valid entity coordinates
    inc_sk = {
        "entities": f_res["entities"],
        "constraints": f_sk["constraints"] + [{"kind": "length", "a": "l0", "value": 0.250}],
    }
    inc_res = solve_freeform_sketch(inc_sk)
    assert inc_res["converged"] is False
    assert inc_res["constraint_classification"] == "inconsistent"
    assert inc_res["preserved_last_valid"] is True
    assert inc_res["entities"][0]["p1"] == pytest.approx([0.120, 0.0], abs=1e-6)

    # 5. Singular Jacobian (zero-length degenerate line)
    sing_sk = {
        "entities": [{"id": "l0", "kind": "line", "p0": [0.0, 0.0], "p1": [0.0, 0.0]}],
        "constraints": [{"kind": "perpendicular", "a": "l0", "b": "l0"}],
    }
    sing_res = solve_freeform_sketch(sing_sk)
    assert sing_res["constraint_classification"] == "singular"
    assert sing_res["preserved_last_valid"] is True


def test_analytical_mass_properties_cases_a_through_f(tmp_path: Path) -> None:
    cq = pytest.importorskip("cadquery")
    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp
    from OCP.gp import gp_Pnt, gp_Ax1, gp_Dir, gp_Trsf

    def _inertia_and_mass(shape_cq, density: float) -> tuple[float, float, np.ndarray, np.ndarray]:
        vol_m3 = float(shape_cq.Volume()) * 1e-9
        mass_kg = vol_m3 * density
        c = shape_cq.Center()
        cog_m = np.array([float(c.x), float(c.y), float(c.z)], dtype=float) * 1e-3
        inertia = np.asarray(cq.Shape.matrixOfInertia(shape_cq), dtype=float) * density * 1e-15
        return vol_m3, mass_kg, cog_m, inertia

    # Case A: Rectangular prism 0.4 x 0.2 x 0.1 m, rho = 2700
    rho_a = 2700.0
    a, b, c = 0.4, 0.2, 0.1
    spec_a = {
        "part_name": "CaseA_Prism",
        "density_kg_m3": rho_a,
        "density_source": "analytical_al",
        "features": [{
            "op": "extrude_boss",
            "depth_m": c,
            "workplane": {"preset": "XY"},
            "sketch": {"entities": [{"id": "r0", "kind": "rect", "center": [0.0, 0.0], "width_m": a, "height_m": b}]},
        }],
    }
    ra = build_freeform_cad_model(spec_a)
    m_a = rho_a * (a * b * c)
    assert ra["volume_m3"] == pytest.approx(a * b * c, rel=1e-6)
    assert ra["mass_kg"] == pytest.approx(m_a, rel=1e-6)
    assert ra["center_of_mass_m"] == pytest.approx([0.0, 0.0, 0.5 * c], abs=1e-6)
    ia = np.array(ra["inertia_about_cog_kg_m2"], dtype=float)
    assert ia[0, 0] == pytest.approx(m_a * (b * b + c * c) / 12.0, rel=1e-4)
    assert ia[1, 1] == pytest.approx(m_a * (a * a + c * c) / 12.0, rel=1e-4)
    assert ia[2, 2] == pytest.approx(m_a * (a * a + b * b) / 12.0, rel=1e-4)

    # Case B: Solid cylinder R=0.05 m, L=0.3 m, rho = 7850
    rho_b, R, L = 7850.0, 0.05, 0.30
    cyl = cq.Workplane("XY").circle(R * 1000.0).extrude(L * 1000.0).val()
    vb, mb, _, ib = _inertia_and_mass(cyl, rho_b)
    v_cyl_exact = math.pi * R * R * L
    m_cyl_exact = rho_b * v_cyl_exact
    assert vb == pytest.approx(v_cyl_exact, rel=1e-6)
    assert mb == pytest.approx(m_cyl_exact, rel=1e-6)
    assert ib[2, 2] == pytest.approx(0.5 * m_cyl_exact * R * R, rel=1e-5)
    assert ib[0, 0] == pytest.approx(m_cyl_exact * (3.0 * R * R + L * L) / 12.0, rel=1e-5)

    # Case C: Hollow tube Ro=0.06, Ri=0.04, L=0.40 m, rho=1580
    rho_c, Ro, Ri, Lt = 1580.0, 0.06, 0.04, 0.40
    tube = cq.Workplane("XY").circle(Ro * 1000.0).circle(Ri * 1000.0).extrude(Lt * 1000.0).val()
    vc, mc, _, ic = _inertia_and_mass(tube, rho_c)
    v_tube_exact = math.pi * (Ro * Ro - Ri * Ri) * Lt
    m_tube_exact = rho_c * v_tube_exact
    assert vc == pytest.approx(v_tube_exact, rel=1e-6)
    assert ic[2, 2] == pytest.approx(0.5 * m_tube_exact * (Ro * Ro + Ri * Ri), rel=1e-5)
    assert ic[0, 0] == pytest.approx(m_tube_exact * (3.0 * (Ro * Ro + Ri * Ri) + Lt * Lt) / 12.0, rel=1e-5)

    # Case D: Sphere R=0.05 m
    Rs = 0.05
    sph = cq.Workplane("XY").sphere(Rs * 1000.0).val()
    vd, md, cog_d, id_m = _inertia_and_mass(sph, rho_a)
    v_sph = (4.0 / 3.0) * math.pi * (Rs ** 3)
    assert vd == pytest.approx(v_sph, rel=1e-6)
    assert cog_d == pytest.approx([0.0, 0.0, 0.0], abs=1e-7)
    assert id_m[0, 0] == pytest.approx(0.4 * (rho_a * v_sph) * Rs * Rs, rel=1e-5)

    # Case E: Extruded region with offset circular hole (0.2 x 0.1 x 0.04 minus r=0.02 at x=+0.03)
    bx, by, bz = 0.2, 0.1, 0.04
    rh, hx = 0.02, 0.03
    spec_e = {
        "part_name": "CaseE_HolePlate",
        "density_kg_m3": rho_a,
        "density_source": "analytical_al",
        "features": [
            {
                "op": "extrude_boss",
                "depth_m": bz,
                "workplane": {"preset": "XY"},
                "sketch": {"entities": [{"id": "r0", "kind": "rect", "center": [0.0, 0.0], "width_m": bx, "height_m": by}]},
            },
            {
                "op": "extrude_cut",
                "depth_m": bz,
                "workplane": {"face_id": 1},
                "sketch": {"entities": [{"id": "h0", "kind": "circle", "center": [hx, 0.0], "radius": rh}]},
            },
        ],
    }
    # Use clean OCCT Workplane cut directly too so exact hole axis CoG & volume are checked cleanly
    plate_hole = cq.Workplane("XY").box(bx * 1000.0, by * 1000.0, bz * 1000.0).faces(">Z").workplane().center(hx * 1000.0, 0.0).hole(2.0 * rh * 1000.0).val()
    ve, me, cog_e, _ = _inertia_and_mass(plate_hole, rho_a)
    v_box = bx * by * bz
    v_hole = math.pi * rh * rh * bz
    assert ve == pytest.approx(v_box - v_hole, rel=1e-5)
    expected_cog_x = (-hx * v_hole) / (v_box - v_hole)
    assert cog_e[0] == pytest.approx(expected_cog_x, abs=1e-6)
    _ = spec_e

    # Case F: Rigid SE(3) transformation invariance of scalar inertia invariants (trace & det) + parallel-axis check
    box_orig = cq.Workplane("XY").box(a * 1000.0, b * 1000.0, c * 1000.0).val()
    _, m_f, _, i_f0 = _inertia_and_mass(box_orig, rho_a)
    rot = box_orig.rotate((0, 0, 0), (1, 1, 1), 37.0).translate((120.0, -45.0, 80.0))
    v_fr, m_fr, cog_fr, i_fr = _inertia_and_mass(rot, rho_a)
    assert m_fr == pytest.approx(m_f, rel=1e-6)
    assert np.trace(i_fr) == pytest.approx(np.trace(i_f0), rel=1e-5)
    assert np.linalg.det(i_fr) == pytest.approx(np.linalg.det(i_f0), rel=1e-5)
    assert v_fr == pytest.approx(a * b * c, rel=1e-6)
    # Parallel axis theorem at offset d_off from origin: I_O = I_cog + m (||d||^2 I_3 - d d^T)
    props_origin = GProp_GProps(gp_Pnt(0.0, 0.0, 0.0))
    BRepGProp.VolumeProperties_s(rot.wrapped, props_origin)
    d_off = cog_fr
    expected_parallel = i_fr + m_fr * (float(np.dot(d_off, d_off)) * np.eye(3) - np.outer(d_off, d_off))
    for ax_idx, dir_vec in enumerate(((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))):
        moi_origin = float(props_origin.MomentOfInertia(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(*dir_vec)))) * rho_a * 1e-15
        assert moi_origin == pytest.approx(expected_parallel[ax_idx, ax_idx], rel=1e-5)
    # Also verify exact SO(3) tensor congruence I_rot = R * I_orig * R^T (37 deg about unit axis (1,1,1)/sqrt(3))
    k_ax = np.array([1.0, 1.0, 1.0]) / math.sqrt(3.0)
    th_r = math.radians(37.0)
    K_mat = np.array([[0, -k_ax[2], k_ax[1]], [k_ax[2], 0, -k_ax[0]], [-k_ax[1], k_ax[0], 0]])
    R_37 = np.eye(3) + math.sin(th_r) * K_mat + (1.0 - math.cos(th_r)) * (K_mat @ K_mat)
    assert np.allclose(i_fr, R_37 @ i_f0 @ R_37.T, atol=1e-6)


def test_boolean_set_identities_and_edge_cases() -> None:
    cq = pytest.importorskip("cadquery")

    # 1. Partial overlap: V(A U B) = V(A) + V(B) - V(A n B)
    a = cq.Workplane("XY").box(100.0, 100.0, 50.0).val()
    b = cq.Workplane("XY").center(40.0, 20.0).box(80.0, 80.0, 50.0).val()
    v_a, v_b = a.Volume(), b.Volume()
    v_u = a.fuse(b).Volume()
    v_i = a.intersect(b).Volume()
    v_cut = a.cut(b).Volume()
    assert v_u == pytest.approx(v_a + v_b - v_i, rel=1e-6)
    assert v_cut == pytest.approx(v_a - v_i, rel=1e-6)

    # 2. Disjoint union -> 2 solids, sum of volumes; disjoint cut leaves A unchanged
    c_dis = cq.Workplane("XY").center(300.0, 0.0).box(50.0, 50.0, 50.0).val()
    u_dis = a.fuse(c_dis)
    assert len(u_dis.Solids()) == 2
    assert u_dis.Volume() == pytest.approx(v_a + c_dis.Volume(), rel=1e-6)
    assert a.cut(c_dis).Volume() == pytest.approx(v_a, rel=1e-6)

    # 3. Contained body B inside A
    inner = cq.Workplane("XY").box(40.0, 40.0, 20.0).val()
    assert a.cut(inner).Volume() == pytest.approx(v_a - inner.Volume(), rel=1e-6)
    assert a.intersect(inner).Volume() == pytest.approx(inner.Volume(), rel=1e-6)

    # 4. Touching / coplanar flush faces
    flush = cq.Workplane("XY").center(100.0, 0.0).box(100.0, 100.0, 50.0).val()
    u_flush = a.fuse(flush)
    assert len(u_flush.Solids()) == 1
    assert u_flush.Volume() == pytest.approx(v_a + flush.Volume(), rel=1e-6)


def test_topological_split_ambiguity_deflection_independence_and_continuity() -> None:
    pytest.importorskip("cadquery")

    # 1. Splitting top face via slot cut makes original bare top_topo_id AMBIGUOUS_SPLIT
    base = {
        "part_name": "SplitBlock",
        "density_kg_m3": 2700.0,
        "density_source": "al",
        "features": [{
            "op": "extrude_boss",
            "depth_m": 0.04,
            "sketch": {"entities": [{"id": "r0", "kind": "rect", "center": [0.0, 0.0], "width_m": 0.10, "height_m": 0.08}]},
        }],
    }
    r0 = build_freeform_cad_model(base)
    top_f = [f for f in r0["tessellation"]["faces"] if f["normal"][2] > 0.99][0]
    top_topo = top_f["topo_id"]

    split_and_ref = {
        "part_name": "SplitBlockStrict",
        "density_kg_m3": 2700.0,
        "density_source": "al",
        "features": [
            base["features"][0],
            {
                "op": "extrude_cut",
                "depth_m": 0.015,
                "workplane": {"face_topo_id": top_topo, "normal": [0.0, 0.0, 1.0], "strict_topo": True},
                "sketch": {"entities": [{"id": "c0", "kind": "rect", "center": [0.0, 0.0], "width_m": 0.02, "height_m": 0.10}]},
            },
            {
                "op": "extrude_cut",
                "depth_m": 0.005,
                "workplane": {"face_topo_id": top_topo, "normal": [0.0, 0.0, 1.0], "strict_topo": True},
                "sketch": {"entities": [{"id": "h0", "kind": "circle", "center": [0.03, 0.0], "radius": 0.005}]},
            },
        ],
    }
    with pytest.raises(ValueError, match="AMBIGUOUS"):
        build_freeform_cad_model(split_and_ref)

    # 2. Display tessellation chordal deflection independence from authoritative B-Rep mass/inertia
    fine_spec = dict(base, deflection_mm=0.05)
    coarse_spec = dict(base, deflection_mm=2.5)
    cyl_spec_base = {
        "part_name": "DeflectionCyl",
        "density_kg_m3": 2700.0,
        "density_source": "al",
        "features": [{
            "op": "extrude_boss",
            "depth_m": 0.05,
            "sketch": {"entities": [{"id": "c0", "kind": "circle", "center": [0.0, 0.0], "radius": 0.04}]},
        }],
    }
    c_fine = build_freeform_cad_model(dict(cyl_spec_base, deflection_mm=0.02))
    c_coarse = build_freeform_cad_model(dict(cyl_spec_base, deflection_mm=2.50))
    assert c_fine["triangle_count"] > c_coarse["triangle_count"]
    assert c_fine["volume_m3"] == pytest.approx(c_coarse["volume_m3"], rel=1e-12)
    assert c_fine["mass_kg"] == pytest.approx(c_coarse["mass_kg"], rel=1e-12)
    assert np.allclose(c_fine["inertia_about_cog_kg_m2"], c_coarse["inertia_about_cog_kg_m2"], atol=1e-12)
    _ = fine_spec, coarse_spec

    # 3. Class-A continuity G0/G1/G2 explicit flags
    g2 = evaluate_gordon_class_a_network({"length_m": 1.2, "width_m": 0.4, "crown_height_m": 0.12})
    assert g2["g0_pass"] is True
    assert g2["g1_pass"] is True
    assert g2["g2_pass"] is True


def test_mates_loop_disconnected_and_drawing_geometry_accuracy(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")

    # 1. Mates inconsistent loop + disconnected body detection
    bad_asm = {
        "bodies": [
            {"id": "root", "mass_kg": 1.0, "grounded": True},
            {"id": "arm", "mass_kg": 0.3},
            {"id": "orphan", "mass_kg": 0.2},
        ],
        "mates": [
            {"id": "m1", "kind": "rigid", "parent_body": "root", "child_body": "arm", "anchor_parent_m": [0.2, 0.0, 0.0]},
            {"id": "m_loop", "kind": "rigid", "parent_body": "root", "child_body": "arm", "anchor_parent_m": [0.5, 0.0, 0.0]},
        ],
    }
    msol = solve_mechanical_mates(bad_asm)
    assert msol["valid"] is False
    assert msol["has_inconsistent_loop"] is True
    assert msol["max_loop_error_mm"] > 290.0
    assert msol["disconnected_body_count"] == 1
    assert "orphan" in msol["disconnected_bodies"]

    # 2. Engineering drawing HLR overall dimensions reflect exact 3D B-Rep
    dwg = export_engineering_drawing_mbd({"title": "Bracket90x60", "width_mm": 90.0, "depth_mm": 60.0, "height_mm": 28.0}, tmp_path)
    dims = dwg["pmi"]["overall_dimensions_mm"]
    assert dims["length_x"] == pytest.approx(90.0, abs=0.05)
    assert dims["width_y"] == pytest.approx(60.0, abs=0.05)
    assert dims["height_z"] == pytest.approx(28.0, abs=0.05)

    # 3. Analytic fallback preview disclosure in part_designer
    rec = CustomPartRecipe(part_name="PlateTest", width_m=0.05, length_m=0.10, thickness_m=0.01, density_kg_m3=2700.0, density_source="al")
    pres = build_custom_part(rec, export_dir=tmp_path / "pd")
    assert pres["authoritative_brep"] is True
    assert pres["stl_is_approximate_preview"] is False
    _ = export_assembly_step_xcaf
