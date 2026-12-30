"""Tests for Embedded 3D Geometry-Conforming Mesher, 3D VLM CFD, C3D8I FEM & OpenFOAM/CalculiX Exporters."""

from __future__ import annotations

import json
import math
from pathlib import Path
import re
import subprocess
import sys

import numpy as np
import pytest

from physics.aerodynamics.embedded_3d_cfd_fea import _c3d8i_stiffness, run_embedded_3d_cfd_fea

ROOT = Path(__file__).resolve().parents[2]


def _parse_openfoam_list_body(path: Path) -> tuple[int, list[str]]:
    text = path.read_text(encoding="utf-8")
    # Strip FoamFile header up to the closing brace
    after_header = text.split("}", 1)[1]
    m = re.search(r"(\d+)\s*\(\s*(.*?)\s*\)\s*$", after_header, re.DOTALL)
    assert m is not None, f"Invalid OpenFOAM list format in {path}"
    declared_count = int(m.group(1))
    entries = [line.strip() for line in m.group(2).splitlines() if line.strip()]
    return declared_count, entries


def test_screening_identity_separates_request_geometry_and_result():
    spec = {"mesh_resolution": "coarse", "prop_diameter_m": 0.25, "rotor_rpm": 1000}
    a = run_embedded_3d_cfd_fea(spec)
    b = run_embedded_3d_cfd_fea({**spec, "rotor_rpm": 1200})
    assert a["propwash_boost_factor"] != b["propwash_boost_factor"]
    assert a["input_sha256"] != b["input_sha256"]
    assert a["computational_mesh_sha256"] == b["computational_mesh_sha256"]
    assert a["result_sha256"] != b["result_sha256"]


def test_fully_constrained_mesh_has_no_yield_ratio(tmp_path: Path) -> None:
    field = tmp_path / "field.json"
    result = run_embedded_3d_cfd_fea({
        "mesh_resolution": "coarse",
        "field_out_path": str(field),
        "bc_regions": [{"patch": "box", "box_min": [-10] * 3, "box_max": [10] * 3}],
    })
    assert result["peak_von_mises_mpa"] == 0
    assert result["structural_fos"] is None
    assert json.loads(field.read_text(encoding="utf-8"))["structural_fos"] is None


def test_embedded_3d_cfd_fea_wing_pressure_stress_and_exports(tmp_path: Path) -> None:
    res = run_embedded_3d_cfd_fea(
        {
            "wingspan_m": 1.65,
            "root_chord_m": 0.28,
            "tip_chord_m": 0.16,
            "sweep_deg": 12.0,
            "airfoil_code": "2412",
            "airspeed_m_s": 24.0,
            "alpha_deg": 6.0,
            "total_mass_kg": 3.0,
            "mesh_resolution": "medium",
        },
        export_dir=tmp_path / "cfd_fea",
    )
    assert res["field_mode"] == "EMBEDDED_3D_VLM_AND_C3D8I_FEM"
    assert res["execution_status"] == "COMPLETED"
    assert res["iterative_convergence_status"] == "NOT_APPLICABLE"
    assert res["field_available"] is True
    assert res["discretization_verified"] is False
    assert "converged" not in res
    assert res["physical_validation_status"] == "UNVALIDATED_CUSTOM"
    assert res["n_fluid_cells"] == 22 * 16 * 14
    assert res["n_solid_elems"] > 64
    assert res["integrated_cl"] > 0.35
    assert res["peak_suction_cp"] < 0.0
    assert res["peak_von_mises_mpa"] > 0.0
    assert res["max_disp_mm"] >= 0.0
    assert res["structural_fos"] > 1.0
    assert len(res["panel_cp"]) == res["n_surface_tris"]
    assert len(res["panel_von_mises_mpa"]) == res["n_surface_tris"]
    assert len(res["streamlines_3d"]) == 9

    # Validate CalculiX .inp completeness (material, section, boundary, loads, nodes/elements)
    ccx_path = Path(res["exports"]["calculix_inp"])
    ccx_text = ccx_path.read_text(encoding="utf-8")
    for card in ("*NODE", "*ELEMENT, TYPE=C3D8I", "*MATERIAL", "*ELASTIC", "*DENSITY", "*SOLID SECTION", "*BOUNDARY", "*CLOAD", "*STEP", "*END STEP"):
        assert card in ccx_text, f"Missing CalculiX card {card}"

    assert Path(res["exports"]["vtk_polydata"]).is_file()

    # Validate complete OpenFOAM polyMesh topology + dictionary decks
    of_dir = Path(res["exports"]["openfoam_dir"])
    for rel in ("system/controlDict", "system/fvSchemes", "system/fvSolution", "0/U", "0/p", "constant/polyMesh/boundary"):
        assert (of_dir / rel).is_file(), f"Missing OpenFOAM file {rel}"

    n_pts_decl, pts_entries = _parse_openfoam_list_body(of_dir / "constant/polyMesh/points")
    assert n_pts_decl == len(pts_entries) and n_pts_decl > 64

    n_faces_decl, face_entries = _parse_openfoam_list_body(of_dir / "constant/polyMesh/faces")
    assert n_faces_decl == len(face_entries)

    n_own_decl, own_entries = _parse_openfoam_list_body(of_dir / "constant/polyMesh/owner")
    n_nbr_decl, nbr_entries = _parse_openfoam_list_body(of_dir / "constant/polyMesh/neighbour")
    assert n_own_decl == n_faces_decl and len(own_entries) == n_faces_decl
    assert len(nbr_entries) == n_nbr_decl and n_nbr_decl < n_faces_decl
    for k in range(n_nbr_decl):
        assert int(own_entries[k]) < int(nbr_entries[k])

    btext = (of_dir / "constant/polyMesh/boundary").read_text(encoding="utf-8")
    patch_counts = [int(v) for v in re.findall(r"nFaces\s+(\d+);", btext)]
    assert sum(patch_counts) == (n_faces_decl - n_nbr_decl)


def test_vlm_symmetric_naca0012_and_c3d8i_no_shear_locking() -> None:
    # Symmetric NACA 0012 at AR=7.5: 0 deg gives zero lift, 5 deg matches lifting-line theory, Cd increases with AoA
    r0 = run_embedded_3d_cfd_fea({"wingspan_m": 1.65, "root_chord_m": 0.22, "tip_chord_m": 0.22, "sweep_deg": 0.0, "airfoil_code": "0012", "airspeed_m_s": 25.0, "alpha_deg": 0.0})
    r5 = run_embedded_3d_cfd_fea({"wingspan_m": 1.65, "root_chord_m": 0.22, "tip_chord_m": 0.22, "sweep_deg": 0.0, "airfoil_code": "0012", "airspeed_m_s": 25.0, "alpha_deg": 5.0})
    r10 = run_embedded_3d_cfd_fea({"wingspan_m": 1.65, "root_chord_m": 0.22, "tip_chord_m": 0.22, "sweep_deg": 0.0, "airfoil_code": "0012", "airspeed_m_s": 25.0, "alpha_deg": 10.0})
    assert abs(r0["integrated_cl"]) < 1e-4
    assert 0.36 <= r5["integrated_cl"] <= 0.48
    assert r0["integrated_cd"] < r5["integrated_cd"] < r10["integrated_cd"]

    # Timoshenko slender cantilever beam (L/h=20, 1 elem thick): C3D8I avoids shear locking (>95% exact)
    E, nu, dx, dy, dz, ny, P = 70e9, 0.33, 0.1, 0.1, 0.05, 10, 100.0
    Ke, _, _, _ = _c3d8i_stiffness(E, nu, dx, dy, dz)
    n_nodes = 2 * (ny + 1) * 2
    ndof = 3 * n_nodes
    K = np.zeros((ndof, ndof))
    def nid(ix: int, iy: int, iz: int) -> int:
        return (ix * (ny + 1) + iy) * 2 + iz
    for iy in range(ny):
        nids = [nid(0,iy,0), nid(1,iy,0), nid(1,iy+1,0), nid(0,iy+1,0), nid(0,iy,1), nid(1,iy,1), nid(1,iy+1,1), nid(0,iy+1,1)]
        dofs = [3 * n + c for n in nids for c in range(3)]
        K[np.ix_(dofs, dofs)] += Ke
    f = np.zeros(ndof)
    tip_nodes = [nid(0,ny,0), nid(1,ny,0), nid(0,ny,1), nid(1,ny,1)]
    for n in tip_nodes:
        f[3 * n + 2] = -P / 4.0
    fixed = [nid(0,0,0), nid(1,0,0), nid(0,0,1), nid(1,0,1)]
    fixed_dofs = [3 * n + c for n in fixed for c in range(3)]
    free = [i for i in range(ndof) if i not in fixed_dofs]
    u = np.zeros(ndof)
    u[free] = np.linalg.solve(K[np.ix_(free, free)], f[free])
    w_fem = abs(float(np.mean([u[3 * n + 2] for n in tip_nodes])))
    L = ny * dy
    I_beam = dx * (dz ** 3) / 12.0
    G = E / (2.0 * (1.0 + nu))
    w_timoshenko = (P * L ** 3) / (3.0 * E * I_beam) + (P * L) / ((5.0 / 6.0) * G * dx * dz)
    assert 0.95 <= (w_fem / w_timoshenko) <= 1.05


def test_embedded_3d_cfd_fea_compressibility_and_cli_roundtrip(tmp_path: Path) -> None:
    sub = run_embedded_3d_cfd_fea({"airspeed_m_s": 50.0, "mach": 0.15, "alpha_deg": 5.0})
    trans = run_embedded_3d_cfd_fea({"airspeed_m_s": 280.0, "mach": 0.82, "alpha_deg": 5.0})
    assert abs(trans["peak_suction_cp"]) > abs(sub["peak_suction_cp"])
    assert trans["peak_von_mises_mpa"] > sub["peak_von_mises_mpa"]
    assert sub["reynolds_number"] > 1e5
    assert 0.0 <= sub["bl_transition_frac"] <= 1.0

    # Invalid non-positive physical inputs must fail closed instead of silent clamping
    with pytest.raises(ValueError):
        run_embedded_3d_cfd_fea({"airspeed_m_s": 0.0, "alpha_deg": 4.0})
    with pytest.raises(ValueError):
        run_embedded_3d_cfd_fea({"airspeed_m_s": 22.0, "total_mass_kg": -1.0})

    # Smooth continuous wave drag across Mach 1.15 boundary (no drop to 0)
    m_114 = run_embedded_3d_cfd_fea({"airspeed_m_s": 388.0, "mach": 1.14, "alpha_deg": 2.0})
    m_116 = run_embedded_3d_cfd_fea({"airspeed_m_s": 395.0, "mach": 1.16, "alpha_deg": 2.0})
    assert m_116["integrated_cd"] > m_114["cd_induced"] + 0.02
    assert math.isfinite(m_116["fea_equilibrium_rel_res"]) and m_116["fea_equilibrium_rel_res"] < 1e-6

    stall_case = run_embedded_3d_cfd_fea({"airspeed_m_s": 24.0, "alpha_deg": 18.0})
    prop_blown = run_embedded_3d_cfd_fea({"airspeed_m_s": 24.0, "alpha_deg": 5.0, "rotor_rpm": 7200.0, "prop_diameter_m": 0.40})
    assert stall_case["bl_separation_frac"] > sub["bl_separation_frac"]
    assert prop_blown["propwash_boost_factor"] > 1.01
    assert prop_blown["integrated_lift_n"] > sub["integrated_lift_n"] * 0.25

    # Tapered/swept solid voxel carving omits empty outer bounding-box corners
    assert sub["n_solid_elems"] < 10 * 18 * 4

    in_p = tmp_path / "in.json"
    out_p = tmp_path / "out.json"
    field_p = tmp_path / "field.json"
    in_p.write_text(
        json.dumps(
            {
                "airspeed_m_s": 20.0,
                "alpha_deg": 5.5,
                "total_mass_kg": 2.4,
                "field_out_path": str(field_p),
                "export_dir": str(tmp_path / "exp"),
            }
        ),
        encoding="utf-8",
    )
    proc = subprocess.run(
        [sys.executable, str(ROOT / "scripts/lab_project.py"), "embedded-cfd-fea", str(in_p), str(out_p)],
        capture_output=True,
        text=True,
        check=True,
    )
    assert proc.returncode == 0
    assert field_p.is_file()
    data = json.loads(field_p.read_text(encoding="utf-8"))
    assert data["n_solid_elems"] > 64 and data["field_mode"] == "EMBEDDED_3D_VLM_AND_C3D8I_FEM"
    assert data["load_transfer_force_error_n"] < 1e-8
    exp_of = tmp_path / "exp" / "openfoam_case"
    assert "aircraft_wall" in (exp_of / "constant/polyMesh/boundary").read_text(encoding="utf-8")
    assert "aircraft_wall { type noSlip; }" in (exp_of / "0/U").read_text(encoding="utf-8")

    # User-authored FEA boundary condition override (xmin clamp)
    bc_res = run_embedded_3d_cfd_fea({"airspeed_m_s": 22.0, "alpha_deg": 5.0, "bc_regions": [{"patch": "xmin"}]})
    assert bc_res["bc_summary"] == ["xmin"] and bc_res["peak_von_mises_mpa"] > 0.0
