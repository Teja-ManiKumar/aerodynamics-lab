"""Comprehensive CAD verification for Section 2: SAT/XCAF Assemblies, Fasteners, EWIS Harness, ECAD IDF 3.0 & HLR/MBD Drawings."""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "packages"))

from geometry.drawing_mbd import export_engineering_drawing_mbd
from geometry.ecad_mcad import build_ecad_pcb_occt, export_idf_emn_emp, parse_idf_emn_emp
from geometry.ewis_harness import build_ewis_3d_bundle_step, evaluate_ewis_harness, export_ewis_nailboard_svg_dxf
from geometry.mechanical_mates import export_assembly_step_xcaf, solve_mechanical_mates, sweep_mate_envelope
from geometry.standard_library import evaluate_bolted_joint_mechanics, generate_fastener_stack_instances


def test_sat_obb_collision_sweep_exploded_and_xcaf_assembly_step(tmp_path: Path) -> None:
    cq = pytest.importorskip("cadquery")

    # Two slender bars overlapping when rotated onto crossing diagonal via SAT OBB
    q45 = [math.cos(math.radians(22.5)), 0.0, 0.0, math.sin(math.radians(22.5))]
    asm_spec = {
        "assembly_name": "VTOL_Tilt_Subassembly",
        "exploded_factor": 0.5,
        "bodies": [
            {"id": "hub", "name": "Hub Chassis", "subassembly_id": "Airframe", "mass_kg": 0.8, "half_extents_m": [0.06, 0.06, 0.03], "grounded": True},
            {"id": "boom_l", "name": "Tilt Boom", "subassembly_id": "Propulsion_Left", "mass_kg": 0.3, "half_extents_m": [0.08, 0.015, 0.015], "local_quat_wxyz": q45},
            {"id": "guard_l", "name": "Carbon Guard", "subassembly_id": "Propulsion_Left", "mass_kg": 0.12, "half_extents_m": [0.015, 0.08, 0.015]},
        ],
        "mates": [
            {"id": "j_boom", "kind": "revolute", "parent_body": "hub", "child_body": "boom_l", "anchor_parent_m": [0.0, 0.14, 0.0], "axis_local": [0.0, 1.0, 0.0], "drive_value": 15.0, "limit_min": -30.0, "limit_max": 90.0},
            {"id": "j_guard", "kind": "rigid", "parent_body": "hub", "child_body": "guard_l", "anchor_parent_m": [0.02, 0.15, 0.0]},
        ],
    }
    sol = solve_mechanical_mates(asm_spec)
    assert sol["collision_method"] == "SAT_15_AXIS_OBB"
    assert sol["any_interference"] is True
    assert ["boom_l", "guard_l"] in sol["interference_pairs"]
    assert sol["body_poses"][1]["exploded_pos_m"] != sol["body_poses"][1]["world_pos_m"]

    env = sweep_mate_envelope(asm_spec, steps=7)
    assert env["swept_interference"] is True
    assert env["steps_evaluated"] == 7

    # Move guard clear and export hierarchical XCAF assembly STEP
    asm_spec["exploded_factor"] = 0.0
    asm_spec["mates"][1]["anchor_parent_m"] = [0.22, 0.15, 0.0]
    sol_ok = solve_mechanical_mates(asm_spec)
    assert sol_ok["any_interference"] is False

    step_p = tmp_path / "vtol_subasm.step"
    xcaf = export_assembly_step_xcaf(asm_spec, step_p)
    assert xcaf["exported"] is True
    assert xcaf["subassembly_count"] == 2
    assert xcaf["component_count"] == 3
    imp = cq.importers.importStep(str(step_p))
    assert len(imp.solids().vals()) == 3
    step_txt = step_p.read_text(encoding="utf-8", errors="ignore")
    assert "Propulsion_Left" in step_txt and "Tilt Boom" in step_txt


@pytest.mark.parametrize("operation", ["sweep", "step"])
def test_inconsistent_assembly_refuses_sweep_and_step_export(tmp_path: Path, operation: str) -> None:
    spec = {
        "bodies": [{"id": "base", "grounded": True}, {"id": "link"}],
        "mates": [
            {"id": "mount_a", "kind": "rigid", "parent_body": "base", "child_body": "link",
             "anchor_parent_m": [0.3, 0.0, 0.0]},
            {"id": "mount_b", "kind": "rigid", "parent_body": "base", "child_body": "link",
             "anchor_parent_m": [0.5, 0.0, 0.0]},
        ],
    }
    assert solve_mechanical_mates(spec)["valid"] is False
    step_path = tmp_path / "invalid.step"
    if operation == "step":
        pytest.importorskip("cadquery")
    with pytest.raises(ValueError, match="Invalid kinematic solution"):
        if operation == "sweep":
            sweep_mate_envelope(spec, steps=3)
        else:
            export_assembly_step_xcaf(spec, step_path)
    assert not step_path.exists()


def test_fastener_torque_preload_bearing_tearout_and_pattern_stacks() -> None:
    safe_j = evaluate_bolted_joint_mechanics({
        "thread_size": "M4",
        "titanium_grade5": False,
        "fasteners_per_joint": 4,
        "shear_load_n": 1800.0,
        "tension_load_n": 800.0,
        "plate_thickness_m": 0.004,
        "edge_distance_m": 0.010,
        "nut_factor_k": 0.20,
    })
    assert safe_j["joint_safe"] is True
    assert safe_j["recommended_torque_nm"] > 2.5
    assert safe_j["bearing_fos"] > 2.0
    assert safe_j["tearout_fos"] > 1.5
    assert safe_j["combined_interaction_ratio"] < 0.25

    bad_j = evaluate_bolted_joint_mechanics({
        "thread_size": "M2",
        "fasteners_per_joint": 1,
        "shear_load_n": 1600.0,
        "tension_load_n": 1400.0,
        "plate_thickness_m": 0.001,
    })
    assert bad_j["joint_safe"] is False

    pat = generate_fastener_stack_instances({"thread_size": "M3", "pattern": "circular", "count": 4, "pcd_m": 0.028})
    assert pat["bom_counts"] == {"bolt": 4, "washer": 4, "locknut": 4}
    assert len(pat["instances"]) == 12
    assert abs(pat["positions_m"][0][0] - 0.014) < 1e-6


def test_ewis_3d_routing_derating_emi_bend_radius_and_nailboard(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")
    ezdxf = pytest.importorskip("ezdxf")

    spec = {
        "ambient_temp_c": 45.0,
        "altitude_m": 3000.0,
        "slack_pct": 5.0,
        "keepout_boxes": [
            {"id": "lipobox", "center_m": [0.0, 0.0, 0.02], "half_extents_m": [0.03, 0.03, 0.02]},
        ],
        "nodes": [
            {"id": "BATT", "pos_m": [-0.10, 0.0, 0.02]},
            {"id": "ESC", "pos_m": [0.10, 0.0, 0.02]},
            {"id": "FC", "pos_m": [0.02, 0.05, 0.05]},
        ],
        "wires": [
            {"id": "W_PWR", "from_node": "BATT", "from_pin": "1", "to_node": "ESC", "to_pin": "1", "awg": 12, "current_a": 22.0, "signal_class": "POWER_HV"},
            {"id": "W_CAN", "from_node": "FC", "from_pin": "CANH", "to_node": "ESC", "to_pin": "RX", "awg": 22, "current_a": 0.3, "signal_class": "CAN_BUS", "shielded": False},
        ],
    }
    ev = evaluate_ewis_harness(spec)
    assert ev["obstacle_detours"] >= 1
    assert ev["derating_factor"] < 1.0
    assert ev["all_ampacity_ok"] is True
    assert ev["emi_compliant"] is False
    assert len(ev["emi_warnings"]) == 1

    nb = export_ewis_nailboard_svg_dxf(ev, tmp_path / "ewis")
    assert Path(nb["svg"]).exists()
    dxf_doc = ezdxf.readfile(nb["dxf"])
    assert len(list(dxf_doc.modelspace())) >= 6

    step_p = tmp_path / "ewis" / "harness_bundle.step"
    assert build_ewis_3d_bundle_step(ev, step_p) is True
    assert step_p.exists()

    # Verify tight U-turn triggers bend-radius violation
    tight = evaluate_ewis_harness({
        "nodes": [{"id": "A", "pos_m": [0.0, 0.0, 0.0]}, {"id": "B", "pos_m": [0.05, 0.0, 0.0]}],
        "wires": [{"id": "W_SHARP", "from_node": "A", "to_node": "B", "awg": 12, "current_a": 5.0, "via_nodes": [[0.005, 0.004, 0.0], [0.0, 0.004, 0.0]]}],
    })
    assert tight["all_bend_radius_ok"] is False


def test_harness_checks_between_samples_and_fails_closed_at_blocked_connector(tmp_path: Path) -> None:
    cq = pytest.importorskip("cadquery")
    spec = {
        "nodes": [{"id": "A", "pos_m": [0, 0, 0]}, {"id": "B", "pos_m": [1, 0, 0]}],
        "wires": [{"from_node": "A", "to_node": "B", "awg": 16, "current_a": 3}],
        "keepout_boxes": [{"id": "tab", "center_m": [0.05, 0, 0], "half_extents_m": [0.002, 0.003, 0.003]}],
    }
    routed = evaluate_ewis_harness(spec)
    assert routed["obstacle_detours"] == 1
    assert routed["all_route_clearance_ok"]
    assert routed["wires"][0]["geom_length_m"] > 1
    assert routed["compliance_status"] == "SCREEN_PASS_UNVALIDATED"
    path = tmp_path / "preview.step"
    assert build_ewis_3d_bundle_step(routed, path)
    cable = cq.importers.importStep(str(path)).val()
    keepout = cq.Solid.makeBox(4, 6, 6, cq.Vector(48, -3, -3))
    assert cable.isValid()
    assert cable.distance(keepout) > 6
    assert cable.BoundingBox().zlen < 30
    valid_bytes = path.read_bytes()

    spec["keepout_boxes"][0]["center_m"][0] = 0
    blocked = evaluate_ewis_harness(spec)
    assert not blocked["all_route_clearance_ok"]
    assert blocked["compliance_status"] == "NON_COMPLIANT"
    artifact = tmp_path / "blocked.step"
    assert build_ewis_3d_bundle_step(blocked, artifact) is False
    assert not artifact.exists()
    assert build_ewis_3d_bundle_step(blocked, path) is False
    assert path.read_bytes() == valid_bytes


def test_ecad_idf_roundtrip_3d_pcb_and_drc(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")

    spec = {
        "board_name": "Autopilot_H7",
        "board_width_mm": 80.0,
        "board_length_mm": 44.0,
        "board_thickness_mm": 1.6,
        "enclosure_top_clearance_mm": 12.0,
        "holes": [{"diam_mm": 3.2, "x_mm": -34.0, "y_mm": -16.0}, {"diam_mm": 3.2, "x_mm": 34.0, "y_mm": 16.0}],
        "components": [
            {"refdes": "U1", "package": "STM32H7", "x_mm": 0.0, "y_mm": 0.0, "width_mm": 14.0, "length_mm": 14.0, "height_mm": 2.0, "side": "TOP", "power_w": 1.4},
            {"refdes": "J1", "package": "JST_GH", "x_mm": -20.0, "y_mm": 0.0, "width_mm": 10.0, "length_mm": 6.0, "height_mm": 4.2, "side": "TOP", "power_w": 0.1},
        ],
    }
    idf = export_idf_emn_emp(spec, tmp_path / "idf")
    parsed = parse_idf_emn_emp(Path(idf["emn"]).read_text(encoding="utf-8"), Path(idf["emp"]).read_text(encoding="utf-8"))
    assert len(parsed["holes"]) == 2
    assert len(parsed["components"]) == 2
    assert abs(parsed["components"][0]["height_mm"] - 2.0) < 1e-6

    res = build_ecad_pcb_occt(spec, export_dir=tmp_path / "pcb_out")
    assert res["drc_passed"] is True
    assert Path(res["step_path"]).exists()

    # Intrude component on mounting hole -> DRC failure
    bad_spec = dict(spec)
    bad_spec["components"] = [{"refdes": "C_BAD", "package": "ELEC", "x_mm": -34.0, "y_mm": -15.5, "width_mm": 8.0, "length_mm": 8.0, "height_mm": 14.0, "side": "TOP"}]
    bad_res = build_ecad_pcb_occt(bad_spec)
    assert bad_res["drc_passed"] is False
    assert len(bad_res["drc_violations"]) >= 2


def test_missing_step_cannot_fall_back_to_example_drawing(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")
    with pytest.raises(FileNotFoundError):
        export_engineering_drawing_mbd({"step_path": str(tmp_path / "missing.step")}, tmp_path)
    assert not list(tmp_path.iterdir())


def test_hlr_engineering_drawing_section_bom_mbd_and_cli(tmp_path: Path) -> None:
    pytest.importorskip("cadquery")
    ezdxf = pytest.importorskip("ezdxf")

    dwg = export_engineering_drawing_mbd({
        "title": "Motor Arm & Bracket",
        "drawing_number": "DWG-ARM-101",
        "revision": "B",
        "width_mm": 85.0,
        "depth_mm": 50.0,
        "height_mm": 22.0,
    }, out_dir=tmp_path / "dwg")
    assert dwg["views_visible_edge_counts"]["TOP (THIRD ANGLE)"] >= 4
    assert dwg["views_hidden_edge_counts"]["FRONT"] >= 1
    assert dwg["section_cut_curves"] >= 4
    assert dwg["section_hatch_lines"] >= 2
    assert len(dwg["pmi"]["feature_control_frames"]) == 4

    dxf_doc = ezdxf.readfile(dwg["dxf_path"])
    layer_names = {ly.dxf.name for ly in dxf_doc.layers}
    assert {"VISIBLE", "HIDDEN", "SECTION_CUT", "HATCH", "DIM_GDT", "BALLOONS", "BOM_TABLE"}.issubset(layer_names)
    svg_txt = Path(dwg["svg_path"]).read_text(encoding="utf-8")
    assert "SECTION A-A" in svg_txt and "DWG-ARM-101 REV B" in svg_txt
    assert "Motor Arm &amp; Bracket" in svg_txt
    assert "EXAMPLE DRILLED BLOCK" in svg_txt and "Released" not in svg_txt
    assert any("EXAMPLE DRILLED BLOCK" in t.dxf.text for t in dxf_doc.modelspace().query("TEXT"))
    pmi_data = json.loads(Path(dwg["mbd_pmi_json"]).read_text(encoding="utf-8"))
    assert pmi_data["geometry_source"] == "EXAMPLE_DRILLED_BLOCK"
    assert pmi_data["qualification"] == "ILLUSTRATIVE_ONLY"
    assert pmi_data["standard"].startswith("ASME Y14.5")

    # End-to-end CLI invocation check for drawing-mbd + fastener-joint
    fj_in = tmp_path / "fj_in.json"
    fj_out = tmp_path / "fj_out.json"
    fj_in.write_text(json.dumps({"thread_size": "M4", "shear_load_n": 900.0}), encoding="utf-8")
    proc = subprocess.run([sys.executable, str(ROOT / "scripts/lab_project.py"), "fastener-joint", str(fj_in), str(fj_out)], capture_output=True, text=True)
    assert proc.returncode == 0, proc.stderr
    assert json.loads(fj_out.read_text(encoding="utf-8"))["joint_safe"] is True
