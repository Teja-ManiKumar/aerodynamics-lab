"""Tests for custom part design, STL/DXF export, provenance refusal, and assembly part swap."""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys

import pytest

from geometry.part_designer import CustomPartRecipe, build_custom_part, swap_assembly_part

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("diameter, blades", [(0.24, 4), (0.08, 2)])
def test_propeller_preview_counts_blades_once_at_entered_diameter(diameter: float, blades: int) -> None:
    recipe = CustomPartRecipe(
        part_name="Custom propeller", sketch_kind="custom_propeller", length_m=diameter,
        width_m=0.015, thickness_m=0.012, circular_pattern_count=blades,
        density_source="UNVERIFIED_ESTIMATE", hole_radius_m=0.0,
    )
    result = build_custom_part(recipe)
    estimate = blades * 0.45 * (diameter / 2) * recipe.width_m * recipe.thickness_m
    assert result["volume_m3"] == pytest.approx(estimate)
    assert result["unit_volume_m3"] == result["volume_m3"]
    assert result["mass_kg"] == pytest.approx(estimate * recipe.density_kg_m3)
    assert not result["authoritative_brep"]


def test_custom_part_requires_density_provenance() -> None:
    with pytest.raises(ValueError, match="density_source provenance"):
        CustomPartRecipe(part_name="Arm", density_kg_m3=1580.0, density_source="")


@pytest.mark.parametrize("command", ["build-custom-part", "swap-assembly-part"])
@pytest.mark.parametrize("field, value", [
    ("density_source", None),
    ("density_source", False),
    ("part_name", None),
    ("circular_pattern_count", 1.9),
    ("circular_pattern_count", True),
    ("revolve_360", "false"),
    ("density_kg_m3", True),
    ("hole_radius_m", False),
])
def test_worker_rejects_malformed_recipe_before_publishing(command, field, value, tmp_path, monkeypatch):
    from scripts import lab_project

    recipe = {"part_name": "Arm", "density_source": "fixture", field: value}
    request = recipe if command == "build-custom-part" else {
        "parts": [{"name": "old", "mass_kg": 1, "position_m": [0, 0, 0]}],
        "target_part_name": "old",
        "replacement": recipe,
    }
    source, output, error = (tmp_path / name for name in ("in.json", "out.json", "error.json"))
    source.write_text(json.dumps(request), encoding="utf-8")
    monkeypatch.setattr(sys, "argv", ["lab_project.py", command, str(source), str(output), "--error-output", str(error)])
    assert lab_project.main() == 2
    assert not output.exists()
    failure = json.loads(error.read_text(encoding="utf-8"))
    assert failure["status"] == "failed" and field in failure["error"]


@pytest.mark.parametrize("length, radius", [(0.453, 0.008), (0.145, 0), (0.145, 0.01)])
def test_stadium_mesh_without_occt(tmp_path, monkeypatch, length, radius):
    from ezdxf.addons.meshex import stl_readfile

    monkeypatch.setitem(sys.modules, "cadquery", None)
    recipe = CustomPartRecipe("Plate", length_m=length, width_m=0.145, hole_radius_m=radius,
                              density_source="synthetic")
    result = build_custom_part(recipe, tmp_path)
    assert not result["authoritative_brep"] and result["exports"]["step"] is None
    mesh = stl_readfile(result["exports"]["stl"]).diagnose()
    assert mesh.is_closed_surface
    assert mesh.volume() * 1e-9 == pytest.approx(result["volume_m3"], rel=5e-4)


@pytest.mark.parametrize("length, radius", [(0.14, 0), (0.453, 0.0725), (0.453, 0.08)])
def test_stadium_rejects_invalid_geometry(length, radius):
    with pytest.raises(ValueError, match="Rounded plate"):
        CustomPartRecipe("Plate", width_m=0.145, length_m=length, hole_radius_m=radius,
                         density_source="synthetic")


def test_build_custom_part_exports_dxf_and_stl_and_preserves_mass(tmp_path: Path) -> None:
    recipe = CustomPartRecipe(
        part_name="Carbon Arm V2",
        sketch_kind="rounded_plate",
        width_m=0.04,
        length_m=0.25,
        thickness_m=0.01,
        hole_radius_m=0.005,
        circular_pattern_count=4,
        density_kg_m3=1600.0,
        density_source="toray_t300_datasheet",
    )
    out = build_custom_part(recipe, export_dir=tmp_path)
    assert out["mass_kg"] > 0.0
    assert out["physical_validation_status"] == "UNVALIDATED_CUSTOM"
    assert Path(out["exports"]["dxf"]).is_file()
    assert Path(out["exports"]["stl"]).is_file()
    assert "CircularPattern_x4" in out["feature_history"]
    assert out["export_scope"] == "single_member"
    assert not out["authoritative_brep"]
    assert out["volume_m3"] == pytest.approx(4 * out["unit_volume_m3"])


@pytest.mark.parametrize("mass, position", [
    (-0.1, [0, 0, 0]),
    (True, [0, 0, 0]),
    (1.0, "123"),
    (1.0, [1, 2, 3, 4]),
    (1.0, [True, 0, 0]),
    (1.0, [0, 0, math.inf]),
])
def test_assembly_swap_refuses_invalid_retained_mass_properties(mass, position):
    recipe = CustomPartRecipe("Arm", density_source="fixture")
    parts = [{"name": "old", "position_m": [0, 0, 0]},
             {"name": "base", "mass_kg": mass, "position_m": position}]
    with pytest.raises(ValueError, match="mass_kg|position_m"):
        swap_assembly_part(parts, target_part_name="old", replacement=recipe)


def test_assembly_swap_requires_unique_target_and_known_position():
    recipe = CustomPartRecipe("Arm", density_source="fixture")
    old = {"name": "old", "mass_kg": 1.0}
    with pytest.raises(ValueError, match="position_m"):
        swap_assembly_part([old], target_part_name="old", replacement=recipe)
    positioned = dict(old, position_m=[0, 0, 0])
    with pytest.raises(ValueError, match="ambiguous"):
        swap_assembly_part([positioned, positioned], target_part_name="old", replacement=recipe)
    result = swap_assembly_part([old], target_part_name="old", replacement=recipe, replacement_position_m=(1, -1, 2))
    assert result["center_of_mass_m"] == pytest.approx([1, -1, 2])


def test_swap_assembly_part_updates_total_mass_and_cog() -> None:
    parts = [
        {"name": "center_frame", "mass_kg": 1.0, "position_m": [0.0, 0.0, 0.0]},
        {"name": "old_arm", "mass_kg": 0.2, "position_m": [0.3, 0.0, 0.0]},
    ]
    replacement = CustomPartRecipe(
        part_name="Heavy Ducted Arm",
        sketch_kind="ring_duct",
        width_m=0.08,
        length_m=0.20,
        thickness_m=0.012,
        density_kg_m3=1580.0,
        density_source="builtin_cfrp",
    )
    res = swap_assembly_part(parts, target_part_name="old_arm", replacement=replacement, replacement_position_m=(0.4, 0.0, 0.0))
    assert res["new_part"] == "Heavy Ducted Arm"
    assert res["total_mass_kg"] > 1.0
    assert res["center_of_mass_m"][0] > 0.0


def test_cli_build_custom_part_roundtrip(tmp_path: Path) -> None:
    in_path = tmp_path / "part_in.json"
    out_path = tmp_path / "part_out.json"
    for sk in ("airfoil_section", "custom_propeller", "custom_body_shell"):
        in_path.write_text(
            json.dumps(
                {
                    "part_name": f"Custom {sk}",
                    "sketch_kind": sk,
                    "length_m": 0.22,
                    "width_m": 0.04,
                    "thickness_m": 0.012,
                    "circular_pattern_count": 3,
                    "density_kg_m3": 450.0,
                    "density_source": "aircraft_spruce_spec",
                    "export_dir": str(tmp_path / "cad_out"),
                }
            ),
            encoding="utf-8",
        )
        proc = subprocess.run(
            [sys.executable, str(ROOT / "scripts/lab_project.py"), "build-custom-part", str(in_path), str(out_path)],
            capture_output=True,
            text=True,
            check=True,
        )
        assert proc.returncode == 0
        payload = json.loads(out_path.read_text(encoding="utf-8"))
        assert payload["sketch_kind"] == sk
        assert payload["mass_kg"] > 0.0
        assert Path(payload["exports"]["dxf"]).is_file()
        assert Path(payload["exports"]["stl"]).is_file()
