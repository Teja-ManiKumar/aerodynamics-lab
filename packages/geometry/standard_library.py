"""Python loader and BOM evaluator for the expanded Standard Part & Propulsion Library."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

_CATALOG_PATH = Path(__file__).resolve().parents[2] / "data" / "components" / "standards" / "standard_library_catalog.json"


def load_standard_library() -> dict[str, Any]:
    """Load the full JSON catalog of standard parts, fasteners, bearings, tubes, and propulsors."""
    return json.loads(_CATALOG_PATH.read_text(encoding="utf-8"))


def list_standard_library(category: str | None = None, query: str | None = None) -> list[dict[str, Any]]:
    """Filter standard library items by category and/or case-insensitive query."""
    items = load_standard_library().get("items", [])
    cat_l = (category or "").strip().lower()
    q_l = (query or "").strip().lower()
    out: list[dict[str, Any]] = []
    for item in items:
        if cat_l and cat_l != "all" and item.get("category", "").lower() != cat_l:
            continue
        if q_l and q_l not in item.get("name", "").lower() and q_l not in item.get("id", "").lower():
            continue
        out.append(item)
    return out


def get_standard_part(part_id: str) -> dict[str, Any]:
    """Retrieve a single standard part specification by ID."""
    for item in load_standard_library().get("items", []):
        if item.get("id") == part_id:
            return item
    raise KeyError(f"Unknown standard library part id: {part_id}")


def build_standard_bom_summary(part_ids: list[str]) -> dict[str, Any]:
    """Summarize total SI mass, part count, and provenance breakdown for inserted library parts."""
    catalog = {it["id"]: it for it in load_standard_library().get("items", [])}
    total_mass_kg = 0.0
    resolved: list[dict[str, Any]] = []
    for pid in part_ids:
        if pid not in catalog:
            raise KeyError(f"Unknown standard library part id: {pid}")
        it = catalog[pid]
        total_mass_kg += float(it["mass_kg"])
        resolved.append({"id": pid, "name": it["name"], "category": it["category"], "mass_kg": float(it["mass_kg"]), "provenance": it["provenance"]})
    return {
        "schema_version": "1.0",
        "count": len(resolved),
        "total_mass_kg": round(total_mass_kg, 6),
        "items": resolved,
    }


_FASTENER_DB = {
    "M2": {"d_m": 0.0020, "shear_n": 1490.0, "tensile_n": 2530.0, "bolt_kg": 0.000255, "washer_kg": 0.00008, "nut_kg": 0.00018},
    "M2.5": {"d_m": 0.0025, "shear_n": 2440.0, "tensile_n": 4130.0, "bolt_kg": 0.000525, "washer_kg": 0.00012, "nut_kg": 0.00028},
    "M3": {"d_m": 0.0030, "shear_n": 3620.0, "tensile_n": 6140.0, "bolt_kg": 0.001000, "washer_kg": 0.00018, "nut_kg": 0.00042},
    "M4": {"d_m": 0.0040, "shear_n": 6320.0, "tensile_n": 10700.0, "bolt_kg": 0.002300, "washer_kg": 0.00032, "nut_kg": 0.00085},
    "M5": {"d_m": 0.0050, "shear_n": 10220.0, "tensile_n": 17300.0, "bolt_kg": 0.004000, "washer_kg": 0.00052, "nut_kg": 0.00140},
    "M6": {"d_m": 0.0060, "shear_n": 14470.0, "tensile_n": 24500.0, "bolt_kg": 0.007600, "washer_kg": 0.00085, "nut_kg": 0.00240},
}


def evaluate_bolted_joint_mechanics(spec: dict[str, Any]) -> dict[str, Any]:
    """VDI 2230 / MIL-HDBK-5 fastener torque-tension, bearing, tearout & combined shear-tension check."""
    import math

    size = str(spec.get("thread_size", "M3")).upper()
    row = _FASTENER_DB.get(size, _FASTENER_DB["M3"])
    ti = bool(spec.get("titanium_grade5", False))
    mat_scale = 0.79 if ti else 1.0
    mass_scale = 0.57 if ti else 1.0
    n_bolts = max(1, int(spec.get("fasteners_per_joint", 4)))
    fv_tot = abs(float(spec.get("shear_load_n", 120.0)))
    ft_tot = abs(float(spec.get("tension_load_n", 0.0)))
    t_plate = max(1e-4, float(spec.get("plate_thickness_m", 0.004)))
    edge_dist = max(row["d_m"], float(spec.get("edge_distance_m", 0.008)))
    br_allow = max(50.0, float(spec.get("plate_bearing_allow_mpa", 520.0))) * 1e6
    shear_plate_allow = br_allow * 0.45
    nut_k = max(0.08, min(0.35, float(spec.get("nut_factor_k", 0.20))))

    v_allow = row["shear_n"] * mat_scale
    t_allow = row["tensile_n"] * mat_scale
    fv = fv_tot / n_bolts
    ft = ft_tot / n_bolts
    preload_n = 0.65 * t_allow
    torque_nm = nut_k * row["d_m"] * preload_n
    shear_fos = v_allow / max(0.25, fv)
    tension_fos = t_allow / max(0.25, ft)
    bearing_cap_n = t_plate * row["d_m"] * br_allow
    bearing_fos = bearing_cap_n / max(0.25, fv)
    tearout_cap_n = 2.0 * t_plate * max(1e-4, edge_dist - 0.5 * row["d_m"]) * shear_plate_allow
    tearout_fos = tearout_cap_n / max(0.25, fv)
    interaction = (fv / v_allow) ** 2 + (ft / t_allow) ** 2
    stack_mass_kg = n_bolts * (row["bolt_kg"] + 2.0 * row["washer_kg"] + row["nut_kg"]) * mass_scale
    ok = shear_fos >= 1.50 and bearing_fos >= 1.25 and tearout_fos >= 1.25 and interaction <= 1.0 and math.isfinite(torque_nm)

    return {
        "schema_version": "1.0",
        "thread_size": size,
        "material": "Ti-6Al-4V" if ti else "ISO 898-1 Class 12.9",
        "fasteners_per_joint": n_bolts,
        "recommended_torque_nm": round(torque_nm, 3),
        "bolt_preload_n": round(preload_n, 2),
        "shear_fos": round(shear_fos, 3),
        "tension_fos": round(tension_fos, 3),
        "bearing_fos": round(bearing_fos, 3),
        "tearout_fos": round(tearout_fos, 3),
        "combined_interaction_ratio": round(interaction, 5),
        "hardware_stack_mass_kg": round(stack_mass_kg, 6),
        "joint_safe": ok,
    }


def generate_fastener_stack_instances(spec: dict[str, Any]) -> dict[str, Any]:
    """Generate patterned [Bolt + Washers + Locknut] stack coordinates for assembly layout & BOM."""
    import math

    size = str(spec.get("thread_size", "M3")).upper()
    row = _FASTENER_DB.get(size, _FASTENER_DB["M3"])
    pattern = str(spec.get("pattern", "circular")).lower()
    center = [float(v) for v in spec.get("center_m", [0.0, 0.0, 0.0])]
    count = max(1, int(spec.get("count", 4)))
    pcd_m = max(0.004, float(spec.get("pcd_m", 0.025)))
    dx_m = float(spec.get("dx_m", 0.020))
    dy_m = float(spec.get("dy_m", 0.0))

    coords: list[list[float]] = []
    if pattern == "linear":
        for i in range(count):
            coords.append([round(center[0] + i * dx_m, 6), round(center[1] + i * dy_m, 6), round(center[2], 6)])
    else:
        r = 0.5 * pcd_m
        for i in range(count):
            ang = 2.0 * math.pi * i / count
            coords.append([round(center[0] + r * math.cos(ang), 6), round(center[1] + r * math.sin(ang), 6), round(center[2], 6)])

    instances = []
    bom = {"bolt": 0, "washer": 0, "locknut": 0}
    total_mass = 0.0
    for i, pos in enumerate(coords):
        instances.append({"id": f"bolt_{i}", "part": f"ISO 4762 {size} Bolt", "pos_m": pos, "mass_kg": row["bolt_kg"]})
        instances.append({"id": f"washer_top_{i}", "part": f"ISO 7089 {size} Washer", "pos_m": pos, "mass_kg": row["washer_kg"]})
        instances.append({"id": f"nut_{i}", "part": f"ISO 7040 {size} Nyloc Nut", "pos_m": [pos[0], pos[1], round(pos[2] - 0.004, 6)], "mass_kg": row["nut_kg"]})
        bom["bolt"] += 1
        bom["washer"] += 1
        bom["locknut"] += 1
        total_mass += row["bolt_kg"] + row["washer_kg"] + row["nut_kg"]

    return {
        "schema_version": "1.0",
        "thread_size": size,
        "pattern": pattern,
        "positions_m": coords,
        "instances": instances,
        "bom_counts": bom,
        "total_hardware_mass_kg": round(total_mass, 6),
    }
