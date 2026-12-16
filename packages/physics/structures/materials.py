"""Structural material database loader (data/components/materials.json).

Every material carries source + uncertainty; a structural check or mass-property
computation that lacks a finite positive density or a valid source must fail closed
("unknown property", not "pass").
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from aeroforge_schemas.component import SOURCED, UNVERIFIED_ESTIMATE


@dataclass(frozen=True)
class MaterialProps:
    id: str
    name: str
    density_kg_m3: float
    youngs_modulus_pa: float
    yield_strength_pa: float
    ultimate_tensile_strength_pa: float
    source: str
    uncertainty_pct: float
    notes: str
    status: str = SOURCED
    physical_identity: dict[str, Any] = field(default_factory=dict)
    units: dict[str, str] = field(default_factory=dict)
    operating_limits: dict[str, float | int] = field(default_factory=dict)
    parameter_provenance: dict[str, Any] = field(default_factory=dict)
    poisson_ratio: float | None = None
    thermal_expansion_per_k: float | None = None
    thermal_conductivity_w_mk: float | None = None
    specific_heat_j_kgk: float | None = None
    version: str = "1.0"
    category: str = ""


def _optional_float(entry: dict[str, Any], key: str, mat_id: str) -> float | None:
    val = entry.get(key)
    if val is None:
        return None
    if isinstance(val, bool) or not math.isfinite(float(val)):
        raise ValueError(f"material {mat_id!r}: {key} must be a finite number")
    return float(val)


def validate_operating_temperature(material: MaterialProps, temp_c: float) -> float:
    """Fail closed when operating temperature is nonfinite or outside declared material limits."""
    if isinstance(temp_c, bool) or not math.isfinite(float(temp_c)):
        raise ValueError(f"material {material.id!r}: operating temperature must be finite")
    t = float(temp_c)
    if t + 273.15 <= 0.0:
        raise ValueError(f"material {material.id!r}: temperature {t} C is below absolute zero")
    limits = material.operating_limits or {}
    t_min = limits.get("min_service_temp_c")
    t_max = limits.get("max_service_temp_c")
    if t_min is not None and t < float(t_min):
        raise ValueError(
            f"material {material.id!r}: temperature {t:.2f} C below min_service_temp_c={float(t_min):.2f} C"
        )
    if t_max is not None and t > float(t_max):
        raise ValueError(
            f"material {material.id!r}: temperature {t:.2f} C exceeds max_service_temp_c={float(t_max):.2f} C"
        )
    return t


def require_thermal_properties(
    material: MaterialProps, *, temp_c: float | None = None
) -> tuple[float, float, float]:
    """Return (cte_per_k, k_w_mk, cp_j_kgk) or raise ValueError if any thermal property is missing/invalid."""
    if temp_c is not None:
        validate_operating_temperature(material, temp_c)
    if (
        material.thermal_expansion_per_k is None
        or material.thermal_conductivity_w_mk is None
        or material.specific_heat_j_kgk is None
    ):
        raise ValueError(f"material {material.id!r}: missing required thermal properties")
    if (
        not math.isfinite(material.thermal_expansion_per_k)
        or not math.isfinite(material.thermal_conductivity_w_mk)
        or material.thermal_conductivity_w_mk <= 0.0
        or not math.isfinite(material.specific_heat_j_kgk)
        or material.specific_heat_j_kgk <= 0.0
    ):
        raise ValueError(f"material {material.id!r}: thermal conductivity and specific heat must be finite > 0")
    return (
        material.thermal_expansion_per_k,
        material.thermal_conductivity_w_mk,
        material.specific_heat_j_kgk,
    )


def load_materials(materials_json: Path | str) -> dict[str, MaterialProps]:
    path = Path(materials_json)
    raw = json.loads(path.read_text(encoding="utf-8"))
    version = str(raw.get("version", "0.1"))
    out: dict[str, MaterialProps] = {}
    for m in raw["materials"]:
        mat_id = m.get("id", "<unknown>")
        density = m.get("density_kg_m3")
        if density is None or isinstance(density, bool) or not math.isfinite(float(density)) or float(density) <= 0.0:
            raise ValueError(f"material {mat_id!r}: missing or non-positive density_kg_m3")
        source = m.get("source")
        if not isinstance(source, str) or not source.strip():
            raise ValueError(f"material {mat_id!r}: missing density/material source")
        if "uncertainty_pct" not in m or m["uncertainty_pct"] is None:
            raise ValueError(f"material {mat_id!r}: missing uncertainty_pct")
        unc = float(m["uncertainty_pct"])
        if not math.isfinite(unc) or unc < 0.0:
            raise ValueError(f"material {mat_id!r}: uncertainty_pct must be finite and >= 0")

        e_mod = float(m["youngs_modulus_pa"])
        ys = float(m["yield_strength_pa"])
        uts = float(m["ultimate_tensile_strength_pa"])
        if not (math.isfinite(e_mod) and e_mod > 0.0 and math.isfinite(ys) and ys > 0.0 and math.isfinite(uts) and uts > 0.0):
            raise ValueError(f"material {mat_id!r}: mechanical moduli and strengths must be finite > 0")

        nu = _optional_float(m, "poisson_ratio", mat_id)
        if nu is not None and not (-1.0 < nu < 0.5):
            raise ValueError(f"material {mat_id!r}: poisson_ratio={nu} must satisfy -1 < nu < 0.5")
        cte = _optional_float(m, "thermal_expansion_per_k", mat_id)
        k_th = _optional_float(m, "thermal_conductivity_w_mk", mat_id)
        if k_th is not None and k_th <= 0.0:
            raise ValueError(f"material {mat_id!r}: thermal_conductivity_w_mk must be > 0")
        cp = _optional_float(m, "specific_heat_j_kgk", mat_id)
        if cp is not None and cp <= 0.0:
            raise ValueError(f"material {mat_id!r}: specific_heat_j_kgk must be > 0")

        limits = dict(m.get("operating_limits") or {})
        if "min_service_temp_c" in limits and "max_service_temp_c" in limits:
            if float(limits["min_service_temp_c"]) >= float(limits["max_service_temp_c"]):
                raise ValueError(f"material {mat_id!r}: invalid operating_limits temperature bounds")

        estimated = bool(m.get("estimated", False))
        status = str(m.get("status") or (UNVERIFIED_ESTIMATE if estimated else SOURCED))
        out[m["id"]] = MaterialProps(
            id=m["id"],
            name=m["name"],
            density_kg_m3=float(density),
            youngs_modulus_pa=e_mod,
            yield_strength_pa=ys,
            ultimate_tensile_strength_pa=uts,
            source=source.strip(),
            uncertainty_pct=unc,
            notes=m.get("notes", ""),
            status=status,
            physical_identity=dict(m.get("physical_identity") or {}),
            units=dict(m.get("units") or {}),
            operating_limits=limits,
            parameter_provenance=dict(m.get("parameter_provenance") or {}),
            poisson_ratio=nu,
            thermal_expansion_per_k=cte,
            thermal_conductivity_w_mk=k_th,
            specific_heat_j_kgk=cp,
            version=version,
            category=str(m.get("category", "")),
        )
    return out


def derived_isotropic_moduli(
    material: MaterialProps, *, allow_homogenized_composite: bool = False
) -> dict[str, float | str]:
    """Compute isotropic G = E/[2(1+nu)] and K = E/[3(1-2nu)] with strict domain & category checks."""
    if material.category == "composite" and not allow_homogenized_composite:
        raise ValueError(
            f"material {material.id!r}: scalar isotropic G/K reduction rejected for composite laminate "
            "(explicit directional ply stiffness or allow_homogenized_composite=True required)"
        )
    if material.poisson_ratio is None:
        raise ValueError(f"material {material.id!r}: poisson_ratio required to derive G and K")
    nu = float(material.poisson_ratio)
    e = float(material.youngs_modulus_pa)
    if not (math.isfinite(e) and e > 0.0 and math.isfinite(nu) and -1.0 < nu < 0.5):
        raise ValueError(f"material {material.id!r}: invalid E={e} or nu={nu} for isotropic elasticity")
    g = e / (2.0 * (1.0 + nu))
    k = e / (3.0 * (1.0 - 2.0 * nu))
    return {
        "youngs_modulus_pa": e,
        "poisson_ratio": nu,
        "shear_modulus_pa": g,
        "bulk_modulus_pa": k,
        "constitutive_scope": (
            "HOMOGENIZED_QUASI_ISOTROPIC_SCREEN" if material.category == "composite" else "ISOTROPIC_LINEAR_ELASTIC"
        ),
    }


def evaluate_material_properties_at_temp(material: MaterialProps, temp_c: float) -> dict[str, Any]:
    """Evaluate catalog properties at operating temperature strictly inside service bounds without extrapolation."""
    t_valid = validate_operating_temperature(material, temp_c)
    return {
        "id": material.id,
        "name": material.name,
        "version": material.version,
        "category": material.category,
        "operating_temp_c": t_valid,
        "reference_temp_c": 25.0,
        "temperature_dependence_model": "CONSTANT_WITHIN_SERVICE_BOUNDS_NO_EXTRAPOLATION",
        "density_kg_m3": material.density_kg_m3,
        "youngs_modulus_pa": material.youngs_modulus_pa,
        "poisson_ratio": material.poisson_ratio,
        "yield_strength_pa": material.yield_strength_pa,
        "ultimate_tensile_strength_pa": material.ultimate_tensile_strength_pa,
        "thermal_expansion_per_k": material.thermal_expansion_per_k,
        "thermal_conductivity_w_mk": material.thermal_conductivity_w_mk,
        "specific_heat_j_kgk": material.specific_heat_j_kgk,
        "status": material.status,
        "within_service_bounds": True,
    }
