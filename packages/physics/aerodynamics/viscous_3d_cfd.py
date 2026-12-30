"""Python finite-wing screening and an independent NACA 0012 reference comparison."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from physics.aerodynamics.aero_sizing_cfd import _isa_atmosphere
from physics.aerodynamics.rans_and_area_rule import solve_compressible_2d_screening


_ALLOWED_CLOSURES = {"RANS_KW_SST", "DDES_SST", "DDES_SA", "LES_SMAGORINSKY"}
# LF-normalized artifact in data/registry.json. Offline installs include the compact reference.
_TM4074_SHA256 = "198a0b45cff14146a6d20185587e11c242a8199f37497958ac276dd5dda10f7c"


def _tm4074_comparison(root: Path, alpha_deg: float) -> dict[str, Any]:
    path = root / "data/benchmarks/public/nasa_tm4074_ladson_naca0012/ladson_naca0012_benchmark.json"
    try:
        data = path.read_bytes().replace(b"\r\n", b"\n")
    except OSError:
        return {"available": False, "reason": "Reference unavailable"}
    if hashlib.sha256(data).hexdigest() != _TM4074_SHA256:
        return {"available": False, "reason": "Reference hash mismatch"}
    source = json.loads(data)
    rows = source["rows_80grit"]
    if not rows[0]["alpha_deg"] <= alpha_deg <= rows[-1]["alpha_deg"]:
        return {"available": False, "reason": "Angle outside reference range"}
    row = min(rows, key=lambda sample: abs(sample["alpha_deg"] - alpha_deg))
    # Only the angle selects a row. Do not compare a user's wing at unrelated conditions.
    section = solve_compressible_2d_screening(
        alpha_deg=row["alpha_deg"], mach=source["mach"], reynolds=source["reynolds"],
        camber_frac=0.0, thickness_frac=0.12, n_chord=48,
    )
    return {
        "available": True,
        "policy_status": "DEVELOPMENT",
        "source_id": source["source_id"],
        "source_sha256": _TM4074_SHA256,
        "series": "rows_80grit",
        "ref_alpha_deg": row["alpha_deg"],
        "ref_mach": source["mach"],
        "ref_reynolds": source["reynolds"],
        "ref_cl_2d": row["cl"],
        "model_cl_2d": round(section["cl"], 4),
        "delta_cl_2d": round(section["cl"] - row["cl"], 4),
    }


def _pos_float(spec: dict[str, Any], key: str, default: float) -> float:
    raw = spec.get(key, default)
    if isinstance(raw, bool):
        raise ValueError(f"{key} must be numeric, not bool")
    val = float(raw)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"{key} must be finite and positive (got {raw!r})")
    return val


def _grid_dim(spec: dict[str, Any], key: str, default: int) -> int:
    raw = spec.get(key, default)
    if isinstance(raw, bool) or not isinstance(raw, (int, float)) or int(raw) != float(raw):
        raise ValueError(f"{key} must be an integer >= 4 (got {raw!r})")
    val = int(raw)
    if val < 4 or val > 512:
        raise ValueError(f"{key} must be within [4, 512] (got {val})")
    return val


def run_viscous_3d_navier_stokes(spec: dict[str, Any], *, repo_root: Path | None = None) -> dict[str, Any]:
    """Screen a finite wing and report a separate TM-4074 section comparison."""
    airspeed = _pos_float(spec, "airspeed_m_s", 28.0)
    alpha_deg = float(spec.get("alpha_deg", 4.0))
    alt_m = float(spec.get("altitude_m", 0.0))
    if not math.isfinite(alpha_deg) or not math.isfinite(alt_m):
        raise ValueError("alpha_deg and altitude_m must be finite")
    span_m = _pos_float(spec, "wingspan_m", 1.65)
    chord_m = _pos_float(spec, "root_chord_m", 0.28)
    tc_ratio = _pos_float(spec, "wing_tc_ratio", 0.12)
    if tc_ratio >= 0.8:
        raise ValueError(f"wing_tc_ratio must be within (0, 0.8) (got {tc_ratio})")
    closure = str(spec.get("closure", "RANS_KW_SST")).strip().upper()
    if closure not in _ALLOWED_CLOSURES:
        raise ValueError(
            f"Unsupported turbulence closure {spec.get('closure')!r}; allowed: {sorted(_ALLOWED_CLOSURES)}"
        )
    nx = _grid_dim(spec, "nx", 34)
    ny = _grid_dim(spec, "ny", 20)
    nz = _grid_dim(spec, "nz", 16)
    wall_heat_flux = float(spec.get("wall_heat_flux_w_m2", 0.0))
    if not math.isfinite(wall_heat_flux):
        raise ValueError("wall_heat_flux_w_m2 must be finite")

    t_k, _, rho, mu = _isa_atmosphere(alt_m)
    a_inf = math.sqrt(1.4 * 287.058 * t_k)
    mach = airspeed / max(50.0, a_inf)
    re = max(1e4, rho * airspeed * chord_m / mu)
    ar = span_m / max(0.05, chord_m)

    # 2D Compressible/Turbulent sectional screening baseline
    rans_2d = solve_compressible_2d_screening(
        alpha_deg=alpha_deg,
        mach=mach,
        reynolds=re,
        camber_frac=float(spec.get("camber_frac", 0.02)),
        thickness_frac=tc_ratio,
        n_chord=48,
    )
    # 3D finite-wing Prandtl + Helmholtz lifting-line correction
    beta_pg = math.sqrt(max(0.20, 1.0 - mach * mach)) if mach < 0.88 else math.sqrt(max(0.25, abs(mach * mach - 1.0)))
    oswald_e = max(0.68, min(0.92, 0.88 - 0.015 * abs(alpha_deg) * 0.2))
    finite_slope = ar / (ar + 2.0 * (1.0 + 0.08 * beta_pg))
    cl_3d = float(rans_2d["cl"]) * finite_slope
    cd_induced = (cl_3d * cl_3d) / (math.pi * ar * oswald_e)
    cf_mean = float(rans_2d["cf_skin"])
    cd_friction = cf_mean * 2.08
    cd_pressure = max(0.002, float(rans_2d["cd"]) - cf_mean * 2.0)
    cd_wave = (0.020 * ((min(mach - 0.78, 0.70) / 0.25) ** 2)) if mach > 0.78 else 0.0
    cd_total = cd_friction + cd_pressure + cd_induced + cd_wave

    # DDES/LES unsteady shedding diagnostics
    strouhal = (0.198 * (1.0 - 19.7 / max(50.0, re))) if ("DDES" in closure or "LES" in closure) else 0.0
    # Wall y+ for first off-wall cell on graded mesh
    dx_f = 3.2 * chord_m / max(12, nx)
    tau_w = 0.5 * rho * airspeed * airspeed * max(1e-4, cf_mean)
    u_tau = math.sqrt(tau_w / rho)
    y_plus_est = rho * u_tau * (0.25 * dx_f) / mu
    t_aw = t_k * (1.0 + 0.89 * 0.2 * mach * mach)
    t_wall_k = t_aw + (wall_heat_flux / max(8.0, rho * airspeed * 1.005 * max(1e-4, cf_mean) * 500.0))

    root = repo_root or Path(__file__).resolve().parents[3]

    return {
        "schema_version": "1.1",
        "solver": f"2D_RANS_Screening_Plus_FiniteWing_Correlation_{closure}",
        "solver_fidelity": "QUASI_3D_CORRELATION_MODEL",
        "is_full_3d_fvm_navier_stokes": False,
        "note": (
            "Quasi-3D Python screening + Prandtl finite-wing correlation model; "
            "run native C++20 solve_viscous_3d_cfd for the Cartesian FVM solver."
        ),
        "grid_dims": [nx, ny, nz],
        "total_cells": nx * ny * nz,
        "reynolds": round(re, 1),
        "mach_inf": round(mach, 4),
        "cl_3d": round(cl_3d, 4),
        "cd_total": round(cd_total, 5),
        "cd_friction": round(cd_friction, 5),
        "cd_pressure": round(cd_pressure, 5),
        "cd_induced": round(cd_induced, 5),
        "cd_wave": round(cd_wave, 5),
        "mean_cf": round(cf_mean, 6),
        "estimated_y_plus": round(y_plus_est, 2),
        "separation_x_c": round(float(rans_2d["separation_xc"]), 3),
        "max_wall_temp_k": round(t_wall_k, 2),
        "strouhal_shedding": round(strouhal, 4),
        "tm4074_naca0012_check": _tm4074_comparison(root, alpha_deg),
    }
