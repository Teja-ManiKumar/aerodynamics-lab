"""Slice 0D weather software core: spatial turbulence gusts, supported rain/wet drag & CL loss, and icing."""

from __future__ import annotations

import math
from typing import Any

import numpy as np

MAX_SUPPORTED_RAIN_MM_H = 100.0
MIN_SUPPORTED_ICING_TEMP_C = -25.0


def _dryden_scale_lengths_m(altitude_m: float) -> tuple[float, float, float]:
    """MIL-F-8785C / NASA altitude-dependent low-to-medium turbulence scale lengths (L_u, L_v, L_w)."""
    h = max(3.0, float(altitude_m))
    if h >= 533.4:
        return 533.4, 533.4, 533.4
    lw = h
    lu = h / ((0.177 + 0.000823 * h) ** 1.2)
    return float(lu), float(lu), float(lw)


def evaluate_spatial_turbulence(
    *,
    altitude_m: float,
    mean_wind_10m_m_s: tuple[float, float, float],
    turbulence_intensity: float,
    seed: int = 42,
    n_samples: int = 20,
    dt_s: float = 0.25,
    probe_points_m: list[tuple[float, float, float]] | None = None,
) -> dict[str, Any]:
    """Spatially & temporally correlated 3D Dryden AR(1) + Fourier spectral turbulence velocity field."""
    if altitude_m < 0.0 or not 0.0 <= turbulence_intensity <= 0.5:
        raise ValueError("altitude_m must be >= 0 and turbulence_intensity in [0, 0.5]")
    if n_samples < 1 or dt_s <= 0.0:
        raise ValueError("n_samples must be >= 1 and dt_s > 0")
    shear_scale = (max(1.0, altitude_m) / 10.0) ** 0.143
    base = np.array(mean_wind_10m_m_s, dtype=float) * shear_scale
    v_ref = max(2.0, float(np.linalg.norm(base)))
    sigma = max(0.05, v_ref) * turbulence_intensity
    lu, lv, lw = _dryden_scale_lengths_m(altitude_m)

    # Exact discrete Dryden AR(1) temporal filter so consecutive samples are physically correlated
    rng = np.random.default_rng(np.random.PCG64(int(seed)))
    phi = np.array(
        [
            math.exp(-dt_s * v_ref / max(1.0, lu)),
            math.exp(-dt_s * v_ref / max(1.0, lv)),
            math.exp(-dt_s * v_ref / max(1.0, lw)),
        ],
        dtype=float,
    )
    inno_scale = np.sqrt(np.maximum(0.0, 1.0 - phi * phi)) * sigma
    gusts = np.zeros((n_samples, 3), dtype=float)
    state = rng.normal(0.0, sigma, size=3)
    for k in range(n_samples):
        if k > 0:
            state = phi * state + inno_scale * rng.normal(0.0, 1.0, size=3)
        gusts[k] = state

    # Deterministic 3D band-limited random Fourier mode field for rotor-to-rotor spatial correlation
    n_modes = 12
    dirs = rng.normal(0.0, 1.0, size=(n_modes, 3))
    dirs /= np.maximum(1e-9, np.linalg.norm(dirs, axis=1, keepdims=True))
    k_mag = rng.uniform(0.3 / max(2.0, lw), 3.0 / max(1.0, min(lu, lw)), size=n_modes)
    k_vecs = dirs * k_mag[:, None]
    phases = rng.uniform(0.0, 2.0 * math.pi, size=n_modes)
    # Orthogonal tangent polarization vectors e_m per mode (divergence-free k . e_m = 0)
    ref_ax = np.array([0.0, 0.0, 1.0], dtype=float)
    pol = np.cross(dirs, ref_ax)
    bad = np.linalg.norm(pol, axis=1) < 1e-4
    pol[bad] = np.cross(dirs[bad], np.array([1.0, 0.0, 0.0]))
    pol /= np.maximum(1e-9, np.linalg.norm(pol, axis=1, keepdims=True))
    amp = sigma * math.sqrt(2.0 / n_modes)

    probe_velocities: list[list[float]] = []
    if probe_points_m:
        for px, py, pz in probe_points_m:
            x_vec = np.array([float(px), float(py), float(pz)], dtype=float)
            arg = k_vecs @ x_vec + phases
            u_pt = base + amp * np.sum(np.cos(arg)[:, None] * pol, axis=0)
            probe_velocities.append([round(float(v), 5) for v in u_pt])

    lag1_corr = float(phi[0])
    return {
        "schema_version": "1.0",
        "turbulence_model": "Correlated_Dryden_AR1_3D_Fourier_Spectral",
        "shear_scale": float(shear_scale),
        "length_scales_m": {"L_u": round(lu, 2), "L_v": round(lv, 2), "L_w": round(lw, 2)},
        "temporal_lag1_correlation": round(lag1_corr, 4),
        "mean_wind_at_alt_m_s": base.tolist(),
        "gust_samples_m_s": (base + gusts).tolist(),
        "probe_velocities_m_s": probe_velocities,
        "seed": int(seed),
    }


def evaluate_rain_wet_effects(
    *,
    rain_mm_h: float,
    base_cl_max: float = 1.45,
    base_cd0: float = 0.025,
) -> dict[str, Any]:
    """Compute bounded rain liquid-water content drag penalty and wet-airfoil CL_max reduction."""
    if rain_mm_h < 0.0 or not math.isfinite(rain_mm_h):
        raise ValueError("rain_mm_h must be finite and >= 0")
    if rain_mm_h > MAX_SUPPORTED_RAIN_MM_H:
        raise ValueError(f"Extreme precipitation {rain_mm_h} mm/h exceeds supported {MAX_SUPPORTED_RAIN_MM_H} mm/h limit")

    # Marshall-Palmer LWC [g/m^3] ~ 0.072 * R^0.88
    lwc_g_m3 = 0.072 * (rain_mm_h ** 0.88) if rain_mm_h > 0.0 else 0.0
    wet_fraction = min(0.28, 0.03 * math.sqrt(rain_mm_h))
    cl_max_wet = base_cl_max * (1.0 - wet_fraction)
    cd0_wet = base_cd0 + 0.0018 * math.sqrt(rain_mm_h)
    return {
        "schema_version": "1.0",
        "rain_mm_h": float(rain_mm_h),
        "liquid_water_content_g_m3": float(lwc_g_m3),
        "wet_cl_max": float(cl_max_wet),
        "wet_cd0": float(cd0_wet),
        "status": "SUPPORTED_WITH_CAVEATS",
        "caveat": "Empirically bounded wet airfoil degradation model; physical validation pending P0D-010/011.",
    }


def evaluate_icing_and_shedding(
    *,
    oat_c: float,
    lwc_g_m3: float,
    exposure_s: float,
    chord_m: float = 0.15,
    airspeed_m_s: float = 18.0,
    anti_ice_power_w: float = 0.0,
    aircraft_mass_kg: float | None = None,
) -> dict[str, Any]:
    """Compute bounded icing accretion mass, drag multiplier, and anti-ice/mechanical shedding."""
    if lwc_g_m3 < 0.0 or exposure_s < 0.0 or chord_m <= 0.0 or airspeed_m_s < 0.0:
        raise ValueError("Icing inputs must be non-negative physical quantities")
    if oat_c < MIN_SUPPORTED_ICING_TEMP_C:
        raise ValueError(f"OAT {oat_c} C colder than supported icing envelope ({MIN_SUPPORTED_ICING_TEMP_C} C)")

    active = oat_c <= 0.0 and lwc_g_m3 > 0.0
    if not active:
        return {"icing_active": False, "accreted_mass_kg": 0.0, "drag_multiplier": 1.0, "shedding_event": False}

    freezing_frac = min(1.0, max(0.05, -oat_c / 8.0))
    raw_mass_kg = 0.001 * lwc_g_m3 * airspeed_m_s * (0.25 * chord_m) * exposure_s * freezing_frac
    # Anti-ice heating or melting near 0C sheds part of accreted ice asymmetrically
    melt_reduction = min(raw_mass_kg, 0.000015 * anti_ice_power_w * exposure_s)
    net_mass_kg = max(0.0, raw_mass_kg - melt_reduction)
    shedding_event = melt_reduction > 0.0 and net_mass_kg > 0.001
    drag_mult = 1.0 + min(1.5, 45.0 * net_mass_kg)
    max_allowable_ice_kg = (
        max(0.015, 0.04 * float(aircraft_mass_kg))
        if (aircraft_mass_kg is not None and float(aircraft_mass_kg) > 0.0)
        else 0.12
    )
    verdict = "FAIL" if net_mass_kg > max_allowable_ice_kg else "NO_MODELED_LIMIT_BREACHED"
    return {
        "schema_version": "1.0",
        "icing_active": True,
        "oat_c": float(oat_c),
        "accreted_mass_kg": float(net_mass_kg),
        "max_allowable_ice_kg": round(max_allowable_ice_kg, 4),
        "drag_multiplier": float(drag_mult),
        "shedding_event": shedding_event,
        "verdict": verdict,
        "physical_validation_status": "UNVALIDATED",
    }


def evaluate_microburst_wind_shear(
    *,
    radial_dist_m: float,
    altitude_m: float,
    peak_outflow_m_s: float = 18.0,
    core_radius_m: float = 120.0,
) -> dict[str, Any]:
    """Axisymmetric Oseguera-Bowles microburst downflow & radial outflow wind-shear field."""
    if radial_dist_m < 0.0 or altitude_m < 0.0 or core_radius_m <= 5.0:
        raise ValueError("Invalid microburst geometry")
    r_n = radial_dist_m / core_radius_m
    z_n = max(0.02, altitude_m / 60.0)
    u_rad = peak_outflow_m_s * r_n * math.exp(0.5 * (1.0 - r_n * r_n)) * math.exp(-0.25 * z_n)
    w_down = -0.85 * peak_outflow_m_s * math.exp(-r_n * r_n) * min(1.0, altitude_m / 40.0)
    severe = math.hypot(u_rad, w_down) > 12.0
    return {
        "schema_version": "1.0",
        "radial_outflow_m_s": round(u_rad, 3),
        "vertical_downdraft_m_s": round(w_down, 3),
        "severe_shear_alert": severe,
        "verdict": "FAIL" if severe else "NO_MODELED_LIMIT_BREACHED",
    }
