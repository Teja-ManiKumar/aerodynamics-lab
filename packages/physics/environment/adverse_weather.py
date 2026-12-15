"""Environmental Wind Fields, Shear, Gusts, Divergence-Free Advected Turbulence, Rain, Dust, and Icing Physics."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

import numpy as np

MAX_SUPPORTED_RAIN_MM_H = 100.0
MIN_SUPPORTED_ICING_TEMP_C = -25.0
ICE_LATENT_HEAT_FUSION_J_KG = 334000.0


def _dryden_scale_lengths_m(altitude_m: float) -> tuple[float, float, float]:
    """MIL-F-8785C / NASA altitude-dependent low-to-medium turbulence scale lengths (L_u, L_v, L_w)."""
    h = max(3.0, float(altitude_m))
    if h >= 533.4:
        return 533.4, 533.4, 533.4
    lw = h
    lu = h / ((0.177 + 0.000823 * h) ** 1.2)
    return float(lu), float(lu), float(lw)


@dataclass
class WindField:
    """Unified 3D world-frame environmental wind evaluator u_wind(x, y, z, t) without double counting.

    Combines cleanly:
      1) Surface-layer power-law mean wind U(z) = U_ref * (z / z_ref)^alpha
      2) Optional deterministic discrete 1-cos gust: 0.5*U_g*(1 - cos(pi*s/H)) for s in [0, 2H]
      3) Optional axisymmetric Oseguera-Bowles microburst downflow/outflow at (xc, yc, zc)
      4) Optional divergence-free band-limited Fourier turbulence field advected by Taylor's hypothesis
    """

    mean_wind_ref_m_s: tuple[float, float, float] = (0.0, 0.0, 0.0)
    ref_height_m: float = 10.0
    shear_exponent: float = 0.0
    gust_peak_m_s: tuple[float, float, float] = (0.0, 0.0, 0.0)
    gust_gradient_h_m: float = 25.0
    gust_start_s: float = 0.0
    gust_convect_speed_m_s: float = 20.0
    turbulence_sigma_m_s: float = 0.0
    turbulence_seed: int = 42
    turbulence_l_u_m: float = 60.0
    turbulence_l_w_m: float = 20.0
    microburst_center_xy_m: tuple[float, float] | None = None
    microburst_peak_outflow_m_s: float = 0.0
    microburst_core_radius_m: float = 120.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.ref_height_m) or self.ref_height_m <= 0.0:
            raise ValueError("ref_height_m must be finite and > 0")
        if not math.isfinite(self.shear_exponent) or not (0.0 <= self.shear_exponent <= 0.6):
            raise ValueError("shear_exponent must be finite and in [0.0, 0.6]")
        if not math.isfinite(self.gust_gradient_h_m) or self.gust_gradient_h_m <= 0.0:
            raise ValueError("gust_gradient_h_m must be finite and > 0")
        if not math.isfinite(self.gust_convect_speed_m_s) or self.gust_convect_speed_m_s < 0.0:
            raise ValueError("gust_convect_speed_m_s must be finite and >= 0")
        if not math.isfinite(self.turbulence_sigma_m_s) or self.turbulence_sigma_m_s < 0.0:
            raise ValueError("turbulence_sigma_m_s must be finite and >= 0")

        rng = np.random.default_rng(np.random.PCG64(int(self.turbulence_seed)))
        n_modes = 24
        dirs = rng.normal(0.0, 1.0, size=(n_modes, 3))
        dirs /= np.maximum(1e-12, np.linalg.norm(dirs, axis=1, keepdims=True))
        k_mag = rng.uniform(
            0.25 / max(1.0, self.turbulence_l_u_m),
            2.5 / max(1.0, self.turbulence_l_w_m),
            size=n_modes,
        )
        self._k_vecs = dirs * k_mag[:, None]
        self._phases = rng.uniform(0.0, 2.0 * math.pi, size=n_modes)
        ref_ax = np.array([0.0, 0.0, 1.0], dtype=float)
        pol = np.cross(dirs, ref_ax)
        bad = np.linalg.norm(pol, axis=1) < 1e-4
        if np.any(bad):
            pol[bad] = np.cross(dirs[bad], np.array([1.0, 0.0, 0.0]))
        pol /= np.maximum(1e-12, np.linalg.norm(pol, axis=1, keepdims=True))
        self._pol = pol
        self._amp = self.turbulence_sigma_m_s * math.sqrt(2.0 / n_modes) if self.turbulence_sigma_m_s > 0.0 else 0.0

    @property
    def max_mode_divergence(self) -> float:
        """Verify k_m . e_m == 0 across all spectral modes."""
        return float(np.max(np.abs(np.sum(self._k_vecs * self._pol, axis=1))))

    def velocity_at(self, x_m: float, y_m: float, z_m: float, t_s: float) -> np.ndarray:
        """Evaluate world-frame wind vector [wx, wy, wz] m/s at (x, y, z, t)."""
        if not (math.isfinite(x_m) and math.isfinite(y_m) and math.isfinite(z_m) and math.isfinite(t_s)):
            raise ValueError("Position and time must be finite")
        if z_m < 0.0:
            raise ValueError("Altitude z_m for surface-layer wind field must be >= 0 m")

        # 1. Power-law mean wind profile
        z_eff = max(0.05, z_m) if self.shear_exponent > 0.0 else self.ref_height_m
        shear = (z_eff / self.ref_height_m) ** self.shear_exponent
        u_total = np.array(self.mean_wind_ref_m_s, dtype=float) * shear

        # 2. Deterministic 1 - cos(pi*s/H) discrete gust on 0 <= s <= 2*H
        s = (t_s - self.gust_start_s) * self.gust_convect_speed_m_s
        if 0.0 <= s <= 2.0 * self.gust_gradient_h_m:
            w_scale = 0.5 * (1.0 - math.cos(math.pi * s / self.gust_gradient_h_m))
            u_total += np.array(self.gust_peak_m_s, dtype=float) * w_scale

        # 3. Signed 3D Oseguera-Bowles microburst perturbation (world ENU: +z up)
        if self.microburst_center_xy_m is not None and abs(self.microburst_peak_outflow_m_s) > 0.0:
            dx = x_m - float(self.microburst_center_xy_m[0])
            dy = y_m - float(self.microburst_center_xy_m[1])
            r = math.hypot(dx, dy)
            r_n = r / max(5.0, self.microburst_core_radius_m)
            z_n = max(0.02, z_m / 60.0)
            u_rad = self.microburst_peak_outflow_m_s * r_n * math.exp(0.5 * (1.0 - r_n * r_n)) * math.exp(-0.25 * z_n)
            w_down = -0.85 * self.microburst_peak_outflow_m_s * math.exp(-r_n * r_n) * min(1.0, z_m / 40.0)
            ux = (u_rad * dx / r) if r > 1e-9 else 0.0
            uy = (u_rad * dy / r) if r > 1e-9 else 0.0
            u_total += np.array([ux, uy, w_down], dtype=float)

        # 4. Taylor-advected divergence-free 3D Fourier turbulence field
        if self._amp > 0.0:
            u_adv = u_total if np.linalg.norm(u_total) > 1e-6 else np.array([max(1.0, self.gust_convect_speed_m_s), 0.0, 0.0])
            x_adv = np.array([x_m, y_m, z_m], dtype=float) - u_adv * t_s
            arg = self._k_vecs @ x_adv + self._phases
            u_total += self._amp * np.sum(np.cos(arg)[:, None] * self._pol, axis=0)

        return u_total

    def relative_velocity_at_point(
        self,
        *,
        point_world_m: tuple[float, float, float] | np.ndarray,
        cog_world_m: tuple[float, float, float] | np.ndarray = (0.0, 0.0, 0.0),
        body_vel_world_m_s: tuple[float, float, float] | np.ndarray = (0.0, 0.0, 0.0),
        body_omega_world_rad_s: tuple[float, float, float] | np.ndarray = (0.0, 0.0, 0.0),
        t_s: float = 0.0,
    ) -> np.ndarray:
        """Compute local air-relative velocity u_rel = u_air(r_P, t) - (v_C + omega x (r_P - r_C))."""
        rp = np.asarray(point_world_m, dtype=float)
        rc = np.asarray(cog_world_m, dtype=float)
        vc = np.asarray(body_vel_world_m_s, dtype=float)
        om = np.asarray(body_omega_world_rad_s, dtype=float)
        if rp.shape != (3,) or rc.shape != (3,) or vc.shape != (3,) or om.shape != (3,):
            raise ValueError("All kinematic vectors must be shape-(3,) 3D world vectors")
        if not (np.all(np.isfinite(rp)) and np.all(np.isfinite(rc)) and np.all(np.isfinite(vc)) and np.all(np.isfinite(om))):
            raise ValueError("All kinematic vectors must be finite")
        u_air = self.velocity_at(float(rp[0]), float(rp[1]), float(rp[2]), float(t_s))
        v_point = vc + np.cross(om, rp - rc)
        return u_air - v_point


def evaluate_spatial_turbulence(
    *,
    altitude_m: float,
    mean_wind_10m_m_s: tuple[float, float, float],
    turbulence_intensity: float,
    seed: int = 42,
    n_samples: int = 20,
    dt_s: float = 0.25,
    probe_points_m: list[tuple[float, float, float]] | None = None,
    encounter_airspeed_m_s: float | None = None,
) -> dict[str, Any]:
    """Ornstein-Uhlenbeck AR(1) temporal filter + divergence-free 3D Fourier spatial turbulence."""
    if not math.isfinite(altitude_m) or altitude_m < 0.0 or not math.isfinite(turbulence_intensity) or not 0.0 <= turbulence_intensity <= 0.5:
        raise ValueError("altitude_m must be >= 0 and turbulence_intensity in [0, 0.5]")
    if n_samples < 1 or not math.isfinite(dt_s) or dt_s <= 0.0:
        raise ValueError("n_samples must be >= 1 and dt_s > 0")
    if encounter_airspeed_m_s is not None and (not math.isfinite(encounter_airspeed_m_s) or encounter_airspeed_m_s <= 0.0):
        raise ValueError("encounter_airspeed_m_s must be finite and > 0")

    shear_scale = (max(1.0, float(altitude_m)) / 10.0) ** 0.143
    base = np.array(mean_wind_10m_m_s, dtype=float) * shear_scale
    v_wind = float(np.linalg.norm(base))
    # Distinguish aircraft encounter speed from ambient wind speed cleanly when calculating temporal scales
    v_enc = float(encounter_airspeed_m_s) if encounter_airspeed_m_s is not None else max(1e-6, v_wind)
    if turbulence_intensity > 0.0:
        sigma_ref = v_wind if v_wind > 1e-6 else (float(encounter_airspeed_m_s) if encounter_airspeed_m_s is not None else 2.5)
        sigma = sigma_ref * float(turbulence_intensity)
    else:
        sigma = 0.0
    lu, lv, lw = _dryden_scale_lengths_m(altitude_m)

    rng = np.random.default_rng(np.random.PCG64(int(seed)))
    phi = np.array(
        [
            math.exp(-dt_s * v_enc / max(1.0, lu)),
            math.exp(-dt_s * v_enc / max(1.0, lv)),
            math.exp(-dt_s * v_enc / max(1.0, lw)),
        ],
        dtype=float,
    )
    inno_scale = np.sqrt(np.maximum(0.0, 1.0 - phi * phi)) * sigma
    gusts = np.zeros((n_samples, 3), dtype=float)
    state = rng.normal(0.0, sigma, size=3) if sigma > 0.0 else np.zeros(3, dtype=float)
    for k in range(n_samples):
        if k > 0 and sigma > 0.0:
            state = phi * state + inno_scale * rng.normal(0.0, 1.0, size=3)
        gusts[k] = state

    wf = WindField(
        mean_wind_ref_m_s=mean_wind_10m_m_s,
        ref_height_m=10.0,
        shear_exponent=0.143,
        turbulence_sigma_m_s=sigma,
        turbulence_seed=seed,
        turbulence_l_u_m=lu,
        turbulence_l_w_m=lw,
    )

    probe_velocities: list[list[float]] = []
    if probe_points_m:
        for px, py, pz in probe_points_m:
            # Evaluate at declared altitude reference if probe pz == 0 on horizontal slice
            z_eval = float(altitude_m) if abs(float(pz)) < 1e-12 else max(0.0, float(pz))
            u_pt = wf.velocity_at(float(px), float(py), z_eval, 0.0)
            probe_velocities.append([round(float(v), 5) for v in u_pt])

    sample_var = np.var(gusts, axis=0)
    return {
        "schema_version": "1.0",
        "turbulence_model": "Correlated_Dryden_AR1_3D_Fourier_Spectral",
        "spectral_coupling_note": "Temporal OU/AR(1) process and 3D divergence-free Fourier modes are separated diagnostics; use WindField.velocity_at(x,y,z,t) for consistent advected spatiotemporal evaluation.",
        "shear_scale": float(shear_scale),
        "length_scales_m": {"L_u": round(lu, 2), "L_v": round(lv, 2), "L_w": round(lw, 2)},
        "encounter_speed_m_s": float(v_enc),
        "sigma_m_s": float(sigma),
        "sample_variance_m2_s2": [float(x) for x in sample_var],
        "max_mode_divergence": wf.max_mode_divergence,
        "temporal_lag1_correlation": round(float(phi[0]), 4),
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

    lwc_g_m3 = 0.072 * (rain_mm_h ** 0.88) if rain_mm_h > 0.0 else 0.0
    wet_fraction = min(0.28, 0.03 * math.sqrt(rain_mm_h))
    cl_max_wet = base_cl_max * (1.0 - wet_fraction)
    cd0_wet = base_cd0 + 0.0018 * math.sqrt(rain_mm_h)
    return {
        "schema_version": "1.0",
        "rain_mm_h": float(rain_mm_h),
        "liquid_water_content_g_m3": float(lwc_g_m3),
        "droplet_size_dist_supported": False,
        "droplet_distribution_model": "NONE_UNIFORM_MARSHALL_PALMER_BULK_SCREENING_ONLY",
        "wet_cl_max": float(cl_max_wet),
        "wet_cd0": float(cd0_wet),
        "status": "SUPPORTED_WITH_CAVEATS",
        "caveat": "Empirically bounded wet-airfoil screening degradation using bulk LWC (Marshall-Palmer drop spectrum not resolved); not multiphase CFD.",
    }


def evaluate_dust_impingement(
    *,
    concentration_kg_m3: float,
    particle_diameter_m: float,
    particle_density_kg_m3: float,
    normal_velocity_m_s: float,
    collection_efficiency: float,
    surface_area_m2: float,
    exposure_s: float,
) -> dict[str, Any]:
    """Evaluate uniform suspended-dust impingement mass m = C_mass * beta * V_normal * A * dt.

    Honesty guard: erosion depth, filter clogging, motor bearing wear, and electronics degradation
    are marked unsupported rather than fabricated from particle concentration alone.
    """
    for name, val, strict in (
        ("concentration_kg_m3", concentration_kg_m3, False),
        ("particle_diameter_m", particle_diameter_m, True),
        ("particle_density_kg_m3", particle_density_kg_m3, True),
        ("normal_velocity_m_s", normal_velocity_m_s, False),
        ("surface_area_m2", surface_area_m2, True),
        ("exposure_s", exposure_s, False),
    ):
        if not math.isfinite(val) or (strict and val <= 0.0) or (not strict and val < 0.0):
            raise ValueError(f"Dust parameter {name}={val} invalid")
    if not math.isfinite(collection_efficiency) or not (0.0 <= collection_efficiency <= 1.0):
        raise ValueError("collection_efficiency must be in [0, 1]")

    m_collected_kg = (
        float(concentration_kg_m3)
        * float(collection_efficiency)
        * float(normal_velocity_m_s)
        * float(surface_area_m2)
        * float(exposure_s)
    )
    return {
        "schema_version": "1.0",
        "collected_dust_mass_kg": float(m_collected_kg),
        "particle_diameter_m": float(particle_diameter_m),
        "particle_density_kg_m3": float(particle_density_kg_m3),
        "erosion_depth_supported": False,
        "filter_clogging_supported": False,
        "motor_electronics_degradation_supported": False,
        "status": "IMPINGEMENT_MASS_ONLY_DOWNSTREAM_DEGRADATION_UNSUPPORTED",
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
    collection_area_m2: float | None = None,
    collection_efficiency: float = 0.8,
    freezing_fraction: float | None = None,
    span_m: float = 1.0,
) -> dict[str, Any]:
    """Compute dimensionally consistent icing collection & freeze mass with heater-energy melt bound.

    When ``collection_area_m2`` is provided, directly integrates:
        m_collected = beta * (LWC_g_m3 * 1e-3) * V * A * exposure_s   [kg]
        m_ice_raw   = f * m_collected                                 [kg]
    Otherwise treats 2D chord-normal thickness (0.25*chord) * span_m cleanly while reporting
    ``mass_per_unit_span_kg_m``. Melting follows ideal heater-only enthalpy upper bound Q / L_f
    (L_f = 334000 J/kg), never equating melt with mechanical ice shedding.
    """
    if (
        not math.isfinite(oat_c)
        or not math.isfinite(lwc_g_m3) or lwc_g_m3 < 0.0
        or not math.isfinite(exposure_s) or exposure_s < 0.0
        or not math.isfinite(chord_m) or chord_m <= 0.0
        or not math.isfinite(airspeed_m_s) or airspeed_m_s < 0.0
        or not math.isfinite(anti_ice_power_w) or anti_ice_power_w < 0.0
        or not math.isfinite(span_m) or span_m <= 0.0
    ):
        raise ValueError("Icing inputs must be finite and non-negative physical quantities")
    if not math.isfinite(collection_efficiency) or not (0.0 <= collection_efficiency <= 1.0):
        raise ValueError("collection_efficiency must be finite and in [0, 1]")
    if freezing_fraction is not None and (not math.isfinite(freezing_fraction) or not (0.0 <= freezing_fraction <= 1.0)):
        raise ValueError("freezing_fraction must be finite and in [0, 1]")
    if collection_area_m2 is not None and (not math.isfinite(collection_area_m2) or collection_area_m2 <= 0.0):
        raise ValueError("collection_area_m2 must be finite and > 0")
    if oat_c < MIN_SUPPORTED_ICING_TEMP_C:
        raise ValueError(f"OAT {oat_c} C colder than supported icing envelope ({MIN_SUPPORTED_ICING_TEMP_C} C)")

    active = oat_c <= 0.0 and lwc_g_m3 > 0.0
    if not active:
        return {
            "schema_version": "1.0",
            "icing_active": False,
            "collected_liquid_mass_kg": 0.0,
            "raw_frozen_mass_kg": 0.0,
            "melt_mass_kg": 0.0,
            "accreted_mass_kg": 0.0,
            "drag_multiplier": 1.0,
            "drag_model_authority": "UNQUALIFIED_EMPIRICAL_MASS_SCALING",
            "threshold_exceeded": False,
            "melt_event": False,
            "mechanical_shedding_supported": False,
            "shedding_event": None,
            "verdict": "NO_MODELED_LIMIT_BREACHED",
            "physical_validation_status": "UNVALIDATED",
        }

    f_freeze = float(freezing_fraction) if freezing_fraction is not None else min(1.0, max(0.05, -oat_c / 8.0))
    lwc_kg_m3 = float(lwc_g_m3) * 1e-3
    m_imp_flux = float(collection_efficiency) * lwc_kg_m3 * float(airspeed_m_s)  # kg / (m^2 s)

    is_2d_span = collection_area_m2 is None
    eff_area_m2 = float(collection_area_m2) if collection_area_m2 is not None else (0.25 * float(chord_m) * float(span_m))

    collected_liquid_kg = m_imp_flux * eff_area_m2 * float(exposure_s)
    raw_frozen_kg = f_freeze * collected_liquid_kg

    # Idealized heater-only melt bound: m_melt <= (P_heater * t) / L_f (L_f = 334000 J/kg)
    q_heater_j = float(anti_ice_power_w) * float(exposure_s)
    max_melt_kg = q_heater_j / ICE_LATENT_HEAT_FUSION_J_KG
    melt_kg = min(raw_frozen_kg, max_melt_kg)
    net_mass_kg = max(0.0, raw_frozen_kg - melt_kg)

    drag_mult = 1.0 + min(1.5, 45.0 * net_mass_kg)
    max_allowable_ice_kg = (
        max(0.015, 0.04 * float(aircraft_mass_kg))
        if (aircraft_mass_kg is not None and float(aircraft_mass_kg) > 0.0)
        else 0.12
    )
    threshold_exceeded = bool(net_mass_kg > max_allowable_ice_kg)
    verdict = (
        "HEURISTIC_MASS_THRESHOLD_EXCEEDED_SCREENING_ONLY"
        if threshold_exceeded
        else "NO_MODELED_LIMIT_BREACHED"
    )
    return {
        "schema_version": "1.0",
        "icing_active": True,
        "oat_c": float(oat_c),
        "area_model": "2D_REFERENCE_SPAN_EXTRUSION" if is_2d_span else "EXPLICIT_COLLECTION_AREA",
        "effective_collection_area_m2": float(eff_area_m2),
        "impinging_flux_kg_m2_s": float(m_imp_flux),
        "mass_per_unit_span_kg_m": float(net_mass_kg / span_m) if is_2d_span else None,
        "collected_liquid_mass_kg": float(collected_liquid_kg),
        "raw_frozen_mass_kg": float(raw_frozen_kg),
        "melt_mass_kg": float(melt_kg),
        "accreted_mass_kg": float(net_mass_kg),
        "max_allowable_ice_kg": round(max_allowable_ice_kg, 4),
        "drag_multiplier": float(drag_mult),
        "drag_model_authority": "UNQUALIFIED_EMPIRICAL_MASS_SCALING",
        "threshold_exceeded": threshold_exceeded,
        "melt_event": bool(melt_kg > 0.0),
        "melt_model_note": "IDEAL_HEATER_ONLY_LATENT_HEAT_UPPER_BOUND_334000_J_KG",
        "mechanical_shedding_supported": False,
        "shedding_status": "UNSUPPORTED_NO_ADHESION_COHESION_MODEL",
        "shedding_event": None,
        "verdict": verdict,
        "physical_validation_status": "UNVALIDATED",
    }


def update_mass_and_cog_with_accretion(
    *,
    original_mass_kg: float,
    original_cog_m: tuple[float, float, float],
    accretions: list[tuple[float, tuple[float, float, float]]],
    original_inertia_tensor_kg_m2: np.ndarray | None = None,
) -> dict[str, Any]:
    """Update aircraft mass, CoG, and optional inertia tensor consistently for lumped accreted masses."""
    if not math.isfinite(original_mass_kg) or original_mass_kg <= 0.0:
        raise ValueError("original_mass_kg must be finite and > 0")
    r0 = np.array(original_cog_m, dtype=float)
    if r0.shape != (3,) or not np.all(np.isfinite(r0)):
        raise ValueError("original_cog_m must be a finite 3-vector")

    m_acc = 0.0
    mr = original_mass_kg * r0
    pts: list[tuple[float, np.ndarray]] = []
    for dm, pos in accretions:
        if not math.isfinite(dm) or dm < 0.0:
            raise ValueError("Accreted mass delta_m_i must be finite and >= 0")
        ri = np.array(pos, dtype=float)
        if ri.shape != (3,) or not np.all(np.isfinite(ri)):
            raise ValueError("Accretion position r_i must be a finite 3-vector")
        m_acc += float(dm)
        mr = mr + float(dm) * ri
        pts.append((float(dm), ri))

    m_new = float(original_mass_kg + m_acc)
    r_new = mr / m_new

    out: dict[str, Any] = {
        "original_mass_kg": float(original_mass_kg),
        "added_mass_kg": float(m_acc),
        "new_mass_kg": m_new,
        "new_cog_m": [float(x) for x in r_new],
        "aero_penalty_from_mass_alone": "UNSUPPORTED_REQUIRES_GEOMETRIC_AERO_MODEL",
    }
    if original_inertia_tensor_kg_m2 is not None:
        i0 = np.asarray(original_inertia_tensor_kg_m2, dtype=float)
        if i0.shape != (3, 3):
            raise ValueError("original_inertia_tensor_kg_m2 must be 3x3")
        # Parallel-axis shift from original CoG r0 to new CoG r_new + point masses dm_i at r_i
        d0 = r0 - r_new
        i_new = i0 + original_mass_kg * (float(np.dot(d0, d0)) * np.eye(3) - np.outer(d0, d0))
        for dm, ri in pts:
            di = ri - r_new
            i_new = i_new + dm * (float(np.dot(di, di)) * np.eye(3) - np.outer(di, di))
        out["new_inertia_tensor_kg_m2"] = i_new.tolist()
    return out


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
    severe_alert = math.hypot(u_rad, w_down) > 12.0
    return {
        "schema_version": "1.0",
        "radial_outflow_m_s": round(u_rad, 3),
        "vertical_downdraft_m_s": round(w_down, 3),
        "severe_shear_alert": severe_alert,
        "wind_threshold_only_does_not_establish_aircraft_failure": True,
        "verdict": "SEVERE_SHEAR_ENV_WARNING_ONLY" if severe_alert else "NO_MODELED_LIMIT_BREACHED",
    }
