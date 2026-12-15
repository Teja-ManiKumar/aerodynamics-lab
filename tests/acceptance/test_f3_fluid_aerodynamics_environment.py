"""Phase F3 verification: atmospheric physics, turbulence stats, wind-relative kinematics, and icing/rain honesty."""

from __future__ import annotations

import math

import numpy as np
import pytest

from physics.environment.adverse_weather import (
    WindField,
    evaluate_dust_impingement,
    evaluate_icing_and_shedding,
    evaluate_rain_wet_effects,
    evaluate_spatial_turbulence,
)
from physics.environment.isa_atmosphere import geometric_to_geopotential_m, isa_atmosphere_1976


def test_isa_1976_layer_continuity_and_sound_speed_provenance() -> None:
    sl = isa_atmosphere_1976(0.0)
    assert math.isclose(sl.temperature_k, 288.15, abs_tol=1e-9)
    assert math.isclose(sl.pressure_pa, 101325.0, rel_tol=1e-6)
    assert math.isclose(sl.density_kg_m3, 1.2250, rel_tol=5e-4)
    assert math.isclose(sl.speed_of_sound_m_s, math.sqrt(1.4 * 287.05287 * 288.15), rel_tol=1e-7)
    assert sl.speed_of_sound_model == "IDEAL_DRY_AIR_GAMMA_1_4"

    # Tropopause / Stratosphere continuous transitions at h = 11 km, 20 km, 32 km
    for alt_gp in (11000.0, 20000.0, 32000.0):
        below = isa_atmosphere_1976(alt_gp - 1e-3, altitude_kind="geopotential_msl")
        exact = isa_atmosphere_1976(alt_gp, altitude_kind="geopotential_msl")
        assert math.isclose(below.temperature_k, exact.temperature_k, rel_tol=1e-5)
        assert math.isclose(below.pressure_pa, exact.pressure_pa, rel_tol=1e-4)
        if alt_gp < 32000.0:
            above = isa_atmosphere_1976(alt_gp + 1e-3, altitude_kind="geopotential_msl")
            assert math.isclose(above.temperature_k, exact.temperature_k, rel_tol=1e-5)
            assert math.isclose(above.pressure_pa, exact.pressure_pa, rel_tol=1e-4)

    # Geometric vs geopotential distinction + humid sound speed approximation flag
    h_gp = geometric_to_geopotential_m(11000.0)
    assert h_gp < 11000.0
    humid = isa_atmosphere_1976(500.0, relative_humidity=0.80)
    assert humid.density_kg_m3 < isa_atmosphere_1976(500.0, relative_humidity=0.0).density_kg_m3
    assert humid.speed_of_sound_model == "DRY_AIR_APPROXIMATION_HUMIDITY_EXCLUDED"


def test_wind_field_divergence_free_turbulence_and_moving_body_kinematics() -> None:
    # Spatial divergence of Fourier turbulence perturbation must be < 1e-12
    wf = WindField(
        mean_wind_ref_m_s=(8.0, 0.0, 0.0),
        shear_exponent=0.0,
        turbulence_sigma_m_s=1.5,
        turbulence_seed=17,
    )
    assert wf.max_mode_divergence < 1e-12
    eps = 1e-5
    x0, y0, z0, t0 = 12.3, -4.7, 35.0, 1.25
    du_dx = (wf.velocity_at(x0 + eps, y0, z0, t0)[0] - wf.velocity_at(x0 - eps, y0, z0, t0)[0]) / (2.0 * eps)
    dv_dy = (wf.velocity_at(x0, y0 + eps, z0, t0)[1] - wf.velocity_at(x0, y0 - eps, z0, t0)[1]) / (2.0 * eps)
    dw_dz = (wf.velocity_at(x0, y0, z0 + eps, t0)[2] - wf.velocity_at(x0, y0, z0 - eps, t0)[2]) / (2.0 * eps)
    assert abs(du_dx + dv_dy + dw_dz) < 1e-8

    # Rotating rigid body relative wind at offset point r_P: u_air - (v_C + omega x (r_P - r_C))
    wf_uniform = WindField(mean_wind_ref_m_s=(10.0, 2.0, -1.0), shear_exponent=0.0, turbulence_sigma_m_s=0.0)
    u_rel = wf_uniform.relative_velocity_at_point(
        point_world_m=(1.0, 2.0, 0.0),
        cog_world_m=(1.0, 0.0, 0.0),
        body_vel_world_m_s=(5.0, 0.0, 0.0),
        body_omega_world_rad_s=(0.0, 0.0, 3.0),
        t_s=0.0,
    )
    # omega x (r_P - r_C) = (0,0,3) x (0,2,0) = (-6, 0, 0) => v_point = (-1, 0, 0) => u_rel = (11, 2, -1)
    assert np.allclose(u_rel, np.array([11.0, 2.0, -1.0]), atol=1e-12)

    # Zero-TI deterministic limit
    det = evaluate_spatial_turbulence(
        altitude_m=20.0,
        mean_wind_10m_m_s=(12.0, -3.0, 0.0),
        turbulence_intensity=0.0,
        n_samples=30,
    )
    assert det["sigma_m_s"] == 0.0
    assert max(det["sample_variance_m2_s2"]) == 0.0

    # Statistical stationarity: long OU AR(1) sample variance and lag-1 correlation vs analytical target
    long_run = evaluate_spatial_turbulence(
        altitude_m=50.0,
        mean_wind_10m_m_s=(15.0, 0.0, 0.0),
        turbulence_intensity=0.10,
        encounter_airspeed_m_s=20.0,
        dt_s=0.5,
        n_samples=2500,
        seed=99,
    )
    mean_u = np.array(long_run["mean_wind_at_alt_m_s"])
    u_fluct = np.array(long_run["gust_samples_m_s"])[:, 0] - mean_u[0]
    empirical_lag1 = float(np.corrcoef(u_fluct[:-1], u_fluct[1:])[0, 1])
    assert abs(empirical_lag1 - long_run["temporal_lag1_correlation"]) < 0.06
    assert abs(math.sqrt(long_run["sample_variance_m2_s2"][0]) - long_run["sigma_m_s"]) / long_run["sigma_m_s"] < 0.15


def test_icing_rain_dust_mass_conservation_and_honesty_classification() -> None:
    # Exact synthetic mass fixture: LWC = 1 g/m^3 (=0.001 kg/m^3), beta=0.5, V=2 m/s, A=0.1 m^2, dt=10 s -> 0.001 kg
    # freezing_fraction f=0.4 -> 0.0004 kg frozen
    ice = evaluate_icing_and_shedding(
        oat_c=-5.0,
        lwc_g_m3=1.0,
        airspeed_m_s=2.0,
        collection_area_m2=0.1,
        collection_efficiency=0.5,
        freezing_fraction=0.4,
        exposure_s=10.0,
        anti_ice_power_w=0.0,
        aircraft_mass_kg=0.01,
    )
    assert math.isclose(ice["collected_liquid_mass_kg"], 0.001, rel_tol=1e-12)
    assert math.isclose(ice["raw_frozen_mass_kg"], 0.0004, rel_tol=1e-12)
    assert math.isclose(ice["accreted_mass_kg"], 0.0004, rel_tol=1e-12)
    assert ice["drag_model_authority"] == "UNQUALIFIED_EMPIRICAL_MASS_SCALING"
    assert ice["physical_validation_status"] == "UNVALIDATED"
    # Even when max_allowable_ice_kg is exceeded, verdict must identify screening heuristic rather than aircraft failure
    heavy_ice = evaluate_icing_and_shedding(
        oat_c=-8.0,
        lwc_g_m3=1.0,
        airspeed_m_s=30.0,
        collection_area_m2=0.5,
        exposure_s=60.0,
        aircraft_mass_kg=1.0,
    )
    assert heavy_ice["threshold_exceeded"] is True
    assert heavy_ice["verdict"] == "HEURISTIC_MASS_THRESHOLD_EXCEEDED_SCREENING_ONLY"

    dust = evaluate_dust_impingement(
        concentration_kg_m3=0.001,
        particle_diameter_m=5e-5,
        particle_density_kg_m3=2650.0,
        normal_velocity_m_s=2.0,
        collection_efficiency=0.5,
        surface_area_m2=0.1,
        exposure_s=10.0,
    )
    assert math.isclose(dust["collected_dust_mass_kg"], 0.001, rel_tol=1e-12)

    rain = evaluate_rain_wet_effects(rain_mm_h=25.0)
    assert rain["droplet_size_dist_supported"] is False
    assert "MARSHALL_PALMER" in rain["droplet_distribution_model"]
