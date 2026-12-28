"""Unit verification tests for Original Phase 8: Multiphysics and Environmental Laboratory."""

from __future__ import annotations

import math

import numpy as np
import pytest

from physics.environment.adverse_weather import (
    WindField,
    evaluate_dust_impingement,
    evaluate_icing_and_shedding,
    evaluate_microburst_wind_shear,
    evaluate_rain_wet_effects,
    evaluate_spatial_turbulence,
    update_mass_and_cog_with_accretion,
)
from physics.environment.isa_atmosphere import (
    geometric_to_geopotential_m,
    isa_atmosphere_1976,
)
from physics.structures.flutter_and_fracture import solve_pk_flutter_2dof
from physics.structures.wingbox_fea_fsi import (
    run_two_way_fsi_wing,
    solve_modal_buckling_and_pk_flutter,
    solve_scalar_fixed_point_aitken,
)


def test_isa_1976_sea_level_tropopause_and_layer_continuity() -> None:
    sl = isa_atmosphere_1976(altitude_m=0.0)
    assert math.isclose(sl.temperature_k, 288.15, abs_tol=1e-6)
    assert math.isclose(sl.pressure_pa, 101325.0, rel_tol=1e-6)
    assert math.isclose(sl.density_kg_m3, 1.2250, rel_tol=1e-4)
    assert math.isclose(sl.speed_of_sound_m_s, math.sqrt(1.4 * 287.05287 * 288.15), rel_tol=1e-5)

    # Tropopause transition continuity (h_gp = 11000 m)
    h11_geom = 11000.0 * 6356766.0 / (6356766.0 - 11000.0)
    below = isa_atmosphere_1976(altitude_m=h11_geom - 1e-4, altitude_kind="geometric_msl")
    above = isa_atmosphere_1976(altitude_m=h11_geom + 1e-4, altitude_kind="geometric_msl")
    assert math.isclose(below.pressure_pa, above.pressure_pa, rel_tol=1e-5)
    assert math.isclose(below.temperature_k, above.temperature_k, abs_tol=1e-3)
    assert math.isclose(geometric_to_geopotential_m(0.0), 0.0)


def test_isa_1976_off_standard_floor_and_saturation_fail_closed() -> None:
    with pytest.raises(ValueError):
        isa_atmosphere_1976(altitude_m=0.0, temperature_offset_k=-500.0)
    with pytest.raises(ValueError):
        isa_atmosphere_1976(altitude_m=20000.0, temperature_offset_k=95.0, relative_humidity=1.0)
    with pytest.raises(ValueError):
        isa_atmosphere_1976(altitude_m=100.0, altitude_kind="AGL")

    off = isa_atmosphere_1976(altitude_m=1000.0, temperature_offset_k=15.0)
    assert off.pressure_profile_note == "LOCAL_NON_HYDROSTATIC_TEMP_OFFSET_AT_STD_PRESSURE"


@pytest.mark.parametrize(("geopotential_m", "outside"), [(-500.0, -math.inf), (32000.0, math.inf)])
def test_isa_1976_geometric_endpoints_and_adjacent_refusal(geopotential_m: float, outside: float) -> None:
    radius_m = 6356766.0
    geometric_m = geopotential_m / (1.0 - geopotential_m / radius_m)
    expected = isa_atmosphere_1976(geopotential_m)
    observed = isa_atmosphere_1976(geometric_m, altitude_kind="geometric_msl")
    assert observed.geopotential_altitude_m == pytest.approx(geopotential_m, abs=1e-11, rel=0.0)
    assert observed.pressure_pa == pytest.approx(expected.pressure_pa, rel=2e-15)

    with pytest.raises(ValueError, match="Geometric altitude"):
        isa_atmosphere_1976(math.nextafter(geometric_m, outside), altitude_kind="geometric_msl")


def test_wind_field_gust_shear_microburst_and_taylor_turbulence() -> None:
    # Gust over 0 <= s <= 2H where s = (t - gust_start_s) * gust_convect_speed_m_s
    # With H=25 m, convect=25 m/s: s=0 at t=0, peak s=25 at t=1.0 s, exit s=50 at t=2.0 s
    wf = WindField(
        mean_wind_ref_m_s=(10.0, 0.0, 0.0),
        ref_height_m=10.0,
        shear_exponent=0.143,
        gust_peak_m_s=(0.0, 0.0, 6.0),
        gust_gradient_h_m=25.0,
        gust_start_s=0.0,
        gust_convect_speed_m_s=25.0,
    )
    v0 = wf.velocity_at(0.0, 0.0, 10.0, 0.0)
    v_peak = wf.velocity_at(0.0, 0.0, 10.0, 1.0)
    v_exit = wf.velocity_at(0.0, 0.0, 10.0, 2.0)
    assert math.isclose(v0[2], 0.0, abs_tol=1e-9)
    assert math.isclose(v_peak[2], 6.0, abs_tol=1e-9)
    assert math.isclose(v_exit[2], 0.0, abs_tol=1e-9)
    assert math.isclose(v0[0], 10.0, rel_tol=1e-6)

    # Microburst warning label must not fabricate aircraft failure from wind alone
    mb = evaluate_microburst_wind_shear(radial_dist_m=120.0, altitude_m=50.0, peak_outflow_m_s=18.0)
    assert mb["wind_threshold_only_does_not_establish_aircraft_failure"] is True
    assert mb["verdict"] == "SEVERE_SHEAR_ENV_WARNING_ONLY"


def test_spatial_turbulence_zero_ti_divergence_free_and_reproducibility() -> None:
    zero = evaluate_spatial_turbulence(
        altitude_m=20.0,
        mean_wind_10m_m_s=(8.0, 0.0, 0.0),
        turbulence_intensity=0.0,
        encounter_airspeed_m_s=20.0,
        probe_points_m=[(0.0, 0.0, 0.0)],
    )
    assert zero["sigma_m_s"] == 0.0
    assert all(abs(v) < 1e-12 for v in zero["sample_variance_m2_s2"])

    t1 = evaluate_spatial_turbulence(
        altitude_m=25.0,
        mean_wind_10m_m_s=(10.0, 0.0, 0.0),
        turbulence_intensity=0.12,
        encounter_airspeed_m_s=25.0,
        probe_points_m=[(0.0, 0.0, 0.0), (0.0, 0.01, 0.0), (0.0, 25.0, 0.0)],
        seed=77,
    )
    t2 = evaluate_spatial_turbulence(
        altitude_m=25.0,
        mean_wind_10m_m_s=(10.0, 0.0, 0.0),
        turbulence_intensity=0.12,
        encounter_airspeed_m_s=25.0,
        probe_points_m=[(0.0, 0.0, 0.0), (0.0, 0.01, 0.0), (0.0, 25.0, 0.0)],
        seed=77,
    )
    assert t1 == t2
    assert t1["max_mode_divergence"] < 1e-12
    assert t1["temporal_lag1_correlation"] > 0.5


def test_rain_caveats_and_dust_impingement_integrity() -> None:
    rain = evaluate_rain_wet_effects(rain_mm_h=60.0)
    assert rain["droplet_size_dist_supported"] is False
    assert "multiphase CFD" in rain["caveat"]

    dust = evaluate_dust_impingement(
        concentration_kg_m3=0.002,
        particle_diameter_m=50e-6,
        particle_density_kg_m3=2650.0,
        normal_velocity_m_s=20.0,
        collection_efficiency=0.6,
        surface_area_m2=0.15,
        exposure_s=30.0,
    )
    expected = 0.002 * 0.6 * 20.0 * 0.15 * 30.0
    assert math.isclose(dust["collected_dust_mass_kg"], expected, rel_tol=1e-9)
    assert dust["erosion_depth_supported"] is False
    assert dust["filter_clogging_supported"] is False
    assert dust["motor_electronics_degradation_supported"] is False


def test_icing_section9_exact_fixture_and_heater_melting_bound() -> None:
    # Section 9 analytical fixture:
    # LWC = 0.0005 kg/m3 (= 0.5 g/m3), V = 20 m/s, A = 0.1 m2, beta = 0.8, f = 0.5, t = 60 s
    # => m_collected = 0.048 kg, m_ice = 0.024 kg
    res = evaluate_icing_and_shedding(
        oat_c=-8.0,
        lwc_g_m3=0.5,
        airspeed_m_s=20.0,
        collection_area_m2=0.1,
        collection_efficiency=0.8,
        freezing_fraction=0.5,
        exposure_s=60.0,
        anti_ice_power_w=100.0,
    )
    assert math.isclose(res["collected_liquid_mass_kg"], 0.048, abs_tol=1e-6)
    assert math.isclose(res["raw_frozen_mass_kg"], 0.024, abs_tol=1e-6)
    # Ideal heater-only upper bound: Q / L_f = (100 * 60) / 334000 = 0.017964 kg < 0.024 kg
    expected_melt = (100.0 * 60.0) / 334000.0
    assert math.isclose(res["melt_mass_kg"], expected_melt, rel_tol=1e-5)
    assert res["mechanical_shedding_supported"] is False
    assert res["shedding_event"] is None


def test_accretion_cog_and_inertia_update() -> None:
    upd = update_mass_and_cog_with_accretion(
        original_mass_kg=10.0,
        original_cog_m=(0.0, 0.0, 0.0),
        original_inertia_tensor_kg_m2=np.diag([1.0, 2.0, 3.0]),
        accretions=[(0.048, (1.0, 0.0, 0.0))],
    )
    assert math.isclose(upd["new_mass_kg"], 10.048, rel_tol=1e-9)
    expected_x = 0.048 / 10.048
    assert math.isclose(upd["new_cog_m"][0], expected_x, rel_tol=1e-9)
    assert upd["aero_penalty_from_mass_alone"] == "UNSUPPORTED_REQUIRES_GEOMETRIC_AERO_MODEL"


def test_flutter_crossing_vs_uncrossed_and_fsi_aitken_work_conservation() -> None:
    flt_cross = solve_pk_flutter_2dof(half_chord_m=0.14, plunging_freq_hz=14.0, torsional_freq_hz=34.0)
    assert flt_cross["flutter_crossing_observed"] is True
    assert flt_cross["status"] == "FLUTTER_CROSSING_DETECTED"
    assert 20.0 < flt_cross["flutter_speed_m_s"] < flt_cross["divergence_speed_m_s"]

    # Quarter-chord elastic axis + zero static unbalance + high mass ratio over k in [0.25, 1.2] => uncrossed
    flt_none = solve_pk_flutter_2dof(
        half_chord_m=0.14,
        plunging_freq_hz=14.0,
        torsional_freq_hz=42.0,
        elastic_axis_a=-0.50,
        cg_offset_x_alpha=0.0,
        mass_ratio_mu=120.0,
        k_min=0.25,
        k_max=1.20,
    )
    assert flt_none["flutter_crossing_observed"] is False
    assert flt_none["flutter_speed_m_s"] is None
    assert flt_none["divergence_speed_m_s"] is None
    assert flt_none["status"] == "NO_FLUTTER_CROSSING_OBSERVED_WITHIN_TESTED_RANGE"

    # WingBox capped sweep reports NO_FLUTTER_CROSSING_OBSERVED_WITHIN_TESTED_RANGE rather than 0.88 * V_div
    wb_unc = solve_modal_buckling_and_pk_flutter(
        {"wingspan_m": 2.2, "skin_thickness_m": 0.0022, "rib_pitch_m": 0.16, "max_flutter_sweep_speed_m_s": 120.0}
    )
    assert wb_unc["flutter_crossing_observed"] is False
    assert wb_unc["flutter_speed_m_s"] is None
    assert wb_unc["flutter_method"] == "NO_FLUTTER_CROSSING_OBSERVED_WITHIN_TESTED_RANGE"

    # FSI virtual work identity 2 * U_strain == f^T u
    fsi = run_two_way_fsi_wing({"wingspan_m": 2.4, "sweep_deg": 15.0, "airspeed_m_s": 40.0})
    assert fsi["converged"] is True
    assert fsi["virtual_work_balance_rel_error"] < 1e-6

    # Aitken scalar linear contraction benchmark x = 3 + 0.8x => x = 15
    ait = solve_scalar_fixed_point_aitken(a=3.0, b=0.8, x0=0.0)
    assert ait["converged"] is True
    assert math.isclose(ait["x"], 15.0, abs_tol=1e-10)
    assert ait["iterations"] <= 5
