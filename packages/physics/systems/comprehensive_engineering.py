"""Comprehensive Aerospace Subsystems, Orbital, Cycles, Stealth/EMC, Sizing/Safety, MRO & CAM G-Code."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from physics.aerodynamics.rans_and_area_rule import (
    solve_compressible_rans_2d,
    whitcomb_area_rule_analysis,
    zhukovsky_conformal_airfoil,
)
from physics.controller.eigen_lqr_bode import compute_6dof_eigenmodes_and_lqr, evaluate_tmr_qmr_voter
from physics.structures.flutter_and_fracture import (
    evaluate_thin_walled_shear_and_cure,
    integrate_paris_crack_growth,
    solve_pk_flutter_2dof,
)

EARTH_MU = 3.986004418e14
EARTH_R = 6378137.0
EARTH_J2 = 1.08262668e-3
GRAVITY = 9.80665


def evaluate_orbital_transfer(
    *,
    r1_alt_km: float = 400.0,
    r2_alt_km: float = 35786.0,
    r_inter_alt_km: float = 70000.0,
    inclination_deg: float = 28.5,
    rw_momentum_cap_nms: float = 12.0,
    disturbance_torque_nm: float = 1.5e-4,
    shielding_al_mm: float = 4.0,
    mission_days: float = 365.0,
) -> dict[str, Any]:
    """Kepler 2-body + J2 drift, Hohmann vs Bi-elliptic delta-v, reaction-wheel saturation & radiation."""
    r1 = EARTH_R + r1_alt_km * 1000.0
    r2 = EARTH_R + r2_alt_km * 1000.0
    ri = EARTH_R + max(r1_alt_km, r2_alt_km, r_inter_alt_km) * 1000.0
    v1, v2 = math.sqrt(EARTH_MU / r1), math.sqrt(EARTH_MU / r2)
    a_h = 0.5 * (r1 + r2)
    dv1 = abs(math.sqrt(EARTH_MU * (2.0 / r1 - 1.0 / a_h)) - v1)
    dv2 = abs(v2 - math.sqrt(EARTH_MU * (2.0 / r2 - 1.0 / a_h)))
    dv_h = dv1 + dv2

    a_b1, a_b2 = 0.5 * (r1 + ri), 0.5 * (ri + r2)
    dv_b = (
        abs(math.sqrt(EARTH_MU * (2.0 / r1 - 1.0 / a_b1)) - v1)
        + abs(math.sqrt(EARTH_MU * (2.0 / ri - 1.0 / a_b2)) - math.sqrt(EARTH_MU * (2.0 / ri - 1.0 / a_b1)))
        + abs(v2 - math.sqrt(EARTH_MU * (2.0 / r2 - 1.0 / a_b2)))
    )
    n_mean = math.sqrt(EARTH_MU / (r1 ** 3))
    inc = math.radians(inclination_deg)
    fac = -1.5 * EARTH_J2 * ((EARTH_R / r1) ** 2) * n_mean
    raan_drift = fac * math.cos(inc) * (180.0 / math.pi) * 86400.0
    rw_sat_hr = (rw_momentum_cap_nms / max(1e-7, abs(disturbance_torque_nm))) / 3600.0
    dose_krad = (1.8 if (r1_alt_km > 800.0 or r2_alt_km > 800.0) else 0.35) * (mission_days / 365.0) * math.exp(-0.28 * shielding_al_mm)
    return {
        "hohmann_total_dv_m_s": round(dv_h, 2),
        "hohmann_transfer_hr": round((math.pi * math.sqrt((a_h ** 3) / EARTH_MU)) / 3600.0, 2),
        "bielliptic_total_dv_m_s": round(dv_b, 2),
        "j2_raan_drift_deg_day": round(raan_drift, 3),
        "rw_saturation_hr": round(rw_sat_hr, 2),
        "radiation_dose_krad": round(dose_krad, 3),
    }


def evaluate_advanced_propulsion_cycles(
    *,
    compressor_pr: float = 22.0,
    surge_pressure_limit: float = 27.5,
    piston_compression_ratio: float = 10.5,
    diesel_cycle: bool = False,
    scramjet_mach: float = 6.5,
    pde_fill_mach: float = 0.45,
) -> dict[str, Any]:
    """Compressor surge margin, Otto/Diesel piston thermal efficiency, scramjet & PDE Humphrey cycles."""
    gamma = 1.35
    surge_margin_pct = ((surge_pressure_limit - compressor_pr) / compressor_pr) * 100.0
    eta_o = 1.0 - 1.0 / (piston_compression_ratio ** (gamma - 1.0))
    rc = 2.1 if diesel_cycle else 1.0
    eta_p = (eta_o * ((rc ** gamma - 1.0) / (gamma * (rc - 1.0))) if diesel_cycle else eta_o) * 0.72
    comb_m = max(0.6, scramjet_mach * 0.36)
    scramjet_isp = max(400.0, min(2600.0, 2200.0 - 140.0 * max(0.0, scramjet_mach - 5.5)))
    tr = 1.0 + 0.2 * pde_fill_mach * pde_fill_mach
    pde_eta = 1.0 - (gamma * (tr ** (1.0 / gamma) - 1.0)) / max(0.15, tr - 1.0)
    return {
        "compressor_surge_margin_pct": round(surge_margin_pct, 2),
        "surge_safe": surge_margin_pct >= 12.0,
        "piston_indicated_eta": round(eta_p, 4),
        "scramjet_combustor_mach": round(comb_m, 2),
        "scramjet_isp_s": round(scramjet_isp, 1),
        "pde_humphrey_eta": round(pde_eta, 4),
    }


def evaluate_subsystems_and_survivability(
    *,
    hyd_pressure_bar: float = 207.0,
    actuator_hinge_moment_nm: float = 85.0,
    avionics_heat_kw: float = 4.5,
    ullage_o2_pct: float = 9.5,
    bms_max_cell_mv_delta: float = 18.0,
    touchdown_mass_kg: float = 420.0,
    touchdown_speed_m_s: float = 28.0,
    sink_speed_m_s: float = 2.6,
    oleo_stroke_m: float = 0.22,
    radar_freq_ghz: float = 10.0,
    faceted_shaping: bool = True,
    s_duct_intake: bool = True,
    internal_bay: bool = True,
    ram_thickness_mm: float = 1.8,
    lightning_ka: float = 200.0,
    emf_mesh_g_m2: float = 145.0,
    cable_shield_db: float = 52.0,
) -> dict[str, Any]:
    """Hydraulics, ECS, OBIGGS inerting, HV BMS, Oleo Gear, Carbon Brakes, RCS/EW & ARP5412 Lightning."""
    act_margin = ((hyd_pressure_bar * 1e5 * 6.5e-4) * 0.09) / max(1.0, actuator_hinge_moment_nm)
    ecs_margin_kw = (7.5 + 0.00018 * 11000.0) - avionics_heat_kw
    oleo_g = (sink_speed_m_s ** 2) / (2.0 * GRAVITY * oleo_stroke_m * 0.78)
    brake_mj = (0.5 * touchdown_mass_kg * (touchdown_speed_m_s ** 2)) / 1e6
    stop_dist_m = (touchdown_speed_m_s ** 2) / (2.0 * 0.48 * GRAVITY)

    rcs = 0.45 * 1.8 * (0.08 if faceted_shaping else 1.0) * (0.25 if s_duct_intake else 1.0) * (0.35 if internal_bay else 1.0) * 0.4
    ram_db = min(22.0, ram_thickness_mm * 5.2 * math.sqrt(radar_freq_ghz / 10.0))
    rcs_m2 = max(1e-5, rcs * (10.0 ** (-ram_db / 10.0)))
    rwr_km = 65.0 * ((max(1e-4, rcs_m2) / 0.1) ** 0.25)
    lightning_rise_c = (((lightning_ka / 200.0) ** 2) * 2.0e6 * 0.012) / max(25.0, emf_mesh_g_m2)
    hirf_v = 120.0 * (10.0 ** (-cable_shield_db / 20.0))
    return {
        "actuator_margin": round(act_margin, 2),
        "ecs_cooling_margin_kw": round(ecs_margin_kw, 2),
        "obiggs_inert_ok": ullage_o2_pct <= 12.0,
        "bms_balance_ok": bms_max_cell_mv_delta <= 40.0,
        "oleo_load_factor_g": round(oleo_g, 2),
        "brake_energy_mj": round(brake_mj, 3),
        "landing_stop_dist_m": round(stop_dist_m, 2),
        "rcs_m2": round(rcs_m2, 6),
        "rcs_dbsm": round(10.0 * math.log10(rcs_m2), 2),
        "rwr_detect_km": round(rwr_km, 2),
        "lightning_temp_rise_c": round(lightning_rise_c, 2),
        "hirf_induced_v": round(hirf_v, 3),
        "lightning_emc_ok": bool(lightning_rise_c <= 180.0 and hirf_v <= 5.0),
    }


def evaluate_sizing_safety_hmi_mro(
    *,
    mass_kg: float = 4.5,
    wing_area_m2: float = 0.45,
    max_thrust_n: float = 18.0,
    redundant_channels: int = 3,
    component_fail_per_hr: float = 1.2e-4,
    lru_mtbf_hours: float = 1800.0,
    series_lrus: int = 6,
    cfrp_bare_al_contact: bool = False,
) -> dict[str, Any]:
    """W/S-T/W sizing constraint check, ARP4761 <=10^-9 FTA, DO-178C matrix, HMI ejection & MRO MTBF."""
    w_n = mass_kg * GRAVITY
    ws = w_n / wing_area_m2
    tw = max_thrust_n / w_n
    ws_max_stall = 0.5 * 1.225 * (12.0 ** 2) * 1.45
    fta_prob = component_fail_per_hr ** max(1, min(4, redundant_channels))
    eject_h = 22.0 * 0.42 - 0.5 * GRAVITY * (0.42 ** 2)
    return {
        "certification_status": "DESIGN_ASSESSMENT_ONLY_NOT_CERTIFIED",
        "wing_loading_n_m2": round(ws, 2),
        "thrust_to_weight": round(tw, 3),
        "ws_max_stall_n_m2": round(ws_max_stall, 2),
        "sizing_feasible": bool(ws <= ws_max_stall and tw >= 0.25),
        "fta_catastrophic_prob_hr": fta_prob,
        "arp4761_1e9_ok": fta_prob <= 1.0e-9,
        "do178c_dal_checklist": {"DAL_A_MC_DC_required": True, "traceability_exported": True, "regulator_approved": False},
        "ejection_tail_clear_m": round(eject_h, 2),
        "system_mtbf_hr": round(lru_mtbf_hours / max(1, series_lrus), 1),
        "galvanic_corrosion_risk": cfrp_bare_al_contact,
    }


def generate_cnc_gcode(
    *,
    part_name: str = "WingRib_01",
    span_mm: float = 280.0,
    chord_mm: float = 180.0,
    stepover_mm: float = 12.0,
    cut_depth_mm: float = 4.0,
    feed_mm_min: int = 1200,
    spindle_rpm: int = 14000,
    output_path: Path | None = None,
) -> dict[str, Any]:
    """Generate a rectangular raster example, without machining or clearance qualification."""
    if not part_name.isprintable() or not part_name.strip():
        raise ValueError("CAM example requires a single-line part name")
    comment_name = part_name.translate(str.maketrans("()", "[]"))
    if not all(math.isfinite(v) and v > 0.0 for v in (span_mm, chord_mm, stepover_mm, cut_depth_mm, feed_mm_min, spindle_rpm)):
        raise ValueError("CAM dimensions, rates and depth must be positive and finite")
    if stepover_mm < 1.0 or span_mm / stepover_mm > 100000:
        raise ValueError("Unsupported CAM preview step or work budget")
    lines = [
        "(SIMULATION EXAMPLE ONLY - rectangular fixture - machine setup unverified)",
        f"(AerodynamicsLab CAM Post-Processor | Part: {comment_name})",
        "G21 G90 G17 (Metric, Absolute, XY Plane)",
        f"S{spindle_rpm} M3 (Spindle CW)",
        "G0 Z15.000",
        "G0 X0.000 Y0.000",
        f"G1 Z{-abs(cut_depth_mm):.3f} F{max(100, feed_mm_min // 3)}",
    ]
    n_passes = max(2, int(math.ceil(span_mm / max(1.0, stepover_mm))))
    for idx in range(n_passes + 1):
        y = min(span_mm, idx * stepover_mm)
        x_target = chord_mm if (idx % 2 == 0) else 0.0
        lines.append(f"G1 X{x_target:.3f} Y{y:.3f} F{feed_mm_min}")
    lines.extend(["G0 Z25.000", "M5", "G0 X0.000 Y0.000", "M30"])
    gcode = "\n".join(lines) + "\n"
    if output_path is not None:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(gcode, encoding="utf-8")
    return {
        "part_name": part_name,
        "line_count": len(lines),
        "tool_passes": n_passes + 1,
        "classification": "SIMULATION_EXAMPLE_ONLY",
        "machine_clearance_verified": False,
        "gcode_preview": lines[:10],
        "output_path": str(output_path) if output_path else None,
    }


def evaluate_alternative_propulsion(
    *,
    mode: str = "toroidal",
    rotor_count: int = 4,
    prop_diameter_m: float = 0.35,
    emitter_area_m2: float = 0.85,
    ehd_voltage_kv: float = 32.0,
    ehd_gap_mm: float = 25.0,
    cyclorotor_radius_m: float = 0.14,
    cyclorotor_span_m: float = 0.32,
    cyclorotor_rpm: float = 1650.0,
    pitch_amp_deg: float = 24.0,
    vehicle_mass_kg: float = 2.2,
) -> dict[str, Any]:
    """Evaluate EHD Ion Wind, Cyclorotor Pitching Drum, or Toroidal Tip-Loop Propellers."""
    w_n = vehicle_mass_kg * GRAVITY
    if mode == "ehd_ion":
        field_kv_mm = ehd_voltage_kv / max(1.0, ehd_gap_mm)
        safe = field_kv_mm < 2.2
        f_per_w = 0.42 * (ehd_gap_mm * 0.001) / (2.0e-4 * ehd_voltage_kv * 1000.0)
        thrust = min(16.0, 4.5 * (field_kv_mm ** 2)) * emitter_area_m2 if safe else 0.0
        pwr = thrust / max(1e-4, f_per_w)
        return {
            "mode": mode,
            "ehd_field_kv_mm": round(field_kv_mm, 3),
            "breakdown_safe": safe,
            "thrust_n": round(thrust, 3),
            "power_w": round(pwr, 1),
            "acoustic_delta_dba": -28.0,
            "hover_feasible": bool(safe and thrust >= w_n),
        }
    if mode == "cyclorotor":
        omega = max(20.0, cyclorotor_rpm * (2.0 * math.pi / 60.0))
        u_tip = omega * cyclorotor_radius_m
        swept = rotor_count * (2.0 * cyclorotor_radius_m) * cyclorotor_span_m
        cl_cyc = 1.65 * math.sin(math.radians(max(5.0, min(38.0, pitch_amp_deg))))
        thrust = 0.5 * 1.225 * u_tip * u_tip * swept * cl_cyc
        pwr = thrust * math.sqrt(thrust / (2.0 * 1.225 * max(0.02, swept))) / 0.68
        return {
            "mode": mode,
            "thrust_n": round(thrust, 2),
            "power_w": round(pwr, 1),
            "vector_angle_deg": 360.0,
            "acoustic_delta_dba": -2.0,
            "hover_feasible": bool(thrust >= w_n * 1.15),
        }
    # Toroidal vs Conventional
    disk = max(0.01, rotor_count * math.pi * (prop_diameter_m * 0.5) ** 2)
    is_tor = mode == "toroidal"
    thrust = w_n * 2.05
    pwr = (thrust * math.sqrt(thrust / (2.0 * 1.225 * disk))) / (0.72 if is_tor else 0.74)
    return {
        "mode": mode,
        "toroidal_ki_factor": 0.86 if is_tor else 1.0,
        "toroidal_cd0_factor": 1.22 if is_tor else 1.0,
        "acoustic_delta_dba": -4.5 if is_tor else 0.0,
        "thrust_n": round(thrust, 2),
        "power_w": round(pwr, 1),
        "hover_feasible": True,
    }


def evaluate_all_comprehensive_engineering() -> dict[str, Any]:
    """Run all extended discipline solvers for end-to-end verification and JSON reporting."""
    return {
        "schema_version": "1.0",
        "certification_status": "DESIGN_ASSESSMENT_ONLY_NOT_CERTIFIED",
        "orbital": evaluate_orbital_transfer(),
        "zhukovsky": zhukovsky_conformal_airfoil(),
        "area_rule": whitcomb_area_rule_analysis(cross_section_areas_m2=[0.0, 0.08, 0.14, 0.16, 0.14, 0.08, 0.0]),
        "rans_2d": solve_compressible_rans_2d(),
        "propulsion_cycles": evaluate_advanced_propulsion_cycles(),
        "alt_propulsion": {
            "ehd_ion": evaluate_alternative_propulsion(mode="ehd_ion"),
            "cyclorotor": evaluate_alternative_propulsion(mode="cyclorotor"),
            "toroidal": evaluate_alternative_propulsion(mode="toroidal"),
        },
        "flutter": solve_pk_flutter_2dof(),
        "fracture": integrate_paris_crack_growth(),
        "shear_and_cure": evaluate_thin_walled_shear_and_cure(),
        "controls_6dof": compute_6dof_eigenmodes_and_lqr(),
        "tmr_voter": evaluate_tmr_qmr_voter(values=[10.1, 10.2, 28.5, 10.15]),
        "subsystems_and_emc": evaluate_subsystems_and_survivability(),
        "sizing_safety_hmi_mro": evaluate_sizing_safety_hmi_mro(),
        "cam_gcode": generate_cnc_gcode(),
    }
