"""Coupled Phase 2 (Human-Scale & Crewed Systems) mechanics, BRS recovery, Eiband G-load, and human-power checks.

Zero drone extrapolation; zero crewed airworthiness authority inferred from software execution.
"""

from __future__ import annotations

import math
from typing import Any

from aeroforge_schemas.human_scale import HumanScaleVehicleContract

GRAVITY = 9.80665


def evaluate_human_scale_contract(
    contract: HumanScaleVehicleContract,
    *,
    rotor_diameter_m: float = 1.65,
    max_total_thrust_n: float = 4200.0,
    wingspan_m: float = 28.0,
    l_over_d: float = 32.0,
    cruise_speed_m_s: float = 7.2,
    battery_voltage_v: float = 400.0,
    battery_capacity_ah: float = 45.0,
    deploy_altitude_m: float = 80.0,
    deploy_speed_m_s: float = 16.0,
    air_density_kg_m3: float = 1.225,
) -> dict[str, Any]:
    """Evaluate complete human-scale takeoff mass, redundancy, BRS parachute recovery, and Eiband +Gz limits."""
    if contract.crewed_flight_authorized:
        raise ValueError("Software evaluation refuses crewed_flight_authorized=True")

    occ = contract.occupant_apparatus
    rec = contract.recovery
    ctl = contract.controls
    rho = max(0.1, float(air_density_kg_m3))
    m_total = float(occ.total_mass_kg)
    w_n = m_total * GRAVITY
    nr = int(rec.rotor_or_actuator_count)

    if rec.mode == "human_scale_evtol":
        r = max(0.15, float(rotor_diameter_m) * 0.5)
        disk_area = nr * math.pi * r * r
        ideal_p = w_n * math.sqrt(w_n / max(0.05, 2.0 * rho * disk_area))
        power_req_w = ideal_p / 0.74 + 450.0
        nom_tw = float(max_total_thrust_n) / w_n
        n1_tw = nom_tw * (nr - 1) / nr if nr >= 2 else 0.0
        n2_tw = nom_tw * (nr - 2) / nr if nr >= 3 else 0.0
        n1_ok = nr >= 4 and n1_tw >= 1.08
        human_pwr_ok = True
        verdict_mode = "HUMAN_SCALE_EVTOL"
    elif rec.mode == "human_powered_aircraft":
        v = max(2.0, float(cruise_speed_m_s))
        power_req_w = (w_n / max(2.0, float(l_over_d))) * v / 0.85
        nom_tw = 1.0
        n1_tw = 1.0
        n2_tw = 1.0
        n1_ok = float(l_over_d) >= 12.0
        human_pwr_ok = power_req_w <= float(ctl.human_muscle_continuous_limit_w)
        verdict_mode = "HUMAN_POWERED_AIRCRAFT"
    else:
        # Bio-human flapping wing study: fails closed against continuous human muscle output
        b = max(1.0, float(wingspan_m))
        disk_area = math.pi * (0.5 * b) ** 2
        ideal_p = w_n * math.sqrt(w_n / max(0.05, 2.0 * rho * disk_area))
        power_req_w = ideal_p / 0.62
        nom_tw = float(ctl.human_muscle_continuous_limit_w) / max(1.0, power_req_w)
        n1_tw = 0.0
        n2_tw = 0.0
        n1_ok = False
        human_pwr_ok = power_req_w <= float(ctl.human_muscle_continuous_limit_w)
        verdict_mode = "HUMAN_BIO_WING_STUDY"

    usable_wh = max(24.0, float(battery_voltage_v)) * max(0.0, float(battery_capacity_ah)) * 0.85
    endurance_min = (usable_wh / power_req_w) * 60.0 if (rec.mode == "human_scale_evtol" and power_req_w > 1.0) else (180.0 if human_pwr_ok else 0.0)

    cd_s = max(0.5, float(rec.brs_canopy_area_m2) * float(rec.brs_cd))
    brs_sink_m_s = math.sqrt((2.0 * w_n) / (rho * cd_s))
    q_dep = 0.5 * rho * float(deploy_speed_m_s) ** 2
    brs_opening_g = (q_dep * cd_s * 1.40) / w_n
    brs_min_alt_m = max(float(rec.min_safe_deploy_alt_m), float(deploy_speed_m_s) * 1.35 + 1.8 * brs_sink_m_s)
    brs_ok = brs_sink_m_s <= 6.5 and float(deploy_altitude_m) >= brs_min_alt_m

    stroke = max(0.04, float(rec.seat_stroke_m) * 0.72)
    seat_gz = (brs_sink_m_s ** 2) / (2.0 * GRAVITY * stroke)
    eiband_ok = seat_gz <= float(rec.max_occupant_gz_limit) and brs_opening_g <= float(rec.max_occupant_gz_limit)

    all_ok = bool(n1_ok and brs_ok and eiband_ok and human_pwr_ok and (rec.mode != "human_scale_evtol" or nom_tw >= 1.35))
    return {
        "schema_version": "1.0",
        "phase": 2,
        "mode": verdict_mode,
        "badge": "UNVALIDATED_HUMAN_SCALE",
        "crewed_flight_authorized": False,
        "physical_acceptance_granted": False,
        "pilot_mass_only_rejected": True,
        "pilot_mass_kg": float(occ.pilot_mass_kg),
        "total_mass_kg": m_total,
        "nominal_tw": round(nom_tw, 4),
        "n_minus_1_tw": round(n1_tw, 4),
        "n_minus_2_tw": round(n2_tw, 4),
        "power_req_w": round(power_req_w, 2),
        "endurance_min": round(endurance_min, 2),
        "brs_sink_speed_m_s": round(brs_sink_m_s, 3),
        "brs_opening_shock_g": round(brs_opening_g, 3),
        "brs_min_deploy_alt_m": round(brs_min_alt_m, 2),
        "seat_impact_gz": round(seat_gz, 3),
        "n_minus_1_ok": n1_ok,
        "brs_recovery_ok": brs_ok,
        "eiband_gz_ok": eiband_ok,
        "human_power_feasible": human_pwr_ok,
        "all_modeled_gates_ok": all_ok,
    }
