"""DARPA X-65 / CRANE Active Flow Control (AFC) Fluidic Sweeping-Jet Slot Solver & Bleed-Air Coupling."""

from __future__ import annotations

import math
from typing import Any


def evaluate_active_flow_control(spec: dict[str, Any]) -> dict[str, Any]:
    """Compute X-65 fluidic sweeping-jet slot momentum C_mu, lift/moment authority, bleed penalty & stealth gain."""
    v_inf = max(12.0, float(spec.get("airspeed_m_s", 145.0)))
    rho = max(0.08, float(spec.get("air_density_kg_m3", 0.909)))  # ~3 km default altitude
    s_ref = max(0.1, float(spec.get("wing_area_m2", 12.5)))
    span_m = max(0.5, float(spec.get("wingspan_m", 9.1)))
    c_mac = max(0.08, float(spec.get("mean_chord_m", s_ref / span_m)))
    sweep_deg = float(spec.get("sweep_deg", 38.0))

    n_slots = max(2, int(spec.get("n_slots", 14)))
    bleed_mdot = max(0.0, float(spec.get("bleed_mass_flow_kg_s", 0.65)))
    core_mdot = max(bleed_mdot + 0.1, float(spec.get("engine_core_mass_flow_kg_s", 14.0)))
    jet_vel_ms = max(40.0, float(spec.get("slot_jet_velocity_m_s", 310.0)))
    gross_thrust_n = max(10.0, float(spec.get("gross_thrust_n", 18000.0)))
    sweeping_freq_hz = max(0.0, float(spec.get("sweeping_jet_hz", 240.0)))
    slot_failure = bool(spec.get("simulate_afc_failure", False))
    backup_flaps_locked = bool(spec.get("backup_flaps_locked", True))

    q_dyn = 0.5 * rho * v_inf * v_inf
    eff_mdot = 0.0 if slot_failure else bleed_mdot
    c_mu = (eff_mdot * jet_vel_ms) / max(1.0, q_dyn * s_ref)

    # Sweeping-jet Strouhal St = f * c_mac / V_inf enhances boundary-layer mixing over steady blowing
    st = (sweeping_freq_hz * c_mac) / v_inf
    st_gain = 1.0 + 0.22 * math.exp(-((st - 0.85) ** 2) / 0.60) if sweeping_freq_hz > 1.0 else 1.0
    cos_sw = max(0.45, math.cos(math.radians(sweep_deg)))

    # Coanda circulation control lift & pitching/rolling authority: dCL ~ 2.9 * sqrt(C_mu) + 1.8 * C_mu
    delta_cl_afc = st_gain * cos_sw * (2.9 * math.sqrt(max(0.0, c_mu)) + 1.8 * c_mu)
    # Aft Coanda slot at ~0.92c creates strong nose-down pitching moment arm
    cm_afc_authority = -0.38 * delta_cl_afc
    # Differential port/starboard outboard slot banks (mean span moment arm ~0.34*b)
    cl_roll_authority = 0.34 * delta_cl_afc * (1.0 - 0.12 / max(1, n_slots // 2))
    cn_yaw_authority = 0.065 * delta_cl_afc

    # Engine compressor bleed-air penalty (~1.8% thrust loss per 1% core bleed extraction)
    bleed_frac = eff_mdot / core_mdot
    thrust_penalty_frac = min(0.45, 1.85 * bleed_frac)
    net_thrust_n = gross_thrust_n * (1.0 - thrust_penalty_frac)

    # Stealth RCS & weight advantage when eliminating external hinged flaps/actuators
    flapless_active = not slot_failure and backup_flaps_locked
    delta_rcs_dbsm = -6.8 if flapless_active else 0.0
    delta_cd0_hinge_drag = -0.0028 if flapless_active else 0.0
    wing_effector_mass_saving_pct = 18.5 if flapless_active else 0.0

    # Fallback mechanical "training wheels" authority when AFC fails and backup flaps unlock
    backup_cl_authority = 0.0 if backup_flaps_locked else 0.42
    total_pitch_authority_ok = (abs(cm_afc_authority) >= 0.035) or (not backup_flaps_locked and backup_cl_authority > 0.2)
    total_roll_authority_ok = (cl_roll_authority >= 0.025) or (not backup_flaps_locked)

    return {
        "schema_version": "1.0",
        "model": "DARPA_X65_CRANE_Active_Flow_Control",
        "n_slots": n_slots,
        "dynamic_pressure_pa": round(q_dyn, 2),
        "momentum_coeff_c_mu": round(c_mu, 6),
        "strouhal_number": round(st, 3),
        "sweeping_mixing_gain": round(st_gain, 3),
        "delta_cl_afc": round(delta_cl_afc, 4),
        "cm_pitch_authority": round(cm_afc_authority, 4),
        "cl_roll_authority": round(cl_roll_authority, 4),
        "cn_yaw_authority": round(cn_yaw_authority, 4),
        "bleed_fraction_pct": round(bleed_frac * 100.0, 2),
        "net_thrust_n": round(net_thrust_n, 2),
        "thrust_penalty_pct": round(thrust_penalty_frac * 100.0, 2),
        "flapless_rcs_delta_dbsm": delta_rcs_dbsm,
        "hinge_drag_delta_cd0": delta_cd0_hinge_drag,
        "wing_mass_saving_pct": wing_effector_mass_saving_pct,
        "afc_failed": slot_failure,
        "backup_flaps_locked": backup_flaps_locked,
        "control_authority_ok": bool(total_pitch_authority_ok and total_roll_authority_ok and net_thrust_n > 0.0),
    }
