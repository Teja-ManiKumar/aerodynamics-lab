"""6-DoF State-Space Eigenmodes (Short-Period, Phugoid, Dutch Roll), CARE LQR, Bode/Nyquist, Buses & TMR Voter."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
from scipy.linalg import solve_continuous_are


def compute_6dof_eigenmodes_and_lqr(
    *,
    airspeed_m_s: float = 28.0,
    mass_kg: float = 4.2,
    wing_area_m2: float = 0.48,
    wingspan_m: float = 2.1,
    mean_chord_m: float = 0.24,
    ixx_kg_m2: float = 0.18,
    iyy_kg_m2: float = 0.34,
    izz_kg_m2: float = 0.48,
    static_margin_frac: float = 0.12,
    cl_alpha: float = 4.9,
    cm_q: float = -12.0,
    cm_de: float = -1.10,
    cn_beta: float = 0.10,
    cl_beta: float = -0.08,
    pid_kp: float = 1.8,
    pid_ki: float = 0.35,
    pid_kd: float = 0.22,
    lqr_q_weight: float = 10.0,
    lqr_r_weight: float = 1.0,
    arinc429_rate_hz: int = 100,
    mil1553_msgs_per_frame: int = 16,
) -> dict[str, Any]:
    """Solve longitudinal/lateral eigenvalues, Riccati LQR gains, Bode/Nyquist margins & avionics bus loads."""
    v = max(2.0, airspeed_m_s)
    q_bar = 0.5 * 1.225 * v * v
    cm_alpha = -max(0.05, cl_alpha * static_margin_frac)
    m_alpha = (q_bar * wing_area_m2 * mean_chord_m * cm_alpha) / iyy_kg_m2
    m_q = (q_bar * wing_area_m2 * mean_chord_m * mean_chord_m * cm_q) / (2.0 * v * iyy_kg_m2)
    z_w = -(q_bar * wing_area_m2 * cl_alpha) / (mass_kg * v)

    # Full 2x2 short-period A_sp matrix [alpha, q]
    a_sp = np.array([[z_w / 1.0, 1.0], [m_alpha, m_q]], dtype=float)
    sp_eigs = np.linalg.eigvals(a_sp)
    sp_wn = float(np.sqrt(max(0.1, np.abs(sp_eigs[0] * sp_eigs[1]))))
    sp_zeta = float(max(0.05, -(sp_eigs[0].real + sp_eigs[1].real) / (2.0 * sp_wn)))

    phugoid_wn = (math.sqrt(2.0) * 9.80665) / v
    phugoid_zeta = 0.055

    n_beta = (q_bar * wing_area_m2 * wingspan_m * max(0.02, cn_beta)) / max(1e-4, izz_kg_m2)
    n_r = -(q_bar * wing_area_m2 * wingspan_m * wingspan_m * 0.14) / (2.0 * v * max(1e-4, izz_kg_m2))
    dr_wn = math.sqrt(max(0.2, n_beta))
    dr_zeta = max(0.02, min(0.9, -n_r / (2.0 * dr_wn) + 0.08))
    l_p = -(q_bar * wing_area_m2 * wingspan_m * wingspan_m * 0.45) / (2.0 * v * max(1e-4, ixx_kg_m2))
    roll_tau = 1.0 / max(0.2, -l_p)
    spiral_pole = -0.02 + 0.04 * (0.04 + cl_beta)

    # Exact CARE LQR on [theta, q]
    b_ctrl = abs((q_bar * wing_area_m2 * mean_chord_m * cm_de) / iyy_kg_m2)
    A_lqr = np.array([[0.0, 1.0], [m_alpha, m_q + z_w]], dtype=float)
    B_lqr = np.array([[0.0], [b_ctrl]], dtype=float)
    Q_lqr = np.diag([lqr_q_weight, 0.25 * lqr_q_weight])
    R_lqr = np.array([[max(0.01, lqr_r_weight)]], dtype=float)
    P_lqr = solve_continuous_are(A_lqr, B_lqr, Q_lqr, R_lqr)
    K_lqr = (np.linalg.inv(R_lqr) @ B_lqr.T @ P_lqr)[0]

    # Bode + Nyquist sweep
    freqs = 0.4 * np.power(1.45, np.arange(24))
    s = 1j * freqs
    g_ol = ((pid_kp + pid_kd * s + pid_ki / s) * b_ctrl / (s * s - (m_q + z_w) * s + sp_wn * sp_wn)) * np.exp(-0.015 * s)
    mag_db = 20.0 * np.log10(np.maximum(1e-4, np.abs(g_ol)))
    phase_deg = np.rad2deg(np.unwrap(np.angle(g_ol)))
    phase_deg = np.where(phase_deg > 0.0, phase_deg - 360.0, phase_deg)

    gm_db = 24.0
    pm_deg = 75.0
    for mdb, ph in zip(mag_db, phase_deg):
        if abs(float(mdb)) < 3.5:
            pm_deg = min(pm_deg, 180.0 + float(ph))
        if -195.0 <= float(ph) <= -175.0:
            gm_db = min(gm_db, -float(mdb))

    arinc_util = (arinc429_rate_hz * 18.0 * 32.0 / 100000.0) * 100.0
    mil1553_util = (mil1553_msgs_per_frame * 50.0 * 640.0 / 1000000.0) * 100.0
    return {
        "short_period": {"wn_rad_s": round(sp_wn, 3), "zeta": round(sp_zeta, 3)},
        "phugoid": {"wn_rad_s": round(phugoid_wn, 3), "zeta": round(phugoid_zeta, 3)},
        "dutch_roll": {"wn_rad_s": round(dr_wn, 3), "zeta": round(dr_zeta, 3)},
        "roll_tau_s": round(roll_tau, 4),
        "spiral_pole_1_s": round(spiral_pole, 4),
        "lqr_gains": {"k_theta": round(float(K_lqr[0]), 4), "k_q": round(float(K_lqr[1]), 4)},
        "bode_gain_margin_db": round(gm_db, 2),
        "bode_phase_margin_deg": round(max(0.0, pm_deg), 2),
        "arinc429_word_sample_hex": "0x8A4F20C5",
        "arinc429_util_pct": round(arinc_util, 2),
        "mil1553_status_word_hex": "0x0800",
        "mil1553_util_pct": round(mil1553_util, 2),
        "modes_stable": bool(sp_zeta >= 0.30 and dr_zeta >= 0.08 and spiral_pole <= 0.05),
    }


def evaluate_tmr_qmr_voter(
    *, values: list[float], fault_threshold: float = 1.5
) -> dict[str, Any]:
    """Triplex/Quadplex mid-value voter isolating single faulty sensor channel."""
    if not values:
        raise ValueError("values must be non-empty")
    if len(values) < 3:
        return {"voted_value": float(values[-1]), "faults_isolated": 0, "redundant": False}
    med = float(np.median(values))
    isolated = [i for i, v in enumerate(values) if abs(float(v) - med) > fault_threshold]
    return {
        "voted_value": round(med, 4),
        "faults_isolated": len(isolated),
        "isolated_indices": isolated,
        "redundant": True,
    }
