"""6-DoF State-Space Eigenmodes (Short-Period, Phugoid, Dutch Roll), CARE LQR, Bode/Nyquist, Buses & TMR Voter."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
from scipy.linalg import solve_continuous_are


def _linear_bode_margins(freqs: np.ndarray, mag_db: np.ndarray, phase_deg: np.ndarray) -> tuple[float | None, float | None, bool, bool]:
    """Detect real interpolated Gain Crossover (|G|=0 dB -> PM) and Phase Crossover (phase=-180 deg -> GM).

    Preserves negative margins (unstable open/closed loop) and distinguishes
    infinite/unbounded no-crossover margins from finite crossovers instead of
    substituting hardcoded defaults.
    """
    pm_candidates: list[float] = []
    gm_candidates: list[float] = []
    for k in range(len(freqs) - 1):
        m0, m1 = float(mag_db[k]), float(mag_db[k + 1])
        p0, p1 = float(phase_deg[k]), float(phase_deg[k + 1])
        if (m0 >= 0.0 >= m1) or (m0 <= 0.0 <= m1):
            dm = m1 - m0
            frac = 0.5 if abs(dm) < 1e-15 else (-m0 / dm)
            frac = max(0.0, min(1.0, frac))
            p_cross = p0 + frac * (p1 - p0)
            pm_candidates.append(180.0 + p_cross)
        # Phase crossover across -180 deg (or odd multiples)
        t0, t1 = p0 + 180.0, p1 + 180.0
        if (t0 >= 0.0 >= t1) or (t0 <= 0.0 <= t1):
            dt = t1 - t0
            frac = 0.5 if abs(dt) < 1e-15 else (-t0 / dt)
            frac = max(0.0, min(1.0, frac))
            m_cross = m0 + frac * (m1 - m0)
            gm_candidates.append(-m_cross)

    pm_fin = len(pm_candidates) > 0
    gm_fin = len(gm_candidates) > 0
    pm_deg = min(pm_candidates) if pm_fin else None
    gm_db = min(gm_candidates) if gm_fin else None
    return gm_db, pm_deg, gm_fin, pm_fin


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
    """Solve longitudinal/lateral eigenvalues, Riccati LQR gains, Bode margins & avionics bus loads."""
    for name, val in (
        ("airspeed_m_s", airspeed_m_s),
        ("mass_kg", mass_kg),
        ("wing_area_m2", wing_area_m2),
        ("wingspan_m", wingspan_m),
        ("mean_chord_m", mean_chord_m),
        ("ixx_kg_m2", ixx_kg_m2),
        ("iyy_kg_m2", iyy_kg_m2),
        ("izz_kg_m2", izz_kg_m2),
        ("lqr_q_weight", lqr_q_weight),
        ("lqr_r_weight", lqr_r_weight),
    ):
        if not math.isfinite(val) or val <= 0.0:
            raise ValueError(f"Control parameter {name} must be finite and > 0, got {val}")

    v = float(airspeed_m_s)
    q_bar = 0.5 * 1.225 * v * v
    # Preserve signed static margin: negative static_margin_frac produces positive Cm_alpha (unstable).
    cm_alpha = -cl_alpha * static_margin_frac
    m_alpha = (q_bar * wing_area_m2 * mean_chord_m * cm_alpha) / iyy_kg_m2
    m_q = (q_bar * wing_area_m2 * mean_chord_m * mean_chord_m * cm_q) / (2.0 * v * iyy_kg_m2)
    z_w = -(q_bar * wing_area_m2 * cl_alpha) / (mass_kg * v)

    # Full 2x2 short-period A_sp matrix [alpha, q]
    a_sp = np.array([[z_w, 1.0], [m_alpha, m_q]], dtype=float)
    sp_eigs, sp_vecs = np.linalg.eig(a_sp)
    sp_eig_residual = float(
        max(np.linalg.norm(a_sp @ sp_vecs[:, i] - sp_eigs[i] * sp_vecs[:, i]) for i in range(2))
    )
    sp_max_real = float(np.max(sp_eigs.real))
    if abs(sp_eigs[0].imag) > 1e-10:
        sigma = float(sp_eigs[0].real)
        omega_d = float(abs(sp_eigs[0].imag))
        sp_wn = float(math.hypot(sigma, omega_d))
        sp_zeta = float(-sigma / sp_wn)
    else:
        lam1, lam2 = float(sp_eigs[0].real), float(sp_eigs[1].real)
        det_sp = lam1 * lam2
        sp_wn = float(math.sqrt(abs(det_sp))) if det_sp != 0.0 else float(max(abs(lam1), abs(lam2)))
        if det_sp > 0.0 and sp_wn > 0.0:
            sp_zeta = float(-(lam1 + lam2) / (2.0 * sp_wn))
        else:
            sp_zeta = float(-sp_max_real / max(1e-12, sp_wn))

    phugoid_wn = (math.sqrt(2.0) * 9.80665) / v
    phugoid_zeta = 0.055  # Screening baseline L/D assumption documented

    n_beta = (q_bar * wing_area_m2 * wingspan_m * cn_beta) / izz_kg_m2
    n_r = -(q_bar * wing_area_m2 * wingspan_m * wingspan_m * 0.14) / (2.0 * v * izz_kg_m2)
    if n_beta > 0.0:
        dr_wn = math.sqrt(n_beta)
        dr_zeta = (-n_r / (2.0 * dr_wn)) + 0.08
    else:
        dr_wn = 0.0
        dr_zeta = -1.0
    l_p = -(q_bar * wing_area_m2 * wingspan_m * wingspan_m * 0.45) / (2.0 * v * ixx_kg_m2)
    roll_tau = (1.0 / (-l_p)) if l_p < -1e-12 else float("inf")
    spiral_pole = -0.02 + 0.04 * (0.04 + cl_beta)

    # Exact CARE LQR on [theta, q]
    b_ctrl = abs((q_bar * wing_area_m2 * mean_chord_m * cm_de) / iyy_kg_m2)
    A_lqr = np.array([[0.0, 1.0], [m_alpha, m_q + z_w]], dtype=float)
    B_lqr = np.array([[0.0], [b_ctrl]], dtype=float)
    Q_lqr = np.diag([lqr_q_weight, 0.25 * lqr_q_weight])
    R_lqr = np.array([[lqr_r_weight]], dtype=float)
    lqr_converged = False
    lqr_riccati_res = float("nan")
    lqr_cl_stable = False
    k_theta = float("nan")
    k_q = float("nan")
    try:
        P_lqr = solve_continuous_are(A_lqr, B_lqr, Q_lqr, R_lqr)
        ric_mat = A_lqr.T @ P_lqr + P_lqr @ A_lqr - P_lqr @ B_lqr @ np.linalg.solve(R_lqr, B_lqr.T @ P_lqr) + Q_lqr
        lqr_riccati_res = float(np.max(np.abs(ric_mat)))
        K_lqr = (np.linalg.solve(R_lqr, B_lqr.T @ P_lqr))[0]
        k_theta = float(K_lqr[0])
        k_q = float(K_lqr[1])
        A_cl = A_lqr - B_lqr @ K_lqr.reshape(1, 2)
        cl_eigs = np.linalg.eigvals(A_cl)
        lqr_cl_stable = bool(np.max(cl_eigs.real) < 0.0)
        lqr_converged = bool(
            math.isfinite(lqr_riccati_res)
            and lqr_riccati_res < 1e-7
            and np.all(np.linalg.eigvalsh(0.5 * (P_lqr + P_lqr.T)) > 0.0)
            and lqr_cl_stable
        )
    except Exception:
        lqr_converged = False

    # Bode sweep using true short-period denominator s^2 - (z_w + m_q) s + (z_w * m_q - m_alpha)
    freqs = np.logspace(math.log10(0.05), math.log10(1000.0), 400)
    s = 1j * freqs
    c0_plant = z_w * m_q - m_alpha
    c1_plant = -(z_w + m_q)
    g_ol = ((pid_kp + pid_kd * s + pid_ki / s) * b_ctrl / (s * s + c1_plant * s + c0_plant)) * np.exp(-0.015 * s)
    mag_abs = np.abs(g_ol)
    mag_db = 20.0 * np.log10(np.maximum(1e-12, mag_abs))
    phase_deg = np.rad2deg(np.unwrap(np.angle(g_ol)))
    phase_deg = np.where(phase_deg > 180.0, phase_deg - 360.0, phase_deg)
    gm_db, pm_deg, gm_finite, pm_finite = _linear_bode_margins(freqs, mag_db, phase_deg)

    modes_stable = bool(sp_max_real < 0.0 and n_beta > 0.0 and dr_zeta > 0.0 and spiral_pole < 0.0)
    control_margins_ok = bool(
        modes_stable
        and ((not gm_finite) or (gm_db is not None and gm_db >= 6.0))
        and ((not pm_finite) or (pm_deg is not None and pm_deg >= 35.0))
    )

    arinc_util = (arinc429_rate_hz * 18.0 * 32.0 / 100000.0) * 100.0
    mil1553_util = (mil1553_msgs_per_frame * 50.0 * 640.0 / 1000000.0) * 100.0
    return {
        "short_period": {
            "wn_rad_s": round(sp_wn, 3),
            "zeta": round(sp_zeta, 3),
            "max_eig_real": round(sp_max_real, 6),
            "eigenpair_residual": sp_eig_residual,
        },
        "phugoid": {"wn_rad_s": round(phugoid_wn, 3), "zeta": round(phugoid_zeta, 3)},
        "dutch_roll": {"wn_rad_s": round(dr_wn, 3), "zeta": round(dr_zeta, 3)},
        "roll_tau_s": round(roll_tau, 4) if math.isfinite(roll_tau) else None,
        "spiral_pole_1_s": round(spiral_pole, 4),
        "cm_alpha": round(cm_alpha, 6),
        "lqr_gains": {
            "k_theta": round(k_theta, 4) if math.isfinite(k_theta) else None,
            "k_q": round(k_q, 4) if math.isfinite(k_q) else None,
            "converged": lqr_converged,
            "riccati_residual": lqr_riccati_res if math.isfinite(lqr_riccati_res) else None,
            "closed_loop_stable": lqr_cl_stable,
        },
        "bode_gain_margin_db": round(gm_db, 2) if gm_db is not None else None,
        "bode_phase_margin_deg": round(pm_deg, 2) if pm_deg is not None else None,
        "bode_gain_margin_finite": gm_finite,
        "bode_phase_margin_finite": pm_finite,
        "arinc429_word_sample_hex": "0x8A4F20C5",
        "arinc429_util_pct": round(arinc_util, 2),
        "mil1553_status_word_hex": "0x0800",
        "mil1553_util_pct": round(mil1553_util, 2),
        "modes_stable": modes_stable,
        "control_margins_ok": control_margins_ok,
        "model_scope_note": "Reduced-order 2x2 short-period + screening lateral/phugoid estimates; not full 12-state or MIL-STD-1797 certification",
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


def evaluate_continuous_lti_stability(a_mat: np.ndarray | list[list[float]]) -> dict[str, Any]:
    """Compute exact eigenvalues and continuous-time asymptotic stability (max Re(lambda) < 0)."""
    A = np.asarray(a_mat, dtype=float)
    if A.ndim != 2 or A.shape[0] == 0 or A.shape[0] != A.shape[1] or not np.all(np.isfinite(A)):
        raise ValueError("A must be a finite non-empty square matrix")
    eigvals, eigvecs = np.linalg.eig(A)
    max_real = float(np.max(eigvals.real))
    max_res = float(max(np.linalg.norm(A @ eigvecs[:, i] - eigvals[i] * eigvecs[:, i]) for i in range(A.shape[0])))
    return {
        "asymptotically_stable": bool(max_real < -1e-12),
        "marginal": bool(-1e-12 <= max_real <= 1e-12),
        "unstable": bool(max_real > 1e-12),
        "max_eig_real": max_real,
        "eigenvalues_real": [float(v.real) for v in eigvals],
        "eigenvalues_imag": [float(v.imag) for v in eigvals],
        "max_eigenpair_residual": max_res,
    }


def evaluate_discrete_lti_stability(ad_mat: np.ndarray | list[list[float]]) -> dict[str, Any]:
    """Compute exact eigenvalues and discrete-time Schur stability (max |lambda| < 1)."""
    Ad = np.asarray(ad_mat, dtype=float)
    if Ad.ndim != 2 or Ad.shape[0] == 0 or Ad.shape[0] != Ad.shape[1] or not np.all(np.isfinite(Ad)):
        raise ValueError("Ad must be a finite non-empty square matrix")
    eigvals, eigvecs = np.linalg.eig(Ad)
    mags = np.abs(eigvals)
    spectral_radius = float(np.max(mags))
    max_res = float(max(np.linalg.norm(Ad @ eigvecs[:, i] - eigvals[i] * eigvecs[:, i]) for i in range(Ad.shape[0])))
    return {
        "asymptotically_stable": bool(spectral_radius < 1.0 - 1e-12),
        "marginal": bool(abs(spectral_radius - 1.0) <= 1e-12),
        "unstable": bool(spectral_radius > 1.0 + 1e-12),
        "spectral_radius": spectral_radius,
        "eigenvalue_magnitudes": [float(v) for v in mags],
        "max_eigenpair_residual": max_res,
    }
