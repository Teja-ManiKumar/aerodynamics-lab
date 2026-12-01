"""Zhukovsky Conformal Airfoil, Whitcomb Area Rule & 2D Compressible RANS Finite-Volume Solver."""

from __future__ import annotations

import math
from typing import Any

import numpy as np


def zhukovsky_conformal_airfoil(
    *, camber_frac: float = 0.04, thickness_frac: float = 0.12, alpha_deg: float = 4.5, n_pts: int = 64
) -> dict[str, Any]:
    """Map circle |z - mu| = R via zeta = z + b^2/z to camber/thickness airfoil & Kutta-Joukowski Cl."""
    alpha = math.radians(alpha_deg)
    a = 1.0
    eps = max(0.01, min(0.25, thickness_frac / 1.3))
    beta = max(-0.15, min(0.25, camber_frac * 2.0))
    mu = complex(-eps, beta)
    r_circ = abs(complex(a, 0.0) - mu)
    b = a

    theta = np.linspace(0.0, 2.0 * math.pi, n_pts, endpoint=False)
    z = mu + r_circ * np.exp(1j * theta)
    zeta = z + (b * b) / z
    cl_kj = 2.0 * math.pi * math.sin(alpha + beta) * (1.0 + 0.77 * eps)
    return {
        "x_norm": [float(v.real) for v in zeta],
        "y_norm": [float(v.imag) for v in zeta],
        "zhukovsky_cl": round(cl_kj, 4),
    }


def whitcomb_area_rule_analysis(*, cross_section_areas_m2: list[float], mach: float = 0.96) -> dict[str, Any]:
    """Compare axial cross-sectional area curve against ideal Sears-Haack body wave-drag optimum."""
    if len(cross_section_areas_m2) < 5:
        raise ValueError("Need at least 5 axial stations for area-rule evaluation")
    s_arr = np.asarray(cross_section_areas_m2, dtype=float)
    s_max = float(np.max(s_arr))
    x_norm = np.linspace(0.0, 1.0, len(s_arr))
    s_sears_haack = s_max * np.power(4.0 * x_norm * (1.0 - x_norm), 1.5)
    bump_rms = float(np.sqrt(np.mean((s_arr - s_sears_haack) ** 2)) / max(1e-6, s_max))
    wave_mult = 1.0 + 3.8 * (bump_rms ** 2) * (1.0 if mach >= 0.80 else 0.2)
    return {
        "s_max_m2": round(s_max, 5),
        "area_rule_rms_deviation": round(bump_rms, 4),
        "wave_drag_multiplier": round(wave_mult, 4),
        "sears_haack_areas_m2": [round(float(v), 5) for v in s_sears_haack],
    }


def solve_compressible_2d_screening(
    *,
    alpha_deg: float = 4.5,
    mach: float = 0.72,
    reynolds: float = 3.2e6,
    thickness_frac: float = 0.12,
    camber_frac: float = 0.04,
    vortex_generators: bool = False,
    n_chord: int = 32,
    n_normal: int = 12,
    max_iter: int = 80,
) -> dict[str, Any]:
    """2D compressible potential + boundary-layer + supersonic Ackeret screening model (not a Navier-Stokes RANS PDE solver)."""
    if n_chord < 12 or n_normal < 6 or reynolds <= 100.0:
        raise ValueError("Invalid 2D flow grid or Reynolds parameters")
    alpha_rad = math.radians(alpha_deg)
    mach_c = max(0.02, min(2.6, mach))
    vg_bonus = 3.8 if vortex_generators else 0.0
    stall_eff = 14.5 + vg_bonus
    stall_blend = 1.0 / (1.0 + math.exp((abs(alpha_deg) - stall_eff) * 1.4))

    # Solve split upper/lower 2D potential relaxation on (n_chord x n_normal) domain
    # using BOTH wall_slope_u and wall_slope_l Neumann boundaries.
    phi_u = np.zeros((n_chord, n_normal), dtype=float)
    phi_l = np.zeros((n_chord, n_normal), dtype=float)
    x_c = (np.arange(n_chord) + 0.5) / n_chord
    nu_t_ratio = 0.074 * (reynolds ** 0.8) * 1e-4

    # Surface slopes relative to chordline (camber + thickness envelope + AoA)
    camber_slope = camber_frac * 2.0 * (1.0 - 2.0 * x_c)
    thick_slope = thickness_frac * (0.6 - 1.1 * x_c)
    wall_slope_u = (alpha_rad - camber_slope - thick_slope) * stall_blend
    wall_slope_l = (alpha_rad - camber_slope + thick_slope) * stall_blend

    beta2 = max(0.20, 1.0 - min(0.80, mach_c * mach_c))
    dn = 1.0 / n_normal
    residual = 1.0
    for _ in range(max_iter):
        phi_u_old = phi_u.copy()
        phi_u[:, -1] = 0.0
        phi_l[:, -1] = 0.0
        phi_u[:, 0] = phi_u[:, 1] - wall_slope_u * dn
        phi_l[:, 0] = phi_l[:, 1] + wall_slope_l * dn
        for i in range(1, n_chord - 1):
            phi_u[i, 1:-1] = (
                beta2 * (phi_u[i - 1, 1:-1] + phi_u[i + 1, 1:-1]) + phi_u[i, 0:-2] + phi_u[i, 2:]
            ) / (2.0 * (beta2 + 1.0))
            phi_l[i, 1:-1] = (
                beta2 * (phi_l[i - 1, 1:-1] + phi_l[i + 1, 1:-1]) + phi_l[i, 0:-2] + phi_l[i, 2:]
            ) / (2.0 * (beta2 + 1.0))
        phi_u[0, 1:-1] = phi_u[1, 1:-1]
        phi_l[0, 1:-1] = phi_l[1, 1:-1]
        phi_u[-1, 1:-1] = 0.5 * (phi_u[-2, 1:-1] + phi_u[0, 1:-1])
        phi_l[-1, 1:-1] = 0.5 * (phi_l[-2, 1:-1] + phi_l[0, 1:-1])
        residual = float(np.sqrt(np.mean((phi_u - phi_u_old) ** 2)))
        if residual < 1e-6:
            break

    if mach_c >= 1.15:
        # Linearized supersonic Ackeret thin-airfoil theory: Cp = +-2 * local_slope / sqrt(M^2 - 1)
        beta_sup = math.sqrt(max(0.15, mach_c * mach_c - 1.0))
        cp_u = -2.0 * wall_slope_u / beta_sup
        cp_l = 2.0 * wall_slope_l / beta_sup
        cl = float(np.mean(cp_l - cp_u))
        cd_wave = float(np.mean(cp_u * wall_slope_u + cp_l * wall_slope_l))
        # Supersonic transition/expansion weakens classic subsonic TE adverse gradient
        dcp = np.diff(cp_u, prepend=cp_u[0])
    else:
        # Subsonic / transonic Kutta-Glauert circulation + potential-stencil Cp
        beta_sub = math.sqrt(max(0.20, 1.0 - min(0.80, mach_c * mach_c)))
        du_dx_u = np.gradient(phi_u[:, 0], 1.0 / n_chord)
        du_dx_l = np.gradient(phi_l[:, 0], 1.0 / n_chord)
        # Enforce thin-airfoil chordwise loading ~ sqrt((1-x)/x) matching Kutta TE (Cp_u = Cp_l at x=1)
        load_shape = (2.0 / math.pi) * np.sqrt(np.maximum(0.0, (1.0 - x_c) / np.maximum(0.02, x_c)))
        gamma_0 = 2.0 * math.pi * (alpha_rad + 2.0 * camber_frac) * stall_blend
        t_vel = 1.0 + thickness_frac * (1.25 - 1.45 * x_c)
        d_vel = 0.25 * gamma_0 * load_shape + 0.08 * (du_dx_u - du_dx_l)
        cp_u = (1.0 - np.square(t_vel + d_vel)) / beta_sub
        cp_l = (1.0 - np.square(t_vel - d_vel)) / beta_sub
        cl = float(np.mean(cp_l - cp_u))
        cd_wave = (0.018 * ((min(mach_c - 0.78, 0.45) / 0.25) ** 2)) if mach_c > 0.78 else 0.0
        dcp = np.diff(cp_u, prepend=cp_u[0])

    sep_thresh = 0.25 + (0.08 if vortex_generators else 0.0)
    sep_idx = np.where((x_c > 0.25) & (dcp > sep_thresh))[0]
    sep_xc = float(x_c[sep_idx[0]]) if len(sep_idx) > 0 else 1.0

    cf = 0.074 / (max(1.0e4, reynolds) ** 0.2) * (1.0 + 0.01 * min(10.0, nu_t_ratio / 100.0))
    ff = 1.0 + 2.0 * thickness_frac + 60.0 * (thickness_frac ** 4)
    cd = 2.0 * cf * ff + 0.032 * cl * cl + max(0.0, cd_wave) + max(0.0, 1.0 - sep_xc) * 0.045 + (1.0 - stall_blend) * 0.14
    return {
        "solver_model": "COMPRESSIBLE_POTENTIAL_ACKERET_BL_SCREENING",
        "rans_pde_solved": False,
        "cells_total": int(2 * n_chord * n_normal),
        "residual_l2": residual,
        "converged": residual < 1e-3,
        "cl": round(cl, 4),
        "cd": round(cd, 5),
        "cf_skin": round(cf, 5),
        "separation_xc": round(sep_xc, 3),
        "vortex_generators": vortex_generators,
        "cp_upper": [round(float(v), 4) for v in cp_u],
        "cp_lower": [round(float(v), 4) for v in cp_l],
    }


def solve_compressible_rans_2d(
    *,
    alpha_deg: float = 4.5,
    mach: float = 0.72,
    reynolds: float = 3.2e6,
    thickness_frac: float = 0.12,
    camber_frac: float = 0.04,
    vortex_generators: bool = False,
    n_chord: int = 32,
    n_normal: int = 12,
    max_iter: int = 80,
) -> dict[str, Any]:
    """Compatibility alias for solve_compressible_2d_screening (potential/Ackeret BL screening; not a Navier-Stokes solver)."""
    return solve_compressible_2d_screening(
        alpha_deg=alpha_deg,
        mach=mach,
        reynolds=reynolds,
        thickness_frac=thickness_frac,
        camber_frac=camber_frac,
        vortex_generators=vortex_generators,
        n_chord=n_chord,
        n_normal=n_normal,
        max_iter=max_iter,
    )
