"""Dynamic 2-DoF Theodorsen p-k Flutter, Paris-Law Crack Growth, Shear Flow & Composite Cure Kinetics."""

from __future__ import annotations

import math
from typing import Any

import numpy as np


def _theodorsen_c(k: float) -> complex:
    """Jones approximation to Theodorsen circulation function C(k) for reduced frequency k."""
    if k <= 1e-6:
        return complex(1.0, 0.0)
    ik = 1j * k
    return 1.0 - (0.165 * ik) / (ik + 0.0455) - (0.335 * ik) / (ik + 0.30)


def solve_pk_flutter_2dof(
    *,
    half_chord_m: float = 0.14,
    plunging_freq_hz: float = 14.0,
    torsional_freq_hz: float = 34.0,
    elastic_axis_a: float = -0.20,
    cg_offset_x_alpha: float = 0.18,
    mass_ratio_mu: float = 24.0,
    r_alpha_sq: float = 0.25,
    air_density_kg_m3: float = 1.225,
    k_min: float = 0.02,
    k_max: float = 1.20,
    n_k_samples: int = 80,
) -> dict[str, Any]:
    """Sweep reduced frequency with complex Theodorsen unsteady aerodynamics (V-g formulation).

    Governing generalized eigenproblem in e^(i*w*t) convention:
      (1 + i*g) * K * q = w^2 * (M + (1/mu)*A(k)) * q  =>  K^-1 (M + (1/mu)*A(k)) q = lam * q
      with lam = (1 + i*g) / w^2, so w = 1/sqrt(Re(lam)) and required structural damping g = Im(lam)/Re(lam).
    Divergence-free/uncrossed sweeps report NO_FLUTTER_CROSSING_OBSERVED_WITHIN_TESTED_RANGE
    without injecting synthetic divergence-cap speed overrides.
    """
    if (
        half_chord_m <= 0.01
        or torsional_freq_hz <= plunging_freq_hz
        or mass_ratio_mu <= 0.0
        or r_alpha_sq <= 0.0
        or air_density_kg_m3 <= 0.0
        or k_min <= 0.0
        or k_max <= k_min
        or n_k_samples < 4
    ):
        raise ValueError("Invalid structural geometry, mass ratio, density, or k sweep range")

    w_h = 2.0 * math.pi * plunging_freq_hz
    w_a = 2.0 * math.pi * torsional_freq_hz
    M = np.array([[1.0, cg_offset_x_alpha], [cg_offset_x_alpha, r_alpha_sq]], dtype=complex)
    K = np.array([[w_h ** 2, 0.0], [0.0, r_alpha_sq * (w_a ** 2)]], dtype=complex)

    ecc = 0.5 + elastic_axis_a
    if ecc > 1e-6:
        div_speed: float | None = w_a * half_chord_m * math.sqrt((mass_ratio_mu * r_alpha_sq) / (2.0 * ecc))
    else:
        div_speed = None  # Quarter-chord or further aft lift behind elastic axis does not diverge

    # Sweep k descending (increasing velocity V) to locate genuine g = 0 crossing
    k_grid = np.linspace(k_max, k_min, n_k_samples)
    sweep_curve: list[dict[str, float]] = []
    min_unstable_v: float | None = None
    prev_k_branches: list[tuple[float, float]] | None = None  # (v, g)

    for k_val in k_grid:
        k = float(k_val)
        ck = _theodorsen_c(k)
        A = np.zeros((2, 2), dtype=complex)
        A[0, 0] = 1.0 - (2j / k) * ck
        A[0, 1] = -(elastic_axis_a + (1.0 / (k * k)) * 2.0 * ck + (1j / k) * (1.0 + 2.0 * (0.5 - elastic_axis_a) * ck))
        A[1, 0] = -elastic_axis_a + (2j / k) * (0.5 + elastic_axis_a) * ck
        # Correct non-circulatory pitch-rate damping term -(i/k)*(0.5 - a)
        A[1, 1] = (
            (0.125 + elastic_axis_a ** 2)
            - (1j / k) * (0.5 - elastic_axis_a)
            + (2.0 / (k * k)) * (0.5 + elastic_axis_a) * ck
            + (2j / k) * (0.5 + elastic_axis_a) * (0.5 - elastic_axis_a) * ck
        )
        mat = np.linalg.solve(K, M + (1.0 / mass_ratio_mu) * A)
        eigs = np.linalg.eigvals(mat)
        cur_branches: list[tuple[float, float]] = []
        for lam in eigs:
            if lam.real > 1e-9:
                w = 1.0 / math.sqrt(lam.real)
                g = float(lam.imag / lam.real)
                v = (w * half_chord_m) / k
                cur_branches.append((v, g))
                sweep_curve.append({"v_m_s": round(v, 2), "freq_hz": round(w / (2.0 * math.pi), 2), "damping_g": round(g, 4)})
                if g >= 0.0 and v > 0.0:
                    if min_unstable_v is None or v < min_unstable_v:
                        min_unstable_v = v
        # Detect zero crossing along sorted-by-frequency/nearest branch between steps
        if prev_k_branches is not None and len(cur_branches) == len(prev_k_branches):
            for v_p, g_p in prev_k_branches:
                # Pair with closest frequency/speed branch in current step
                v_c, g_c = min(cur_branches, key=lambda pair: abs(pair[0] - v_p))
                if g_p < 0.0 <= g_c and (g_c - g_p) > 1e-12:
                    frac = -g_p / (g_c - g_p)
                    v_cross = v_p + frac * (v_c - v_p)
                    if min_unstable_v is None or v_cross < min_unstable_v:
                        min_unstable_v = v_cross
        prev_k_branches = cur_branches

    crossing_observed = min_unstable_v is not None
    return {
        "flutter_crossing_observed": crossing_observed,
        "status": "FLUTTER_CROSSING_DETECTED" if crossing_observed else "NO_FLUTTER_CROSSING_OBSERVED_WITHIN_TESTED_RANGE",
        "flutter_speed_m_s": round(min_unstable_v, 2) if min_unstable_v is not None else None,
        "divergence_speed_m_s": round(div_speed, 2) if div_speed is not None else None,
        "pk_branch_samples": len(sweep_curve),
        "air_density_kg_m3": air_density_kg_m3,
        "k_range": [float(k_min), float(k_max)],
        "vg_convention": "K^-1 (M + A/mu) q = ((1 + i*g)/w^2) q; flutter when g crosses < 0 to >= 0",
    }


def integrate_paris_crack_growth(
    *,
    initial_crack_mm: float = 1.2,
    fracture_toughness_mpa_sqrt_m: float = 32.0,
    stress_range_mpa: float = 85.0,
    paris_c: float = 1.8e-11,
    paris_m: float = 3.1,
) -> dict[str, Any]:
    """Integrate Paris law da/dN = C*(Y*dSigma*sqrt(pi*a))^m from a0 to Kc critical length."""
    y_geom = 1.12
    a_crit_m = ((fracture_toughness_mpa_sqrt_m / (y_geom * stress_range_mpa)) ** 2) / math.pi
    a0_m = initial_crack_mm * 1e-3
    cycles = 0.0
    if a_crit_m > a0_m:
        grid = np.linspace(a0_m, a_crit_m, 100)
        da = float(grid[1] - grid[0])
        mids = 0.5 * (grid[:-1] + grid[1:])
        dk = y_geom * stress_range_mpa * np.sqrt(math.pi * mids)
        dadn = np.maximum(1e-14, paris_c * np.power(dk, paris_m))
        cycles = float(np.sum(da / dadn))
    return {
        "critical_crack_mm": round(a_crit_m * 1000.0, 2),
        "cycles_to_critical": round(cycles, 1),
        "ndi_interval_cycles": round(cycles * 0.25, 1),
        "fracture_safe": bool(a_crit_m * 1000.0 > initial_crack_mm * 2.0 and cycles >= 10000.0),
    }


def evaluate_thin_walled_shear_and_cure(
    *,
    torque_nm: float = 240.0,
    closed_cell_area_m2: float = 0.012,
    web_shear_n: float = 4500.0,
    web_height_m: float = 0.14,
    web_thickness_m: float = 0.002,
    cure_temp_c: float = 180.0,
    cure_time_min: float = 120.0,
    autoclave_bar: float = 6.5,
) -> dict[str, Any]:
    """Bredt-Batho shear flow, open C-channel shear center, diagonal tension web & autoclave cure kinetics."""
    q_flow = torque_nm / (2.0 * max(1e-4, closed_cell_area_m2))
    shear_center_m = 0.42 * web_height_m
    tau_web = web_shear_n / max(1e-5, web_height_m * web_thickness_m)
    tau_cr = 4.8e10 * ((web_thickness_m / max(0.02, web_height_m)) ** 2)
    diag_k = math.tanh(0.5 * math.log10(tau_web / max(1.0, tau_cr))) if tau_web > tau_cr else 0.0

    t_k = cure_temp_c + 273.15
    rate = 0.025 * math.exp(-4800.0 * (1.0 / t_k - 1.0 / 453.15))
    doc = 1.0 - math.exp(-rate * max(1.0, cure_time_min))
    void_pct = max(0.15, min(6.5, 2.8 / max(0.5, autoclave_bar)))
    return {
        "shear_flow_n_m": round(q_flow, 1),
        "shear_center_offset_m": round(shear_center_m, 4),
        "diagonal_tension_k": round(diag_k, 3),
        "resin_degree_of_cure": round(doc, 4),
        "void_fraction_pct": round(void_pct, 2),
        "cure_ok": bool(doc >= 0.90 and void_pct <= 1.5),
    }
