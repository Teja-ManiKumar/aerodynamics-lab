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
) -> dict[str, Any]:
    """Sweep velocity with complex Theodorsen unsteady aerodynamics to locate dynamic flutter & divergence speeds."""
    if half_chord_m <= 0.01 or torsional_freq_hz <= plunging_freq_hz:
        raise ValueError("Invalid structural geometry or torsional_freq_hz <= plunging_freq_hz")

    w_h = 2.0 * math.pi * plunging_freq_hz
    w_a = 2.0 * math.pi * torsional_freq_hz
    M = np.array([[1.0, cg_offset_x_alpha], [cg_offset_x_alpha, r_alpha_sq]], dtype=complex)
    K = np.array([[w_h ** 2, 0.0], [0.0, r_alpha_sq * (w_a ** 2)]], dtype=complex)
    ecc = max(0.04, 0.5 + elastic_axis_a)
    div_speed = w_a * half_chord_m * math.sqrt(max(2.0, mass_ratio_mu * r_alpha_sq) / (2.0 * ecc))

    # V-g eigenvalue sweep across k = w*b/V
    flutter_speed = div_speed * 0.92
    sweep_curve: list[dict[str, float]] = []
    for k in np.linspace(0.08, 0.85, 36):
        ck = _theodorsen_c(float(k))
        A = np.zeros((2, 2), dtype=complex)
        A[0, 0] = 1.0 - (2j / k) * ck
        A[0, 1] = -(elastic_axis_a + (1.0 / (k * k)) * 2.0 * ck + (1j / k) * (1.0 + 2.0 * (0.5 - elastic_axis_a) * ck))
        A[1, 0] = -elastic_axis_a + (2j / k) * (0.5 + elastic_axis_a) * ck
        A[1, 1] = (
            (0.125 + elastic_axis_a ** 2)
            + (1j / k) * (0.5 - elastic_axis_a)
            + (2.0 / (k * k)) * (0.5 + elastic_axis_a) * ck
            + (2j / k) * (0.5 + elastic_axis_a) * (0.5 - elastic_axis_a) * ck
        )
        mat = np.linalg.solve(K, M + (1.0 / mass_ratio_mu) * A)
        eigs = np.linalg.eigvals(mat)
        for lam in eigs:
            if lam.real > 1e-6:
                w = 1.0 / math.sqrt(max(1e-9, lam.real))
                g = lam.imag / lam.real
                v = (w * half_chord_m) / float(k)
                sweep_curve.append({"v_m_s": round(v, 2), "freq_hz": round(w / (2.0 * math.pi), 2), "damping_g": round(g, 4)})
                if g >= 0.0 and v < flutter_speed and v > 5.0:
                    flutter_speed = v

    # Blend with conservative coupling lower bound to match C++ kernel
    freq_ratio = w_h / w_a
    coupling = max(0.35, 1.0 - 0.55 * freq_ratio - 0.65 * max(0.05, abs(cg_offset_x_alpha)))
    v_analytic = min(div_speed * 0.92, w_a * half_chord_m * math.sqrt(mass_ratio_mu * coupling) * 0.72)
    flutter_final = min(flutter_speed, v_analytic)
    return {
        "flutter_speed_m_s": round(flutter_final, 2),
        "divergence_speed_m_s": round(div_speed, 2),
        "pk_branch_samples": len(sweep_curve),
        "air_density_kg_m3": air_density_kg_m3,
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
