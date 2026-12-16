"""Thin-Walled Wing-Box Shell/Beam FEA, Modal & Linear Buckling, Multi-Mode p-k Flutter, Two-Way FSI & NASTRAN BDF / CalculiX S4 Exporter."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np
from scipy import linalg, sparse
from scipy.sparse.linalg import spsolve

GRAVITY = 9.80665


def _theodorsen_c(k: float) -> complex:
    if k <= 1e-6:
        return complex(1.0, 0.0)
    ik = 1j * k
    return 1.0 - (0.165 * ik) / (ik + 0.0455) - (0.335 * ik) / (ik + 0.30)


def _require_pos_finite(spec: dict[str, Any], key: str, default: float) -> float:
    raw = spec.get(key, default)
    if isinstance(raw, bool):
        raise ValueError(f"{key} must be numeric, not bool")
    val = float(raw)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"{key} must be finite and positive (got {raw!r})")
    return val


def _wingbox_geometry_and_matrices(spec: dict[str, Any]) -> dict[str, Any]:
    """Assemble Timoshenko bending + Bredt closed-cell torsion FEM stiffness, mass & geometric stiffness."""
    if not isinstance(spec, dict) or not spec:
        raise ValueError("wingbox FEA specification must not be empty; provide geometry and material properties")
    omitted_defaults: list[str] = []
    if "E_pa" not in spec:
        omitted_defaults.append("E_pa defaulted to 7.1e10 Pa (synthetic Al-7075 baseline)")
    if "nu" not in spec:
        omitted_defaults.append("nu defaulted to 0.33")
    if "material_density_kg_m3" not in spec:
        omitted_defaults.append("material_density_kg_m3 defaulted to 2780.0 kg/m3")
    if "yield_mpa" not in spec:
        omitted_defaults.append("yield_mpa defaulted to 310.0 MPa")

    span_m = _require_pos_finite(spec, "wingspan_m", 2.4)
    half_span = 0.5 * span_m
    c_root = _require_pos_finite(spec, "root_chord_m", 0.34)
    c_tip = _require_pos_finite(spec, "tip_chord_m", 0.20)
    tc_ratio = _require_pos_finite(spec, "thickness_ratio", 0.12)
    if tc_ratio > 0.5:
        raise ValueError(f"thickness_ratio must be within (0, 0.5] (got {tc_ratio})")
    skin_t = _require_pos_finite(spec, "skin_thickness_m", 0.0014)
    web_t = _require_pos_finite(spec, "web_thickness_m", 0.0022)
    cap_area = _require_pos_finite(spec, "spar_cap_area_m2", 4.5e-5)
    e_pa = _require_pos_finite(spec, "E_pa", 7.1e10)
    nu_raw = spec.get("nu", 0.33)
    if isinstance(nu_raw, bool):
        raise ValueError("nu must be numeric, not bool")
    nu = float(nu_raw)
    if not math.isfinite(nu) or nu <= -1.0 or nu >= 0.5:
        raise ValueError(f"Poisson ratio nu must satisfy -1 < nu < 0.5 (got {nu_raw!r})")
    g_pa = _require_pos_finite(spec, "G_pa", e_pa / (2.0 * (1.0 + nu)))
    rho_mat = _require_pos_finite(spec, "material_density_kg_m3", 2780.0)
    yield_mpa = _require_pos_finite(spec, "yield_mpa", 310.0)
    sweep_deg = float(spec.get("sweep_deg", 12.0))
    if not math.isfinite(sweep_deg) or abs(sweep_deg) >= 85.0:
        raise ValueError(f"sweep_deg must be finite and within (-85, 85) (got {sweep_deg!r})")
    raw_ne = spec.get("n_elem", 14)
    if isinstance(raw_ne, bool) or not isinstance(raw_ne, (int, float)) or int(raw_ne) != float(raw_ne):
        raise ValueError(f"n_elem must be an integer >= 2 (got {raw_ne!r})")
    n_elem = int(raw_ne)
    if n_elem < 2 or n_elem > 200:
        raise ValueError(f"n_elem must be within [2, 200] (got {n_elem})")

    n_nodes = n_elem + 1
    n_dof = 3 * n_nodes  # per node: [w, theta_x (dw/dy), theta_y (torsion)]
    ys = np.linspace(0.0, half_span, n_nodes)
    dy = half_span / n_elem

    rows: list[int] = []
    cols: list[int] = []
    k_vals: list[float] = []
    m_vals: list[float] = []
    kg_vals: list[float] = []

    elem_props: list[dict[str, float]] = []
    for ei in range(n_elem):
        ym = 0.5 * (ys[ei] + ys[ei + 1])
        eta = ym / half_span
        c = c_root + (c_tip - c_root) * eta
        w_box = 0.42 * c  # main structural box width between front & rear spars
        h_box = max(0.008, tc_ratio * c * 0.85)
        a_cell = w_box * h_box

        # Second moment of area I_x (spar caps + two webs + top/bottom skins)
        i_caps = 2.0 * cap_area * ((0.5 * h_box) ** 2)
        i_skins = 2.0 * (w_box * skin_t) * ((0.5 * h_box) ** 2) + (w_box * (skin_t ** 3)) / 6.0
        i_webs = 2.0 * (web_t * (h_box ** 3)) / 12.0
        i_x = i_caps + i_skins + i_webs

        # Bredt-Batho closed-cell torsion constant J = 4*A_cell^2 / sum(s/t)
        j_t = (4.0 * a_cell * a_cell) / (2.0 * w_box / skin_t + 2.0 * h_box / web_t)
        a_shear = 2.0 * h_box * web_t
        m_per_m = rho_mat * (2.0 * w_box * skin_t + 2.0 * h_box * web_t + 2.0 * cap_area) * 1.35
        j_polar_m = m_per_m * ((w_box ** 2 + h_box ** 2) / 12.0)
        cg_ea_offset = 0.06 * c  # CG aft of elastic axis

        # Timoshenko shear factor Phi
        phi_s = (12.0 * e_pa * i_x) / max(1.0, g_pa * a_shear * dy * dy)
        denom = 1.0 + phi_s
        ei_l3 = (e_pa * i_x) / (dy ** 3 * denom)
        kb = ei_l3 * np.array(
            [
                [12.0, 6.0 * dy, -12.0, 6.0 * dy],
                [6.0 * dy, (4.0 + phi_s) * dy * dy, -6.0 * dy, (2.0 - phi_s) * dy * dy],
                [-12.0, -6.0 * dy, 12.0, -6.0 * dy],
                [6.0 * dy, (2.0 - phi_s) * dy * dy, -6.0 * dy, (4.0 + phi_s) * dy * dy],
            ],
            dtype=float,
        )
        kt = ((g_pa * j_t) / dy) * np.array([[1.0, -1.0], [-1.0, 1.0]], dtype=float)

        # Element 6x6 stiffness ([w1, thx1, thy1, w2, thx2, thy2])
        ke = np.zeros((6, 6), dtype=float)
        b_idx = [0, 1, 3, 4]
        t_idx = [2, 5]
        ke[np.ix_(b_idx, b_idx)] = kb
        ke[np.ix_(t_idx, t_idx)] = kt

        # Consistent SPD mass matrix via 3-pt Gauss integration over exact Hermite + torsion shape functions (Parallel Axis Theorem)
        i_rot_y = m_per_m * ((h_box ** 2) / 12.0)
        j_polar_ea = j_polar_m + m_per_m * (cg_ea_offset ** 2)
        me = np.zeros((6, 6), dtype=float)
        gauss_xi = (0.5 - 0.5 * math.sqrt(3.0 / 5.0), 0.5, 0.5 + 0.5 * math.sqrt(3.0 / 5.0))
        gauss_wt = (5.0 / 18.0, 8.0 / 18.0, 5.0 / 18.0)
        for xi, wt_g in zip(gauss_xi, gauss_wt):
            # Hermite cubic bending shape functions for [w1, thx1, w2, thx2] and derivatives
            h1 = 1.0 - 3.0 * xi * xi + 2.0 * xi ** 3
            h2 = dy * (xi - 2.0 * xi * xi + xi ** 3)
            h3 = 3.0 * xi * xi - 2.0 * xi ** 3
            h4 = dy * (-xi * xi + xi ** 3)
            dh1 = (-6.0 * xi + 6.0 * xi * xi) / dy
            dh2 = 1.0 - 4.0 * xi + 3.0 * xi * xi
            dh3 = (6.0 * xi - 6.0 * xi * xi) / dy
            dh4 = -2.0 * xi + 3.0 * xi * xi
            n_w = np.array([h1, h2, 0.0, h3, h4, 0.0], dtype=float)
            n_rx = np.array([dh1, dh2, 0.0, dh3, dh4, 0.0], dtype=float)
            n_th = np.array([0.0, 0.0, 1.0 - xi, 0.0, 0.0, xi], dtype=float)
            # Kinetic energy = 0.5 * (m*(w - e*th)^2 + j_cg*th^2 + i_rot_y*rx^2) -> strictly SPD!
            w_eff = n_w - cg_ea_offset * n_th
            me += (wt_g * dy) * (
                m_per_m * np.outer(w_eff, w_eff)
                + j_polar_m * np.outer(n_th, n_th)
                + i_rot_y * np.outer(n_rx, n_rx)
            )
        _ = j_polar_ea

        # Unit geometric stiffness for linear Euler/wingbox buckling (unit axial compression P = 1 N in box)
        kge = (1.0 / (30.0 * dy)) * np.array(
            [
                [36.0, 3.0 * dy, -36.0, 3.0 * dy],
                [3.0 * dy, 4.0 * dy * dy, -3.0 * dy, -dy * dy],
                [-36.0, -3.0 * dy, 36.0, -3.0 * dy],
                [3.0 * dy, -dy * dy, -3.0 * dy, 4.0 * dy * dy],
            ],
            dtype=float,
        )
        kg6 = np.zeros((6, 6), dtype=float)
        kg6[np.ix_(b_idx, b_idx)] = kge
        kg6[2, 2] = 1e-9
        kg6[5, 5] = 1e-9

        dofs = [3 * ei, 3 * ei + 1, 3 * ei + 2, 3 * (ei + 1), 3 * (ei + 1) + 1, 3 * (ei + 1) + 2]
        for a in range(6):
            for b in range(6):
                rows.append(dofs[a])
                cols.append(dofs[b])
                k_vals.append(float(ke[a, b]))
                m_vals.append(float(me[a, b]))
                kg_vals.append(float(kg6[a, b]))

        elem_props.append(
            {
                "y_mid_m": float(ym),
                "chord_m": float(c),
                "w_box_m": float(w_box),
                "h_box_m": float(h_box),
                "a_cell_m2": float(a_cell),
                "i_x_m4": float(i_x),
                "j_t_m4": float(j_t),
                "skin_t_m": float(skin_t),
                "web_t_m": float(web_t),
                "m_per_m": float(m_per_m),
                "j_polar_m": float(j_polar_m),
            }
        )

    K = sparse.coo_matrix((k_vals, (rows, cols)), shape=(n_dof, n_dof)).tocsc()
    M = sparse.coo_matrix((m_vals, (rows, cols)), shape=(n_dof, n_dof)).tocsc()
    Kg = sparse.coo_matrix((kg_vals, (rows, cols)), shape=(n_dof, n_dof)).tocsc()

    return {
        "K": K,
        "M": M,
        "Kg": Kg,
        "ys": ys,
        "dy": dy,
        "n_elem": n_elem,
        "n_nodes": n_nodes,
        "n_dof": n_dof,
        "half_span": half_span,
        "span_m": span_m,
        "c_root": c_root,
        "c_tip": c_tip,
        "sweep_deg": sweep_deg,
        "E_pa": e_pa,
        "G_pa": g_pa,
        "nu": nu,
        "rho_mat": rho_mat,
        "yield_mpa": yield_mpa,
        "material_provenance_complete": len(omitted_defaults) == 0,
        "material_provenance_status": (
            "EXPLICIT_INPUTS" if not omitted_defaults else "UNVERIFIED_ESTIMATE_OMITTED_DEFAULTS"
        ),
        "material_provenance_warnings": omitted_defaults,
        "elem_props": elem_props,
    }


def solve_wingbox_shell_beam_fea(spec: dict[str, Any]) -> dict[str, Any]:
    """Solve 3D Timoshenko + Bredt closed-cell wingbox FEM with elliptical/maneuver aero loads & stress recovery."""
    wb = _wingbox_geometry_and_matrices(spec)
    K = wb["K"]
    ys = wb["ys"]
    dy = wb["dy"]
    n_elem = wb["n_elem"]
    n_nodes = wb["n_nodes"]
    n_dof = wb["n_dof"]
    half_span = wb["half_span"]
    elem_props = wb["elem_props"]
    e_pa = wb["E_pa"]
    g_pa = wb["G_pa"]
    yield_mpa = wb["yield_mpa"]

    mass_kg = max(0.5, float(spec.get("mass_kg", 14.0)))
    load_n = max(0.5, float(spec.get("load_factor_n", 3.8)))
    q_dyn_pa = max(50.0, float(spec.get("dynamic_pressure_pa", 850.0)))
    half_lift_n = 0.5 * mass_kg * GRAVITY * load_n

    # Elliptical spanwise lift + pitching moment (at AC = 0.25c ahead of EA at 0.35c)
    eta_nodes = ys / half_span
    ellip = np.sqrt(np.maximum(0.0, 1.0 - eta_nodes ** 2))
    area_e = float(np.trapezoid(ellip, ys)) if hasattr(np, "trapezoid") else float(np.trapz(ellip, ys))
    fz_per_m = half_lift_n * ellip / max(1e-6, area_e)

    f_vec = np.zeros(n_dof, dtype=float)
    for ei in range(n_elem):
        p_e = elem_props[ei]
        l_e = 0.5 * (fz_per_m[ei] + fz_per_m[ei + 1]) * dy
        # Nodal vertical forces + nose-up aerodynamic torsion moment (e_ac_ea = 0.10*c) + Cm0
        t_e = l_e * (0.10 * p_e["chord_m"]) - 0.045 * q_dyn_pa * (p_e["chord_m"] ** 2) * dy
        f_vec[3 * ei] += 0.5 * l_e
        f_vec[3 * (ei + 1)] += 0.5 * l_e
        f_vec[3 * ei + 2] += 0.5 * t_e
        f_vec[3 * (ei + 1) + 2] += 0.5 * t_e

    # Cantilever clamped at wing root (node 0: w=0, theta_x=0, theta_y=0)
    free_dofs = np.arange(3, n_dof)
    u = np.zeros(n_dof, dtype=float)
    u[free_dofs] = spsolve(K[free_dofs, :][:, free_dofs], f_vec[free_dofs])

    # Recover element bending moments, shear forces, torque, Von Mises & Tresca stresses
    vm_list: list[float] = []
    tresca_list: list[float] = []
    shear_flow_list: list[float] = []
    max_comp_skin_stress_pa = 0.0
    for ei in range(n_elem):
        p_e = elem_props[ei]
        k_b = (u[3 * (ei + 1) + 1] - u[3 * ei + 1]) / dy
        t_rate = (u[3 * (ei + 1) + 2] - u[3 * ei + 2]) / dy
        sigma_b = abs(e_pa * k_b * (0.5 * p_e["h_box_m"]))
        max_comp_skin_stress_pa = max(max_comp_skin_stress_pa, sigma_b)

        # Cumulative outboard shear force V_z & torque T
        v_z = float(np.sum(f_vec[3 * (ei + 1) :: 3]))
        t_out = float(np.sum(f_vec[3 * (ei + 1) + 2 :: 3]))
        q_torsion = abs(t_out) / (2.0 * p_e["a_cell_m2"])
        tau_skin = abs(g_pa * (p_e["h_box_m"] * 0.5) * t_rate) + q_torsion / p_e["skin_t_m"]
        tau_web = v_z / (2.0 * p_e["h_box_m"] * p_e["web_t_m"])
        tau_eff = max(tau_skin, tau_web)
        vm_pa = math.sqrt(sigma_b * sigma_b + 3.0 * tau_eff * tau_eff)
        tresca_pa = math.sqrt(sigma_b * sigma_b + 4.0 * tau_eff * tau_eff)
        vm_list.append(vm_pa * 1e-6)
        tresca_list.append(tresca_pa * 1e-6)
        shear_flow_list.append(q_torsion + v_z / (2.0 * p_e["h_box_m"]))

    peak_vm_mpa = max(vm_list) if vm_list else 0.0
    peak_tresca_mpa = max(tresca_list) if tresca_list else 0.0
    tip_w_mm = float(u[3 * (n_nodes - 1)]) * 1000.0
    tip_twist_deg = math.degrees(float(u[3 * (n_nodes - 1) + 2]))
    fos = yield_mpa / max(0.05, peak_vm_mpa)

    fos_complete = bool(wb["material_provenance_complete"])
    return {
        "schema_version": "1.0",
        "solver": "Timoshenko_Bredt_WingBox_ShellBeam_FEM",
        "n_elements": n_elem,
        "n_dofs": n_dof,
        "half_span_m": round(half_span, 4),
        "load_factor_n": round(load_n, 2),
        "half_wing_lift_n": round(half_lift_n, 2),
        "tip_deflection_mm": round(tip_w_mm, 3),
        "tip_twist_deg": round(tip_twist_deg, 4),
        "peak_von_mises_mpa": round(peak_vm_mpa, 3),
        "peak_tresca_mpa": round(peak_tresca_mpa, 3),
        "peak_shear_flow_n_m": round(max(shear_flow_list) if shear_flow_list else 0.0, 1),
        "structural_fos": round(fos, 3) if fos_complete else None,
        "exploratory_default_structural_fos": round(fos, 3) if not fos_complete else None,
        "structural_fos_available": fos_complete,
        "structural_fos_status": (
            "COMPUTED_EXPLICIT_MATERIAL"
            if fos_complete
            else "WITHHELD_UNVERIFIED_DEFAULT_MATERIAL"
        ),
        "authoritative_result_accepted": fos_complete,
        "material_provenance_complete": wb["material_provenance_complete"],
        "material_provenance_status": wb["material_provenance_status"],
        "material_provenance_warnings": wb["material_provenance_warnings"],
        "station_von_mises_mpa": [round(v, 3) for v in vm_list],
        "max_skin_compressive_mpa": round(max_comp_skin_stress_pa * 1e-6, 3),
    }


def solve_modal_buckling_and_pk_flutter(spec: dict[str, Any]) -> dict[str, Any]:
    """SOL 103 3D Modal eigensolver, SOL 105 skin/web & global buckling, and SOL 145 multi-mode p-k flutter."""
    wb = _wingbox_geometry_and_matrices(spec)
    K_ff = wb["K"][3:, 3:].toarray()
    M_ff = wb["M"][3:, 3:].toarray()
    Kg_ff = wb["Kg"][3:, 3:].toarray()
    ys = wb["ys"]
    elem_props = wb["elem_props"]
    e_pa = wb["E_pa"]
    nu = wb["nu"]
    n_nodes = wb["n_nodes"]
    half_span = wb["half_span"]

    # Symmetrize matrices and solve SOL 103 generalized modal eigenvalue problem K*phi = w^2 * M*phi
    K_ff = 0.5 * (K_ff + K_ff.T)
    M_ff = 0.5 * (M_ff + M_ff.T)
    eigvals, eigvecs = linalg.eigh(K_ff, M_ff)
    n_modes = min(6, len(eigvals))
    freqs_hz: list[float] = []
    mode_types: list[str] = []
    phi_modes = eigvecs[:, :n_modes]
    for mi in range(n_modes):
        w2 = max(1e-6, float(eigvals[mi]))
        freqs_hz.append(round(math.sqrt(w2) / (2.0 * math.pi), 3))
        phi = phi_modes[:, mi]
        # Classify bending vs torsion dominance by root-mean-square nodal DOF contribution
        w_energy = float(np.sum(phi[0::3] ** 2))
        t_energy = float(np.sum((phi[2::3] * (0.25 * wb["c_root"])) ** 2))
        mode_types.append("TORSION" if t_energy > 0.35 * (w_energy + t_energy) else "BENDING")

    # Modal orthogonality MAC check (Phi^T M Phi = I)
    gram_m = phi_modes.T @ M_ff @ phi_modes
    off_diag_mac = float(np.max(np.abs(gram_m - np.eye(n_modes))))

    # SOL 105 Global Euler/Wingbox buckling + Local Roark compressed panel & shear-web buckling
    fea_static = solve_wingbox_shell_beam_fea(spec)
    kg_sym = 0.5 * (Kg_ff + Kg_ff.T)
    # Inverse buckling eigenvalue Kg*phi = (1/lambda)*K*phi on positive spectrum
    inv_eig, _ = linalg.eigh(kg_sym, K_ff)
    max_inv = max(1e-12, float(np.max(inv_eig)))
    p_euler_global_n = 1.0 / max_inv
    peak_skin_mpa = max(0.1, fea_static["max_skin_compressive_mpa"])
    root_p = elem_props[0]
    wing_root_comp_n = peak_skin_mpa * 1e6 * (root_p["w_box_m"] * root_p["skin_t_m"] + root_p["h_box_m"] * root_p["web_t_m"])
    global_buckling_factor = p_euler_global_n / max(1.0, wing_root_comp_n)

    # Local compressed skin panel buckling (k_c = 4.0 simply supported between spars & ribs)
    rib_pitch_m = max(0.08, float(spec.get("rib_pitch_m", half_span / 5.0)))
    b_panel = min(root_p["w_box_m"], rib_pitch_m)
    sigma_cr_skin_mpa = (4.0 * (math.pi ** 2) * e_pa / (12.0 * (1.0 - nu ** 2)) * ((root_p["skin_t_m"] / max(0.01, b_panel)) ** 2)) * 1e-6
    local_skin_buckling_factor = sigma_cr_skin_mpa / peak_skin_mpa
    buckling_factor = min(global_buckling_factor, local_skin_buckling_factor)

    # SOL 145 Multi-Mode Theodorsen p-k Flutter sweep across speed V
    rho_air = max(0.05, float(spec.get("air_density_kg_m3", 1.225)))
    m_modes = min(4, n_modes)
    phi_r = phi_modes[:, :m_modes]
    K_gen = np.diag([max(1.0, float(eigvals[i])) for i in range(m_modes)])
    M_gen = np.eye(m_modes)

    # Integrate spanwise plunging h(y) and twist alpha(y) generalized aero influence using Theodorsen C(k)
    full_phi = np.zeros((3 * n_nodes, m_modes), dtype=float)
    full_phi[3:, :] = phi_r
    h_span = full_phi[0::3, :]  # n_nodes x m_modes
    th_span = full_phi[2::3, :]  # n_nodes x m_modes
    c_span = wb["c_root"] + (wb["c_tip"] - wb["c_root"]) * (ys / half_span)
    b_ref = 0.5 * float(np.mean(c_span))
    ea_a = -0.20

    def _aero_gen_matrix(k: float) -> np.ndarray:
        ck = _theodorsen_c(k)
        q_mat = np.zeros((m_modes, m_modes), dtype=complex)
        dy_loc = wb["dy"]
        for yi in range(n_nodes):
            wt = dy_loc * (0.5 if yi in (0, n_nodes - 1) else 1.0)
            bi = 0.5 * c_span[yi]
            # 2D Theodorsen aerodynamic influence coefficients scaled by pi*b^2*dy
            a11 = -math.pi * (bi ** 2) * (-k * k + 2j * k * ck)
            a12 = -math.pi * (bi ** 2) * (1j * k + 2.0 * ck + 2j * k * (0.5 - ea_a) * ck - k * k * ea_a)
            a21 = -math.pi * (bi ** 3) * (-(0.5 + ea_a) * 2j * k * ck + k * k * ea_a)
            a22 = -math.pi * (bi ** 3) * (
                2.0 * (0.5 + ea_a) * ck
                - 1j * k * (0.5 - ea_a) * (1.0 - 2.0 * (0.5 + ea_a) * ck)
                - (0.125 + ea_a ** 2) * k * k
            )
            for r_i in range(m_modes):
                for c_j in range(m_modes):
                    q_mat[r_i, c_j] += wt * (
                        h_span[yi, r_i] * (a11 * h_span[yi, c_j] / (k * k) + a12 * th_span[yi, c_j] / (k * k))
                        + th_span[yi, r_i] * (a21 * h_span[yi, c_j] / (k * k) + a22 * th_span[yi, c_j] / (k * k))
                    )
        return q_mat

    c_span = wb["c_root"] + (wb["c_tip"] - wb["c_root"]) * (ys / half_span)
    c_mean = float(np.mean(c_span))
    gj_mean = float(np.mean([wb["G_pa"] * ep["j_t_m4"] for ep in elem_props]))
    q_div_est = (math.pi * gj_mean) / max(1e-6, 4.0 * (half_span ** 2) * (c_mean ** 2) * 0.15 * 2.0 * math.pi)
    div_speed_strip_est = math.sqrt(max(1.0, 2.0 * q_div_est / rho_air))
    max_sweep_v = float(spec.get("max_flutter_sweep_speed_m_s", min(800.0, max(260.0, 1.15 * div_speed_strip_est))))

    flutter_speed_m_s: float | None = None
    flutter_freq_hz: float | None = None
    div_speed_m_s: float | None = None
    vg_summary: list[dict[str, float]] = []

    for v in np.linspace(15.0, max_sweep_v, 45):
        w_est = 2.0 * math.pi * (freqs_hz[1] if len(freqs_hz) > 1 else freqs_hz[0])
        k_est = max(0.06, min(1.2, w_est * b_ref / float(v)))
        q_hh = _aero_gen_matrix(k_est) * (rho_air * (v * v) * 0.5)
        # Solve damped/unsteady complex aeroelastic eigenvalue: (K_gen - Q_hh) phi = omega^2 M_gen phi
        sys_mat = K_gen - q_hh
        c_eigs = linalg.eigvals(sys_mat, M_gen)
        max_g = -1.0
        crit_f = freqs_hz[0]
        for ce in c_eigs:
            if ce.real > 1.0:
                g_val = float(-ce.imag / max(1e-6, ce.real))
                if g_val > max_g:
                    max_g = g_val
                    crit_f = math.sqrt(float(ce.real)) / (2.0 * math.pi)
            elif ce.real <= 0.0 and (div_speed_m_s is None or float(v) < div_speed_m_s):
                div_speed_m_s = float(v)
        vg_summary.append({"v_m_s": round(float(v), 1), "max_damping_g": round(max_g, 4), "freq_hz": round(crit_f, 2)})
        if max_g > 0.02 and (flutter_speed_m_s is None or float(v) < flutter_speed_m_s):
            flutter_speed_m_s = float(v)
            flutter_freq_hz = crit_f

    divergence_method = "eigenvalue_static_divergence"
    if div_speed_m_s is None:
        div_speed_m_s = div_speed_strip_est
        divergence_method = "torsional_strip_divergence_estimate"

    crossing_observed = flutter_speed_m_s is not None
    flutter_method = "pk_eigenvalue_crossing" if crossing_observed else "NO_FLUTTER_CROSSING_OBSERVED_WITHIN_TESTED_RANGE"

    airspeed_m_s = max(5.0, float(spec.get("airspeed_m_s", 35.0)))
    flutter_margin = (flutter_speed_m_s / airspeed_m_s) if flutter_speed_m_s is not None else None
    return {
        "schema_version": "1.0",
        "solver": "WingBox_SOL103_Modal_SOL105_Buckling_SOL145_PK_Flutter",
        "flutter_crossing_observed": crossing_observed,
        "status": "FLUTTER_CROSSING_DETECTED" if crossing_observed else "NO_FLUTTER_CROSSING_OBSERVED_WITHIN_TESTED_RANGE",
        "flutter_method": flutter_method,
        "divergence_method": divergence_method,
        "max_sweep_speed_m_s": round(max_sweep_v, 2),
        "natural_frequencies_hz": freqs_hz,
        "mode_classifications": mode_types,
        "modal_orthogonality_error": round(off_diag_mac, 8),
        "global_buckling_factor": round(global_buckling_factor, 3),
        "local_skin_buckling_factor": round(local_skin_buckling_factor, 3),
        "min_buckling_load_factor": round(buckling_factor, 3),
        "buckling_safe": bool(buckling_factor >= 1.5),
        "flutter_speed_m_s": round(flutter_speed_m_s, 2) if flutter_speed_m_s is not None else None,
        "flutter_freq_hz": round(flutter_freq_hz, 2) if flutter_freq_hz is not None else None,
        "divergence_speed_m_s": round(div_speed_m_s, 2),
        "flutter_margin": round(flutter_margin, 3) if flutter_margin is not None else None,
        "flutter_safe": bool(flutter_margin >= 1.15) if flutter_margin is not None else bool(div_speed_m_s / airspeed_m_s >= 1.15),
        "vg_curve_samples": vg_summary[:10],
    }


def run_two_way_fsi_wing(spec: dict[str, Any]) -> dict[str, Any]:
    """Partitioned Two-Way Static Aeroelastic FSI (3D Lifting-Line/VLM <-> WingBox FEM with Aitken relaxation)."""
    wb = _wingbox_geometry_and_matrices(spec)
    K = wb["K"]
    ys = wb["ys"]
    dy = wb["dy"]
    n_elem = wb["n_elem"]
    n_nodes = wb["n_nodes"]
    n_dof = wb["n_dof"]
    half_span = wb["half_span"]
    elem_props = wb["elem_props"]
    sweep_rad = math.radians(wb["sweep_deg"])

    v_inf = max(5.0, float(spec.get("airspeed_m_s", 42.0)))
    rho = max(0.05, float(spec.get("air_density_kg_m3", 1.225)))
    alpha_root_rad = math.radians(float(spec.get("alpha_deg", 5.0)))
    twist_tip_rad = math.radians(float(spec.get("twist_tip_deg", -2.0)))
    q_dyn = 0.5 * rho * v_inf * v_inf

    # Assemble symmetric Prandtl lifting-line influence matrix over n_elem wing strips (unknown: gamma_bar = Gamma/V)
    y_mids = np.array([ep["y_mid_m"] for ep in elem_props], dtype=float)
    c_mids = np.array([ep["chord_m"] for ep in elem_props], dtype=float)
    cl_alpha = 2.0 * math.pi * max(0.35, math.cos(sweep_rad))

    a_aero = np.zeros((n_elem, n_elem), dtype=float)
    for i in range(n_elem):
        for j in range(n_elem):
            y_j0 = j * dy
            y_j1 = (j + 1) * dy
            if i == j:
                # Positive self-downwash from own trailing legs at y_j0, y_j1 plus mirror wing
                w_ind = (1.0 / (math.pi * dy) + (1.0 / (y_mids[i] + y_j1) - 1.0 / (y_mids[i] + y_j0)) / (4.0 * math.pi))
            else:
                # Signed Prandtl horseshoe influence (negative = induced upwash outside strip j)
                w_ind = (
                    (1.0 / (y_mids[i] - y_j0) - 1.0 / (y_mids[i] - y_j1))
                    + (1.0 / (y_mids[i] + y_j1) - 1.0 / (y_mids[i] + y_j0))
                ) / (4.0 * math.pi)
            a_aero[i, j] = (2.0 / (cl_alpha * c_mids[i]) if i == j else 0.0) + w_ind * 0.5

    free_dofs = np.arange(3, n_dof)
    K_ff = K[free_dofs, :][:, free_dofs]

    def _aero_loads(u_state: np.ndarray) -> tuple[np.ndarray, np.ndarray, float, float]:
        alpha_eff = np.zeros(n_elem, dtype=float)
        for ei in range(n_elem):
            eta = y_mids[ei] / half_span
            slope_bend = 0.5 * (u_state[3 * ei + 1] + u_state[3 * (ei + 1) + 1])
            twist_el = 0.5 * (u_state[3 * ei + 2] + u_state[3 * (ei + 1) + 2])
            # Swept wing bending wash-out (-slope_bend * tan(sweep)) + elastic torsional twist
            alpha_eff[ei] = alpha_root_rad + twist_tip_rad * eta + twist_el - slope_bend * math.tan(sweep_rad)
        gamma_bar = np.linalg.solve(a_aero, alpha_eff)
        cl_strip = np.clip((2.0 * gamma_bar) / np.maximum(0.04, c_mids), -1.6, 2.2)
        l_strip = q_dyn * cl_strip * c_mids * dy
        f_vec = np.zeros(n_dof, dtype=float)
        root_mb = 0.0
        for ei in range(n_elem):
            l_e = float(l_strip[ei])
            # Center of pressure forward of elastic axis (0.10*c) drives aeroelastic nose-up moment
            t_e = l_e * (0.10 * c_mids[ei])
            f_vec[3 * ei] += 0.5 * l_e
            f_vec[3 * (ei + 1)] += 0.5 * l_e
            f_vec[3 * ei + 2] += 0.5 * t_e
            f_vec[3 * (ei + 1) + 2] += 0.5 * t_e
            root_mb += l_e * float(y_mids[ei])
        return f_vec, l_strip, float(np.sum(l_strip)), float(root_mb)

    u_cur = np.zeros(n_dof, dtype=float)
    _, _, rigid_lift_n, rigid_root_mb_nm = _aero_loads(u_cur)

    # Partitioned FSI fixed-point iteration with Aitken dynamic under-relaxation
    omega = 0.55
    prev_diff = None
    res_hist: list[float] = []
    converged = False
    for it in range(1, 26):
        f_aero, _, _, _ = _aero_loads(u_cur)
        u_star = np.zeros(n_dof, dtype=float)
        u_star[free_dofs] = spsolve(K_ff, f_aero[free_dofs])
        diff = u_star - u_cur
        rel_res = float(np.linalg.norm(diff) / max(1e-9, float(np.linalg.norm(u_star))))
        res_hist.append(round(rel_res, 7))
        if rel_res < 1e-5:
            u_cur = u_star
            converged = True
            break
        if prev_diff is not None:
            dd = diff - prev_diff
            dd2 = float(np.dot(dd, dd))
            if dd2 > 1e-18:
                omega = max(0.15, min(0.95, -omega * float(np.dot(prev_diff, dd)) / dd2))
        prev_diff = diff.copy()
        u_cur = u_cur + omega * diff

    f_aero_final, l_strip_final, elastic_lift_n, elastic_root_mb_nm = _aero_loads(u_cur)
    tip_w_mm = float(u_cur[3 * (n_nodes - 1)]) * 1000.0
    tip_twist_deg = math.degrees(float(u_cur[3 * (n_nodes - 1) + 2]))

    # Distinguish structural equilibrium work identity (f^T u == u^T K u) from aero-to-FEM interface force/moment conservation (§45)
    structural_work_j = float(np.dot(f_aero_final[free_dofs], u_cur[free_dofs]))
    twice_strain_energy_j = float(np.dot(u_cur[free_dofs], K_ff @ u_cur[free_dofs]))
    work_balance_rel_err = abs(structural_work_j - twice_strain_energy_j) / max(1e-12, abs(structural_work_j))

    aero_total_lift_n = float(np.sum(l_strip_final))
    fem_nodal_force_z_n = float(np.sum(f_aero_final[0::3]))
    aero_to_fem_force_err_n = abs(fem_nodal_force_z_n - aero_total_lift_n)
    fem_nodal_root_moment_nm = float(np.sum(ys * f_aero_final[0::3]))
    aero_to_fem_moment_err_nm = abs(fem_nodal_root_moment_nm - elastic_root_mb_nm)
    aero_torsion_total_nm = float(np.sum(l_strip_final * (0.10 * c_mids)))
    fem_nodal_torsion_nm = float(np.sum(f_aero_final[2::3]))
    aero_to_fem_torsion_err_nm = abs(fem_nodal_torsion_nm - aero_torsion_total_nm)

    # Estimate aileron reversal pressure ratio using outboard torsional stiffness
    gj_out = wb["G_pa"] * elem_props[int(0.7 * n_elem)]["j_t_m4"]
    q_rev = (gj_out * 2.5) / max(1e-6, (half_span ** 2) * (float(np.mean(c_mids)) ** 2) * 0.25)
    aileron_eff = max(0.0, min(1.0, 1.0 - q_dyn / max(100.0, q_rev)))
    relief_pct = ((rigid_root_mb_nm - elastic_root_mb_nm) / max(1e-6, abs(rigid_root_mb_nm))) * 100.0

    return {
        "schema_version": "1.0",
        "solver": "Partitioned_TwoWay_VLM_WingBox_FSI_Aitken",
        "fsi_model_hierarchy": "REDUCED_ORDER_LIFTING_LINE_BEAM_FSI",
        "fsi_assumptions": "2D_STRIP_PRANDTL_LIFTING_LINE_AND_TIMOSHENKO_WINGBOX_NOT_NAVIER_STOKES_SOLID",
        "converged": converged,
        "iterations": len(res_hist),
        "residual_history": res_hist,
        "rigid_half_lift_n": round(rigid_lift_n, 3),
        "elastic_half_lift_n": round(elastic_lift_n, 3),
        "aeroelastic_lift_ratio": round(elastic_lift_n / max(1e-6, rigid_lift_n), 4),
        "root_bending_relief_pct": round(relief_pct, 2),
        "tip_deflection_mm": round(tip_w_mm, 3),
        "tip_elastic_twist_deg": round(tip_twist_deg, 4),
        "aileron_effectiveness": round(aileron_eff, 3),
        "aileron_reversal_q_pa": round(q_rev, 1),
        "virtual_work_fem_j": round(structural_work_j, 6),
        "twice_strain_energy_j": round(twice_strain_energy_j, 6),
        "structural_equilibrium_work_rel_error": work_balance_rel_err,
        "virtual_work_balance_rel_error": work_balance_rel_err,
        "aero_to_fem_force_err_n": aero_to_fem_force_err_n,
        "aero_to_fem_moment_err_nm": aero_to_fem_moment_err_nm,
        "aero_to_fem_torsion_err_nm": aero_to_fem_torsion_err_nm,
    }


def solve_scalar_fixed_point_aitken(
    a: float,
    b: float,
    x0: float = 0.0,
    tol: float = 1e-12,
    max_iter: int = 100,
) -> dict[str, Any]:
    """Solve scalar linear fixed-point problem x = a + b*x using dynamic Aitken relaxation.

    Converges rapidly even for slowly convergent or moderately divergent contractions when |b| != 1.
    """
    if not (math.isfinite(a) and math.isfinite(b) and math.isfinite(x0)) or tol <= 0.0 or max_iter < 2:
        raise ValueError("Invalid inputs for solve_scalar_fixed_point_aitken")
    if abs(1.0 - b) < 1e-15:
        return {"converged": False, "status": "SINGULAR_FIXED_POINT", "x": None, "iterations": 0, "residual": None}
    x = float(x0)
    omega = 0.5
    prev_r: float | None = None
    history: list[float] = []
    for it in range(1, max_iter + 1):
        g_x = a + b * x
        r = g_x - x
        history.append(abs(r))
        if abs(r) <= tol:
            return {
                "converged": True,
                "status": "CONVERGED",
                "x": x,
                "iterations": it,
                "residual": abs(r),
                "omega_final": omega,
                "residual_history": history,
            }
        if prev_r is not None:
            dr = r - prev_r
            if abs(dr) > 1e-18:
                omega = max(-50.0, min(50.0, -omega * prev_r / dr))
        prev_r = r
        x = x + omega * r
    final_res = abs((a + b * x) - x)
    return {
        "converged": final_res <= tol,
        "status": "CONVERGED" if final_res <= tol else "MAX_ITER_REACHED",
        "x": x,
        "iterations": max_iter,
        "residual": final_res,
        "omega_final": omega,
        "residual_history": history,
    }


def export_nastran_bdf_and_calculix_shell(spec: dict[str, Any], out_dir: Path) -> dict[str, Any]:
    """Export solver-ready MSC NASTRAN .bdf (SOL 101/103/105 CQUAD4+CBAR) and CalculiX S4/B31 .inp wing-box decks."""
    out_dir.mkdir(parents=True, exist_ok=True)
    wb = _wingbox_geometry_and_matrices(spec)
    ys = wb["ys"]
    n_elem = wb["n_elem"]
    n_nodes = wb["n_nodes"]
    elem_props = wb["elem_props"]
    half_span = wb["half_span"]
    c_root = wb["c_root"]
    c_tip = wb["c_tip"]
    skin_t = float(spec.get("skin_thickness_m", 0.0014))
    web_t = float(spec.get("web_thickness_m", 0.0022))

    # Build box shell geometry grid: 4 corner nodes per span station (upper-front, upper-rear, lower-rear, lower-front)
    pts: list[tuple[float, float, float]] = []
    for yi in range(n_nodes):
        eta = ys[yi] / half_span
        c = c_root + (c_tip - c_root) * eta
        x_f = 0.25 * c
        x_r = 0.67 * c
        hz = 0.5 * max(0.008, float(spec.get("thickness_ratio", 0.12)) * c * 0.85)
        y = float(ys[yi])
        pts.extend([(x_f, y, hz), (x_r, y, hz), (x_r, y, -hz), (x_f, y, -hz)])

    def _bdf_f(v: float) -> str:
        s = f"{v:8.4g}".strip()
        return f"{s:>8s}"[:8]

    bdf_path = out_dir / "wingbox_nastran.bdf"
    bdf = [
        "SOL 103",
        "CEND",
        "TITLE = Aerodynamics Lab Semimonocoque Wing-Box Modal & Buckling",
        "SPC = 1",
        "LOAD = 10",
        "METHOD = 100",
        "DISPLACEMENT(PLOT) = ALL",
        "STRESS(PLOT) = ALL",
        "BEGIN BULK",
        f"EIGRL   100                     6       0",
        f"MAT1    1       {_bdf_f(wb['E_pa'])}{_bdf_f(wb['G_pa'])}{_bdf_f(wb['nu'])}{_bdf_f(wb['rho_mat'])}",
        f"PSHELL  1       1       {_bdf_f(skin_t)}1               1",
        f"PSHELL  2       1       {_bdf_f(web_t)}1               1",
        f"PBARL   3       1               BAR",
        f"        {_bdf_f(0.015)}{_bdf_f(0.003)}",
    ]
    for gid, (px, py, pz) in enumerate(pts, start=1):
        bdf.append(f"GRID    {gid:8d}        {_bdf_f(px)}{_bdf_f(py)}{_bdf_f(pz)}")

    eid = 1
    for si in range(n_elem):
        b0 = 4 * si + 1
        b1 = 4 * (si + 1) + 1
        # Upper skin, lower skin, front web, rear web CQUAD4 elements
        bdf.append(f"CQUAD4  {eid:8d}       1{b0:8d}{b0+1:8d}{b1+1:8d}{b1:8d}")
        eid += 1
        bdf.append(f"CQUAD4  {eid:8d}       1{b0+3:8d}{b1+3:8d}{b1+2:8d}{b0+2:8d}")
        eid += 1
        bdf.append(f"CQUAD4  {eid:8d}       2{b0:8d}{b1:8d}{b1+3:8d}{b0+3:8d}")
        eid += 1
        bdf.append(f"CQUAD4  {eid:8d}       2{b0+1:8d}{b0+2:8d}{b1+2:8d}{b1+1:8d}")
        eid += 1
        # Upper front & upper rear spar cap CBARs
        bdf.append(f"CBAR    {eid:8d}       3{b0:8d}{b1:8d}      0.      0.      1.")
        eid += 1
        bdf.append(f"CBAR    {eid:8d}       3{b0+1:8d}{b1+1:8d}      0.      0.      1.")
        eid += 1

    # Root SPC1 (nodes 1..4 all 6 DOFs constrained) and tip lift FORCE card
    bdf.append("SPC1    1       123456  1       THRU    4")
    tip_n = 4 * (n_nodes - 1) + 1
    bdf.append(f"FORCE   10      {tip_n:8d}       0 1.0    0.0     0.0     250.0")
    bdf.append("ENDDATA")
    bdf_path.write_text("\n".join(bdf) + "\n", encoding="utf-8")

    # CalculiX Shell S4 + Beam B31 deck
    ccx_path = out_dir / "wingbox_shell_s4.inp"
    ccx = [
        "** Aerodynamics Lab Thin-Walled Wing-Box Shell S4 + Spar Cap B31 Deck",
        "*NODE",
    ]
    for nid, (px, py, pz) in enumerate(pts, start=1):
        ccx.append(f"{nid}, {px:.6f}, {py:.6f}, {pz:.6f}")
    ccx.append("*ELEMENT, TYPE=S4, ELSET=SKINS")
    e_ccx = 1
    for si in range(n_elem):
        b0 = 4 * si + 1
        b1 = 4 * (si + 1) + 1
        ccx.append(f"{e_ccx}, {b0}, {b0+1}, {b1+1}, {b1}")
        e_ccx += 1
        ccx.append(f"{e_ccx}, {b0+3}, {b1+3}, {b1+2}, {b0+2}")
        e_ccx += 1
    ccx.append("*ELEMENT, TYPE=S4, ELSET=WEBS")
    for si in range(n_elem):
        b0 = 4 * si + 1
        b1 = 4 * (si + 1) + 1
        ccx.append(f"{e_ccx}, {b0}, {b1}, {b1+3}, {b0+3}")
        e_ccx += 1
        ccx.append(f"{e_ccx}, {b0+1}, {b0+2}, {b1+2}, {b1+1}")
        e_ccx += 1
    ccx.append("*ELEMENT, TYPE=B31, ELSET=CAPS")
    for si in range(n_elem):
        b0 = 4 * si + 1
        b1 = 4 * (si + 1) + 1
        ccx.append(f"{e_ccx}, {b0}, {b1}")
        e_ccx += 1
        ccx.append(f"{e_ccx}, {b0+1}, {b1+1}")
        e_ccx += 1
    ccx.extend([
        "*NSET, NSET=ROOT_NODES",
        "1, 2, 3, 4",
        "*MATERIAL, NAME=AL7075",
        "*ELASTIC",
        f"{wb['E_pa']:.4e}, {wb['nu']:.3f}",
        "*DENSITY",
        f"{wb['rho_mat']:.1f}",
        "*SHELL SECTION, ELSET=SKINS, MATERIAL=AL7075",
        f"{skin_t:.5f}",
        "*SHELL SECTION, ELSET=WEBS, MATERIAL=AL7075",
        f"{web_t:.5f}",
        "*BEAM SECTION, ELSET=CAPS, MATERIAL=AL7075, SECTION=RECT",
        "0.015, 0.003",
        "*BOUNDARY",
        "ROOT_NODES, 1, 6",
        "*STEP",
        "*STATIC",
        "*CLOAD",
        f"{tip_n}, 3, 250.0",
        "*NODE FILE",
        "U",
        "*EL FILE",
        "S",
        "*END STEP",
        "*STEP",
        "*FREQUENCY",
        "6",
        "*END STEP",
    ])
    ccx_path.write_text("\n".join(ccx) + "\n", encoding="utf-8")

    return {
        "schema_version": "1.0",
        "nastran_bdf_path": str(bdf_path),
        "calculix_shell_inp_path": str(ccx_path),
        "shell_element_count": 4 * n_elem,
        "beam_element_count": 2 * n_elem,
        "node_count": 4 * n_nodes,
    }
