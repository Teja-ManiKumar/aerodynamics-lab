"""Classical Laminate Theory (CLT), Tsai-Wu & Hashin Failure, Sandwich Wrinkling, Fishnet Draping & Ply-Book DXF Nesting."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np

# Orthotropic Aerospace Prepreg & Core Database (SI units)
_PLY_DB: dict[str, dict[str, Any]] = {
    "T700_EPOXY_UD": {
        "E1_pa": 135e9, "E2_pa": 9.2e9, "G12_pa": 5.1e9, "nu12": 0.30,
        "Xt_pa": 2550e6, "Xc_pa": 1470e6, "Yt_pa": 62e6, "Yc_pa": 240e6, "S12_pa": 98e6,
        "alpha1_k": -0.5e-6, "alpha2_k": 28e-6, "rho_kg_m3": 1580.0,
        "ply_thick_mm": 0.15, "lock_angle_deg": 42.0, "is_core": False,
    },
    "T300_3K_TWILL": {
        "E1_pa": 62e9, "E2_pa": 62e9, "G12_pa": 4.8e9, "nu12": 0.05,
        "Xt_pa": 880e6, "Xc_pa": 720e6, "Yt_pa": 880e6, "Yc_pa": 720e6, "S12_pa": 82e6,
        "alpha1_k": 2.1e-6, "alpha2_k": 2.1e-6, "rho_kg_m3": 1520.0,
        "ply_thick_mm": 0.22, "lock_angle_deg": 52.0, "is_core": False,
    },
    "EGLASS_EPOXY_UD": {
        "E1_pa": 45e9, "E2_pa": 10e9, "G12_pa": 4.2e9, "nu12": 0.28,
        "Xt_pa": 1100e6, "Xc_pa": 680e6, "Yt_pa": 38e6, "Yc_pa": 130e6, "S12_pa": 58e6,
        "alpha1_k": 6.5e-6, "alpha2_k": 22e-6, "rho_kg_m3": 1950.0,
        "ply_thick_mm": 0.18, "lock_angle_deg": 45.0, "is_core": False,
    },
    "NOMEX_HRH10_CORE": {
        "E1_pa": 0.14e9, "E2_pa": 0.14e9, "G12_pa": 0.042e9, "nu12": 0.25,
        "G_core_xz_pa": 45e6, "G_core_yz_pa": 24e6, "tau_core_pa": 1.15e6, "E_core_z_pa": 140e6,
        "Xt_pa": 3e6, "Xc_pa": 3e6, "Yt_pa": 3e6, "Yc_pa": 3e6, "S12_pa": 1.15e6,
        "alpha1_k": 15e-6, "alpha2_k": 15e-6, "rho_kg_m3": 48.0,
        "ply_thick_mm": 3.00, "lock_angle_deg": 89.0, "is_core": True,
    },
}


def _q_bar(mat: dict[str, Any], angle_deg: float) -> tuple[np.ndarray, np.ndarray]:
    """Compute local reduced stiffness [Q] and off-axis transformed [Q_bar] in global axes."""
    e1, e2, g12, nu12 = mat["E1_pa"], mat["E2_pa"], mat["G12_pa"], mat["nu12"]
    nu21 = nu12 * (e2 / e1)
    denom = max(1e-6, 1.0 - nu12 * nu21)
    q11 = e1 / denom
    q22 = e2 / denom
    q12 = nu12 * e2 / denom
    q66 = g12
    q_local = np.array([[q11, q12, 0.0], [q12, q22, 0.0], [0.0, 0.0, q66]], dtype=float)

    th = math.radians(angle_deg)
    c, s = math.cos(th), math.sin(th)
    c2, s2 = c * c, s * s
    t_inv = np.array([
        [c2, s2, -2.0 * s * c],
        [s2, c2, 2.0 * s * c],
        [s * c, -s * c, c2 - s2],
    ], dtype=float)
    # Inverse stress rotation and its work-conjugate strain rotation. The
    # transpose already maps engineering shear strain to the ply frame.
    return q_local, t_inv @ q_local @ t_inv.T


def _reserve_factor(quadratic: float, linear: float) -> float:
    """First positive crossing of quadratic * load² + linear * load = 1."""
    if quadratic <= 0.0:
        return 1.0 / linear if linear > 0.0 else math.inf
    discriminant = math.hypot(linear, 2.0 * math.sqrt(quadratic))
    if linear >= 0.0:
        return 2.0 / (discriminant + linear)
    return (discriminant - linear) / (2.0 * quadratic)


def _tsai_wu_and_hashin(
    sig1: float, sig2: float, tau12: float, mat: dict[str, Any]
) -> tuple[float, float, float, str]:
    """Evaluate current-load indices and first failure under proportional load."""
    xt, xc = mat["Xt_pa"], mat["Xc_pa"]
    yt, yc = mat["Yt_pa"], mat["Yc_pa"]
    s12 = mat["S12_pa"]

    # Tsai-Wu F_ij * sigma_i * sigma_j + F_i * sigma_i <= 1
    f1 = (1.0 / xt) - (1.0 / xc)
    f2 = (1.0 / yt) - (1.0 / yc)
    f11 = 1.0 / (xt * xc)
    f22 = 1.0 / (yt * yc)
    f66 = 1.0 / (s12 * s12)
    f12 = -0.5 * math.sqrt(f11 * f22)
    tw_linear = f1 * sig1 + f2 * sig2
    tw_quadratic = f11 * sig1**2 + f22 * sig2**2 + f66 * tau12**2 + 2.0 * f12 * sig1 * sig2

    shear = (tau12 / s12) ** 2
    if sig1 >= 0.0:
        fiber_name, fiber = "Fiber Tension", ((sig1 / xt) ** 2 + shear, 0.0)
    else:
        fiber_name, fiber = "Fiber Compression", ((sig1 / xc) ** 2, 0.0)

    if sig2 >= 0.0:
        matrix_name, matrix = "Matrix Tension", ((sig2 / yt) ** 2 + shear, 0.0)
    else:
        matrix_name = "Matrix Compression"
        matrix = ((sig2 / (2.0 * s12)) ** 2 + shear, ((yc / (2.0 * s12)) ** 2 - 1.0) * (sig2 / yc))

    reserves = (
        (_reserve_factor(tw_quadratic, tw_linear), "Tsai-Wu"),
        (_reserve_factor(*fiber), fiber_name),
        (_reserve_factor(*matrix), matrix_name),
    )
    reserve, mode = min(reserves, key=lambda item: item[0])
    return max(0.0, tw_linear + tw_quadratic), max(0.0, sum(fiber), sum(matrix)), reserve, mode


def evaluate_composite_laminate(spec: dict[str, Any]) -> dict[str, Any]:
    """Solve full [A, B, D] CLT equations, thermal cure warp, Tsai-Wu & Hashin FPF, sandwich core & layup DFM rules."""
    plies_raw = spec.get("plies") or [
        {"material": "T700_EPOXY_UD", "angle_deg": 0.0},
        {"material": "T700_EPOXY_UD", "angle_deg": 45.0},
        {"material": "T700_EPOXY_UD", "angle_deg": -45.0},
        {"material": "T700_EPOXY_UD", "angle_deg": 90.0},
        {"material": "T700_EPOXY_UD", "angle_deg": 90.0},
        {"material": "T700_EPOXY_UD", "angle_deg": -45.0},
        {"material": "T700_EPOXY_UD", "angle_deg": 45.0},
        {"material": "T700_EPOXY_UD", "angle_deg": 0.0},
    ]
    nx = float(spec.get("Nx_n_m", 0.0))
    ny = float(spec.get("Ny_n_m", 0.0))
    nxy = float(spec.get("Nxy_n_m", 0.0))
    mx = float(spec.get("Mx_nm_m", 0.0))
    my = float(spec.get("My_nm_m", 0.0))
    mxy = float(spec.get("Mxy_nm_m", 0.0))
    vx = float(spec.get("Vx_n_m", 0.0))
    vy = float(spec.get("Vy_n_m", 0.0))
    delta_temp_c = float(spec.get("delta_temp_c", -155.0))  # 180C cure cool-down to 25C

    resolved: list[tuple[dict[str, Any], float, float]] = []
    tot_h_m = 0.0
    areal_mass_kg_m2 = 0.0
    for p in plies_raw:
        mkey = str(p.get("material", "T700_EPOXY_UD")).upper()
        if mkey not in _PLY_DB:
            raise ValueError(f"Unknown composite material: {mkey!r}")
        mat = _PLY_DB[mkey]
        t_m = max(1e-5, float(p.get("thickness_mm", mat["ply_thick_mm"])) * 1e-3)
        ang = float(p.get("angle_deg", 0.0))
        resolved.append((mat, ang, t_m))
        tot_h_m += t_m
        areal_mass_kg_m2 += mat["rho_kg_m3"] * t_m

    A = np.zeros((3, 3), dtype=float)
    B = np.zeros((3, 3), dtype=float)
    D = np.zeros((3, 3), dtype=float)
    N_th = np.zeros(3, dtype=float)
    M_th = np.zeros(3, dtype=float)

    z_cur = -0.5 * tot_h_m
    ply_bounds: list[tuple[float, float]] = []
    for mat, ang, t_m in resolved:
        z0, z1 = z_cur, z_cur + t_m
        ply_bounds.append((z0, z1))
        z_cur = z1
        _, q_bar = _q_bar(mat, ang)
        A += q_bar * (z1 - z0)
        B += 0.5 * q_bar * (z1**2 - z0**2)
        D += (1.0 / 3.0) * q_bar * (z1**3 - z0**3)

        th = math.radians(ang)
        c, s = math.cos(th), math.sin(th)
        a1, a2 = mat["alpha1_k"], mat["alpha2_k"]
        ax = a1 * c * c + a2 * s * s
        ay = a1 * s * s + a2 * c * c
        axy = 2.0 * (a1 - a2) * s * c
        a_vec = np.array([ax, ay, axy], dtype=float) * delta_temp_c
        q_a = q_bar @ a_vec
        N_th += q_a * (z1 - z0)
        M_th += 0.5 * q_a * (z1**2 - z0**2)

    ABD = np.block([[A, B], [B, D]])
    F_mech = np.array([nx, ny, nxy, mx, my, mxy], dtype=float)
    # Solve purely mechanical strain & curvature plus combined thermal cure warp curvature
    eps_kap_mech = np.linalg.solve(ABD, F_mech)
    eps_kap_cure = np.linalg.solve(ABD, np.concatenate([N_th, M_th]))

    # Effective engineering laminate moduli
    a_inv = np.linalg.inv(A - B @ np.linalg.inv(D) @ B)
    ex_eff = 1.0 / (tot_h_m * a_inv[0, 0])
    ey_eff = 1.0 / (tot_h_m * a_inv[1, 1])
    gxy_eff = 1.0 / (tot_h_m * a_inv[2, 2])
    nuxy_eff = -a_inv[0, 1] / a_inv[0, 0]

    ply_results: list[dict[str, Any]] = []
    max_tw_fi = 0.0
    max_hashin_fi = 0.0
    fpf_rf = math.inf
    worst_ply = 1
    worst_mode = "None"
    core_shear_fos = 99.0
    wrinkling_fos = 99.0
    face_e_max = 0.0

    for k, ((mat, ang, t_m), (z0, z1)) in enumerate(zip(resolved, ply_bounds), start=1):
        z_mid = 0.5 * (z0 + z1)
        eps_g = eps_kap_mech[:3] + z_mid * eps_kap_mech[3:]
        _, q_bar = _q_bar(mat, ang)
        sig_g = q_bar @ eps_g

        th = math.radians(ang)
        c, s = math.cos(th), math.sin(th)
        c2, s2 = c * c, s * s
        t_sig = np.array([
            [c2, s2, 2.0 * s * c],
            [s2, c2, -2.0 * s * c],
            [-s * c, s * c, c2 - s2],
        ], dtype=float)
        sig_local = t_sig @ sig_g
        tw_fi, hash_fi, ply_reserve, dom_m = _tsai_wu_and_hashin(
            float(sig_local[0]), float(sig_local[1]), float(sig_local[2]), mat
        )
        if mat["is_core"]:
            v_res = math.hypot(vx, vy)
            tau_c = v_res / max(1e-5, t_m)
            core_shear_fos = min(core_shear_fos, mat["tau_core_pa"] / max(1.0, tau_c))
        else:
            face_e_max = max(face_e_max, mat["E1_pa"])
        if ply_reserve < fpf_rf:
            fpf_rf = ply_reserve
            worst_ply = k
            worst_mode = dom_m
        max_tw_fi = max(max_tw_fi, tw_fi)
        max_hashin_fi = max(max_hashin_fi, hash_fi)
        ply_results.append({
            "ply": k,
            "angle_deg": ang,
            "thickness_mm": round(t_m * 1e3, 3),
            "sigma_1_mpa": round(float(sig_local[0]) * 1e-6, 2),
            "sigma_2_mpa": round(float(sig_local[1]) * 1e-6, 2),
            "tau_12_mpa": round(float(sig_local[2]) * 1e-6, 2),
            "tsai_wu_fi": round(tw_fi, 4),
            "hashin_fi": round(hash_fi, 4),
            "mode": dom_m,
        })

    # Sandwich facesheet Hoff wrinkling check
    for mat, _, _ in resolved:
        if mat["is_core"] and face_e_max > 0.0:
            sig_wrinkle = 0.5 * (face_e_max * mat["E_core_z_pa"] * mat["G_core_xz_pa"]) ** (1.0 / 3.0)
            peak_comp = max([abs(pr["sigma_1_mpa"]) * 1e6 for pr in ply_results] + [1.0])
            wrinkling_fos = min(wrinkling_fos, sig_wrinkle / peak_comp)

    # Aerospace layup rule checks (symmetry, balance, ply grouping <= 4)
    is_symmetric = bool(np.max(np.abs(B)) <= 1e-3 * max(1.0, float(np.max(np.abs(A))) * tot_h_m))
    plus45 = sum(1 for _, a, _ in resolved if abs((a % 180.0) - 45.0) < 1.0)
    minus45 = sum(1 for _, a, _ in resolved if abs((a % 180.0) - 135.0) < 1.0)
    is_balanced = (plus45 == minus45)
    max_run = 1
    cur_run = 1
    for i in range(1, len(resolved)):
        if abs(resolved[i][1] - resolved[i - 1][1]) < 0.5 and not resolved[i][0]["is_core"]:
            cur_run += 1
            max_run = max(max_run, cur_run)
        else:
            cur_run = 1
    grouping_ok = max_run <= 4

    drop_ratio = float(spec.get("ply_drop_taper_ratio", 24.0))
    taper_ok = drop_ratio >= 20.0
    fpf_rf = min(1000.0, fpf_rf)

    return {
        "schema_version": "1.0",
        "ply_count": len(resolved),
        "total_thickness_mm": round(tot_h_m * 1e3, 3),
        "areal_mass_kg_m2": round(areal_mass_kg_m2, 4),
        "Ex_gpa": round(ex_eff * 1e-9, 2),
        "Ey_gpa": round(ey_eff * 1e-9, 2),
        "Gxy_gpa": round(gxy_eff * 1e-9, 2),
        "nuxy": round(nuxy_eff, 4),
        "A11_n_m": round(float(A[0, 0]), 1),
        "D11_nm": round(float(D[0, 0]), 3),
        "coupling_norm_B": round(float(np.linalg.norm(B)), 3),
        "cure_warp_kappa_1_m": [round(float(v), 5) for v in eps_kap_cure[3:]],
        "max_tsai_wu_fi": round(max_tw_fi, 4),
        "max_hashin_fi": round(max_hashin_fi, 4),
        "first_ply_reserve_factor": round(fpf_rf, 3),
        "critical_ply": worst_ply,
        "critical_mode": worst_mode,
        "core_shear_fos": round(core_shear_fos, 2),
        "facesheet_wrinkling_fos": round(wrinkling_fos, 2),
        "layup_rules": {
            "symmetric": is_symmetric,
            "balanced_pm45": is_balanced,
            "max_consecutive_same_ply": max_run,
            "grouping_ok_le4": grouping_ok,
            "ply_drop_taper_ok_1_to_20": taper_ok,
        },
        "laminate_safe": bool(fpf_rf >= 1.5 and core_shear_fos >= 1.5 and wrinkling_fos >= 1.5),
        "plies": ply_results,
    }


def compute_ply_draping_and_flat_patterns(spec: dict[str, Any], out_dir: Path | None = None) -> dict[str, Any]:
    """Run kinematic curved-surface fiber draping shear/wrinkle simulation & export nested laser-cutter DXF kit."""
    span_mm = max(20.0, float(spec.get("span_m", 0.65)) * 1000.0)
    chord_mm = max(20.0, float(spec.get("chord_m", 0.24)) * 1000.0)
    camber_mm = float(spec.get("max_camber_m", 0.022)) * 1000.0
    n_u, n_v = 10, 10
    mat_key = str(spec.get("material", "T700_EPOXY_UD")).upper()
    lock_deg = float(_PLY_DB.get(mat_key, _PLY_DB["T700_EPOXY_UD"])["lock_angle_deg"])
    angles = [float(a) for a in spec.get("ply_angles_deg", [0.0, 45.0, -45.0, 90.0])]

    # Evaluate Gaussian curvature-induced shear deviation on curved wing/fuselage loft
    max_shear_deg = 0.0
    shear_grid: list[float] = []
    for iu in range(n_u):
        u = iu / (n_u - 1)
        for iv in range(n_v):
            v = iv / (n_v - 1)
            # Local Gaussian curvature proxy ~ (camber / chord)^2 * edge taper distortion
            slope_x = (4.0 * camber_mm / chord_mm) * (1.0 - 2.0 * v)
            slope_y = (camber_mm / span_mm) * (2.0 * u - 1.0)
            shear_rad = math.atan(min(1.8, abs(slope_x * slope_y) * 18.0 + abs(camber_mm / chord_mm) * 0.45 * abs(math.sin(math.pi * v))))
            s_deg = math.degrees(shear_rad)
            max_shear_deg = max(max_shear_deg, s_deg)
            shear_grid.append(round(s_deg, 2))

    wrinkle_risk = max_shear_deg > lock_deg
    arc_scale = math.hypot(1.0, 2.0 * camber_mm / max(1.0, chord_mm))
    flat_c = chord_mm * arc_scale
    flat_s = span_mm

    dxf_path: str | None = None
    if out_dir is not None:
        import ezdxf
        out_dir.mkdir(parents=True, exist_ok=True)
        doc = ezdxf.new("R2010")
        msp = doc.modelspace()
        for idx, ang in enumerate(angles):
            lname = f"PLY_{idx+1:02d}_{int(round(ang))}DEG"
            doc.layers.add(lname, color=(idx % 6) + 1)
            ox = (idx % 2) * (flat_c + 25.0)
            oy = (idx // 2) * (flat_s + 25.0)
            pts = [(ox, oy), (ox + flat_c, oy), (ox + flat_c, oy + flat_s), (ox, oy + flat_s), (ox, oy)]
            msp.add_lwpolyline(pts, dxfattribs={"layer": lname})
            # Fiber rosette direction arrow inside flat pattern
            cx, cy = ox + 0.5 * flat_c, oy + 0.5 * flat_s
            ar = math.radians(ang)
            al = 0.28 * min(flat_c, flat_s)
            msp.add_line((cx - al * math.cos(ar), cy - al * math.sin(ar)),
                         (cx + al * math.cos(ar), cy + al * math.sin(ar)), dxfattribs={"layer": lname})
            msp.add_text(f"PLY {idx+1} ({ang:+.0f} deg)", height=6.0, dxfattribs={"layer": lname, "insert": (ox + 8.0, oy + 10.0)})
        p_dxf = out_dir / "nested_ply_flat_patterns.dxf"
        doc.saveas(str(p_dxf))
        dxf_path = str(p_dxf)

    return {
        "schema_version": "1.0",
        "material": mat_key,
        "ply_count": len(angles),
        "flat_ply_chord_mm": round(flat_c, 2),
        "flat_ply_span_mm": round(flat_s, 2),
        "max_drape_shear_deg": round(max_shear_deg, 2),
        "locking_angle_deg": lock_deg,
        "wrinkle_risk": wrinkle_risk,
        "nested_dxf_path": dxf_path,
        "shear_samples_deg": shear_grid[:12],
    }
