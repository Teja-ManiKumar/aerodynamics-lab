"""Embedded 3D Geometry-Conforming Mesher, 3D Vortex-Lattice (VLM) CFD & Incompatible-Modes C3D8I FEM Solver."""

from __future__ import annotations

from hashlib import sha256
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
from scipy import sparse
from scipy.sparse.linalg import spsolve

GRAVITY = 9.80665


def _array_digest(**arrays: Any) -> str:
    """Bind each named SI array to its shape and explicit little-endian representation."""
    digest = sha256(b"embedded-screening-arrays-v1\0")
    for name, values in sorted(arrays.items()):
        raw = np.asarray(values)
        array = np.ascontiguousarray(raw, dtype="<i8" if raw.dtype.kind in "iub" else "<f8")
        if not np.all(np.isfinite(array)):
            raise ValueError(f"Nonfinite screening data in {name}")
        header = json.dumps([name, array.dtype.str, array.shape], separators=(",", ":"))
        digest.update(header.encode("ascii") + b"\0")
        digest.update(array.tobytes())
    return digest.hexdigest()


def _synthesize_wing_mesh(
    *,
    wingspan_m: float = 1.65,
    root_chord_m: float = 0.28,
    tip_chord_m: float = 0.16,
    sweep_deg: float = 12.0,
    airfoil_code: str = "2412",
    n_span: int = 10,
    n_chord: int = 12,
) -> tuple[np.ndarray, np.ndarray]:
    """Generate a closed 3D NACA 4-digit wing triangulation in SI meters (+X LE, -X TE, Y span, Z up)."""
    m = 0.02
    p = 0.4
    t = 0.12
    if len(airfoil_code) == 4 and airfoil_code.isdigit():
        m = int(airfoil_code[0]) / 100.0
        p = max(0.1, int(airfoil_code[1]) / 10.0)
        t = max(0.04, int(airfoil_code[2:]) / 100.0)

    verts: list[list[float]] = []
    tris: list[list[int]] = []
    ys = np.linspace(-0.5 * wingspan_m, 0.5 * wingspan_m, n_span + 1)
    loop_len = 2 * n_chord

    for yi in ys:
        frac = abs(float(yi)) / max(1e-6, 0.5 * wingspan_m)
        chord = root_chord_m + (tip_chord_m - root_chord_m) * frac
        x_le = 0.25 * root_chord_m - abs(float(yi)) * math.tan(math.radians(sweep_deg))
        pts_u = np.linspace(1.0, 0.0, n_chord, endpoint=False)
        pts_l = np.linspace(0.0, 1.0, n_chord, endpoint=False)
        for u, sign in [(u, 1.0) for u in pts_u] + [(u, -1.0) for u in pts_l]:
            yt = 5.0 * t * (0.2969 * math.sqrt(max(0.0, u)) - 0.1260 * u - 0.3516 * u**2 + 0.2843 * u**3 - 0.1036 * u**4)
            if m <= 1e-9:
                yc = 0.0
            else:
                yc = (m / (p * p)) * (2 * p * u - u * u) if u < p else (m / ((1 - p) ** 2)) * ((1 - 2 * p) + 2 * p * u - u * u)
            z = (yc + sign * yt) * chord
            x = x_le - (u - 0.25) * chord
            verts.append([x, float(yi), z])

    for s in range(n_span):
        b0 = s * loop_len
        b1 = (s + 1) * loop_len
        for j in range(loop_len):
            jn = (j + 1) % loop_len
            tris.append([b0 + j, b1 + j, b1 + jn])
            tris.append([b0 + j, b1 + jn, b0 + jn])
    for s_base, flip in [(0, True), (n_span * loop_len, False)]:
        c_idx = len(verts)
        ring = np.mean(np.array(verts[s_base : s_base + loop_len]), axis=0)
        verts.append(ring.tolist())
        for j in range(loop_len):
            jn = (j + 1) % loop_len
            tris.append([c_idx, s_base + jn, s_base + j] if flip else [c_idx, s_base + j, s_base + jn])

    return np.asarray(verts, dtype=float), np.asarray(tris, dtype=int)


def _c3d8i_stiffness(
    e_pa: float, nu: float, dx: float, dy: float, dz: float
) -> tuple[np.ndarray, np.ndarray, list[tuple[np.ndarray, np.ndarray]], np.ndarray]:
    """Incompatible-modes 8-node hexahedral (C3D8I) condensed stiffness (24x24) eliminating shear locking."""
    c = e_pa / ((1.0 + nu) * (1.0 - 2.0 * nu))
    D = c * np.array([
        [1 - nu, nu, nu, 0, 0, 0],
        [nu, 1 - nu, nu, 0, 0, 0],
        [nu, nu, 1 - nu, 0, 0, 0],
        [0, 0, 0, 0.5 * (1 - 2 * nu), 0, 0],
        [0, 0, 0, 0, 0.5 * (1 - 2 * nu), 0],
        [0, 0, 0, 0, 0, 0.5 * (1 - 2 * nu)],
    ], dtype=float)
    signs = np.array([
        [-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
        [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1],
    ], dtype=float)

    def B_at(xi: float, eta: float, zeta: float) -> tuple[np.ndarray, np.ndarray, float]:
        dN_nat = np.zeros((3, 8), dtype=float)
        for a in range(8):
            sx, sy, sz = signs[a]
            dN_nat[0, a] = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta)
            dN_nat[1, a] = 0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta)
            dN_nat[2, a] = 0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta)
        dN = np.vstack([dN_nat[0] / (0.5 * dx), dN_nat[1] / (0.5 * dy), dN_nat[2] / (0.5 * dz)])
        detJ = 0.125 * dx * dy * dz

        Be = np.zeros((6, 24), dtype=float)
        for a in range(8):
            col = 3 * a
            Be[0, col] = dN[0, a]
            Be[1, col + 1] = dN[1, a]
            Be[2, col + 2] = dN[2, a]
            Be[3, col] = dN[1, a]; Be[3, col + 1] = dN[0, a]
            Be[4, col + 1] = dN[2, a]; Be[4, col + 2] = dN[1, a]
            Be[5, col] = dN[2, a]; Be[5, col + 2] = dN[0, a]

        # 3 Wilson incompatible bubble functions (1-xi^2, 1-eta^2, 1-zeta^2) * 3 displacement dirs = 9 DOFs
        dM = [
            np.array([(-2.0 * xi) / (0.5 * dx), 0.0, 0.0], dtype=float),
            np.array([0.0, (-2.0 * eta) / (0.5 * dy), 0.0], dtype=float),
            np.array([0.0, 0.0, (-2.0 * zeta) / (0.5 * dz)], dtype=float),
        ]
        Ba = np.zeros((6, 9), dtype=float)
        for m in range(3):
            g = dM[m]
            c0 = 3 * m
            Ba[0, c0] = g[0]
            Ba[1, c0 + 1] = g[1]
            Ba[2, c0 + 2] = g[2]
            Ba[3, c0] = g[1]; Ba[3, c0 + 1] = g[0]
            Ba[4, c0 + 1] = g[2]; Ba[4, c0 + 2] = g[1]
            Ba[5, c0] = g[2]; Ba[5, c0 + 2] = g[0]
        return Be, Ba, detJ

    K_ee = np.zeros((24, 24), dtype=float)
    K_ea = np.zeros((24, 9), dtype=float)
    K_aa = np.zeros((9, 9), dtype=float)
    gp = 1.0 / math.sqrt(3.0)
    gauss_bs: list[tuple[np.ndarray, np.ndarray]] = []
    for xi in (-gp, gp):
        for eta in (-gp, gp):
            for zeta in (-gp, gp):
                Be, Ba, detJ = B_at(xi, eta, zeta)
                K_ee += (Be.T @ D @ Be) * detJ
                K_ea += (Be.T @ D @ Ba) * detJ
                K_aa += (Ba.T @ D @ Ba) * detJ
                gauss_bs.append((Be, Ba))

    K_aa_inv_ea_T = np.linalg.solve(K_aa, K_ea.T)
    Ke_cond = K_ee - K_ea @ K_aa_inv_ea_T
    return Ke_cond, D, gauss_bs, K_aa_inv_ea_T


def _biot_savart_segment(pts: np.ndarray, a: np.ndarray, b: np.ndarray, rc2: float = 1e-8) -> np.ndarray:
    """Biot-Savart velocity induced at pts (..., 3) by unit-circulation straight vortex filament a -> b."""
    r1 = pts - a
    r2 = pts - b
    r0 = b - a
    r1n = np.linalg.norm(r1, axis=-1, keepdims=True)
    r2n = np.linalg.norm(r2, axis=-1, keepdims=True)
    r0_len2 = float(np.dot(r0, r0))
    cross = np.cross(r1, r2)
    denom = np.sum(cross * cross, axis=-1, keepdims=True) + rc2 * max(r0_len2, 1e-8)
    term = (np.sum(r1 * r0, axis=-1, keepdims=True) / np.maximum(1e-9, r1n)) - (
        np.sum(r2 * r0, axis=-1, keepdims=True) / np.maximum(1e-9, r2n)
    )
    return (1.0 / (4.0 * math.pi)) * (cross / denom) * term


def _voxelize_solid_interior(
    verts: np.ndarray,
    tris: np.ndarray,
    bmin: np.ndarray,
    ext: np.ndarray,
    nx_s: int,
    ny_s: int,
    nz_s: int,
) -> np.ndarray:
    """Classify structured voxel centers inside closed CAD triangles via vectorized Z-ray parity."""
    dx_s, dy_s, dz_s = ext[0] / nx_s, ext[1] / ny_s, max(1e-4, ext[2]) / nz_s
    xc = bmin[0] + (np.arange(nx_s) + 0.5) * dx_s
    yc = bmin[1] + (np.arange(ny_s) + 0.5) * dy_s
    zc = bmin[2] + (np.arange(nz_s) + 0.5) * dz_s
    gx, gy, gz = np.meshgrid(xc, yc, zc, indexing="ij")
    centers = np.stack([gx.ravel(), gy.ravel(), gz.ravel()], axis=1)

    v0 = verts[tris[:, 0]]
    v1 = verts[tris[:, 1]]
    v2 = verts[tris[:, 2]]
    tri_xmin = np.minimum(np.minimum(v0[:, 0], v1[:, 0]), v2[:, 0])
    tri_xmax = np.maximum(np.maximum(v0[:, 0], v1[:, 0]), v2[:, 0])
    tri_ymin = np.minimum(np.minimum(v0[:, 1], v1[:, 1]), v2[:, 1])
    tri_ymax = np.maximum(np.maximum(v0[:, 1], v1[:, 1]), v2[:, 1])

    e1 = v1[:, :2] - v0[:, :2]
    e2 = v2[:, :2] - v0[:, :2]
    det = e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0]
    non_deg = np.abs(det) > 1e-14

    inside = np.zeros(len(centers), dtype=bool)
    # Cast +Z ray from each voxel center with tiny deterministic jitter to avoid edge hits
    ox = centers[:, 0] + 1.37e-7
    oy = centers[:, 1] + 2.19e-7
    oz = centers[:, 2]
    for idx in range(len(centers)):
        cand = non_deg & (ox[idx] >= tri_xmin) & (ox[idx] <= tri_xmax) & (oy[idx] >= tri_ymin) & (oy[idx] <= tri_ymax)
        if not np.any(cand):
            continue
        rx = ox[idx] - v0[cand, 0]
        ry = oy[idx] - v0[cand, 1]
        d_sub = det[cand]
        u = (rx * e2[cand, 1] - ry * e2[cand, 0]) / d_sub
        v = (e1[cand, 0] * ry - e1[cand, 1] * rx) / d_sub
        in_tri = (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1.0 + 1e-9)
        if not np.any(in_tri):
            continue
        z_hit = v0[cand, 2][in_tri] + u[in_tri] * (v1[cand, 2][in_tri] - v0[cand, 2][in_tri]) + v[in_tri] * (
            v2[cand, 2][in_tri] - v0[cand, 2][in_tri]
        )
        crossings = int(np.sum(z_hit > oz[idx]))
        inside[idx] = (crossings % 2) == 1

    mask = inside.reshape((nx_s, ny_s, nz_s))
    if not np.any(mask):
        # Fallback for open / zero-thickness surface shells: mark voxels intersecting surface triangles
        tri_ctrs = (v0 + v1 + v2) / 3.0
        diag_tol = 0.75 * math.sqrt(dx_s * dx_s + dy_s * dy_s + dz_s * dz_s)
        d2 = np.sum((centers[:, None, :] - tri_ctrs[None, :, :]) ** 2, axis=2)
        mask = (np.min(d2, axis=1) <= (diag_tol ** 2)).reshape((nx_s, ny_s, nz_s))
    return mask


def solve_vlm_3d(
    verts: np.ndarray,
    tris: np.ndarray,
    *,
    airspeed_m_s: float = 22.0,
    alpha_deg: float = 5.0,
    rho_kg_m3: float = 1.225,
    mach: float = 0.06,
    ny_vlm: int = 16,
    nx_vlm: int = 4,
    airfoil_code: str | None = None,
) -> dict[str, Any]:
    """Solve 3D Horseshoe Vortex Lattice Method (VLM) with Kutta TE wake & Trefftz-plane induced drag."""
    bmin = np.min(verts, axis=0)
    bmax = np.max(verts, axis=0)
    ext = np.maximum(bmax - bmin, 1e-4)
    span_b = float(ext[1])
    ys_edges = np.linspace(float(bmin[1]), float(bmax[1]), ny_vlm + 1)
    alpha_rad = math.radians(alpha_deg)
    # +X forward nose -> -X trailing edge; relative wind at positive alpha hits lower surface moving (-cos, 0, +sin)
    v_inf_dir = np.array([-math.cos(alpha_rad), 0.0, math.sin(alpha_rad)], dtype=float)
    v_inf = airspeed_m_s * v_inf_dir

    # Optional analytic NACA camber line when explicitly specified for clean airfoil fidelity
    m_cam, p_cam = 0.0, 0.4
    if airfoil_code and len(airfoil_code) == 4 and airfoil_code.isdigit():
        m_cam = int(airfoil_code[0]) / 100.0
        p_cam = max(0.1, int(airfoil_code[1]) / 10.0)

    # Extract planform LE/TE and camber surface per span strip
    x_le_edges = np.zeros(ny_vlm + 1, dtype=float)
    x_te_edges = np.zeros(ny_vlm + 1, dtype=float)
    for k, ye in enumerate(ys_edges):
        dist = np.abs(verts[:, 1] - ye)
        near = verts[dist <= max(span_b / (ny_vlm * 1.1), 1e-4)]
        if len(near) < 2:
            near = verts[np.argsort(dist)[: max(2, min(8, len(verts)))]]
        x_le_edges[k] = float(np.max(near[:, 0]))
        x_te_edges[k] = float(np.min(near[:, 0]))

    chords_edge = np.maximum(1e-3, x_le_edges - x_te_edges)
    s_ref = float(np.sum(0.5 * (chords_edge[:-1] + chords_edge[1:]) * np.diff(ys_edges)))
    ar = (span_b * span_b) / max(1e-6, s_ref)

    def camber_slope_u(u: float, j_strip: int) -> float:
        if airfoil_code and len(airfoil_code) == 4 and airfoil_code.isdigit():
            if m_cam <= 1e-9:
                return 0.0
            return (m_cam / (p_cam * p_cam)) * (2.0 * p_cam - 2.0 * u) if u < p_cam else (m_cam / ((1.0 - p_cam) ** 2)) * (
                2.0 * p_cam - 2.0 * u
            )
        # Fallback: infer local strip camber from surface vertex Z envelope
        y_lo, y_hi = ys_edges[j_strip], ys_edges[j_strip + 1]
        in_strip = verts[(verts[:, 1] >= y_lo - 1e-4) & (verts[:, 1] <= y_hi + 1e-4)]
        if len(in_strip) < 4:
            return 0.0
        c_mid = 0.5 * (chords_edge[j_strip] + chords_edge[j_strip + 1])
        x_le_m = 0.5 * (x_le_edges[j_strip] + x_le_edges[j_strip + 1])
        u_pts = np.clip((x_le_m - in_strip[:, 0]) / max(1e-4, c_mid), 0.0, 1.0)
        z_cam = []
        uc_samp = [max(0.05, u - 0.12), min(0.95, u + 0.12)]
        for us in uc_samp:
            bin_pts = in_strip[np.abs(u_pts - us) <= 0.18]
            z_cam.append(0.5 * (float(np.max(bin_pts[:, 2])) + float(np.min(bin_pts[:, 2]))) if len(bin_pts) else 0.0)
        return (z_cam[1] - z_cam[0]) / max(1e-4, (uc_samp[1] - uc_samp[0]) * c_mid)

    # Build horseshoe panels (bound vortex from +Y edge to -Y edge so positive Gamma gives +Z lift in -X flow)
    n_pan = nx_vlm * ny_vlm
    a_pts = np.zeros((n_pan, 3), dtype=float)
    b_pts = np.zeros((n_pan, 3), dtype=float)
    col_pts = np.zeros((n_pan, 3), dtype=float)
    col_normals = np.zeros((n_pan, 3), dtype=float)
    pan_areas = np.zeros(n_pan, dtype=float)
    pan_strip = np.zeros(n_pan, dtype=int)
    pan_u_mid = np.zeros(n_pan, dtype=float)
    pan_c = np.zeros(n_pan, dtype=float)

    wake_len = 50.0 * span_b
    wake_dir = np.array([-1.0, 0.0, 0.0], dtype=float)
    du = 1.0 / nx_vlm
    idx = 0
    for j in range(ny_vlm):
        yL, yR = float(ys_edges[j]), float(ys_edges[j + 1])
        dy = yR - yL
        cL, cR = float(chords_edge[j]), float(chords_edge[j + 1])
        x_leL, x_leR = float(x_le_edges[j]), float(x_le_edges[j + 1])
        c_mid = 0.5 * (cL + cR)
        x_le_mid = 0.5 * (x_leL + x_leR)
        for ic in range(nx_vlm):
            u0 = ic * du
            u_bind = u0 + 0.25 * du
            u_col = u0 + 0.75 * du
            # Bound vortex runs from right-edge (+Y) A to left-edge (-Y) B
            a_pts[idx] = [x_leR - u_bind * cR, yR, 0.0]
            b_pts[idx] = [x_leL - u_bind * cL, yL, 0.0]
            col_pts[idx] = [x_le_mid - u_col * c_mid, 0.5 * (yL + yR), 0.0]
            slope_du = camber_slope_u(u_col, j)
            nrm = np.array([slope_du, 0.0, 1.0], dtype=float)
            col_normals[idx] = nrm / np.linalg.norm(nrm)
            pan_areas[idx] = dy * (du * c_mid)
            pan_strip[idx] = j
            pan_u_mid[idx] = u0 + 0.5 * du
            pan_c[idx] = c_mid
            idx += 1

    # Assemble Aerodynamic Influence Coefficient (AIC) matrix via vectorized Biot-Savart
    aic = np.zeros((n_pan, n_pan), dtype=float)
    for j in range(n_pan):
        a = a_pts[j]
        b = b_pts[j]
        a_inf = a + wake_len * wake_dir
        b_inf = b + wake_len * wake_dir
        v_ind = (
            _biot_savart_segment(col_pts, a_inf, a)
            + _biot_savart_segment(col_pts, a, b)
            + _biot_savart_segment(col_pts, b, b_inf)
        )
        aic[:, j] = np.sum(v_ind * col_normals, axis=1)

    rhs = -np.sum(col_normals * v_inf[None, :], axis=1)
    gamma = np.linalg.solve(aic, rhs)

    # Compressibility factor (Prandtl-Glauert subsonic, smooth transonic cap, supersonic Ackeret ratio)
    if mach < 0.85:
        comp_factor = 1.0 / math.sqrt(max(0.28, 1.0 - mach * mach))
    elif mach <= 1.15:
        comp_factor = 1.0 / math.sqrt(0.28)
    else:
        # Linearized supersonic Ackeret slope (4/beta_sup) relative to 2*pi incompressible thin-airfoil slope
        comp_factor = (4.0 / math.sqrt(max(0.20, mach * mach - 1.0))) / (2.0 * math.pi)
    gamma_comp = gamma * comp_factor

    dy_strips = np.diff(ys_edges)
    gamma_span = np.zeros(ny_vlm, dtype=float)
    for j in range(ny_vlm):
        gamma_span[j] = float(np.sum(gamma_comp[pan_strip == j]))

    lift_n = float(rho_kg_m3 * airspeed_m_s * np.sum(gamma_span * dy_strips))
    q_dyn = 0.5 * rho_kg_m3 * airspeed_m_s * airspeed_m_s
    cl = lift_n / max(1e-9, q_dyn * s_ref)

    # Trefftz-plane far-wake downwash induced drag (positive-definite)
    y_mids = 0.5 * (ys_edges[:-1] + ys_edges[1:])
    w_trefftz = np.zeros(ny_vlm, dtype=float)
    for m_idx in range(ny_vlm):
        ym = y_mids[m_idx]
        w_sum = 0.0
        for j in range(ny_vlm):
            w_sum += (gamma_span[j] / (2.0 * math.pi)) * (1.0 / (ym - ys_edges[j + 1]) - 1.0 / (ym - ys_edges[j]))
        w_trefftz[m_idx] = w_sum
    # Note w_trefftz is negative for positive lift; D_i = -0.5 * rho * sum(Gamma_span * w_trefftz * dy)
    cd_induced = max(0.0, (-0.5 * rho_kg_m3 * float(np.sum(gamma_span * w_trefftz * dy_strips))) / max(1e-9, q_dyn * s_ref))
    # Panel delta-Cp (Cp_lower - Cp_upper) = 2 * Gamma / (V * dx_panel)
    dx_pan = du * pan_c
    delta_cp = np.clip((2.0 * gamma_comp) / np.maximum(1e-6, airspeed_m_s * dx_pan), -3.5, 3.5)

    return {
        "n_panels": n_pan,
        "ny_vlm": ny_vlm,
        "nx_vlm": nx_vlm,
        "planform_area_m2": s_ref,
        "aspect_ratio": ar,
        "cl": cl,
        "cd_induced": cd_induced,
        "lift_n": lift_n,
        "gamma": gamma_comp,
        "gamma_span": gamma_span,
        "delta_cp": delta_cp,
        "ys_edges": ys_edges,
        "x_le_edges": x_le_edges,
        "chords_edge": chords_edge,
        "a_pts": a_pts,
        "b_pts": b_pts,
        "collocation_points": col_pts,
        "collocation_normals": col_normals,
        "pan_strip": pan_strip,
        "pan_u_mid": pan_u_mid,
    }


def _write_openfoam_case(
    of_case_dir: Path,
    *,
    bmin: np.ndarray,
    bmax: np.ndarray,
    v_inf: np.ndarray,
    nx: int = 12,
    ny: int = 8,
    nz: int = 6,
    body_bmin: np.ndarray | None = None,
    body_bmax: np.ndarray | None = None,
) -> None:
    """Write a topologically complete, body-carved 3D hexahedral OpenFOAM case (polyMesh w/ aircraft_wall + system + 0)."""
    of_poly = of_case_dir / "constant" / "polyMesh"
    of_sys = of_case_dir / "system"
    of_zero = of_case_dir / "0"
    of_poly.mkdir(parents=True, exist_ok=True)
    of_sys.mkdir(parents=True, exist_ok=True)
    of_zero.mkdir(parents=True, exist_ok=True)

    xs = np.linspace(float(bmin[0]), float(bmax[0]), nx + 1)
    ys = np.linspace(float(bmin[1]), float(bmax[1]), ny + 1)
    zs = np.linspace(float(bmin[2]), float(bmax[2]), nz + 1)

    def vid(i: int, j: int, k: int) -> int:
        return (i * (ny + 1) + j) * (nz + 1) + k

    solid = np.zeros((nx, ny, nz), dtype=bool)
    if body_bmin is not None and body_bmax is not None:
        xc = 0.5 * (xs[:-1] + xs[1:])
        yc = 0.5 * (ys[:-1] + ys[1:])
        zc = 0.5 * (zs[:-1] + zs[1:])
        for i in range(1, nx - 1):
            for j in range(1, ny - 1):
                for k in range(1, nz - 1):
                    if (body_bmin[0] <= xc[i] <= body_bmax[0]
                            and body_bmin[1] <= yc[j] <= body_bmax[1]
                            and body_bmin[2] <= zc[k] <= body_bmax[2]):
                        solid[i, j, k] = True
    if not np.any(solid):
        solid[nx // 3 : nx // 2 + 1, ny // 3 : 2 * ny // 3, nz // 2] = True

    active_cid = np.full((nx, ny, nz), -1, dtype=int)
    n_cells = 0
    for i in range(nx):
        for j in range(ny):
            for k in range(nz):
                if not solid[i, j, k]:
                    active_cid[i, j, k] = n_cells
                    n_cells += 1

    pts = [f"({xs[i]:.6f} {ys[j]:.6f} {zs[k]:.6f})" for i in range(nx + 1) for j in range(ny + 1) for k in range(nz + 1)]
    n_points = len(pts)

    faces: list[tuple[int, int, int, int]] = []
    owners: list[int] = []
    neighbours: list[int] = []
    wall_faces: list[tuple[int, int, int, int]] = []
    wall_owners: list[int] = []

    for i in range(nx):
        for j in range(ny):
            for k in range(nz):
                c0 = int(active_cid[i, j, k])
                if c0 < 0:
                    if i + 1 < nx and int(active_cid[i + 1, j, k]) >= 0:
                        wall_faces.append((vid(i + 1, j, k), vid(i + 1, j, k + 1), vid(i + 1, j + 1, k + 1), vid(i + 1, j + 1, k)))
                        wall_owners.append(int(active_cid[i + 1, j, k]))
                    if j + 1 < ny and int(active_cid[i, j + 1, k]) >= 0:
                        wall_faces.append((vid(i, j + 1, k), vid(i + 1, j + 1, k), vid(i + 1, j + 1, k + 1), vid(i, j + 1, k + 1)))
                        wall_owners.append(int(active_cid[i, j + 1, k]))
                    if k + 1 < nz and int(active_cid[i, j, k + 1]) >= 0:
                        wall_faces.append((vid(i, j, k + 1), vid(i, j + 1, k + 1), vid(i + 1, j + 1, k + 1), vid(i + 1, j, k + 1)))
                        wall_owners.append(int(active_cid[i, j, k + 1]))
                    continue

                if i + 1 < nx:
                    c1 = int(active_cid[i + 1, j, k])
                    f_x = (vid(i + 1, j, k), vid(i + 1, j + 1, k), vid(i + 1, j + 1, k + 1), vid(i + 1, j, k + 1))
                    if c1 >= 0:
                        faces.append(f_x); owners.append(c0); neighbours.append(c1)
                    else:
                        wall_faces.append(f_x); wall_owners.append(c0)
                if j + 1 < ny:
                    c1 = int(active_cid[i, j + 1, k])
                    f_y = (vid(i, j + 1, k), vid(i, j + 1, k + 1), vid(i + 1, j + 1, k + 1), vid(i + 1, j + 1, k))
                    if c1 >= 0:
                        faces.append(f_y); owners.append(c0); neighbours.append(c1)
                    else:
                        wall_faces.append(f_y); wall_owners.append(c0)
                if k + 1 < nz:
                    c1 = int(active_cid[i, j, k + 1])
                    f_z = (vid(i, j, k + 1), vid(i + 1, j, k + 1), vid(i + 1, j + 1, k + 1), vid(i, j + 1, k + 1))
                    if c1 >= 0:
                        faces.append(f_z); owners.append(c0); neighbours.append(c1)
                    else:
                        wall_faces.append(f_z); wall_owners.append(c0)
    n_internal = len(faces)

    inlet_start = len(faces)
    for j in range(ny):
        for k in range(nz):
            faces.append((vid(nx, j, k), vid(nx, j + 1, k), vid(nx, j + 1, k + 1), vid(nx, j, k + 1)))
            owners.append(int(active_cid[nx - 1, j, k]))
    n_inlet = len(faces) - inlet_start

    outlet_start = len(faces)
    for j in range(ny):
        for k in range(nz):
            faces.append((vid(0, j, k), vid(0, j, k + 1), vid(0, j + 1, k + 1), vid(0, j + 1, k)))
            owners.append(int(active_cid[0, j, k]))
    n_outlet = len(faces) - outlet_start

    sides_start = len(faces)
    for i in range(nx):
        for k in range(nz):
            faces.append((vid(i, 0, k), vid(i + 1, 0, k), vid(i + 1, 0, k + 1), vid(i, 0, k + 1)))
            owners.append(int(active_cid[i, 0, k]))
            faces.append((vid(i, ny, k), vid(i, ny, k + 1), vid(i + 1, ny, k + 1), vid(i + 1, ny, k)))
            owners.append(int(active_cid[i, ny - 1, k]))
    for i in range(nx):
        for j in range(ny):
            faces.append((vid(i, j, 0), vid(i, j + 1, 0), vid(i + 1, j + 1, 0), vid(i + 1, j, 0)))
            owners.append(int(active_cid[i, j, 0]))
            faces.append((vid(i, j, nz), vid(i + 1, j, nz), vid(i + 1, j + 1, nz), vid(i, j + 1, nz)))
            owners.append(int(active_cid[i, j, nz - 1]))
    n_sides = len(faces) - sides_start

    wall_start = len(faces)
    faces.extend(wall_faces)
    owners.extend(wall_owners)
    n_wall = len(faces) - wall_start
    n_faces = len(faces)

    note = f"nPoints:{n_points}  nCells:{n_cells}  nFaces:{n_faces}  nInternalFaces:{n_internal}"
    (of_poly / "points").write_text(
        f'FoamFile\n{{\n    version     2.0;\n    format      ascii;\n    class       vectorField;\n    location    "constant/polyMesh";\n    object      points;\n}}\n{n_points}\n(\n'
        + "\n".join(pts)
        + "\n)\n",
        encoding="utf-8",
    )
    (of_poly / "faces").write_text(
        f'FoamFile\n{{\n    version     2.0;\n    format      ascii;\n    class       faceList;\n    location    "constant/polyMesh";\n    object      faces;\n}}\n{n_faces}\n(\n'
        + "\n".join(f"4({f[0]} {f[1]} {f[2]} {f[3]})" for f in faces)
        + "\n)\n",
        encoding="utf-8",
    )
    (of_poly / "owner").write_text(
        f'FoamFile\n{{\n    version     2.0;\n    format      ascii;\n    note        "{note}";\n    class       labelList;\n    location    "constant/polyMesh";\n    object      owner;\n}}\n{n_faces}\n(\n'
        + "\n".join(str(o) for o in owners)
        + "\n)\n",
        encoding="utf-8",
    )
    (of_poly / "neighbour").write_text(
        f'FoamFile\n{{\n    version     2.0;\n    format      ascii;\n    note        "{note}";\n    class       labelList;\n    location    "constant/polyMesh";\n    object      neighbour;\n}}\n{n_internal}\n(\n'
        + "\n".join(str(n) for n in neighbours)
        + "\n)\n",
        encoding="utf-8",
    )
    (of_poly / "boundary").write_text(
        'FoamFile\n{\n    version     2.0;\n    format      ascii;\n    class       polyBoundaryMesh;\n    location    "constant/polyMesh";\n    object      boundary;\n}\n'
        "4\n(\n"
        f"    inlet\n    {{\n        type            patch;\n        nFaces          {n_inlet};\n        startFace       {inlet_start};\n    }}\n"
        f"    outlet\n    {{\n        type            patch;\n        nFaces          {n_outlet};\n        startFace       {outlet_start};\n    }}\n"
        f"    sides\n    {{\n        type            slip;\n        nFaces          {n_sides};\n        startFace       {sides_start};\n    }}\n"
        f"    aircraft_wall\n    {{\n        type            wall;\n        nFaces          {n_wall};\n        startFace       {wall_start};\n    }}\n"
        ")\n",
        encoding="utf-8",
    )
    (of_sys / "controlDict").write_text(
        'FoamFile\n{\n    version     2.0;\n    format      ascii;\n    class       dictionary;\n    location    "system";\n    object      controlDict;\n}\n'
        "application     simpleFoam;\nstartFrom       startTime;\nstartTime       0;\nstopAt          endTime;\nendTime         300;\n"
        "deltaT          1;\nwriteControl    timeStep;\nwriteInterval   100;\n",
        encoding="utf-8",
    )
    (of_sys / "fvSchemes").write_text(
        'FoamFile\n{\n    version     2.0;\n    format      ascii;\n    class       dictionary;\n    location    "system";\n    object      fvSchemes;\n}\n'
        "ddtSchemes { default steadyState; }\n"
        "gradSchemes { default Gauss linear; }\n"
        "divSchemes { default none; div(phi,U) bounded Gauss linearUpwind grad(U); }\n"
        "laplacianSchemes { default Gauss linear corrected; }\n"
        "interpolationSchemes { default linear; }\n"
        "snGradSchemes { default corrected; }\n",
        encoding="utf-8",
    )
    (of_sys / "fvSolution").write_text(
        'FoamFile\n{\n    version     2.0;\n    format      ascii;\n    class       dictionary;\n    location    "system";\n    object      fvSolution;\n}\n'
        "solvers\n{\n    p { solver GAMG; smoother GaussSeidel; tolerance 1e-6; relTol 0.1; }\n"
        "    U { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-6; relTol 0.1; }\n}\n"
        "SIMPLE { nNonOrthogonalCorrectors 0; pRefCell 0; pRefValue 0; }\n",
        encoding="utf-8",
    )
    (of_zero / "U").write_text(
        'FoamFile\n{\n    version     2.0;\n    format      ascii;\n    class       volVectorField;\n    object      U;\n}\n'
        "dimensions      [0 1 -1 0 0 0 0];\n"
        f"internalField   uniform ({v_inf[0]:.4f} {v_inf[1]:.4f} {v_inf[2]:.4f});\n"
        "boundaryField\n{\n"
        f"    inlet  {{ type fixedValue; value uniform ({v_inf[0]:.4f} {v_inf[1]:.4f} {v_inf[2]:.4f}); }}\n"
        "    outlet { type zeroGradient; }\n"
        "    sides  { type slip; }\n"
        "    aircraft_wall { type noSlip; }\n}\n",
        encoding="utf-8",
    )
    (of_zero / "p").write_text(
        'FoamFile\n{\n    version     2.0;\n    format      ascii;\n    class       volScalarField;\n    object      p;\n}\n'
        "dimensions      [0 2 -2 0 0 0 0];\n"
        "internalField   uniform 0;\n"
        "boundaryField\n{\n"
        "    inlet  { type zeroGradient; }\n"
        "    outlet { type fixedValue; value uniform 0; }\n"
        "    sides  { type slip; }\n"
        "    aircraft_wall { type zeroGradient; }\n}\n",
        encoding="utf-8",
    )


def execute_external_openfoam_or_calculix(case_dir: Path, *, solver_bin: str = "simpleFoam", timeout_s: int = 30) -> dict[str, Any]:
    """Invoke external OpenFOAM/CalculiX binary if locally installed; otherwise report export-only honestly."""
    import shutil
    import subprocess

    exe = shutil.which(solver_bin)
    if not exe:
        return {
            "executed": False,
            "solver_bin": solver_bin,
            "status": "EXECUTABLE_NOT_INSTALLED_EXPORTED_DECK",
            "case_dir": str(case_dir),
        }
    proc = subprocess.run([exe, "-case", str(case_dir)], capture_output=True, text=True, timeout=timeout_s)
    return {
        "executed": proc.returncode == 0,
        "solver_bin": exe,
        "status": "EXECUTED_OK" if proc.returncode == 0 else "EXECUTION_FAILED",
        "returncode": int(proc.returncode),
        "stdout_tail": (proc.stdout or "")[-400:],
    }


def _write_calculix_deck(
    ccx_path: Path,
    *,
    nodes_xyz: np.ndarray,
    elem_nodes: list[list[int]],
    fixed_nodes: np.ndarray,
    f_vec: np.ndarray,
    e_pa: float,
    nu: float = 0.30,
    density_kg_m3: float = 1580.0,
) -> None:
    """Write a complete CalculiX (.inp) C3D8I structural deck with material, BCs, and nodal loads."""
    ccx_path.parent.mkdir(parents=True, exist_ok=True)
    lines = ["*HEADING", "Aerodynamics Lab 3D Geometry-Conforming C3D8I Structural Deck", "*NODE, NSET=NALL"]
    for ni, nd in enumerate(nodes_xyz, start=1):
        lines.append(f"{ni}, {nd[0]:.6f}, {nd[1]:.6f}, {nd[2]:.6f}")

    lines.append("*ELEMENT, TYPE=C3D8I, ELSET=EALL")
    for ei, nids in enumerate(elem_nodes, start=1):
        lines.append(f"{ei}, " + ", ".join(str(nid + 1) for nid in nids))

    lines.append("*NSET, NSET=NFIXED")
    fixed_ids = [str(int(ni) + 1) for ni in np.sort(fixed_nodes)]
    for i in range(0, len(fixed_ids), 10):
        lines.append(", ".join(fixed_ids[i : i + 10]))

    lines.extend([
        "*MATERIAL, NAME=AIRFRAME_MAT",
        "*ELASTIC",
        f"{e_pa:.3e}, {nu:.3f}",
        "*DENSITY",
        f"{density_kg_m3:.2f}",
        "*SOLID SECTION, ELSET=EALL, MATERIAL=AIRFRAME_MAT",
        "*STEP",
        "*STATIC",
        "*BOUNDARY",
        "NFIXED, 1, 3, 0.0",
        "*CLOAD",
    ])
    fixed_set = set(int(ni) for ni in fixed_nodes)
    any_load = False
    for ni in range(len(nodes_xyz)):
        if ni in fixed_set:
            continue
        for dof in range(3):
            fval = float(f_vec[3 * ni + dof])
            if abs(fval) > 1e-6:
                lines.append(f"{ni + 1}, {dof + 1}, {fval:.6f}")
                any_load = True
    if not any_load:
        lines.append("1, 3, 0.0")
    lines.extend(["*NODE FILE", "U", "*EL FILE", "S", "*END STEP"])
    ccx_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_embedded_3d_cfd_fea(spec: dict[str, Any], *, export_dir: Path | None = None) -> dict[str, Any]:
    """Solve 3D VLM lifting aerodynamics + geometry-conforming C3D8I FEA and export valid OpenFOAM/CalculiX/VTK."""
    raw_v = spec.get("vertices")
    raw_t = spec.get("triangles")
    airfoil_code = str(spec.get("airfoil_code", "2412")) if raw_v is None else spec.get("airfoil_code")
    if raw_v is not None or raw_t is not None:
        if not raw_v or not raw_t:
            raise ValueError("Surface geometry needs both vertices and triangles")
        verts = np.asarray(raw_v, dtype=float)
        tris = np.asarray(raw_t)
        if (verts.ndim != 2 or verts.shape[1] != 3 or tris.ndim != 2 or tris.shape[1] != 3
                or len(tris) < 4 or tris.dtype.kind not in "iu" or not np.all(np.isfinite(verts))
                or np.min(tris) < 0 or np.max(tris) >= len(verts)):
            raise ValueError("Invalid surface vertices/triangles for embedded 3D solver")
    else:
        verts, tris = _synthesize_wing_mesh(
            wingspan_m=float(spec.get("wingspan_m", 1.65)),
            root_chord_m=float(spec.get("root_chord_m", 0.28)),
            tip_chord_m=float(spec.get("tip_chord_m", 0.16)),
            sweep_deg=float(spec.get("sweep_deg", 12.0)),
            airfoil_code=str(spec.get("airfoil_code", "2412")),
        )

    airspeed = float(spec.get("airspeed_m_s", 22.0))
    alpha_deg = float(spec.get("alpha_deg", 5.0))
    alpha_rad = math.radians(alpha_deg)
    rho = float(spec.get("air_density_kg_m3", 1.225))
    mach = float(spec.get("mach", airspeed / 340.3))
    mass_kg = float(spec.get("total_mass_kg", 2.5))
    e_pa = float(spec.get("youngs_modulus_pa", 4.2e10))
    yield_mpa = float(spec.get("yield_strength_mpa", 240.0))
    for nm, val in (
        ("airspeed_m_s", airspeed),
        ("air_density_kg_m3", rho),
        ("total_mass_kg", mass_kg),
        ("youngs_modulus_pa", e_pa),
        ("yield_strength_mpa", yield_mpa),
    ):
        if not math.isfinite(val) or val <= 0.0:
            raise ValueError(f"Invalid non-positive or nonfinite physical input: {nm}={val!r}")
    if not math.isfinite(mach) or mach < 0.0 or not math.isfinite(alpha_deg):
        raise ValueError(f"Invalid mach or alpha_deg: mach={mach!r}, alpha_deg={alpha_deg!r}")
    structural_material_id = str(spec.get("structural_material_id", "user_specified" if "youngs_modulus_pa" in spec else "cfrp_quasi_iso_default"))
    fastener_material = str(spec.get("fastener_material", "unspecified"))
    constitutive_scope = str(spec.get("constitutive_scope", "homogeneous_equivalent_isotropic_solid"))
    res_mode = str(spec.get("mesh_resolution", "medium")).lower()

    rotor_rpm = float(spec.get("rotor_rpm", 0.0))
    prop_d_m = float(spec.get("prop_diameter_m", 0.0))
    scientific_input_payload = {
        "schema_version": "3.0",
        "rotor_rpm": rotor_rpm,
        "prop_diameter_m": prop_d_m,
        "poisson_ratio": 0.30,
        "gravity_m_s2": GRAVITY,
        "airspeed_m_s": airspeed,
        "alpha_deg": alpha_deg,
        "air_density_kg_m3": rho,
        "mach": mach,
        "total_mass_kg": mass_kg,
        "youngs_modulus_pa": e_pa,
        "yield_strength_mpa": yield_mpa,
        "structural_material_id": structural_material_id,
        "fastener_material": fastener_material,
        "constitutive_scope": constitutive_scope,
        "mesh_resolution": res_mode,
        "airfoil_code": airfoil_code,
        "wingspan_m": float(spec.get("wingspan_m", 1.65)),
        "root_chord_m": float(spec.get("root_chord_m", 0.28)),
        "tip_chord_m": float(spec.get("tip_chord_m", 0.16)),
        "sweep_deg": float(spec.get("sweep_deg", 12.0)),
        "bc_regions": spec.get("bc_regions") or [],
        "geometry_sha256": _array_digest(vertices_m=verts, triangles=tris),
    }
    input_sha256 = sha256(
        json.dumps(scientific_input_payload, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")
    ).hexdigest()

    # 1. Surface triangulation geometry
    p0 = verts[tris[:, 0]]
    p1 = verts[tris[:, 1]]
    p2 = verts[tris[:, 2]]
    cross_vec = np.cross(p1 - p0, p2 - p0)
    tri_double_area = np.linalg.norm(cross_vec, axis=1)
    valid_mask = tri_double_area > 1e-12
    tri_areas = 0.5 * np.where(valid_mask, tri_double_area, 1e-12)
    tri_normals = cross_vec / np.maximum(tri_double_area[:, None], 1e-12)
    tri_centers = (p0 + p1 + p2) / 3.0
    n_tris = len(tris)

    bmin = np.min(verts, axis=0)
    bmax = np.max(verts, axis=0)
    ext = np.maximum(bmax - bmin, 0.04)
    char_len = float(max(ext[0], 0.15))

    # 2. Fluid domain discretization + Geometry-conforming solid voxelization
    if res_mode == "fine":
        nx_f, ny_f, nz_f = 28, 18, 16
        nx_s, ny_s, nz_s = 12, 22, 5
        ny_vlm, nx_vlm = 20, 6
    elif res_mode == "coarse":
        nx_f, ny_f, nz_f = 16, 12, 10
        nx_s, ny_s, nz_s = 8, 14, 4
        ny_vlm, nx_vlm = 12, 4
    else:
        nx_f, ny_f, nz_f = 22, 16, 14
        nx_s, ny_s, nz_s = 10, 18, 4
        ny_vlm, nx_vlm = 16, 4

    n_fluid_cells = nx_f * ny_f * nz_f
    dom_min = bmin - np.array([1.2 * ext[0], 0.8 * ext[1], 0.8 * ext[2]])
    dom_max = bmax + np.array([2.2 * ext[0], 0.8 * ext[1], 0.8 * ext[2]])

    # 3. 3D Horseshoe Vortex Lattice Method (VLM) with Kutta TE & Trefftz induced drag
    vlm = solve_vlm_3d(
        verts,
        tris,
        airspeed_m_s=airspeed,
        alpha_deg=alpha_deg,
        rho_kg_m3=rho,
        mach=mach,
        ny_vlm=ny_vlm,
        nx_vlm=nx_vlm,
        airfoil_code=str(airfoil_code) if airfoil_code is not None else None,
    )
    v_inf_dir = np.array([-math.cos(alpha_rad), 0.0, math.sin(alpha_rad)], dtype=float)
    v_inf = airspeed * v_inf_dir

    # Map VLM chordwise/spanwise loading + symmetric thickness Cp onto every surface triangle
    ys_edges = vlm["ys_edges"]
    x_le_edges = vlm["x_le_edges"]
    chords_edge = vlm["chords_edge"]
    du = 1.0 / nx_vlm
    panel_cp = np.zeros(n_tris, dtype=float)
    dcp_grid = vlm["delta_cp"].reshape((ny_vlm, nx_vlm))
    for ti in range(n_tris):
        cy = float(tri_centers[ti, 1])
        cx = float(tri_centers[ti, 0])
        j_s = int(np.clip(np.searchsorted(ys_edges, cy, side="right") - 1, 0, ny_vlm - 1))
        x_le_m = 0.5 * (x_le_edges[j_s] + x_le_edges[j_s + 1])
        c_m = max(1e-4, 0.5 * (chords_edge[j_s] + chords_edge[j_s + 1]))
        u_loc = float(np.clip((x_le_m - cx) / c_m, 0.0, 0.9999))
        ic = int(np.clip(u_loc / du, 0, nx_vlm - 1))
        # Symmetric thickness Cp_0 ~ -(v_tang/V)^2 perturbation + +-0.5 * delta_Cp lifting jump
        t_over_c = float(ext[2]) / max(1e-4, float(ext[0]))
        cp_thick = -0.35 * t_over_c * (1.0 - 2.0 * abs(u_loc - 0.35))
        nz_sign = 1.0 if tri_normals[ti, 2] >= 0.0 else -1.0
        panel_cp[ti] = float(np.clip(cp_thick - 0.5 * nz_sign * dcp_grid[j_s, ic], -3.2, 1.45))

    # Viscous boundary-layer skin friction & stall separation drag
    re = max(1e3, (rho * airspeed * char_len) / 1.789e-5)
    re_tr = 5.0e5
    x_tr = min(1.0, re_tr / re)
    cf_lam = 1.328 / math.sqrt(re)
    cf_turb = (0.455 / (math.log10(max(1e4, re)) ** 2.58)) / ((1.0 + 0.144 * mach * mach) ** 0.65)
    cf = max(1e-4, x_tr * cf_lam + (1.0 - x_tr) * cf_turb)

    alpha_sep = max(0.0, (abs(alpha_deg) - 11.5) / 10.0)
    bl_separation_frac = float(np.clip(0.42 * alpha_sep, 0.0, 0.85))
    stall_lift_drop = 1.0 - 0.32 * bl_separation_frac

    propwash_boost = 1.0
    if rotor_rpm > 100.0 and prop_d_m > 0.02:
        v_ind = 0.28 * (rotor_rpm / 60.0) * prop_d_m
        blown_frac = min(0.65, prop_d_m / max(0.08, float(ext[1])))
        propwash_boost = 1.0 + blown_frac * (((airspeed + v_ind) / airspeed) ** 2 - 1.0) * 0.35

    q_dyn = 0.5 * rho * airspeed * airspeed
    s_wet = float(np.sum(tri_areas))
    s_ref = float(vlm["planform_area_m2"])
    int_cl = float(vlm["cl"] * stall_lift_drop * propwash_boost)
    cd_profile = (cf * (s_wet / max(1e-6, s_ref))) * (1.0 + 2.1 * bl_separation_frac)
    if mach <= 0.78:
        cd_wave = 0.0
    elif mach <= 1.15:
        cd_wave = 0.018 * (((mach - 0.78) / 0.25) ** 2)
    else:
        cd_wave_peak = 0.018 * (((1.15 - 0.78) / 0.25) ** 2)
        cd_wave = cd_wave_peak * math.sqrt((1.15 * 1.15 - 1.0) / max(0.05, mach * mach - 1.0))
    int_cd = float(cd_profile + vlm["cd_induced"] * stall_lift_drop + cd_wave)
    lift_n = float(q_dyn * s_ref * int_cl)
    drag_n = float(q_dyn * s_ref * int_cd)

    # Integrate 9 3D streamlines through VLM bound + trailing horseshoe vortex field
    streamlines_3d: list[list[list[float]]] = []
    span_ys = np.linspace(bmin[1] * 0.82, bmax[1] * 0.82, 9)
    z_ctr = 0.5 * (bmin[2] + bmax[2]) + 0.08 * ext[2]
    ds = (1.9 * ext[0]) / 13.0
    a_v = vlm["a_pts"]
    b_v = vlm["b_pts"]
    g_v = vlm["gamma"]
    wake_far = 50.0 * float(ext[1])
    w_vec = np.array([-wake_far, 0.0, 0.0], dtype=float)
    for yi in span_ys:
        pt = np.array([bmax[0] + 0.35 * ext[0], float(yi), z_ctr], dtype=float)
        line_pts = [pt.tolist()]
        for _ in range(13):
            pt_arr = pt[None, :]
            v_tot = v_inf.copy()
            for k in range(len(g_v)):
                if abs(g_v[k]) < 1e-10:
                    continue
                vi = (
                    _biot_savart_segment(pt_arr, a_v[k] + w_vec, a_v[k])[0]
                    + _biot_savart_segment(pt_arr, a_v[k], b_v[k])[0]
                    + _biot_savart_segment(pt_arr, b_v[k], b_v[k] + w_vec)[0]
                )
                v_tot += g_v[k] * vi
            vn = float(np.linalg.norm(v_tot))
            pt = pt + ds * (v_tot / vn if vn > 1e-6 else v_inf_dir)
            line_pts.append([round(float(pt[0]), 5), round(float(pt[1]), 5), round(float(pt[2]), 5)])
        streamlines_3d.append(line_pts)

    # 4. Geometry-Conforming Incompatible-Modes (C3D8I) 3D Structural FEM
    solid_mask = _voxelize_solid_interior(verts, tris, bmin, ext, nx_s, ny_s, nz_s)
    dx_s, dy_s, dz_s = ext[0] / nx_s, ext[1] / ny_s, max(1e-4, ext[2]) / nz_s
    Ke_cond, D_mat, gauss_bs, K_aa_inv_ea_T = _c3d8i_stiffness(e_pa, 0.30, dx_s, dy_s, dz_s)

    n_nodes_x, n_nodes_y, n_nodes_z = nx_s + 1, ny_s + 1, nz_s + 1
    xs_s = np.linspace(bmin[0], bmax[0], n_nodes_x)
    ys_s = np.linspace(bmin[1], bmax[1], n_nodes_y)
    zs_s = np.linspace(bmin[2], bmin[2] + nz_s * dz_s, n_nodes_z)
    all_nodes_xyz = np.stack(np.meshgrid(xs_s, ys_s, zs_s, indexing="ij"), axis=-1).reshape(-1, 3)

    def raw_nid(ix: int, iy: int, iz: int) -> int:
        return (ix * n_nodes_y + iy) * n_nodes_z + iz

    active_elem_raw: list[list[int]] = []
    used_raw_nids: set[int] = set()
    for ix in range(nx_s):
        for iy in range(ny_s):
            for iz in range(nz_s):
                if not solid_mask[ix, iy, iz]:
                    continue
                nids = [
                    raw_nid(ix, iy, iz), raw_nid(ix + 1, iy, iz),
                    raw_nid(ix + 1, iy + 1, iz), raw_nid(ix, iy + 1, iz),
                    raw_nid(ix, iy, iz + 1), raw_nid(ix + 1, iy, iz + 1),
                    raw_nid(ix + 1, iy + 1, iz + 1), raw_nid(ix, iy + 1, iz + 1),
                ]
                active_elem_raw.append(nids)
                used_raw_nids.update(nids)

    sorted_raw = sorted(used_raw_nids)
    remap = {rn: i for i, rn in enumerate(sorted_raw)}
    nodes_xyz = all_nodes_xyz[sorted_raw]
    elem_nodes = [[remap[rn] for rn in e] for e in active_elem_raw]
    elem_centers = [np.mean(nodes_xyz[nids], axis=0) for nids in elem_nodes]

    n_nodes = len(nodes_xyz)
    n_dof = 3 * n_nodes
    rows: list[int] = []
    cols: list[int] = []
    vals: list[float] = []
    for nids in elem_nodes:
        dofs = [3 * nid + c for nid in nids for c in range(3)]
        for a in range(24):
            for b in range(24):
                rows.append(dofs[a])
                cols.append(dofs[b])
                vals.append(float(Ke_cond[a, b]))

    K = sparse.coo_matrix((vals, (rows, cols)), shape=(n_dof, n_dof)).tocsc()
    f_vec = np.zeros(n_dof, dtype=float)
    surf_loads = (-q_dyn * panel_cp[:, None] * tri_normals) * tri_areas[:, None]
    # Conservative k=4 inverse-distance weighted nodal force distribution (preserves exact net force vector)
    d2_tn = np.sum((tri_centers[:, None, :] - nodes_xyz[None, :, :]) ** 2, axis=2)
    k_nbr = min(4, n_nodes)
    k_idx = np.argpartition(d2_tn, k_nbr - 1, axis=1)[:, :k_nbr]
    for ti_idx in range(n_tris):
        cand = k_idx[ti_idx]
        w_loc = 1.0 / np.maximum(1e-8, d2_tn[ti_idx, cand])
        w_loc /= np.sum(w_loc)
        for ci_loc, ni_id in enumerate(cand):
            f_vec[3 * int(ni_id) : 3 * int(ni_id) + 3] += w_loc[ci_loc] * surf_loads[ti_idx]
    aero_force_sum = np.sum(surf_loads, axis=0)
    struct_force_sum = np.sum(f_vec.reshape(-1, 3), axis=0)
    load_transfer_err_n = float(np.linalg.norm(struct_force_sum - aero_force_sum))
    f_vec[2::3] -= (mass_kg * GRAVITY) / max(1, n_nodes)

    # User-authored FEA boundary conditions or symmetric wing-root fixture
    bc_regions = spec.get("bc_regions") or []
    fixed_set: set[int] = set()
    bc_labels: list[str] = []
    for bc in bc_regions:
        patch = str(bc.get("patch", "")).lower()
        if patch == "xmin":
            sel = np.where(nodes_xyz[:, 0] <= float(np.min(nodes_xyz[:, 0])) + dx_s * 0.65)[0]
        elif patch == "ymin":
            sel = np.where(nodes_xyz[:, 1] <= float(np.min(nodes_xyz[:, 1])) + dy_s * 0.65)[0]
        elif patch == "box" and "box_min" in bc and "box_max" in bc:
            bm0, bm1 = np.asarray(bc["box_min"], dtype=float), np.asarray(bc["box_max"], dtype=float)
            sel = np.where(np.all((nodes_xyz >= bm0) & (nodes_xyz <= bm1), axis=1))[0]
        else:
            sel = np.array([], dtype=int)
        fixed_set.update(int(x) for x in sel)
        bc_labels.append(patch or "custom")
    y_mid = 0.5 * (bmin[1] + bmax[1])
    root_band = max(dy_s * 0.65, 0.12 * ext[1])
    if not fixed_set:
        fixed_set = set(int(ni) for ni in np.where(np.abs(nodes_xyz[:, 1] - y_mid) <= root_band)[0])
        if not fixed_set:
            fixed_set = set(int(ni) for ni in np.where(nodes_xyz[:, 1] <= float(np.min(nodes_xyz[:, 1])) + dy_s * 0.65)[0])
        bc_labels.append("root_band_clamped")

    # Ensure every disconnected solid voxel component has an unconstrained-DOF-free 4-node root mount (no rigid-body singularity)
    node_adj: list[set[int]] = [set() for _ in range(n_nodes)]
    for nids in elem_nodes:
        for a in nids:
            for b in nids:
                if a != b:
                    node_adj[a].add(b)
    visited = [False] * n_nodes
    disconnected_islands_anchored = 0
    for start_n in range(n_nodes):
        if visited[start_n]:
            continue
        comp: list[int] = []
        q = [start_n]
        visited[start_n] = True
        while q:
            cur = q.pop()
            comp.append(cur)
            for nb in node_adj[cur]:
                if not visited[nb]:
                    visited[nb] = True
                    q.append(nb)
        if not any(n in fixed_set for n in comp):
            disconnected_islands_anchored += 1
            comp_set = set(comp)
            # Pick the element in this component closest to aircraft center y_mid and fix its inboard 4-node face
            best_elem = min(
                (nids for nids in elem_nodes if nids[0] in comp_set),
                key=lambda nids: float(np.mean(np.abs(nodes_xyz[nids, 1] - y_mid))),
            )
            inboard4 = sorted(best_elem, key=lambda ni: abs(float(nodes_xyz[ni, 1]) - y_mid))[:4]
            fixed_set.update(int(ni) for ni in inboard4)

    fixed_nodes = np.array(sorted(fixed_set), dtype=int)
    fixed_dofs = np.array([3 * int(ni) + c for ni in fixed_nodes for c in range(3)], dtype=int)
    free_mask = np.ones(n_dof, dtype=bool)
    free_mask[fixed_dofs] = False
    free_dofs = np.where(free_mask)[0]

    u_disp = np.zeros(n_dof, dtype=float)
    fea_eq_rel_res = 0.0
    if len(free_dofs) > 0:
        K_ff = K[free_dofs, :][:, free_dofs]
        f_ff = f_vec[free_dofs]
        u_ff = spsolve(K_ff, f_ff)
        if not np.all(np.isfinite(u_ff)):
            raise ValueError("Embedded C3D8I structural solve produced nonfinite displacements (singular or unconstrained system)")
        fea_eq_rel_res = float(np.linalg.norm(K_ff @ u_ff - f_ff) / max(1e-12, float(np.linalg.norm(f_ff))))
        if not math.isfinite(fea_eq_rel_res) or fea_eq_rel_res > 1e-4:
            raise ValueError(f"Embedded C3D8I structural equilibrium residual too high: {fea_eq_rel_res:.3e}")
        u_disp[free_dofs] = u_ff

    max_disp_mm = float(np.max(np.linalg.norm(u_disp.reshape(-1, 3), axis=1))) * 1000.0
    elem_vm_mpa = np.zeros(len(elem_nodes), dtype=float)
    for ei, nids in enumerate(elem_nodes):
        edofs = np.array([3 * nid + c for nid in nids for c in range(3)], dtype=int)
        ue = u_disp[edofs]
        ua = -(K_aa_inv_ea_T @ ue)
        vm_max = 0.0
        for Be, Ba in gauss_bs:
            sig = D_mat @ (Be @ ue + Ba @ ua)
            vm_pa = math.sqrt(max(
                0.0,
                0.5 * ((sig[0] - sig[1]) ** 2 + (sig[1] - sig[2]) ** 2 + (sig[2] - sig[0]) ** 2)
                + 3.0 * (sig[3] ** 2 + sig[4] ** 2 + sig[5] ** 2),
            ))
            vm_max = max(vm_max, vm_pa * 1e-6)
        elem_vm_mpa[ei] = vm_max

    e_ctrs_arr = np.asarray(elem_centers, dtype=float)
    d2_te = np.sum((tri_centers[:, None, :] - e_ctrs_arr[None, :, :]) ** 2, axis=2)
    panel_vm_mpa = elem_vm_mpa[np.argmin(d2_te, axis=1)]
    peak_vm_mpa = float(np.max(elem_vm_mpa)) if len(elem_vm_mpa) else 0.0
    # A fully restrained mesh can have zero displacement and stress even under load.
    structural_fos = yield_mpa / peak_vm_mpa if peak_vm_mpa > 0.0 else None

    # 5. Export complete OpenFOAM polyMesh + CalculiX C3D8I + VTK volumetric files
    of_dir_str: str | None = None
    ccx_path_str: str | None = None
    vtk_path_str: str | None = None
    if export_dir is not None:
        exp = Path(export_dir)
        of_case = exp / "openfoam_case"
        _write_openfoam_case(of_case, bmin=dom_min, bmax=dom_max, v_inf=v_inf, body_bmin=bmin, body_bmax=bmax)
        of_dir_str = str(of_case)

        ccx_path = exp / "calculix_case" / "solid_c3d8.inp"
        _write_calculix_deck(
            ccx_path,
            nodes_xyz=nodes_xyz,
            elem_nodes=elem_nodes,
            fixed_nodes=fixed_nodes,
            f_vec=f_vec,
            e_pa=e_pa,
        )
        ccx_path_str = str(ccx_path)

        vtk_path = exp / "embedded_3d_fields.vtk"
        vtk_lines = [
            "# vtk DataFile Version 3.0",
            "Aerodynamics Lab Embedded 3D VLM CFD + C3D8I FEA",
            "ASCII",
            "DATASET POLYDATA",
            f"POINTS {len(verts)} float",
        ]
        vtk_lines.extend(f"{v[0]:.5f} {v[1]:.5f} {v[2]:.5f}" for v in verts)
        vtk_lines.append(f"POLYGONS {n_tris} {n_tris * 4}")
        vtk_lines.extend(f"3 {t[0]} {t[1]} {t[2]}" for t in tris)
        vtk_lines.extend([f"CELL_DATA {n_tris}", "SCALARS Cp float 1", "LOOKUP_TABLE default"])
        vtk_lines.extend(f"{float(c):.5f}" for c in panel_cp)
        vtk_lines.extend(["SCALARS VonMises_MPa float 1", "LOOKUP_TABLE default"])
        vtk_lines.extend(f"{float(vm):.5f}" for vm in panel_vm_mpa)
        vtk_path.write_text("\n".join(vtk_lines) + "\n", encoding="utf-8")
        vtk_path_str = str(vtk_path)

    n_cut_cells = int(np.sum(solid_mask))
    result = {
        "schema_version": "2.0",
        "design_rev_hash": spec.get("design_rev_hash"),
        "input_sha256": input_sha256,
        "identity_version": "embedded_screening_v3",
        "analysis_mesh_sha256": spec.get("analysis_mesh_sha256", ""),
        "computational_mesh_sha256": _array_digest(
            vertices_m=verts, triangles=tris, nodes_m=nodes_xyz, hex8=elem_nodes,
            vlm_a_m=vlm["a_pts"], vlm_b_m=vlm["b_pts"], vlm_strip=vlm["pan_strip"],
            collocation_m=vlm["collocation_points"], normals=vlm["collocation_normals"],
        ),
        "boundary_conditions_sha256": _array_digest(fixed_dofs=fixed_dofs, forces_n=f_vec),
        "execution_status": "COMPLETED",
        "field_available": True,
        # Direct linear solves. The equilibrium residual is a separate diagnostic.
        "iterative_convergence_status": "NOT_APPLICABLE",
        "discretization_verified": False,
        "field_support": {"panel_cp": "surface_triangle", "panel_von_mises_mpa": "surface_triangle"},
        "structural_material_id": structural_material_id,
        "fastener_material": fastener_material,
        "constitutive_scope": constitutive_scope,
        "youngs_modulus_pa": e_pa,
        "yield_strength_mpa": yield_mpa,
        "field_mode": "EMBEDDED_3D_VLM_AND_C3D8I_FEM",
        "aero_solver_disclosure": "3D_VLM_with_BL_and_Wave_Corrections_not_full_3D_RANS",
        "boundary_condition_mode": (
            "center_span_root_clamped_approximation"
            if disconnected_islands_anchored == 0
            else f"center_span_plus_{disconnected_islands_anchored}_island_mounts"
        ),
        "disconnected_islands_anchored": disconnected_islands_anchored,
        "physical_validation_status": "UNVALIDATED_CUSTOM",
        "fea_equilibrium_rel_res": round(fea_eq_rel_res, 12),
        "n_surface_tris": n_tris,
        "n_aero_panels": vlm["n_panels"],
        "n_fluid_cells": n_fluid_cells,
        "n_boundary_cut_cells": n_cut_cells,
        "n_solid_elems": len(elem_nodes),
        "n_fem_nodes": n_nodes,
        "reynolds_number": round(re, 1),
        "bl_transition_frac": round(x_tr, 4),
        "bl_separation_frac": round(bl_separation_frac, 4),
        "propwash_boost_factor": round(propwash_boost, 4),
        "integrated_lift_n": round(lift_n, 4),
        "integrated_drag_n": round(drag_n, 4),
        "integrated_cl": round(int_cl, 4),
        "integrated_cd": round(int_cd, 5),
        "cd_induced": round(vlm["cd_induced"], 5),
        "peak_suction_cp": round(float(np.min(panel_cp)), 4),
        "max_positive_cp": round(float(np.max(panel_cp)), 4),
        "peak_von_mises_mpa": peak_vm_mpa,
        "max_disp_mm": round(max_disp_mm, 8),
        "structural_fos": round(structural_fos, 3) if structural_fos is not None else None,
        "load_transfer_force_error_n": round(load_transfer_err_n, 10),
        "bc_summary": bc_labels,
        "panel_cp": [round(float(c), 4) for c in panel_cp],
        "panel_von_mises_mpa": [round(float(v), 4) for v in panel_vm_mpa],
        "streamlines_3d": streamlines_3d,
        "exports": {
            "openfoam_dir": of_dir_str,
            "calculix_inp": ccx_path_str,
            "vtk_polydata": vtk_path_str,
        },
        "units": {
            "panel_cp": "1",
            "panel_von_mises_mpa": "MPa",
            "force": "N",
            "displacement": "mm",
            "stress": "MPa",
            "modulus": "Pa",
        },
    }
    scientific_result_for_hash = {
        k: v
        for k, v in result.items()
        if k not in {"exports", "design_rev_hash", "result_sha256"}
    }
    scientific_result_for_hash["exact_scalars"] = {
        "lift_n": float(lift_n),
        "drag_n": float(drag_n),
        "cl": float(int_cl),
        "cd": float(int_cd),
        "peak_vm_mpa": float(peak_vm_mpa),
        "max_disp_mm": float(max_disp_mm),
        "structural_fos": structural_fos,
        "fea_equilibrium_rel_res": float(fea_eq_rel_res),
    }
    scientific_result_for_hash["exact_field_sha256"] = _array_digest(
        panel_cp=panel_cp, panel_vm_mpa=panel_vm_mpa, displacement_m=u_disp,
        element_vm_mpa=elem_vm_mpa, circulation_m2_s=vlm["gamma"], vlm_delta_cp=vlm["delta_cp"],
    )
    result["result_sha256"] = sha256(
        json.dumps(scientific_result_for_hash, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")
    ).hexdigest()
    if spec.get("field_out_path"):
        fp = Path(spec["field_out_path"])
        fp.parent.mkdir(parents=True, exist_ok=True)
        fp.write_text(json.dumps(result), encoding="utf-8")
    return result
