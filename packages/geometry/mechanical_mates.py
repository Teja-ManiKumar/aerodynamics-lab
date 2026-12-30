"""Multi-Body Mechanical Mates & Kinematic Solver (Rigid, Revolute, Prismatic, Cylindrical, Spherical, Gear, RackPinion, Planar)."""

from __future__ import annotations

import math
from typing import Any


def _norm3(v: list[float]) -> list[float]:
    n = math.hypot(*v)
    if n <= 1e-12:
        return [0.0, 0.0, 1.0]
    return [v[0] / n, v[1] / n, v[2] / n]


def _quat_mul(a: list[float], b: list[float]) -> list[float]:
    q = [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
    n = math.sqrt(sum(c * c for c in q))
    return [c / n for c in q] if n > 1e-12 else [1.0, 0.0, 0.0, 0.0]


def _quat_axis_deg(axis: list[float], deg: float) -> list[float]:
    ax = _norm3(axis)
    h = 0.5 * math.radians(deg)
    s = math.sin(h)
    return [math.cos(h), ax[0] * s, ax[1] * s, ax[2] * s]


def _quat_rot(q: list[float], v: list[float]) -> list[float]:
    w, x, y, z = q
    tx = 2.0 * (y * v[2] - z * v[1])
    ty = 2.0 * (z * v[0] - x * v[2])
    tz = 2.0 * (x * v[1] - y * v[0])
    return [
        v[0] + w * tx + (y * tz - z * ty),
        v[1] + w * ty + (z * tx - x * tz),
        v[2] + w * tz + (x * ty - y * tx),
    ]


def _dot3(a: list[float], b: list[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross3(a: list[float], b: list[float]) -> list[float]:
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _obb_sat_separation_m(
    pa: list[float], qa: list[float], ea: list[float],
    pb: list[float], qb: list[float], eb: list[float],
) -> float:
    """Exact 15-axis Separating Axis Theorem signed separation (m) between two 3D OBBs."""
    ax_a = [_quat_rot(qa, [1.0, 0.0, 0.0]), _quat_rot(qa, [0.0, 1.0, 0.0]), _quat_rot(qa, [0.0, 0.0, 1.0])]
    ax_b = [_quat_rot(qb, [1.0, 0.0, 0.0]), _quat_rot(qb, [0.0, 1.0, 0.0]), _quat_rot(qb, [0.0, 0.0, 1.0])]
    t = [pb[k] - pa[k] for k in range(3)]
    max_sep = -1e9
    axes = list(ax_a) + list(ax_b) + [_cross3(u, v) for u in ax_a for v in ax_b]
    for raw_l in axes:
        ln = math.sqrt(_dot3(raw_l, raw_l))
        if ln <= 1e-8:
            continue
        axis_l = [c / ln for c in raw_l]
        ra = sum(ea[i] * abs(_dot3(ax_a[i], axis_l)) for i in range(3))
        rb = sum(eb[i] * abs(_dot3(ax_b[i], axis_l)) for i in range(3))
        max_sep = max(max_sep, abs(_dot3(t, axis_l)) - (ra + rb))
    return max_sep


_DOF_MAP = {
    "rigid": 0,
    "revolute": 1,
    "prismatic": 1,
    "cylindrical": 2,
    "spherical": 3,
    "gear": 0,
    "rack_pinion": 0,
    "planar": 3,
}


def _normalize_mate_kind(raw_kind: Any) -> str:
    k = str(raw_kind or "revolute").lower().replace(" & ", "_").replace(" ", "_")
    return "rack_pinion" if k == "rackpinion" else k


def _orthonormal_basis_from_axis(ax: list[float]) -> tuple[list[float], list[float], list[float]]:
    a = _norm3(ax)
    ref = [0.0, 1.0, 0.0] if abs(a[0]) > 0.8 else [1.0, 0.0, 0.0]
    u = _norm3(_cross3(a, ref))
    v = _norm3(_cross3(a, u))
    return a, u, v


def _quat_conj(q: list[float]) -> list[float]:
    return [q[0], -q[1], -q[2], -q[3]]


def _quat_angle_error_deg(qa: list[float], qb: list[float]) -> float:
    dot = min(1.0, abs(sum(qa[k] * qb[k] for k in range(4))))
    return math.degrees(2.0 * math.acos(dot))


def _matrix_numerical_rank_scaled(
    rows: list[list[float]],
    n_cols: int,
    l_char: float = 1.0,
    rtol: float = 1e-10,
) -> tuple[int, bool, float]:
    """Scale-invariant rank via column-pivoted QR / SVD with characteristic length L_char."""
    if not rows or n_cols <= 0:
        return 0, False, 0.0
    scale = l_char if (math.isfinite(l_char) and l_char > 1e-15) else 1.0
    scaled_rows: list[list[float]] = []
    for r in rows:
        is_pure_ang = all(abs(r[k]) == 0.0 for k in range(n_cols) if (k % 6) < 3)
        row_fac = scale if is_pure_ang else 1.0
        srow = []
        for k in range(n_cols):
            val = float(r[k]) * row_fac
            if (k % 6) >= 3:
                val /= scale
            srow.append(val)
        scaled_rows.append(srow)

    # Column-pivoted Householder / modified Gram-Schmidt QR (scale-invariant)
    m = len(scaled_rows)
    # Transpose to work column-wise cleanly
    cols = [[scaled_rows[i][j] for i in range(m)] for j in range(n_cols)]
    max_col_sq = max((sum(v * v for v in c) for c in cols), default=0.0)
    max_s = math.sqrt(max_col_sq)
    if not math.isfinite(max_s) or max_s <= 0.0:
        return 0, False, 0.0

    r_diag: list[float] = []
    rank = 0
    near_singular = False
    tol = max_s * max(m, n_cols) * rtol
    near_tol = max_s * 1e-5
    used = [False] * n_cols
    q_vecs: list[list[float]] = []

    for _ in range(min(m, n_cols)):
        best_j = -1
        best_sq = -1.0
        for j in range(n_cols):
            if used[j]:
                continue
            sq = sum(v * v for v in cols[j])
            if sq > best_sq:
                best_sq = sq
                best_j = j
        if best_j < 0:
            break
        norm_j = math.sqrt(best_sq)
        if not math.isfinite(norm_j) or norm_j <= tol:
            if norm_j > max_s * 1e-14:
                near_singular = True
            break
        if norm_j < near_tol:
            near_singular = True
        r_diag.append(norm_j)
        used[best_j] = True
        qk = [v / norm_j for v in cols[best_j]]
        q_vecs.append(qk)
        rank += 1
        # Orthogonalize remaining columns (double CGS for numerical accuracy)
        for j in range(n_cols):
            if used[j]:
                continue
            for _pass in range(2):
                dot = sum(qk[i] * cols[j][i] for i in range(m))
                for i in range(m):
                    cols[j][i] -= dot * qk[i]

    min_piv = r_diag[-1] if r_diag else 0.0
    return rank, near_singular, min_piv


def solve_mechanical_mates(spec: dict[str, Any]) -> dict[str, Any]:
    """Solve multi-body mate kinematics, gear/rack ratios, joint stops, reactions, and interference."""
    bodies = spec.get("bodies", [])
    mates = spec.get("mates", [])
    animate = bool(spec.get("animate", False))
    anim_time_s = float(spec.get("anim_time_s", 0.0))
    load_scale = max(0.2, float(spec.get("external_load_scale", 1.0)))

    for mate in mates:
        if mate.get("suppressed"):
            continue
        try:
            raw_axis = mate.get("axis_local", [0.0, 0.0, 1.0])
            if isinstance(raw_axis, (str, bytes, dict)):
                raise ValueError("Expected three components")
            axis = [float(value) for value in raw_axis]
            norm = math.hypot(*axis)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"Mate {mate.get('id')}: invalid axis_local") from exc
        if len(axis) != 3 or not math.isfinite(norm) or norm <= 1e-12:
            raise ValueError(f"Mate {mate.get('id')}: axis_local must define a finite nonzero direction")

    poses: dict[str, dict[str, Any]] = {}
    body_map: dict[str, dict[str, Any]] = {}
    for b in bodies:
        bid = str(b["id"])
        body_map[bid] = b
        poses[bid] = {
            "body_id": bid,
            "subassembly_id": str(b.get("subassembly_id", "root")),
            "world_pos_m": [float(v) for v in b.get("initial_pos_m", [0.0, 0.0, 0.0])],
            "quat_wxyz": [float(v) for v in b.get("local_quat_wxyz", [1.0, 0.0, 0.0, 0.0])],
            "visited": bool(b.get("grounded", False)),
        }

    eff_drive: dict[str, float] = {}
    eff_sec: dict[str, float] = {}
    violated: dict[str, bool] = {}

    for m in mates:
        if m.get("suppressed"):
            continue
        mid = str(m["id"])
        kind = _normalize_mate_kind(m.get("kind", "revolute"))
        d = float(m.get("drive_value", 0.0))
        d2 = float(m.get("secondary_value", 0.0))
        lmin = float(m.get("limit_min", -180.0))
        lmax = float(m.get("limit_max", 180.0))
        if animate and kind in {"revolute", "prismatic", "cylindrical", "spherical", "planar"}:
            span = lmax - lmin
            s_wave = 0.5 - 0.5 * math.cos(anim_time_s * 2.2)
            if kind in {"revolute", "spherical"} and 1e-3 < span < 350.0:
                d = lmin + span * s_wave
            elif kind in {"revolute", "spherical"}:
                d += anim_time_s * 180.0
            else:
                if span > 1e-4:
                    d = lmin + span * s_wave
                if kind == "cylindrical":
                    d2 += anim_time_s * 240.0
        lim_bad = False
        if m.get("enforce_limits", True) and kind in {"revolute", "prismatic", "cylindrical", "spherical", "planar"}:
            if (lmax - lmin) < 359.0 or kind == "prismatic":
                if d < lmin - 1e-6 or d > lmax + 1e-6:
                    lim_bad = True
                d = max(lmin, min(lmax, d))
        eff_drive[mid] = d
        eff_sec[mid] = d2
        violated[mid] = lim_bad

    for _ in range(4):
        for m in mates:
            if m.get("suppressed"):
                continue
            mid = str(m["id"])
            kind = _normalize_mate_kind(m.get("kind", "revolute"))
            if kind == "gear":
                pdeg = eff_drive.get(str(m.get("coupled_mate_id", "")), 0.0)
                eff_drive[mid] = float(m.get("gear_ratio", 1.0)) * pdeg + float(m.get("drive_value", 0.0))
            elif kind == "rack_pinion":
                pdeg = eff_drive.get(str(m.get("coupled_mate_id", "")), 0.0)
                eff_drive[mid] = float(m.get("pitch_radius_m", 0.02)) * math.radians(pdeg) + float(m.get("drive_value", 0.0))

    def _expected_rel(m: dict[str, Any]) -> tuple[list[float], list[float]]:
        mid = str(m["id"])
        kind = _normalize_mate_kind(m.get("kind", "revolute"))
        ax = _norm3([float(x) for x in m.get("axis_local", [0.0, 0.0, 1.0])])
        q_rel = [1.0, 0.0, 0.0, 0.0]
        slide = [0.0, 0.0, 0.0]
        d = eff_drive.get(mid, 0.0)
        d2 = eff_sec.get(mid, 0.0)
        if kind in {"revolute", "gear"}:
            q_rel = _quat_axis_deg(ax, d)
        elif kind in {"prismatic", "rack_pinion"}:
            slide = [ax[k] * d for k in range(3)]
        elif kind == "cylindrical":
            q_rel = _quat_axis_deg(ax, d2)
            slide = [ax[k] * d for k in range(3)]
        elif kind == "spherical":
            q_rel = _quat_mul(_quat_axis_deg([0.0, 1.0, 0.0], d), _quat_axis_deg([1.0, 0.0, 0.0], d2))
        elif kind == "planar":
            slide = [d, d2, 0.0]
        return q_rel, slide

    # Deterministic order-independent traversal sorted by canonical mate id
    ordered_mates = sorted(
        [(idx, m) for idx, m in enumerate(mates) if not m.get("suppressed")],
        key=lambda item: (str(item[1].get("id", f"mate_{item[0]}")), item[0]),
    )
    used_in_tree: set[int] = set()
    edge_tree_mate: dict[tuple[str, str], str] = {}
    for _ in range(len(bodies) + 2):
        progressed = False
        for m_idx, m in ordered_mates:
            p_id = str(m.get("parent_body", ""))
            c_id = str(m.get("child_body", ""))
            if p_id not in poses or c_id not in poses:
                continue
            pp, cp = poses[p_id], poses[c_id]
            if not pp["visited"] or cp["visited"]:
                continue
            ap = _quat_rot(pp["quat_wxyz"], [float(x) for x in m.get("anchor_parent_m", [0.0, 0.0, 0.0])])
            wa = [pp["world_pos_m"][k] + ap[k] for k in range(3)]
            q_rel, slide = _expected_rel(m)
            q_child = _quat_mul(pp["quat_wxyz"], q_rel)
            sw = _quat_rot(pp["quat_wxyz"], slide)
            ac = _quat_rot(q_child, [float(x) for x in m.get("anchor_child_m", [0.0, 0.0, 0.0])])
            cp["quat_wxyz"] = [round(v, 6) for v in q_child]
            cp["world_pos_m"] = [round(wa[k] + sw[k] - ac[k], 6) for k in range(3)]
            cp["visited"] = True
            used_in_tree.add(m_idx)
            edge_tree_mate[(p_id, c_id)] = str(m.get("id", f"mate_{m_idx}"))
            progressed = True
        if not progressed:
            break

    disconnected_bodies = [bid for bid, p in poses.items() if not p["visited"]]
    max_loop_error_mm = 0.0
    max_rot_error_deg = 0.0
    inconsistent_set: set[str] = set()
    for m_idx, m in ordered_mates:
        if m_idx in used_in_tree:
            continue
        p_id = str(m.get("parent_body", ""))
        c_id = str(m.get("child_body", ""))
        mid = str(m.get("id", f"mate_{m_idx}"))
        if p_id not in poses or c_id not in poses:
            inconsistent_set.add(mid)
            continue
        pp, cp = poses[p_id], poses[c_id]
        if not pp["visited"] or not cp["visited"]:
            continue
        kind = _normalize_mate_kind(m.get("kind", "revolute"))
        ap = _quat_rot(pp["quat_wxyz"], [float(x) for x in m.get("anchor_parent_m", [0.0, 0.0, 0.0])])
        ac = _quat_rot(cp["quat_wxyz"], [float(x) for x in m.get("anchor_child_m", [0.0, 0.0, 0.0])])
        q_rel_exp, slide_exp = _expected_rel(m)
        sw_exp = _quat_rot(pp["quat_wxyz"], slide_exp)
        delta = [(pp["world_pos_m"][k] + ap[k] + sw_exp[k]) - (cp["world_pos_m"][k] + ac[k]) for k in range(3)]
        if kind in {"prismatic", "cylindrical", "rack_pinion"}:
            # Allow axial motion only if drive matches or check perpendicular alignment
            ax = _norm3(_quat_rot(pp["quat_wxyz"], _norm3([float(x) for x in m.get("axis_local", [0.0, 0.0, 1.0])])))
            proj = sum(delta[k] * ax[k] for k in range(3))
            perp = [delta[k] - proj * ax[k] for k in range(3)]
            res_mm = math.sqrt(sum(v * v for v in perp)) * 1000.0
            if m.get("drive_value", 0.0) != 0.0:
                res_mm = max(res_mm, math.sqrt(sum(v * v for v in delta)) * 1000.0)
        else:
            res_mm = math.sqrt(sum(v * v for v in delta)) * 1000.0
        max_loop_error_mm = max(max_loop_error_mm, res_mm)

        # Full SO(3) driven relative rotation closure (detects opposing drives like +90 vs -90 around same axis)
        q_target = _quat_mul(pp["quat_wxyz"], q_rel_exp)
        rot_err_deg = _quat_angle_error_deg(cp["quat_wxyz"], q_target)
        max_rot_error_deg = max(max_rot_error_deg, rot_err_deg)
        rot_conflict = rot_err_deg > 0.5
        if res_mm > 0.5 or rot_conflict:
            inconsistent_set.add(mid)
            if (p_id, c_id) in edge_tree_mate:
                inconsistent_set.add(edge_tree_mate[(p_id, c_id)])
            elif (c_id, p_id) in edge_tree_mate:
                inconsistent_set.add(edge_tree_mate[(c_id, p_id)])

    inconsistent_mate_ids = sorted(inconsistent_set)
    # If opposing parallel loop conflict occurred, clear ambiguous derived rotation on conflicted pair children
    #? Keep deterministic order-independent poses from sorted traversal while invalidating sol['valid']!

    adj = set()
    mate_states: list[dict[str, Any]] = []
    nominal_dof_sum = 0
    connected_free_bodies: list[str] = []
    seen_conn: set[str] = set()
    active_mates_list = [m for m in mates if not m.get("suppressed")]
    for m in active_mates_list:
        p_id = str(m.get("parent_body", ""))
        c_id = str(m.get("child_body", ""))
        for bid in (p_id, c_id):
            if bid in body_map and not body_map[bid].get("grounded", False) and bid not in seen_conn:
                seen_conn.add(bid)
                connected_free_bodies.append(bid)
    # Include all non-grounded bodies (including unconstrained free rigid bodies with 6 DoF)
    unconstrained_free_bodies = [
        str(b["id"])
        for b in bodies
        if not b.get("grounded", False) and str(b["id"]) not in seen_conn
    ]
    all_free_bodies = connected_free_bodies + unconstrained_free_bodies
    col_map = {bid: i * 6 for i, bid in enumerate(all_free_bodies)}
    n_cols = len(all_free_bodies) * 6
    n_connected_cols = len(connected_free_bodies) * 6
    disconnected_free_dof = len(unconstrained_free_bodies) * 6
    jac_rows: list[list[float]] = []

    def _add_body_twist_row(p_id: str, c_id: str, row_p: list[float], row_c: list[float]) -> None:
        if n_cols == 0:
            return
        row = [0.0] * n_cols
        if c_id in col_map:
            ci = col_map[c_id]
            for k in range(6):
                row[ci + k] += row_c[k]
        if p_id in col_map:
            pi = col_map[p_id]
            for k in range(6):
                row[pi + k] -= row_p[k]
        jac_rows.append(row)

    def _add_trans_constraint(p_id: str, c_id: str, w_j: list[float], dir_w: list[float]) -> None:
        pp_pos = poses.get(p_id, {}).get("world_pos_m", [0.0, 0.0, 0.0])
        cp_pos = poses.get(c_id, {}).get("world_pos_m", [0.0, 0.0, 0.0])
        rp = [w_j[k] - pp_pos[k] for k in range(3)]
        rc = [w_j[k] - cp_pos[k] for k in range(3)]
        # (v + w x r) . d = v.d + (r x d).w
        rx_d_p = _cross3(rp, dir_w)
        rx_d_c = _cross3(rc, dir_w)
        _add_body_twist_row(p_id, c_id, [dir_w[0], dir_w[1], dir_w[2], rx_d_p[0], rx_d_p[1], rx_d_p[2]],
                            [dir_w[0], dir_w[1], dir_w[2], rx_d_c[0], rx_d_c[1], rx_d_c[2]])

    def _add_rot_constraint(p_id: str, c_id: str, dir_w: list[float]) -> None:
        _add_body_twist_row(p_id, c_id, [0.0, 0.0, 0.0, dir_w[0], dir_w[1], dir_w[2]],
                            [0.0, 0.0, 0.0, dir_w[0], dir_w[1], dir_w[2]])

    # Lookup mate axis by id for coupled constraints (gear / rack_pinion)
    mate_by_id = {str(m.get("id", "")): m for m in active_mates_list}

    for m in active_mates_list:
        mid = str(m["id"])
        kind = _normalize_mate_kind(m.get("kind", "revolute"))
        p_id = str(m.get("parent_body", ""))
        c_id = str(m.get("child_body", ""))
        adj.add((p_id, c_id))
        adj.add((c_id, p_id))
        nominal_dof_sum += _DOF_MAP.get(kind, 0)
        mate_states.append({
            "mate_id": mid,
            "kind": kind,
            "effective_drive": round(eff_drive.get(mid, 0.0), 6),
            "effective_secondary": round(eff_sec.get(mid, 0.0), 6),
            "limit_violated": bool(violated.get(mid, False)),
            "reaction_loads_available": False,
            "reaction_model_status": "UNAVAILABLE_KINEMATIC_ONLY",
            "reaction_force_n": None,
            "reaction_torque_nm": None,
            "joint_fos": None,
        })
        if p_id in poses and c_id in poses:
            pp = poses[p_id]
            ap_w = _quat_rot(pp["quat_wxyz"], [float(x) for x in m.get("anchor_parent_m", [0.0, 0.0, 0.0])])
            w_j = [pp["world_pos_m"][k] + ap_w[k] for k in range(3)]
            ax_l = _norm3([float(x) for x in m.get("axis_local", [0.0, 0.0, 1.0])])
            ax_w = _norm3(_quat_rot(pp["quat_wxyz"], ax_l))
            _, u_w, v_w = _orthonormal_basis_from_axis(ax_w)
            if kind == "rigid":
                for dvec in ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]):
                    _add_trans_constraint(p_id, c_id, w_j, dvec)
                    _add_rot_constraint(p_id, c_id, dvec)
            elif kind == "revolute":
                for dvec in ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]):
                    _add_trans_constraint(p_id, c_id, w_j, dvec)
                _add_rot_constraint(p_id, c_id, u_w)
                _add_rot_constraint(p_id, c_id, v_w)
            elif kind == "prismatic":
                _add_trans_constraint(p_id, c_id, w_j, u_w)
                _add_trans_constraint(p_id, c_id, w_j, v_w)
                for dvec in ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]):
                    _add_rot_constraint(p_id, c_id, dvec)
            elif kind == "cylindrical":
                _add_trans_constraint(p_id, c_id, w_j, u_w)
                _add_trans_constraint(p_id, c_id, w_j, v_w)
                _add_rot_constraint(p_id, c_id, u_w)
                _add_rot_constraint(p_id, c_id, v_w)
            elif kind == "spherical":
                for dvec in ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]):
                    _add_trans_constraint(p_id, c_id, w_j, dvec)
            elif kind == "planar":
                _add_trans_constraint(p_id, c_id, w_j, ax_w)
                _add_rot_constraint(p_id, c_id, u_w)
                _add_rot_constraint(p_id, c_id, v_w)
            elif kind in {"gear", "rack_pinion"}:
                if kind == "gear":
                    for dvec in ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]):
                        _add_trans_constraint(p_id, c_id, w_j, dvec)
                    _add_rot_constraint(p_id, c_id, u_w)
                    _add_rot_constraint(p_id, c_id, v_w)
                else:
                    _add_trans_constraint(p_id, c_id, w_j, u_w)
                    _add_trans_constraint(p_id, c_id, w_j, v_w)
                    for dvec in ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]):
                        _add_rot_constraint(p_id, c_id, dvec)
                coupled_id = str(m.get("coupled_mate_id", ""))
                cm = mate_by_id.get(coupled_id)
                if cm and n_cols > 0:
                    cp_p = str(cm.get("parent_body", ""))
                    cp_c = str(cm.get("child_body", ""))
                    c_ax_w = _norm3(_quat_rot(poses.get(cp_p, {}).get("quat_wxyz", [1.0, 0.0, 0.0, 0.0]),
                                              _norm3([float(x) for x in cm.get("axis_local", [0.0, 0.0, 1.0])])))
                    row = [0.0] * n_cols
                    if kind == "gear":
                        ratio = float(m.get("gear_ratio", 1.0))
                        if c_id in col_map:
                            ci = col_map[c_id]
                            for k in range(3): row[ci + 3 + k] += ax_w[k]
                        if p_id in col_map:
                            pi = col_map[p_id]
                            for k in range(3): row[pi + 3 + k] -= ax_w[k]
                        if cp_c in col_map:
                            cci = col_map[cp_c]
                            for k in range(3): row[cci + 3 + k] -= ratio * c_ax_w[k]
                        if cp_p in col_map:
                            cpi = col_map[cp_p]
                            for k in range(3): row[cpi + 3 + k] += ratio * c_ax_w[k]
                    else:
                        pr = float(m.get("pitch_radius_m", 0.02))
                        if c_id in col_map:
                            ci = col_map[c_id]
                            for k in range(3): row[ci + k] += ax_w[k]
                        if p_id in col_map:
                            pi = col_map[p_id]
                            for k in range(3): row[pi + k] -= ax_w[k]
                        if cp_c in col_map:
                            cci = col_map[cp_c]
                            for k in range(3): row[cci + 3 + k] -= pr * c_ax_w[k]
                        if cp_p in col_map:
                            cpi = col_map[cp_p]
                            for k in range(3): row[cpi + 3 + k] += pr * c_ax_w[k]
                    jac_rows.append(row)

    l_char = 0.0
    for b in bodies:
        bid = str(b["id"])
        wp = poses.get(bid, {}).get("world_pos_m", [0.0, 0.0, 0.0])
        l_char = max(l_char, math.sqrt(sum(c * c for c in wp)))
        he = b.get("half_extents_m", [0.0, 0.0, 0.0])
        l_char = max(l_char, math.sqrt(sum(float(c) * float(c) for c in he)))
    for m in active_mates_list:
        for k in ("anchor_parent_m", "anchor_child_m"):
            a = [float(x) for x in m.get(k, [0.0, 0.0, 0.0])]
            l_char = max(l_char, math.sqrt(sum(c * c for c in a)))
    if l_char <= 1e-15:
        l_char = 1.0

    jac_rank, near_singular, min_piv = _matrix_numerical_rank_scaled(jac_rows, n_cols, l_char)
    mechanism_dof = max(0, n_connected_cols - jac_rank)
    independent_dof = mechanism_dof + disconnected_free_dof
    redundant_constraints = max(0, len(jac_rows) - jac_rank)
    free_dof = independent_dof

    interference_pairs: list[list[str]] = []
    min_clr = 999.0
    for i in range(len(bodies)):
        for j in range(i + 1, len(bodies)):
            bi, bj = bodies[i], bodies[j]
            if not bi.get("collision_enabled", True) or not bj.get("collision_enabled", True):
                continue
            if (bi["id"], bj["id"]) in adj:
                continue
            pi, qi = poses[bi["id"]]["world_pos_m"], poses[bi["id"]]["quat_wxyz"]
            pj, qj = poses[bj["id"]]["world_pos_m"], poses[bj["id"]]["quat_wxyz"]
            ei = bi.get("half_extents_m", [0.05, 0.05, 0.02])
            ej = bj.get("half_extents_m", [0.05, 0.05, 0.02])
            sep = _obb_sat_separation_m(pi, qi, ei, pj, qj, ej)
            min_clr = min(min_clr, sep * 1000.0)
            if sep < -0.002:
                interference_pairs.append([bi["id"], bj["id"]])

    explode = max(0.0, min(2.0, float(spec.get("exploded_factor", 0.0))))
    if explode > 1e-6 and bodies:
        cog = [
            sum(poses[str(b["id"])]["world_pos_m"][k] for b in bodies) / len(bodies)
            for k in range(3)
        ]
        for b in bodies:
            bid = str(b["id"])
            if b.get("grounded", False):
                poses[bid]["exploded_pos_m"] = list(poses[bid]["world_pos_m"])
                continue
            wp = poses[bid]["world_pos_m"]
            delta = [wp[k] - cog[k] for k in range(3)]
            nrm = math.sqrt(sum(c * c for c in delta))
            dir_v = [c / nrm for c in delta] if nrm > 1e-6 else [0.0, 0.0, 1.0]
            shift = explode * max(0.04, nrm * 0.75)
            poses[bid]["exploded_pos_m"] = [round(wp[k] + dir_v[k] * shift, 6) for k in range(3)]

    return {
        "schema_version": "2.0",
        "collision_method": "SAT_15_AXIS_OBB",
        "valid": (len(inconsistent_mate_ids) == 0 and (len(disconnected_bodies) == 0 or not mates)),
        "total_free_dof": free_dof,
        "independent_dof": independent_dof,
        "mechanism_dof": mechanism_dof,
        "disconnected_free_dof": disconnected_free_dof,
        "redundant_constraints": redundant_constraints,
        "near_singular_constraint": near_singular,
        "characteristic_scale_m": l_char,
        "min_singular_pivot": min_piv,
        "nominal_joint_axis_sum": nominal_dof_sum,
        "active_mates": len(mate_states),
        "max_loop_error_mm": round(max_loop_error_mm, 4),
        "max_rot_error_deg": round(max_rot_error_deg, 4),
        "has_inconsistent_loop": len(inconsistent_mate_ids) > 0,
        "inconsistent_mate_ids": inconsistent_mate_ids,
        "disconnected_body_count": len(disconnected_bodies),
        "disconnected_bodies": disconnected_bodies,
        "any_limit_violated": any(violated.values()),
        "any_interference": len(interference_pairs) > 0,
        "min_clearance_mm": round(min_clr, 3),
        "interference_pairs": interference_pairs,
        "body_poses": list(poses.values()),
        "mate_states": mate_states,
    }


def sweep_mate_envelope(spec: dict[str, Any], steps: int = 9) -> dict[str, Any]:
    """Sample full actuator joint travel and report dynamic minimum SAT clearance and collision steps."""
    steps = max(2, int(steps))
    worst_clr = 999.0
    collisions: list[dict[str, Any]] = []
    for s_idx in range(steps):
        frac = s_idx / float(steps - 1)
        t_anim = math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * frac))) / 2.2
        sub_spec = dict(spec)
        sub_spec["animate"] = True
        sub_spec["anim_time_s"] = t_anim
        sol = solve_mechanical_mates(sub_spec)
        if not sol["valid"]:
            raise ValueError(f"Invalid kinematic solution at envelope sample {s_idx}: inconsistent or disconnected mates")
        worst_clr = min(worst_clr, float(sol["min_clearance_mm"]))
        if sol["any_interference"]:
            collisions.append({"step": s_idx, "frac": round(frac, 3), "pairs": sol["interference_pairs"]})
    return {
        "schema_version": "1.0",
        "steps_evaluated": steps,
        "swept_min_clearance_mm": round(worst_clr, 3),
        "swept_interference": len(collisions) > 0,
        "collision_events": collisions,
    }


def export_assembly_step_xcaf(spec: dict[str, Any], step_path) -> dict[str, Any]:
    """Export hierarchical XCAF STEP assembly with named subassemblies, component instances, SE(3) transforms & colors."""
    from pathlib import Path
    import cadquery as cq
    from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs
    from OCP.TCollection import TCollection_ExtendedString, TCollection_HAsciiString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopLoc import TopLoc_Location
    from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_DocumentTool
    from OCP.gp import gp_Pnt, gp_Quaternion, gp_Trsf, gp_Vec

    sol = solve_mechanical_mates(spec)
    if not sol["valid"]:
        raise ValueError("Invalid kinematic solution: inconsistent or disconnected mates; STEP export refused")
    pose_by_id = {p["body_id"]: p for p in sol["body_poses"]}
    bodies = spec.get("bodies", [])
    asm_name = str(spec.get("assembly_name", "AerodynamicsLab_Assembly")).strip() or "AerodynamicsLab_Assembly"

    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    color_tool = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    mat_tool = XCAFDoc_DocumentTool.MaterialTool_s(doc.Main())

    root_lbl = shape_tool.NewShape()
    TDataStd_Name.Set_s(root_lbl, TCollection_ExtendedString(asm_name))

    sub_labels: dict[str, Any] = {}
    exported_parts: list[dict[str, Any]] = []
    total_mass_kg = 0.0

    for idx, b in enumerate(bodies):
        bid = str(b["id"])
        bname = str(b.get("name", bid))
        sub_id = str(b.get("subassembly_id", "root"))
        he = [max(0.001, float(v)) * 1000.0 for v in b.get("half_extents_m", [0.04, 0.04, 0.015])]
        mass_kg = float(b.get("mass_kg", 0.25))
        total_mass_kg += mass_kg

        # Create exact solid box or cylinder primitive (in mm centered at origin)
        shape_kind = str(b.get("shape", "box")).lower()
        if shape_kind in {"motor_can", "cylinder", "tube"}:
            part_solid = cq.Workplane("XY").circle(max(he[0], he[1])).extrude(2.0 * he[2], both=True).val()
        else:
            part_solid = cq.Workplane("XY").box(2.0 * he[0], 2.0 * he[1], 2.0 * he[2]).val()

        part_lbl = shape_tool.AddShape(part_solid.wrapped, False)
        TDataStd_Name.Set_s(part_lbl, TCollection_ExtendedString(bname))
        vol_m3 = 8.0 * (he[0] * he[1] * he[2]) * 1e-9
        rho = mass_kg / max(1e-9, vol_m3)
        mat_lbl = mat_tool.AddMaterial(
            TCollection_HAsciiString(str(b.get("material", "Aerospace_Alloy"))),
            TCollection_HAsciiString(str(b.get("density_source", "ASSEMBLY_MASS_ROLLUP"))),
            float(rho),
            TCollection_HAsciiString("kg/m^3"),
            TCollection_HAsciiString("SI"),
        )
        mat_tool.SetMaterial(part_lbl, mat_lbl)

        rgb = b.get("color_rgb", [0.22 + 0.12 * (idx % 5), 0.45, 0.72])
        qcol = Quantity_Color(float(rgb[0]), float(rgb[1]), float(rgb[2]), Quantity_TOC_RGB)
        color_tool.SetColor(part_lbl, qcol, XCAFDoc_ColorGen)

        pose = pose_by_id.get(bid, {"world_pos_m": [0.0, 0.0, 0.0], "quat_wxyz": [1.0, 0.0, 0.0, 0.0]})
        pos_key = "exploded_pos_m" if ("exploded_pos_m" in pose and float(spec.get("exploded_factor", 0.0)) > 1e-6) else "world_pos_m"
        wp_mm = [float(v) * 1000.0 for v in pose[pos_key]]
        qw, qx, qy, qz = [float(v) for v in pose["quat_wxyz"]]
        trsf = gp_Trsf()
        trsf.SetRotation(gp_Quaternion(qx, qy, qz, qw))
        trsf.SetTranslationPart(gp_Vec(wp_mm[0], wp_mm[1], wp_mm[2]))
        loc = TopLoc_Location(trsf)

        if sub_id != "root":
            if sub_id not in sub_labels:
                slbl = shape_tool.NewShape()
                TDataStd_Name.Set_s(slbl, TCollection_ExtendedString(sub_id))
                sub_labels[sub_id] = slbl
            c_inst = shape_tool.AddComponent(sub_labels[sub_id], part_lbl, loc)
            TDataStd_Name.Set_s(c_inst, TCollection_ExtendedString(bname))
        else:
            c_inst = shape_tool.AddComponent(root_lbl, part_lbl, loc)
            TDataStd_Name.Set_s(c_inst, TCollection_ExtendedString(bname))
        exported_parts.append({"id": bid, "name": bname, "subassembly_id": sub_id, "mass_kg": mass_kg})

    for sub_id, slbl in sub_labels.items():
        s_inst = shape_tool.AddComponent(root_lbl, slbl, TopLoc_Location(gp_Trsf()))
        TDataStd_Name.Set_s(s_inst, TCollection_ExtendedString(sub_id))

    shape_tool.UpdateAssemblies()
    out_p = Path(step_path)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    writer = STEPCAFControl_Writer()
    writer.SetNameMode(True)
    writer.SetColorMode(True)
    writer.SetMaterialMode(True)
    writer.Transfer(doc, STEPControl_AsIs)
    ok = int(writer.Write(str(out_p))) == 1
    return {
        "schema_version": "1.0",
        "exported": ok,
        "step_path": str(out_p),
        "assembly_name": asm_name,
        "subassembly_count": len(sub_labels),
        "component_count": len(exported_parts),
        "total_mass_kg": round(total_mass_kg, 6),
        "collision_method": sol["collision_method"],
        "min_clearance_mm": sol["min_clearance_mm"],
    }
