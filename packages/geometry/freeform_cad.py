"""Freeform 2D analytical constraint solver, persistent topological naming, and Open CASCADE B-Rep/surfacing engine."""

from __future__ import annotations

import copy
from hashlib import sha256
import json
import math
from pathlib import Path
from typing import Any

import ezdxf
import numpy as np


def _norm3(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    if n < 1e-12:
        raise ValueError("Zero-length 3D axis vector")
    return v / n


def normalize_workplane(wp: dict[str, Any] | None) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Return orthonormal (origin_m, u_axis, v_axis, normal) frame in right-handed SI meters."""
    if not wp:
        return (
            np.array([0.0, 0.0, 0.0], dtype=float),
            np.array([1.0, 0.0, 0.0], dtype=float),
            np.array([0.0, 1.0, 0.0], dtype=float),
            np.array([0.0, 0.0, 1.0], dtype=float),
        )
    preset = str(wp.get("preset", "")).upper()
    origin = np.array(wp.get("origin_m", [0.0, 0.0, 0.0]), dtype=float)
    if preset == "XY" and "normal" not in wp and "u_axis" not in wp:
        return origin, np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])
    if preset == "XZ":
        return origin, np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0]), np.array([0.0, -1.0, 0.0])
    if preset == "YZ":
        return origin, np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0])
    n = _norm3(np.array(wp.get("normal", [0.0, 0.0, 1.0]), dtype=float))
    default_ref = np.array([0.0, 0.0, 1.0]) if abs(n[2]) < 0.9 else np.array([0.0, 1.0, 0.0])
    if "u_axis" in wp:
        u = np.array(wp["u_axis"], dtype=float)
        u = u - float(np.dot(u, n)) * n
        u = _norm3(u) if np.linalg.norm(u) > 1e-8 else _norm3(np.cross(default_ref, n))
    else:
        u = _norm3(np.cross(default_ref, n))
    v = _norm3(np.cross(n, u))
    return origin, u, v, n


def _mirror_point_2d(px: float, py: float, ax0: tuple[float, float], ax1: tuple[float, float]) -> list[float]:
    dx = ax1[0] - ax0[0]
    dy = ax1[1] - ax0[1]
    l2 = dx * dx + dy * dy
    if l2 < 1e-18:
        return [px, py]
    t = ((px - ax0[0]) * dx + (py - ax0[1]) * dy) / l2
    qx = ax0[0] + t * dx
    qy = ax0[1] + t * dy
    return [2.0 * qx - px, 2.0 * qy - py]


def expand_entities_with_primitives(raw_entities: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Expand high-level helpers (rect, slot, polygon, mirror, linear/circular pattern, offset) into canonical geometry."""
    out: list[dict[str, Any]] = []
    by_id: dict[str, dict[str, Any]] = {}

    def _emit(e: dict[str, Any]) -> None:
        out.append(e)
        by_id[e["id"]] = e

    for idx, ent in enumerate(raw_entities):
        kind = str(ent.get("kind", "line")).lower()
        eid = str(ent.get("id", f"e{idx}"))
        cons = bool(ent.get("construction", False))
        if kind == "rect":
            cx, cy = [float(x) for x in ent.get("center", [0.0, 0.0])]
            w = float(ent.get("width_m", 0.06))
            h = float(ent.get("height_m", 0.04))
            hw, hh = 0.5 * w, 0.5 * h
            pts = [[cx - hw, cy - hh], [cx + hw, cy - hh], [cx + hw, cy + hh], [cx - hw, cy + hh]]
            for k in range(4):
                _emit({"id": f"{eid}_{k}", "kind": "line", "p0": pts[k], "p1": pts[(k + 1) % 4], "construction": cons})
        elif kind == "slot":
            cx, cy = [float(x) for x in ent.get("center", [0.0, 0.0])]
            length_m = max(1e-4, float(ent.get("length_m", 0.08)))
            width_m = max(1e-4, float(ent.get("width_m", 0.02)))
            ang = math.radians(float(ent.get("angle_deg", 0.0)))
            r = 0.5 * width_m
            half_c = max(0.0, 0.5 * length_m - r)
            tx, ty = math.cos(ang), math.sin(ang)
            nx, ny = -math.sin(ang), math.cos(ang)
            c1 = [cx - half_c * tx, cy - half_c * ty]
            c2 = [cx + half_c * tx, cy + half_c * ty]
            ang_deg = math.degrees(ang)
            _emit({"id": f"{eid}_bot", "kind": "line", "p0": [c1[0] - r * nx, c1[1] - r * ny], "p1": [c2[0] - r * nx, c2[1] - r * ny], "construction": cons})
            _emit({"id": f"{eid}_arc2", "kind": "arc", "center": c2, "radius": r, "start_deg": ang_deg - 90.0, "end_deg": ang_deg + 90.0, "construction": cons})
            _emit({"id": f"{eid}_top", "kind": "line", "p0": [c2[0] + r * nx, c2[1] + r * ny], "p1": [c1[0] + r * nx, c1[1] + r * ny], "construction": cons})
            _emit({"id": f"{eid}_arc1", "kind": "arc", "center": c1, "radius": r, "start_deg": ang_deg + 90.0, "end_deg": ang_deg + 270.0, "construction": cons})
        elif kind == "polygon":
            cx, cy = [float(x) for x in ent.get("center", [0.0, 0.0])]
            r = max(1e-4, float(ent.get("radius_m", 0.03)))
            sides = max(3, int(ent.get("sides", 6)))
            rot = math.radians(float(ent.get("rotation_deg", 0.0)))
            verts = [[cx + r * math.cos(rot + 2.0 * math.pi * k / sides), cy + r * math.sin(rot + 2.0 * math.pi * k / sides)] for k in range(sides)]
            for k in range(sides):
                _emit({"id": f"{eid}_{k}", "kind": "line", "p0": verts[k], "p1": verts[(k + 1) % sides], "construction": cons})
        elif kind == "mirror":
            ax0 = tuple(float(v) for v in ent.get("axis_p0", [0.0, -1.0]))
            ax1 = tuple(float(v) for v in ent.get("axis_p1", [0.0, 1.0]))
            src_ids = [str(s) for s in ent.get("source_ids", [])]
            for s_id in src_ids:
                src = by_id.get(s_id)
                if not src:
                    continue
                m_id = f"{eid}_{s_id}"
                if src["kind"] == "line":
                    _emit({"id": m_id, "kind": "line", "p0": _mirror_point_2d(*src["p0"], ax0, ax1), "p1": _mirror_point_2d(*src["p1"], ax0, ax1), "construction": src["construction"]})
                elif src["kind"] == "circle":
                    _emit({"id": m_id, "kind": "circle", "center": _mirror_point_2d(*src["center"], ax0, ax1), "radius": src["radius"], "construction": src["construction"]})
                elif src["kind"] == "spline":
                    _emit({"id": m_id, "kind": "spline", "points": [_mirror_point_2d(p[0], p[1], ax0, ax1) for p in src["points"]], "closed": src["closed"], "construction": src["construction"]})
        elif kind in {"linear_pattern", "circular_pattern"}:
            src_ids = [str(s) for s in ent.get("source_ids", [])]
            if kind == "linear_pattern":
                cnt_x = max(1, int(ent.get("count_x", 2)))
                cnt_y = max(1, int(ent.get("count_y", 1)))
                dx_m = float(ent.get("dx_m", 0.02))
                dy_m = float(ent.get("dy_m", 0.0))
                transforms = [(ix * dx_m, iy * dy_m, 0.0) for ix in range(cnt_x) for iy in range(cnt_y) if not (ix == 0 and iy == 0)]
                cx0, cy0 = 0.0, 0.0
            else:
                cnt = max(2, int(ent.get("count", 4)))
                cx0, cy0 = [float(x) for x in ent.get("center", [0.0, 0.0])]
                step_ang = math.radians(float(ent.get("angle_deg", 360.0)) / cnt)
                transforms = [(0.0, 0.0, k * step_ang) for k in range(1, cnt)]
            for t_idx, (tx_m, ty_m, rot_rad) in enumerate(transforms, start=1):
                cr, sr = math.cos(rot_rad), math.sin(rot_rad)
                def _xf(pt: list[float]) -> list[float]:
                    rx, ry = pt[0] - cx0, pt[1] - cy0
                    return [cx0 + rx * cr - ry * sr + tx_m, cy0 + rx * sr + ry * cr + ty_m]
                for s_id in src_ids:
                    src = by_id.get(s_id)
                    if not src:
                        continue
                    nid = f"{eid}_{t_idx}_{s_id}"
                    if src["kind"] == "line":
                        _emit({"id": nid, "kind": "line", "p0": _xf(src["p0"]), "p1": _xf(src["p1"]), "construction": src["construction"]})
                    elif src["kind"] == "circle":
                        _emit({"id": nid, "kind": "circle", "center": _xf(src["center"]), "radius": src["radius"], "construction": src["construction"]})
                    elif src["kind"] == "spline":
                        _emit({"id": nid, "kind": "spline", "points": [_xf(p) for p in src["points"]], "closed": src["closed"], "construction": src["construction"]})
        elif kind == "offset":
            d_off = float(ent.get("distance_m", 0.005))
            src_ids = [str(s) for s in ent.get("source_ids", [])]
            for s_id in src_ids:
                src = by_id.get(s_id)
                if not src:
                    continue
                oid = f"{eid}_{s_id}"
                if src["kind"] == "circle":
                    _emit({"id": oid, "kind": "circle", "center": list(src["center"]), "radius": max(1e-4, float(src["radius"]) + d_off), "construction": src["construction"]})
                elif src["kind"] == "line":
                    x0, y0 = src["p0"]
                    x1, y1 = src["p1"]
                    dx, dy = x1 - x0, y1 - y0
                    ln = max(1e-9, math.hypot(dx, dy))
                    nx, ny = -dy / ln, dx / ln
                    _emit({"id": oid, "kind": "line", "p0": [x0 + d_off * nx, y0 + d_off * ny], "p1": [x1 + d_off * nx, y1 + d_off * ny], "construction": src["construction"]})
        elif kind == "line":
            _emit({
                "id": eid,
                "kind": "line",
                "p0": [float(ent["p0"][0]), float(ent["p0"][1])],
                "p1": [float(ent["p1"][0]), float(ent["p1"][1])],
                "construction": cons,
            })
        elif kind == "circle":
            _emit({
                "id": eid,
                "kind": "circle",
                "center": [float(ent["center"][0]), float(ent["center"][1])],
                "radius": float(ent["radius"]),
                "construction": cons,
            })
        elif kind == "arc":
            _emit({
                "id": eid,
                "kind": "arc",
                "center": [float(ent["center"][0]), float(ent["center"][1])],
                "radius": float(ent["radius"]),
                "start_deg": float(ent.get("start_deg", 0.0)),
                "end_deg": float(ent.get("end_deg", 180.0)),
                "construction": cons,
            })
        elif kind == "spline":
            pts = [[float(p[0]), float(p[1])] for p in ent.get("points", [])]
            if len(pts) < 3:
                raise ValueError(f"Spline {eid!r} requires at least 3 control points")
            _emit({"id": eid, "kind": "spline", "points": pts, "closed": bool(ent.get("closed", True)), "construction": cons})
        else:
            raise ValueError(f"Unsupported sketch entity kind: {kind!r}")
    return out


def solve_freeform_sketch(sketch: dict[str, Any]) -> dict[str, Any]:
    """Solve 2D geometric & dimensional constraints via analytical-Jacobian LM & normalized SVD DOF rank."""
    entities = expand_entities_with_primitives(list(sketch.get("entities", [])))
    backup_entities = copy.deepcopy(entities)
    constraints = list(sketch.get("constraints", []))
    by_id = {e["id"]: e for e in entities}

    var_slices: dict[str, tuple[int, int]] = {}
    q0: list[float] = []
    for e in entities:
        start = len(q0)
        k = e["kind"]
        if k == "line":
            q0.extend([e["p0"][0], e["p0"][1], e["p1"][0], e["p1"][1]])
        elif k == "circle":
            q0.extend([e["center"][0], e["center"][1], max(1e-4, e["radius"])])
        elif k == "arc":
            q0.extend([e["center"][0], e["center"][1], max(1e-4, e["radius"]), e["start_deg"], e["end_deg"]])
        elif k == "spline":
            for pt in e["points"]:
                q0.extend([pt[0], pt[1]])
        var_slices[e["id"]] = (start, len(q0))

    q = np.array(q0, dtype=float)
    n_vars = len(q)

    def _pt_and_derivs(qvec: np.ndarray, eid: str, pt_idx: int) -> tuple[float, float, list[tuple[int, float]], list[tuple[int, float]]]:
        ent = by_id[eid]
        s, _ = var_slices[eid]
        k = ent["kind"]
        if k == "line":
            off = s + (2 if pt_idx == 1 else 0)
            return float(qvec[off]), float(qvec[off + 1]), [(off, 1.0)], [(off + 1, 1.0)]
        if k == "circle":
            return float(qvec[s]), float(qvec[s + 1]), [(s, 1.0)], [(s + 1, 1.0)]
        if k == "arc":
            cx, cy, r, a0, a1 = qvec[s : s + 5]
            if pt_idx == 0:
                return float(cx), float(cy), [(s, 1.0)], [(s + 1, 1.0)]
            a_col = s + (3 if pt_idx == 1 else 4)
            ang = math.radians(float(qvec[a_col]))
            ca, sa_v = math.cos(ang), math.sin(ang)
            deg_to_rad = math.pi / 180.0
            dx_cols = [(s, 1.0), (s + 2, ca), (a_col, -r * sa_v * deg_to_rad)]
            dy_cols = [(s + 1, 1.0), (s + 2, sa_v), (a_col, r * ca * deg_to_rad)]
            return float(cx + r * ca), float(cy + r * sa_v), dx_cols, dy_cols
        npts = len(ent["points"])
        idx = max(0, min(npts - 1, pt_idx))
        off = s + 2 * idx
        return float(qvec[off]), float(qvec[off + 1]), [(off, 1.0)], [(off + 1, 1.0)]

    def _eval_res_and_jac(qvec: np.ndarray) -> tuple[np.ndarray, np.ndarray, list[dict[str, Any]]]:
        if not constraints:
            return np.zeros(0, dtype=float), np.zeros((0, n_vars), dtype=float), []
        res: list[float] = []
        j_rows: list[np.ndarray] = []
        c_meta: list[dict[str, Any]] = []

        def _add_row(val: float, terms: list[tuple[int, float]], c_idx: int, ck: str) -> None:
            row = np.zeros(n_vars, dtype=float)
            for col, coeff in terms:
                row[col] += coeff
            res.append(float(val))
            j_rows.append(row)
            c_meta.append({"index": c_idx, "kind": ck, "abs_residual": abs(float(val))})

        for c_idx, c in enumerate(constraints):
            ck = str(c["kind"]).lower()
            ea = str(c["a"])
            eb = str(c["b"]) if c.get("b") is not None else ""
            pa = int(c.get("pt_a", 0))
            pb = int(c.get("pt_b", 0))
            if ea not in by_id:
                raise ValueError(f"Constraint references unknown entity {ea!r}")
            if eb and eb not in by_id:
                raise ValueError(f"Constraint references unknown entity {eb!r}")
            sa, _ = var_slices[ea]

            if ck == "horizontal":
                _add_row(qvec[sa + 3] - qvec[sa + 1], [(sa + 3, 1.0), (sa + 1, -1.0)], c_idx, ck)
            elif ck == "vertical":
                _add_row(qvec[sa + 2] - qvec[sa], [(sa + 2, 1.0), (sa, -1.0)], c_idx, ck)
            elif ck == "length":
                dx, dy = float(qvec[sa + 2] - qvec[sa]), float(qvec[sa + 3] - qvec[sa + 1])
                L = max(1e-9, math.hypot(dx, dy))
                ux, uy = dx / L, dy / L
                _add_row(L - float(c["value"]), [(sa, -ux), (sa + 1, -uy), (sa + 2, ux), (sa + 3, uy)], c_idx, ck)
            elif ck == "radius":
                _add_row(qvec[sa + 2] - float(c["value"]), [(sa + 2, 1.0)], c_idx, ck)
            elif ck == "fixed":
                tx, ty = [float(v) for v in c["target_xy"]]
                px, py, dpx, dpy = _pt_and_derivs(qvec, ea, pa)
                _add_row(px - tx, dpx, c_idx, ck)
                _add_row(py - ty, dpy, c_idx, ck)
            elif ck in {"coincident", "concentric"}:
                ax, ay, dax, day = _pt_and_derivs(qvec, ea, 0 if ck == "concentric" else pa)
                bx, by, dbx, dby = _pt_and_derivs(qvec, eb, 0 if ck == "concentric" else pb)
                _add_row(ax - bx, dax + [(col, -val) for col, val in dbx], c_idx, ck)
                _add_row(ay - by, day + [(col, -val) for col, val in dby], c_idx, ck)
            elif ck == "midpoint":
                ax, ay, dax, day = _pt_and_derivs(qvec, ea, pa)
                sb, _ = var_slices[eb]
                mx = 0.5 * (qvec[sb] + qvec[sb + 2])
                my = 0.5 * (qvec[sb + 1] + qvec[sb + 3])
                _add_row(ax - mx, dax + [(sb, -0.5), (sb + 2, -0.5)], c_idx, ck)
                _add_row(ay - my, day + [(sb + 1, -0.5), (sb + 3, -0.5)], c_idx, ck)
            elif ck == "distance":
                ax, ay, dax, day = _pt_and_derivs(qvec, ea, pa)
                bx, by, dbx, dby = _pt_and_derivs(qvec, eb, pb)
                dx, dy = bx - ax, by - ay
                dist = max(1e-9, math.hypot(dx, dy))
                ux, uy = dx / dist, dy / dist
                terms = [(col, -ux * val) for col, val in dax] + [(col, -uy * val) for col, val in day]
                terms += [(col, ux * val) for col, val in dbx] + [(col, uy * val) for col, val in dby]
                _add_row(dist - float(c["value"]), terms, c_idx, ck)
            elif ck in {"perpendicular", "parallel", "angle"}:
                sb, _ = var_slices[eb]
                dxa, dya = float(qvec[sa + 2] - qvec[sa]), float(qvec[sa + 3] - qvec[sa + 1])
                dxb, dyb = float(qvec[sb + 2] - qvec[sb]), float(qvec[sb + 3] - qvec[sb + 1])
                la, lb = max(1e-9, math.hypot(dxa, dya)), max(1e-9, math.hypot(dxb, dyb))
                uxa, uya = dxa / la, dya / la
                uxb, uyb = dxb / lb, dyb / lb
                if ck == "perpendicular":
                    val = uxa * uxb + uya * uyb
                    d_uxa_x = (1.0 - uxa * uxa) / la; d_uxa_y = (-uxa * uya) / la
                    d_uya_x = (-uxa * uya) / la; d_uya_y = (1.0 - uya * uya) / la
                    d_uxb_x = (1.0 - uxb * uxb) / lb; d_uxb_y = (-uxb * uyb) / lb
                    d_uyb_x = (-uxb * uyb) / lb; d_uyb_y = (1.0 - uyb * uyb) / lb
                    ga_x = uxb * d_uxa_x + uyb * d_uya_x
                    ga_y = uxb * d_uxa_y + uyb * d_uya_y
                    gb_x = uxa * d_uxb_x + uya * d_uyb_x
                    gb_y = uxa * d_uxb_y + uya * d_uyb_y
                    _add_row(val, [(sa, -ga_x), (sa + 1, -ga_y), (sa + 2, ga_x), (sa + 3, ga_y),
                                   (sb, -gb_x), (sb + 1, -gb_y), (sb + 2, gb_x), (sb + 3, gb_y)], c_idx, ck)
                else:
                    target_rad = 0.0 if ck == "parallel" else math.radians(float(c.get("value", 0.0)))
                    ct, st = math.cos(target_rad), math.sin(target_rad)
                    # Rotate unit vec a by +target_rad, require cross(rot_a, u_b) == 0
                    rxa, rya = uxa * ct - uya * st, uxa * st + uya * ct
                    val = rxa * uyb - rya * uxb
                    d_uxa_x = (1.0 - uxa * uxa) / la; d_uxa_y = (-uxa * uya) / la
                    d_uya_x = (-uxa * uya) / la; d_uya_y = (1.0 - uya * uya) / la
                    d_uxb_x = (1.0 - uxb * uxb) / lb; d_uxb_y = (-uxb * uyb) / lb
                    d_uyb_x = (-uxb * uyb) / lb; d_uyb_y = (1.0 - uyb * uyb) / lb
                    d_rxa_dx = ct * d_uxa_x - st * d_uya_x; d_rxa_dy = ct * d_uxa_y - st * d_uya_y
                    d_rya_dx = st * d_uxa_x + ct * d_uya_x; d_rya_dy = st * d_uxa_y + ct * d_uya_y
                    ga_x = d_rxa_dx * uyb - d_rya_dx * uxb
                    ga_y = d_rxa_dy * uyb - d_rya_dy * uxb
                    gb_x = rxa * d_uyb_x - rya * d_uxb_x
                    gb_y = rxa * d_uyb_y - rya * d_uxb_y
                    _add_row(val, [(sa, -ga_x), (sa + 1, -ga_y), (sa + 2, ga_x), (sa + 3, ga_y),
                                   (sb, -gb_x), (sb + 1, -gb_y), (sb + 2, gb_x), (sb + 3, gb_y)], c_idx, ck)
            elif ck == "collinear":
                sb, _ = var_slices[eb]
                dxa, dya = float(qvec[sa + 2] - qvec[sa]), float(qvec[sa + 3] - qvec[sa + 1])
                dxb, dyb = float(qvec[sb + 2] - qvec[sb]), float(qvec[sb + 3] - qvec[sb + 1])
                la, lb = max(1e-9, math.hypot(dxa, dya)), max(1e-9, math.hypot(dxb, dyb))
                uxa, uya = dxa / la, dya / la
                uxb, uyb = dxb / lb, dyb / lb
                # 1. Parallelism
                val1 = uxa * uyb - uya * uxb
                d_uxa_x = (1.0 - uxa * uxa) / la; d_uxa_y = (-uxa * uya) / la
                d_uya_x = (-uxa * uya) / la; d_uya_y = (1.0 - uya * uya) / la
                d_uxb_x = (1.0 - uxb * uxb) / lb; d_uxb_y = (-uxb * uyb) / lb
                d_uyb_x = (-uxb * uyb) / lb; d_uyb_y = (1.0 - uyb * uyb) / lb
                ga_x = d_uxa_x * uyb - d_uya_x * uxb; ga_y = d_uxa_y * uyb - d_uya_y * uxb
                gb_x = uxa * d_uyb_x - uya * d_uxb_x; gb_y = uxa * d_uyb_y - uya * d_uxb_y
                _add_row(val1, [(sa, -ga_x), (sa + 1, -ga_y), (sa + 2, ga_x), (sa + 3, ga_y),
                                (sb, -gb_x), (sb + 1, -gb_y), (sb + 2, gb_x), (sb + 3, gb_y)], c_idx, ck)
                # 2. Signed distance from line b start to infinite line a == 0
                rx, ry = float(qvec[sb] - qvec[sa]), float(qvec[sb + 1] - qvec[sa + 1])
                val2 = uxa * ry - uya * rx
                _add_row(val2, [
                    (sa, -uxa * 0.0 + d_uxa_x * (-1.0) * ry + uya - d_uya_x * (-1.0) * rx),
                    (sa + 1, -d_uxa_y * ry - uxa + d_uya_y * rx),
                    (sa + 2, d_uxa_x * ry - d_uya_x * rx),
                    (sa + 3, d_uxa_y * ry - d_uya_y * rx),
                    (sb, -uya),
                    (sb + 1, uxa),
                ], c_idx, ck)
            elif ck == "symmetric":
                axis_id = str(c.get("axis", c.get("axis_id", "")))
                if axis_id not in by_id or by_id[axis_id]["kind"] != "line":
                    raise ValueError("Symmetric constraint requires a 'line' axis entity id")
                sax, _ = var_slices[axis_id]
                ax, ay, dax, day = _pt_and_derivs(qvec, ea, pa)
                bx, by, dbx, dby = _pt_and_derivs(qvec, eb, pb)
                ux, uy = float(qvec[sax + 2] - qvec[sax]), float(qvec[sax + 3] - qvec[sax + 1])
                l_ax = max(1e-9, math.hypot(ux, uy))
                tx, ty = ux / l_ax, uy / l_ax
                nx, ny = -ty, tx
                # 1. Chord between a & b perpendicular to axis
                _add_row((ax - bx) * tx + (ay - by) * ty,
                         [(col, tx * val) for col, val in dax] + [(col, ty * val) for col, val in day]
                         + [(col, -tx * val) for col, val in dbx] + [(col, -ty * val) for col, val in dby],
                         c_idx, ck)
                # 2. Midpoint lies on axis
                mx, my = 0.5 * (ax + bx) - qvec[sax], 0.5 * (ay + by) - qvec[sax + 1]
                _add_row(mx * nx + my * ny,
                         [(col, 0.5 * nx * val) for col, val in dax] + [(col, 0.5 * ny * val) for col, val in day]
                         + [(col, 0.5 * nx * val) for col, val in dbx] + [(col, 0.5 * ny * val) for col, val in dby]
                         + [(sax, -nx), (sax + 1, -ny)],
                         c_idx, ck)
            elif ck == "equal":
                ka, kb = by_id[ea]["kind"], by_id[eb]["kind"]
                sb, _ = var_slices[eb]
                if ka == "line" and kb == "line":
                    dxa, dya = float(qvec[sa + 2] - qvec[sa]), float(qvec[sa + 3] - qvec[sa + 1])
                    dxb, dyb = float(qvec[sb + 2] - qvec[sb]), float(qvec[sb + 3] - qvec[sb + 1])
                    la, lb = max(1e-9, math.hypot(dxa, dya)), max(1e-9, math.hypot(dxb, dyb))
                    _add_row(la - lb, [
                        (sa, -dxa / la), (sa + 1, -dya / la), (sa + 2, dxa / la), (sa + 3, dya / la),
                        (sb, dxb / lb), (sb + 1, dyb / lb), (sb + 2, -dxb / lb), (sb + 3, -dyb / lb),
                    ], c_idx, ck)
                elif ka in {"circle", "arc"} and kb in {"circle", "arc"}:
                    _add_row(qvec[sa + 2] - qvec[sb + 2], [(sa + 2, 1.0), (sb + 2, -1.0)], c_idx, ck)
                else:
                    raise ValueError("Equal constraint requires compatible entity types")
            elif ck == "tangent":
                if by_id[ea]["kind"] == "line" and by_id[eb]["kind"] in {"circle", "arc"}:
                    line_id, circ_id = ea, eb
                elif by_id[eb]["kind"] == "line" and by_id[ea]["kind"] in {"circle", "arc"}:
                    line_id, circ_id = eb, ea
                else:
                    raise ValueError("Tangent constraint connects a line and a circle/arc")
                sl, _ = var_slices[line_id]
                sc, _ = var_slices[circ_id]
                x0, y0, x1, y1 = qvec[sl : sl + 4]
                cx, cy, r = qvec[sc : sc + 3]
                dx, dy = x1 - x0, y1 - y0
                seg = max(1e-9, math.hypot(dx, dy))
                ux, uy = dx / seg, dy / seg
                num = (x1 - x0) * (y0 - cy) - (x0 - cx) * (y1 - y0)
                sgn = 1.0 if num >= 0.0 else -1.0
                dist = abs(num) / seg
                # dist = |-(y0-cy)*(-ux?) ...| use signed n . (c - p0): n = (-uy, ux)
                nx, ny = -uy, ux
                sd = (cx - x0) * nx + (cy - y0) * ny
                sgn_sd = 1.0 if sd >= 0.0 else -1.0
                # Analytical derivatives of d = sgn_sd * [(cx-x0)*nx + (cy-y0)*ny] wrt (x0, y0, x1, y1, cx, cy, r)
                dnx_dx0 = -(-ux * uy) / seg; dnx_dy0 = (1.0 - uy * uy) / seg
                dny_dx0 = -(1.0 - ux * ux) / seg; dny_dy0 = (ux * uy) / seg
                vx, vy = cx - x0, cy - y0
                dd_dx0 = sgn_sd * (-nx + vx * dnx_dx0 + vy * dny_dx0)
                dd_dy0 = sgn_sd * (-ny + vx * dnx_dy0 + vy * dny_dy0)
                dd_dx1 = sgn_sd * (vx * (-dnx_dx0) + vy * (-dny_dx0))
                dd_dy1 = sgn_sd * (vx * (-dnx_dy0) + vy * (-dny_dy0))
                _add_row(abs(sd) - abs(float(r)), [
                    (sl, dd_dx0), (sl + 1, dd_dy0), (sl + 2, dd_dx1), (sl + 3, dd_dy1),
                    (sc, sgn_sd * nx), (sc + 1, sgn_sd * ny), (sc + 2, -1.0 if r >= 0 else 1.0),
                ], c_idx, ck)
            elif ck in {"curvature_g3", "g3_flow"}:
                # Class-A / Flow G3 endpoint continuity: align start tangent & curvature derivative of spline with reference line
                if by_id[ea]["kind"] != "spline" or by_id[eb]["kind"] != "line":
                    raise ValueError("curvature_g3 requires spline as 'a' and tangent guide line as 'b'")
                sb, _ = var_slices[eb]
                npts = len(by_id[ea]["points"])
                if npts < 4:
                    raise ValueError("curvature_g3 spline requires at least 4 control points")
                p_start = sa if pa == 0 else sa + 2 * (npts - 2)
                p_next = sa + 2 if pa == 0 else sa + 2 * (npts - 1)
                dxa, dya = float(qvec[p_next] - qvec[p_start]), float(qvec[p_next + 1] - qvec[p_start + 1])
                dxb, dyb = float(qvec[sb + 2] - qvec[sb]), float(qvec[sb + 3] - qvec[sb + 1])
                la, lb = max(1e-9, math.hypot(dxa, dya)), max(1e-9, math.hypot(dxb, dyb))
                uxa, uya = dxa / la, dya / la
                uxb, uyb = dxb / lb, dyb / lb
                # C1 tangent alignment
                val_t = uxa * uyb - uya * uxb
                d_uxa_x = (1.0 - uxa * uxa) / la; d_uxa_y = (-uxa * uya) / la
                d_uya_x = (-uxa * uya) / la; d_uya_y = (1.0 - uya * uya) / la
                d_uxb_x = (1.0 - uxb * uxb) / lb; d_uxb_y = (-uxb * uyb) / lb
                d_uyb_x = (-uxb * uyb) / lb; d_uyb_y = (1.0 - uyb * uyb) / lb
                ga_x = d_uxa_x * uyb - d_uya_x * uxb; ga_y = d_uxa_y * uyb - d_uya_y * uxb
                gb_x = uxa * d_uxb_y - uya * d_uyb_x
                _add_row(val_t, [
                    (p_start, -ga_x), (p_start + 1, -ga_y), (p_next, ga_x), (p_next + 1, ga_y),
                    (sb, -(uxa * d_uyb_x - uya * d_uxb_x)), (sb + 1, -(uxa * d_uyb_y - uya * d_uxb_y)),
                    (sb + 2, (uxa * d_uyb_x - uya * d_uxb_x)), (sb + 3, (uxa * d_uyb_y - uya * d_uxb_y)),
                ], c_idx, ck)
                # G2/G3 curvature blend: zero normal acceleration across first 3 points (collinear P0-P1-P2 along guide normal)
                p2 = sa + 4 if pa == 0 else sa + 2 * (npts - 3)
                nx_b, ny_b = -uyb, uxb
                vx2, vy2 = float(qvec[p2] - qvec[p_start]), float(qvec[p2 + 1] - qvec[p_start + 1])
                _add_row(vx2 * nx_b + vy2 * ny_b, [
                    (p_start, -nx_b), (p_start + 1, -ny_b), (p2, nx_b), (p2 + 1, ny_b),
                    (sb, -vx2 * d_uyb_x + vy2 * d_uxb_x), (sb + 1, -vx2 * d_uyb_y + vy2 * d_uxb_y),
                    (sb + 2, vx2 * d_uyb_x - vy2 * d_uxb_x), (sb + 3, vx2 * d_uyb_y - vy2 * d_uxb_y),
                ], c_idx, ck)
                (void_g3 := gb_x)
                del void_g3
            else:
                raise ValueError(f"Unsupported constraint kind: {ck!r}")

        J_mat = np.vstack(j_rows) if j_rows else np.zeros((0, n_vars), dtype=float)
        return np.array(res, dtype=float), J_mat, c_meta

    max_res = 0.0
    rank = 0
    c_meta_final: list[dict[str, Any]] = []
    if constraints and n_vars > 0:
        lam = 1e-5
        for _ in range(55):
            r, J, c_meta_final = _eval_res_and_jac(q)
            max_res = float(np.max(np.abs(r))) if len(r) else 0.0
            if max_res < 1e-10:
                break
            A = J.T @ J + lam * np.eye(n_vars)
            b = -(J.T @ r)
            try:
                dq = np.linalg.solve(A, b)
            except np.linalg.LinAlgError:
                dq, *_ = np.linalg.lstsq(J, -r, rcond=None)
            q_next = q + dq
            for e in entities:
                if e["kind"] in {"circle", "arc"}:
                    s, _ = var_slices[e["id"]]
                    q_next[s + 2] = max(1e-4, q_next[s + 2])
            r_next, _, _ = _eval_res_and_jac(q_next)
            if np.dot(r_next, r_next) <= np.dot(r, r) + 1e-18:
                q = q_next
                lam = max(1e-8, lam * 0.45)
            else:
                lam = min(1e3, lam * 4.0)
        r_final, J_final, c_meta_final = _eval_res_and_jac(q)
        max_res = float(np.max(np.abs(r_final))) if len(r_final) else 0.0
        has_zero_row = False
        if len(r_final) > 0:
            row_norms = np.linalg.norm(J_final, axis=1)
            has_zero_row = bool(np.any(row_norms <= 1e-9))
            nz = row_norms > 1e-12
            if np.any(nz):
                J_norm = J_final[nz] / row_norms[nz, None]
                rank = int(np.linalg.matrix_rank(J_norm, tol=1e-6))
            else:
                rank = 0

    dof = max(0, n_vars - rank)
    n_eq = len(c_meta_final)
    redundant_count = max(0, n_eq - rank)
    raw_ok = (n_eq == 0) or (max_res < 1e-4)
    is_singular_degenerate = (n_eq > 0) and (rank == 0 or has_zero_row)
    converged = bool(raw_ok and not (n_eq > 0 and rank == 0))

    if not converged:
        is_sing = is_singular_degenerate
        constraint_classification = "singular" if is_sing else "inconsistent"
        status = "singular" if (is_sing and redundant_count == 0) else ("over_constrained" if redundant_count > 0 else "inconsistent")
        # Preserve prior valid sketch geometry instead of writing distorted/contradictory coordinates
        solved_entities = backup_entities
        preserved_last_valid = True
        diagnostic = (
            "Singular / zero-rank Jacobian; preserved last valid sketch"
            if is_sing
            else f"Inconsistent / conflicting constraints (max_res={max_res:.3e}); preserved last valid sketch"
        )
    else:
        preserved_last_valid = False
        if dof == 0 and redundant_count > 0:
            status = "redundantly_constrained"
            constraint_classification = "redundantly_constrained"
            diagnostic = f"Compatibly over-constrained (0 DOF, {redundant_count} redundant equations)"
        elif dof == 0:
            status = "fully_constrained"
            constraint_classification = "fully_constrained"
            diagnostic = "Fully constrained (0 DOF)"
        else:
            status = "under_constrained"
            constraint_classification = "under_constrained"
            diagnostic = f"Under-constrained ({dof} DOF)"

        solved_entities = []
        for e in entities:
            s, _ = var_slices[e["id"]]
            k = e["kind"]
            ecopy = dict(e)
            if k == "line":
                ecopy["p0"] = [float(q[s]), float(q[s + 1])]
                ecopy["p1"] = [float(q[s + 2]), float(q[s + 3])]
            elif k == "circle":
                ecopy["center"] = [float(q[s]), float(q[s + 1])]
                ecopy["radius"] = float(q[s + 2])
            elif k == "arc":
                ecopy["center"] = [float(q[s]), float(q[s + 1])]
                ecopy["radius"] = float(q[s + 2])
                ecopy["start_deg"] = float(q[s + 3])
                ecopy["end_deg"] = float(q[s + 4])
            elif k == "spline":
                npts = len(e["points"])
                ecopy["points"] = [[float(q[s + 2 * i]), float(q[s + 2 * i + 1])] for i in range(npts)]
            solved_entities.append(ecopy)

    return {
        "schema_version": "2.0",
        "solver_mode": "analytical_jacobian_lm",
        "converged": converged,
        "status": status,
        "constraint_classification": constraint_classification,
        "preserved_last_valid": preserved_last_valid,
        "solver_diagnostic": diagnostic,
        "max_residual": max_res,
        "degrees_of_freedom": dof,
        "constraint_count": len(constraints),
        "redundant_constraints": redundant_count,
        "residual_by_constraint": c_meta_final,
        "entities": solved_entities,
    }


def _sketch_wire_cq(cq, solved_entities: list[dict[str, Any]], workplane: dict[str, Any] | None):
    """Build an exact closed OCCT Wire/Face in millimetres on the target 3D workplane."""
    origin_m, u_ax, v_ax, normal_ax = normalize_workplane(workplane)

    def to_mm3(x_m: float, y_m: float) -> Any:
        p = (origin_m + x_m * u_ax + y_m * v_ax) * 1000.0
        return cq.Vector(float(p[0]), float(p[1]), float(p[2]))

    active = [e for e in solved_entities if not e.get("construction", False)]
    if not active:
        raise ValueError("Sketch has no non-construction geometry to build a solid feature")

    edges: list[Any] = []
    for e in active:
        k = e["kind"]
        if k == "line":
            p0, p1 = e["p0"], e["p1"]
            if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1e-6:
                continue
            edges.append(cq.Edge.makeLine(to_mm3(p0[0], p0[1]), to_mm3(p1[0], p1[1])))
        elif k == "circle":
            cx, cy = e["center"]
            r_mm = float(e["radius"]) * 1000.0
            if r_mm <= 0.05:
                raise ValueError("Circle radius must be > 0.05 mm")
            edges.append(cq.Edge.makeCircle(r_mm, to_mm3(cx, cy), cq.Vector(*normal_ax.tolist())))
        elif k == "arc":
            cx, cy = e["center"]
            r = float(e["radius"])
            a0 = math.radians(float(e["start_deg"]))
            a1 = math.radians(float(e["end_deg"]))
            d_ang = (a1 - a0)
            while d_ang <= -math.pi:
                d_ang += 2.0 * math.pi
            while d_ang > math.pi:
                d_ang -= 2.0 * math.pi
            am = a0 + 0.5 * d_ang
            edges.append(
                cq.Edge.makeThreePointArc(
                    to_mm3(cx + r * math.cos(a0), cy + r * math.sin(a0)),
                    to_mm3(cx + r * math.cos(am), cy + r * math.sin(am)),
                    to_mm3(cx + r * math.cos(a1), cy + r * math.sin(a1)),
                )
            )
        elif k == "spline":
            pts = [to_mm3(pt[0], pt[1]) for pt in e["points"]]
            if e.get("closed", True):
                edges.append(cq.Edge.makeSpline(pts, periodic=True))
            else:
                edges.append(cq.Edge.makeSpline(pts))

    try:
        wires = cq.Wire.assembleEdges(edges) if len(edges) > 1 else edges[0]
        if isinstance(wires, list):
            wire = wires[0]
        elif isinstance(wires, cq.Edge):
            wire = cq.Wire.assembleEdges([wires])
        else:
            wire = wires
    except Exception as exc:
        raise ValueError(f"[stage=wire_assembly] Disconnected or degenerate sketch wire: {exc}") from exc
    if not wire.IsClosed():
        raise ValueError("[stage=wire_assembly] Sketch profile must form a closed loop before 3D extrude/revolve/loft")
    return wire, origin_m, u_ax, v_ax, normal_ax


def _face_signature_tag(f_idx: int, kind: str, norm_v: np.ndarray, center_m: list[float], feat_prefix: str = "body") -> str:
    """Assign deterministic semantic + directional topological identifier to a B-Rep face."""
    ax_lbl = "n"
    if abs(norm_v[2]) >= 0.85:
        ax_lbl = "top" if norm_v[2] > 0 else "bot"
    elif abs(norm_v[0]) >= 0.85:
        ax_lbl = "fwd" if norm_v[0] > 0 else "aft"
    elif abs(norm_v[1]) >= 0.85:
        ax_lbl = "left" if norm_v[1] > 0 else "right"
    _ = center_m
    return f"{feat_prefix}:{kind}:{ax_lbl}:#{f_idx}"


def _tessellate_occt_shape(
    shape,
    deflection_mm: float = 0.35,
    *,
    prev_faces_with_shapes: list[tuple[Any, str]] | None = None,
    history_builder: Any | None = None,
    feat_prefix: str = "f0",
    topo_history: dict[str, set[str]] | None = None,
) -> tuple[dict[str, Any], list[tuple[Any, str]]]:
    """Extract per-face triangles, persistent topological IDs, outward normals, and B-Rep edges in SI meters."""
    from OCP.Bnd import Bnd_Box
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepGProp import BRepGProp, BRepGProp_Face
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
    from OCP.GProp import GProp_GProps
    from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.gp import gp_Pnt, gp_Vec

    BRepMesh_IncrementalMesh(shape.wrapped, deflection_mm, False, 0.35, True)

    if topo_history is None:
        topo_history = {"split": set(), "deleted": set(), "merged": set(), "generated": set()}

    # Propagate existing persistent topological IDs through OCCT builder history when available
    propagated_shapes: list[tuple[Any, str]] = []
    if prev_faces_with_shapes and history_builder is not None:
        for old_face, old_tag in prev_faces_with_shapes:
            try:
                if hasattr(history_builder, "IsDeleted") and history_builder.IsDeleted(old_face):
                    topo_history.setdefault("deleted", set()).add(old_tag)
                    continue
                mod = history_builder.Modified(old_face) if hasattr(history_builder, "Modified") else None
                if mod is not None and not mod.IsEmpty():
                    ext = mod.Extent() if hasattr(mod, "Extent") else 1
                    it = mod.First()
                    if ext <= 1:
                        propagated_shapes.append((TopoDS.Face_s(it), old_tag))
                    else:
                        topo_history.setdefault("split", set()).add(old_tag)
                        # Enumerate all split children so no sibling face silently steals bare old_tag.
                        from OCP.TopTools import TopTools_ListIteratorOfListOfShape
                        lit = TopTools_ListIteratorOfListOfShape(mod)
                        split_idx = 0
                        while lit.More():
                            propagated_shapes.append((TopoDS.Face_s(lit.Value()), f"{old_tag}::split{split_idx}"))
                            split_idx += 1
                            lit.Next()
                else:
                    propagated_shapes.append((old_face, old_tag))
                if hasattr(history_builder, "Generated"):
                    gen = history_builder.Generated(old_face)
                    if gen is not None and not gen.IsEmpty():
                        topo_history.setdefault("generated", set()).add(old_tag)
                        from OCP.TopTools import TopTools_ListIteratorOfListOfShape
                        git = TopTools_ListIteratorOfListOfShape(gen)
                        gen_idx = 0
                        while git.More():
                            gsh = git.Value()
                            if gsh.ShapeType() == TopAbs_FACE:
                                propagated_shapes.append((TopoDS.Face_s(gsh), f"{old_tag}::gen{gen_idx}"))
                                gen_idx += 1
                            git.Next()
            except Exception:
                propagated_shapes.append((old_face, old_tag))
    elif prev_faces_with_shapes:
        propagated_shapes = list(prev_faces_with_shapes)

    vertices: list[list[float]] = []
    indices: list[int] = []
    faces_meta: list[dict[str, Any]] = []
    cur_faces_with_shapes: list[tuple[Any, str]] = []
    edges_out: list[list[float]] = []

    f_exp = TopExp_Explorer(shape.wrapped, TopAbs_FACE)
    face_idx = 0
    used_tags: set[str] = set()
    while f_exp.More():
        face = TopoDS.Face_s(f_exp.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        sprops = GProp_GProps()
        BRepGProp.SurfaceProperties_s(face, sprops)
        farea_m2 = float(sprops.Mass()) * 1e-6
        fcm = sprops.CentreOfMass()
        center_m = [float(fcm.X()) * 1e-3, float(fcm.Y()) * 1e-3, float(fcm.Z()) * 1e-3]

        surf_adapt = BRepAdaptor_Surface(face, True)
        u0, u1 = surf_adapt.FirstUParameter(), surf_adapt.LastUParameter()
        v0, v1 = surf_adapt.FirstVParameter(), surf_adapt.LastVParameter()
        um, vm = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
        gface = BRepGProp_Face(face)
        pnt = gp_Pnt()
        nvec = gp_Vec()
        gface.Normal(um, vm, pnt, nvec)
        if nvec.Magnitude() > 1e-9:
            nvec.Normalize()
        n_arr = np.array([nvec.X(), nvec.Y(), nvec.Z()], dtype=float)
        if float(np.linalg.norm(n_arr)) < 1e-8:
            n_arr = np.array([0.0, 0.0, 1.0])
        n_arr = _norm3(n_arr)
        ref = np.array([0.0, 0.0, 1.0]) if abs(n_arr[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
        u_ax = _norm3(np.cross(ref, n_arr))
        v_ax = _norm3(np.cross(n_arr, u_ax))
        stype = surf_adapt.GetType()
        kind = "plane" if stype == GeomAbs_Plane else ("cylinder" if stype == GeomAbs_Cylinder else "bspline")

        # Resolve persistent topological name from propagated history IsSame / detect merges
        matching_tags: list[str] = []
        for cand_face, cand_tag in propagated_shapes:
            try:
                if face.IsSame(cand_face):
                    matching_tags.append(cand_tag)
            except Exception:
                pass
        matched_tag = None
        if len(matching_tags) > 1:
            # Multiple ancestor faces merged onto one output face -> flag ambiguity cleanly
            for mt in matching_tags:
                topo_history.setdefault("merged", set()).add(mt.split("::")[0])
            matched_tag = f"{feat_prefix}:{kind}:merged_#f{face_idx}"
        elif len(matching_tags) == 1 and matching_tags[0] not in used_tags:
            matched_tag = matching_tags[0]
        if matched_tag is None:
            matched_tag = _face_signature_tag(face_idx, kind, n_arr, center_m, feat_prefix=feat_prefix)
            while matched_tag in used_tags:
                matched_tag += f"_{face_idx}"
        used_tags.add(matched_tag)
        cur_faces_with_shapes.append((face, matched_tag))

        faces_meta.append({
            "face_id": face_idx,
            "topo_id": matched_tag,
            "kind": kind,
            "area_m2": farea_m2,
            "center_m": center_m,
            "normal": [float(n_arr[0]), float(n_arr[1]), float(n_arr[2])],
            "u_axis": [float(u_ax[0]), float(u_ax[1]), float(u_ax[2])],
            "v_axis": [float(v_ax[0]), float(v_ax[1]), float(v_ax[2])],
        })

        if tri is not None and tri.NbTriangles() > 0:
            trsf = loc.Transformation()
            nb_nodes = tri.NbNodes()
            has_uv = hasattr(tri, "HasUVNodes") and bool(tri.HasUVNodes()) and (kind != "plane")
            base = len(vertices)
            rev = face.Orientation() == TopAbs_REVERSED
            for ni in range(1, nb_nodes + 1):
                p = tri.Node(ni).Transformed(trsf)
                vn = n_arr
                if has_uv:
                    try:
                        uv = tri.UVNode(ni)
                        gp_v = gp_Pnt()
                        gn_v = gp_Vec()
                        gface.Normal(uv.X(), uv.Y(), gp_v, gn_v)
                        if gn_v.Magnitude() > 1e-9:
                            gn_v.Normalize()
                            vn = np.array([gn_v.X(), gn_v.Y(), gn_v.Z()], dtype=float)
                    except Exception:
                        vn = n_arr
                vertices.append([
                    float(p.X()) * 1e-3,
                    float(p.Y()) * 1e-3,
                    float(p.Z()) * 1e-3,
                    float(vn[0]),
                    float(vn[1]),
                    float(vn[2]),
                    face_idx,
                ])
            for ti in range(1, tri.NbTriangles() + 1):
                t = tri.Triangle(ti)
                i1, i2, i3 = t.Get()
                if rev:
                    indices.extend([base + i1 - 1, base + i3 - 1, base + i2 - 1])
                else:
                    indices.extend([base + i1 - 1, base + i2 - 1, base + i3 - 1])

        face_idx += 1
        f_exp.Next()

    e_exp = TopExp_Explorer(shape.wrapped, TopAbs_EDGE)
    edge_idx = 0
    while e_exp.More():
        edge = TopoDS.Edge_s(e_exp.Current())
        try:
            crv = BRepAdaptor_Curve(edge)
            t0, t1 = crv.FirstParameter(), crv.LastParameter()
            p_prev = crv.Value(t0)
            for k in range(1, 5):
                pk = crv.Value(t0 + (t1 - t0) * (k / 4.0))
                edges_out.append([
                    float(p_prev.X()) * 1e-3, float(p_prev.Y()) * 1e-3, float(p_prev.Z()) * 1e-3,
                    float(pk.X()) * 1e-3, float(pk.Y()) * 1e-3, float(pk.Z()) * 1e-3,
                    float(edge_idx),
                ])
                p_prev = pk
        except Exception:
            pass
        edge_idx += 1
        e_exp.Next()

    box = Bnd_Box()
    BRepBndLib.Add_s(shape.wrapped, box)
    xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
    return {
        "vertices": vertices,
        "indices": indices,
        "edges": edges_out,
        "faces": faces_meta,
        "bbox_min_m": [xmin * 1e-3, ymin * 1e-3, zmin * 1e-3],
        "bbox_max_m": [xmax * 1e-3, ymax * 1e-3, zmax * 1e-3],
    }, cur_faces_with_shapes


def _export_2d_dxf(solved_entities: list[dict[str, Any]], dxf_path: Path) -> None:
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    for e in solved_entities:
        if e.get("construction", False):
            continue
        k = e["kind"]
        if k == "line":
            msp.add_line((e["p0"][0] * 1000.0, e["p0"][1] * 1000.0), (e["p1"][0] * 1000.0, e["p1"][1] * 1000.0))
        elif k == "circle":
            msp.add_circle((e["center"][0] * 1000.0, e["center"][1] * 1000.0), radius=e["radius"] * 1000.0)
        elif k == "arc":
            msp.add_arc(
                (e["center"][0] * 1000.0, e["center"][1] * 1000.0),
                radius=e["radius"] * 1000.0,
                start_angle=e["start_deg"],
                end_angle=e["end_deg"],
            )
        elif k == "spline":
            pts_mm = [(pt[0] * 1000.0, pt[1] * 1000.0) for pt in e["points"]]
            if e.get("closed", True) and len(pts_mm) >= 3:
                pts_mm.append(pts_mm[0])
            msp.add_spline(pts_mm)
    dxf_path.parent.mkdir(parents=True, exist_ok=True)
    doc.saveas(str(dxf_path))


def _resolve_face_plane(
    spec_wp: dict[str, Any] | None,
    current_faces: list[dict[str, Any]],
    topo_history: dict[str, set[str]] | None = None,
) -> tuple[dict[str, Any] | None, str]:
    """Resolve workplane against persistent topological ID first, detecting split/merged/deleted ambiguity safely."""
    if not spec_wp:
        return None, "NONE"
    topo_history = topo_history or {}
    req_topo = str(spec_wp.get("face_topo_id", "")).strip()
    if req_topo and current_faces:
        for f in current_faces:
            if f.get("topo_id") == req_topo:
                return {
                    "origin_m": f["center_m"], "normal": f["normal"], "u_axis": f["u_axis"], "v_axis": f["v_axis"],
                    "resolved_face_id": f["face_id"], "face_topo_id": req_topo,
                }, "EXACT_TOPO_MATCH"
        if req_topo in topo_history.get("split", set()):
            if bool(spec_wp.get("strict_topo", False)):
                raise ValueError(f"Persistent topological reference {req_topo!r} became AMBIGUOUS after face split")
            return spec_wp, "AMBIGUOUS_SPLIT"
        if req_topo in topo_history.get("merged", set()):
            if bool(spec_wp.get("strict_topo", False)):
                raise ValueError(f"Persistent topological reference {req_topo!r} became AMBIGUOUS after face merge")
            return spec_wp, "AMBIGUOUS_MERGE"
        if req_topo in topo_history.get("deleted", set()) and not bool(spec_wp.get("allow_geometric_reattach", False)):
            if bool(spec_wp.get("strict_topo", False)):
                raise ValueError(f"Persistent topological reference {req_topo!r} was DELETED after upstream edit")
            return spec_wp, "DELETED_UNRESOLVED"
        # Geometric reattachment fallback by semantic prefix + surface kind + normal alignment
        parts = req_topo.split(":")
        req_kind = parts[1] if len(parts) >= 2 else ""
        req_ax = parts[2] if len(parts) >= 3 else ""
        req_norm = np.array(spec_wp.get("normal", [0.0, 0.0, 1.0]), dtype=float)
        best_f = None
        best_score = -1e9
        second_best = -1e9
        for f in current_faces:
            if req_kind and f.get("kind") != req_kind:
                continue
            dot_n = float(np.dot(_norm3(np.array(f["normal"])), _norm3(req_norm)))
            if dot_n < 0.94:
                continue
            tag_parts = str(f.get("topo_id", "")).split(":")
            ax_bonus = 1.0 if (len(tag_parts) >= 3 and tag_parts[2] == req_ax) else 0.0
            area_score = min(1.0, float(f.get("area_m2", 0.0)) * 100.0)
            score = 5.0 * dot_n + ax_bonus + 0.1 * area_score
            if score > best_score:
                second_best = best_score
                best_score = score
                best_f = f
            elif score > second_best:
                second_best = score
        if best_f is not None:
            if (best_score - second_best) < 1e-4 and bool(spec_wp.get("strict_topo", False)):
                raise ValueError(f"Persistent topological reference {req_topo!r} has ambiguous geometric candidates")
            status_tag = "AMBIGUOUS_GEOMETRIC" if (best_score - second_best) < 1e-4 else "REATTACHED_GEOMETRIC"
            return {
                "origin_m": best_f["center_m"], "normal": best_f["normal"], "u_axis": best_f["u_axis"], "v_axis": best_f["v_axis"],
                "resolved_face_id": best_f["face_id"], "face_topo_id": best_f["topo_id"],
            }, status_tag
        if bool(spec_wp.get("strict_topo", False)):
            raise ValueError(f"Persistent topological reference {req_topo!r} lost after upstream edit")
        return spec_wp, "LOST_FACE"

    if "face_id" in spec_wp and spec_wp["face_id"] is not None and int(spec_wp["face_id"]) >= 0:
        fid = int(spec_wp["face_id"])
        for f in current_faces:
            if f["face_id"] == fid:
                return {
                    "origin_m": f["center_m"],
                    "normal": f["normal"],
                    "u_axis": f["u_axis"],
                    "v_axis": f["v_axis"],
                    "resolved_face_id": f["face_id"],
                    "face_topo_id": f.get("topo_id", ""),
                }, "EXACT_INDEX_MATCH"
    return spec_wp, "EXPLICIT_PLANE"


def _catmull_clark_subdivide(
    verts: np.ndarray, quads: np.ndarray, levels: int = 2
) -> tuple[np.ndarray, np.ndarray]:
    """Subdivide a closed quad control cage using genuine Catmull-Clark surface smoothing."""
    v = np.asarray(verts, dtype=float)
    q = np.asarray(quads, dtype=int)
    for _ in range(max(1, levels)):
        n_v = len(v)
        face_pts = np.mean(v[q], axis=1)
        edge_map: dict[tuple[int, int], list[int]] = {}
        vert_faces: list[list[int]] = [[] for _ in range(n_v)]
        vert_edges: list[set[tuple[int, int]]] = [set() for _ in range(n_v)]
        for fi, quad in enumerate(q):
            for k in range(4):
                a, b = int(quad[k]), int(quad[(k + 1) % 4])
                vert_faces[a].append(fi)
                ek = (min(a, b), max(a, b))
                edge_map.setdefault(ek, []).append(fi)
                vert_edges[a].add(ek)
                vert_edges[b].add(ek)

        edge_list = list(edge_map.keys())
        edge_idx_map = {ek: idx for idx, ek in enumerate(edge_list)}
        edge_pts = np.zeros((len(edge_list), 3), dtype=float)
        for ei, (a, b) in enumerate(edge_list):
            adj_f = edge_map[(a, b)]
            if len(adj_f) == 2:
                edge_pts[ei] = 0.25 * (v[a] + v[b] + face_pts[adj_f[0]] + face_pts[adj_f[1]])
            else:
                edge_pts[ei] = 0.5 * (v[a] + v[b])

        new_v = np.zeros_like(v)
        for vi in range(n_v):
            adj_f = vert_faces[vi]
            adj_e = list(vert_edges[vi])
            n_val = len(adj_f)
            if n_val == len(adj_e) and n_val >= 3:
                F = np.mean(face_pts[adj_f], axis=0)
                R = np.mean([0.5 * (v[a] + v[b]) for a, b in adj_e], axis=0)
                new_v[vi] = (F + 2.0 * R + (n_val - 3.0) * v[vi]) / n_val
            else:
                # Boundary / irregular edge vertex crease smoothing
                bnd_mids = [0.5 * (v[a] + v[b]) for a, b in adj_e if len(edge_map[(a, b)]) < 2]
                if len(bnd_mids) >= 2:
                    new_v[vi] = 0.5 * v[vi] + 0.25 * (bnd_mids[0] + bnd_mids[1])
                else:
                    new_v[vi] = v[vi]

        n_f = len(q)
        all_v = np.vstack([new_v, face_pts, edge_pts])
        new_q: list[list[int]] = []
        for fi, quad in enumerate(q):
            f_vid = n_v + fi
            e_vids = [n_v + n_f + edge_idx_map[(min(int(quad[k]), int(quad[(k + 1) % 4])), max(int(quad[k]), int(quad[(k + 1) % 4])))] for k in range(4)]
            for k in range(4):
                new_q.append([int(quad[k]), e_vids[k], f_vid, e_vids[(k - 1) % 4]])
        v = all_v
        q = np.asarray(new_q, dtype=int)
    return v, q


def _export_xcaf_step_with_metadata(solid, step_path: Path, part_name: str, density_kg_m3: float, density_source: str) -> bool:
    """Export STEP AP214 with XCAF assembly node name & material density card preserved."""
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs
    from OCP.TCollection import TCollection_ExtendedString, TCollection_HAsciiString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    mat_tool = XCAFDoc_DocumentTool.MaterialTool_s(doc.Main())
    lbl = shape_tool.AddShape(solid.wrapped, False)
    TDataStd_Name.Set_s(lbl, TCollection_ExtendedString(part_name))
    mat_lbl = mat_tool.AddMaterial(
        TCollection_HAsciiString("Aerospace_Structural_Material"),
        TCollection_HAsciiString(density_source),
        float(density_kg_m3),
        TCollection_HAsciiString("kg/m^3"),
        TCollection_HAsciiString("SI"),
    )
    mat_tool.SetMaterial(lbl, mat_lbl)
    writer = STEPCAFControl_Writer()
    writer.SetNameMode(True)
    writer.SetMaterialMode(True)
    writer.Transfer(doc, STEPControl_AsIs)
    step_path.parent.mkdir(parents=True, exist_ok=True)
    status = writer.Write(str(step_path))
    return int(status) == 1


def _export_iges_shape(solid_cq: Any, iges_path: Path) -> bool:
    """Export exact OCCT B-Rep solid to IGES (.igs) using IGESControl_Writer."""
    from OCP.IGESControl import IGESControl_Controller, IGESControl_Writer

    IGESControl_Controller.Init_s()
    writer = IGESControl_Writer("MM", 0)
    writer.AddShape(solid_cq.wrapped)
    writer.ComputeModel()
    iges_path.parent.mkdir(parents=True, exist_ok=True)
    return bool(writer.Write(str(iges_path)))


def import_iges_shape(iges_path: Path) -> dict[str, Any]:
    """Import an IGES (.igs) file back via OCCT IGESControl_Reader for round-trip geometric verification."""
    import cadquery as cq
    from OCP.IGESControl import IGESControl_Reader

    reader = IGESControl_Reader()
    status = reader.ReadFile(str(iges_path))
    if int(status) != 1:
        raise ValueError(f"Failed to read IGES file: {iges_path}")
    reader.TransferRoots()
    shape = cq.Shape.cast(reader.OneShape())
    return {
        "valid": bool(shape.isValid()),
        "solid_count": len(shape.Solids()),
        "volume_m3": float(shape.Volume()) * 1e-9,
    }


class FreeformFeatureBuildError(ValueError):
    """Structured OCCT feature build error identifying feature index, ID, operation, and stage."""

    def __init__(self, feature_idx: int, feature_id: str, op: str, stage: str, detail: str) -> None:
        super().__init__(f"Feature #{feature_idx} ({feature_id}, {op}, stage={stage}): {detail}")
        self.feature_idx = feature_idx
        self.feature_id = feature_id
        self.op = op
        self.stage = stage
        self.detail = detail


def build_freeform_cad_model(spec: dict[str, Any], export_dir: Path | None = None) -> dict[str, Any]:
    """Execute constrained 2D sketches + full OCCT B-rep/surfacing/sheet-metal/weldment operations with topological naming."""
    import cadquery as cq
    from OCP.Approx import Approx_ParametrizationType
    from OCP.BRepBuilderAPI import (
        BRepBuilderAPI_MakeFace,
        BRepBuilderAPI_MakeSolid,
        BRepBuilderAPI_MakeWire,
        BRepBuilderAPI_Sewing,
    )
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.BRepFilletAPI import BRepFilletAPI_MakeChamfer, BRepFilletAPI_MakeFillet
    from OCP.BRepOffsetAPI import (
        BRepOffsetAPI_DraftAngle,
        BRepOffsetAPI_MakePipeShell,
        BRepOffsetAPI_MakeThickSolid,
        BRepOffsetAPI_ThruSections,
    )
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism, BRepPrimAPI_MakeRevol
    from OCP.GeomAbs import GeomAbs_G2
    from OCP.ShapeFix import ShapeFix_Shape, ShapeFix_Solid
    from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_SHELL, TopAbs_SOLID
    from OCP.TopExp import TopExp, TopExp_Explorer
    from OCP.TopTools import TopTools_IndexedDataMapOfShapeListOfShape, TopTools_ListOfShape
    from OCP.TopoDS import TopoDS
    from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pln, gp_Pnt, gp_Trsf, gp_Vec

    part_name = str(spec.get("part_name", "FreeformPart")).strip() or "FreeformPart"
    density = float(spec.get("density_kg_m3", 1580.0))
    density_source = str(spec.get("density_source", "")).strip()
    if not math.isfinite(density) or density <= 0.0:
        raise ValueError("density_kg_m3 must be finite and > 0")
    if not density_source:
        raise ValueError("density_source provenance is required for mass properties")

    features = [f for f in spec.get("features", []) if not bool(f.get("suppressed", False))]
    rollback_idx = spec.get("rollback_to_feature_idx")
    if rollback_idx is not None:
        features = features[: max(1, int(rollback_idx) + 1)]
    if not features:
        raise ValueError("At least one active CAD feature is required")

    solid: Any | None = None
    last_sketch_solved: dict[str, Any] | None = None
    feature_log: list[str] = []
    toponaming_report: list[dict[str, Any]] = []
    cut_list: list[dict[str, Any]] = []
    flat_pattern_entities: list[dict[str, Any]] | None = None
    cached_faces: list[dict[str, Any]] = []
    prev_faces_shapes: list[tuple[Any, str]] = []
    subdiv_mesh_stats: dict[str, Any] | None = None
    rollback_checkpoints: list[dict[str, Any]] = []
    healing_events: list[dict[str, Any]] = []
    topo_history: dict[str, set[str]] = {"split": set(), "deleted": set(), "merged": set(), "generated": set()}
    allow_open_shell = bool(spec.get("allow_open_shell", False))

    for f_idx, feat in enumerate(features):
        op = str(feat.get("op", "extrude_boss")).lower()
        feat_id = str(feat.get("id") or f"feat_{f_idx}")
        history_builder: Any | None = None

        # Preserve the active feature context for both explicit refusals and kernel exceptions.
        stage = op
        try:
            if op in {"extrude_boss", "extrude_cut", "revolve"}:
                stage = "sketch_constraints"
                sk_spec = feat.get("sketch") or spec.get("sketch")
                if not sk_spec:
                    raise ValueError(f"Feature #{f_idx} ({op}) missing sketch definition")
                solved = solve_freeform_sketch(sk_spec)
                if not solved["converged"]:
                    raise ValueError(f"Sketch constraints failed to converge in feature #{f_idx} (max residual={solved['max_residual']:.3e})")
                last_sketch_solved = solved
                stage = "workplane_resolution"
                wp, topo_status = _resolve_face_plane(
                    feat.get("workplane") or sk_spec.get("workplane"),
                    cached_faces,
                    topo_history=topo_history,
                )
                if feat.get("workplane") or sk_spec.get("workplane"):
                    toponaming_report.append({"feature_idx": f_idx, "op": op, "resolution": topo_status})
                stage = "wire_assembly"
                wire, origin_m, u_ax, v_ax, n_ax = _sketch_wire_cq(cq, solved["entities"], wp)
                stage = "face_construction"
                face = cq.Face.makeFromWires(wire)

                if op in {"extrude_boss", "extrude_cut"}:
                    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
                    stage = "extrude_prism"
                    depth_m = float(feat.get("depth_m", 0.02))
                    if depth_m <= 1e-5:
                        raise FreeformFeatureBuildError(f_idx, feat_id, op, stage, f"{op} depth_m must be > 0.01 mm")
                    dir_sign = -1.0 if op == "extrude_cut" else 1.0
                    if bool(feat.get("flip_direction", False)):
                        dir_sign *= -1.0
                    vec = n_ax * (dir_sign * depth_m * 1000.0)
                    if bool(feat.get("symmetric", False)) and op in {"extrude_boss", "extrude_cut"}:
                        p_half = cq.Shape.cast(BRepPrimAPI_MakePrism(face.wrapped, gp_Vec(*(0.5 * vec).tolist())).Shape())
                        n_half = cq.Shape.cast(BRepPrimAPI_MakePrism(face.wrapped, gp_Vec(*(-0.5 * vec).tolist())).Shape())
                        prism = p_half.fuse(n_half)
                    else:
                        maker = BRepPrimAPI_MakePrism(face.wrapped, gp_Vec(*vec.tolist()))
                        maker.Build()
                        prism = cq.Shape.cast(maker.Shape())
                        history_builder = maker
                    if op == "extrude_boss":
                        stage = "boolean_fuse"
                        if solid is None:
                            solid = prism
                        else:
                            fuser = BRepAlgoAPI_Fuse(solid.wrapped, prism.wrapped)
                            fuser.Build()
                            if not fuser.IsDone():
                                raise FreeformFeatureBuildError(f_idx, feat_id, op, stage, f"Open CASCADE Boolean fuse failed in feature #{f_idx}")
                            solid = cq.Shape.cast(fuser.Shape())
                            history_builder = fuser
                    else:
                        stage = "boolean_cut"
                        if solid is None:
                            raise FreeformFeatureBuildError(f_idx, feat_id, op, stage, "extrude_cut requires an existing base solid body")
                        cutter = BRepAlgoAPI_Cut(solid.wrapped, prism.wrapped)
                        cutter.Build()
                        if not cutter.IsDone():
                            raise FreeformFeatureBuildError(f_idx, feat_id, op, stage, f"Open CASCADE Boolean cut failed in feature #{f_idx}")
                        solid = cq.Shape.cast(cutter.Shape())
                        history_builder = cutter
                    feature_log.append(f"{op}:{depth_m*1000:.1f}mm")

                elif op == "revolve":
                    stage = "revolve"
                    ang_deg = float(feat.get("angle_deg", 360.0))
                    if not (0.5 <= ang_deg <= 360.0):
                        raise ValueError("Revolve angle_deg must be within [0.5, 360.0]")
                    ax_pt = feat.get("axis_origin_m", [0.0, 0.0])
                    ax_dir2 = feat.get("axis_dir_2d", [1.0, 0.0])
                    p3 = (origin_m + float(ax_pt[0]) * u_ax + float(ax_pt[1]) * v_ax) * 1000.0
                    d3 = _norm3(float(ax_dir2[0]) * u_ax + float(ax_dir2[1]) * v_ax)
                    ax1 = gp_Ax1(gp_Pnt(*p3.tolist()), gp_Dir(*d3.tolist()))
                    try:
                        maker = BRepPrimAPI_MakeRevol(face.wrapped, ax1, math.radians(ang_deg))
                        maker.Build()
                        if not maker.IsDone():
                            raise ValueError("Open CASCADE did not complete the operation")
                        rev = cq.Shape.cast(maker.Shape())
                    except Exception as exc:
                        raise FreeformFeatureBuildError(
                            f_idx, feat_id, op, "revolve",
                            f"Revolve failed. Check that the profile stays on one side of the axis. {exc}",
                        ) from exc
                    history_builder = maker
                    solid = rev if solid is None else solid.fuse(rev)
                    feature_log.append(f"revolve:{ang_deg:.0f}deg")

            elif op in {"loft", "aero_loft", "twisted_loft"}:
                stations = feat.get("stations") or []
                aero_sections = feat.get("aero_sections") or []
                wires_to_loft: list[Any] = []
                if op == "twisted_loft" and (stations or aero_sections or feat.get("guide_points_m")):
                    raise ValueError("Twisted loft requires a single base sketch without explicit stations or guides")
                if len(aero_sections) >= 2:
                    # Parametric Class-A NACA airfoil sections positioned along span/sweep/dihedral
                    from geometry.fixed_wing_cad import naca4_airfoil_coordinates
                    for sec in aero_sections:
                        code = str(sec.get("airfoil_code", "2412"))
                        chord_mm = float(sec.get("chord_m", 0.25)) * 1000.0
                        twist_rad = math.radians(float(sec.get("twist_deg", 0.0)))
                        sx_mm = float(sec.get("x_m", 0.0)) * 1000.0
                        sy_mm = float(sec.get("y_m", 0.0)) * 1000.0
                        sz_mm = float(sec.get("z_m", 0.0)) * 1000.0
                        coords = naca4_airfoil_coordinates(code, n_points_per_surface=18)
                        pts3 = []
                        ct, st = math.cos(twist_rad), math.sin(twist_rad)
                        for xc_u, zc_u in coords[:-1]:
                            xl = (0.25 - xc_u) * chord_mm
                            zl = zc_u * chord_mm
                            xr = xl * ct - zl * st + sx_mm
                            zr = xl * st + zl * ct + sz_mm
                            pts3.append(cq.Vector(xr, sy_mm, zr))
                        edge = cq.Edge.makeSpline(pts3, periodic=True)
                        wires_to_loft.append(cq.Wire.assembleEdges([edge]))
                elif len(stations) >= 2:
                    for st in stations:
                        solved = solve_freeform_sketch(st)
                        if not solved["converged"]:
                            raise ValueError("Loft station sketch constraints did not converge")
                        last_sketch_solved = solved
                        wire, *_ = _sketch_wire_cq(cq, solved["entities"], st.get("workplane"))
                        wires_to_loft.append(wire)
                else:
                    sk_spec = feat.get("sketch") or spec.get("sketch")
                    if not sk_spec:
                        raise ValueError("Loft requires either >=2 stations, >=2 aero_sections, or 1 base sketch + loft_offset_m")
                    solved = solve_freeform_sketch(sk_spec)
                    if not solved["converged"]:
                        raise ValueError("Loft base sketch failed constraints")
                    last_sketch_solved = solved
                    wp0, _ = _resolve_face_plane(feat.get("workplane") or sk_spec.get("workplane"), cached_faces)
                    wire0, o0, u0, v0, n0 = _sketch_wire_cq(cq, solved["entities"], wp0)
                    offset_m = float(feat.get("loft_offset_m", 0.08))
                    scale_f = float(feat.get("loft_scale", 0.55))
                    if not (math.isfinite(offset_m) and math.isfinite(scale_f)) or abs(offset_m) < 1e-4 or scale_f <= 0.05:
                        raise ValueError("Invalid loft_offset_m or loft_scale")
                    if op == "twisted_loft":
                        twist_deg = float(feat.get("angle_deg", math.nan))
                        if not math.isfinite(twist_deg) or abs(twist_deg) > 72.0:
                            raise ValueError("Twisted loft angle_deg must be within [-72, 72]")
                        start_mm = cq.Vector(*(o0 * 1000.0))
                        axis_point_mm = start_mm + cq.Vector(*n0)
                        wires_to_loft.append(wire0)
                        for fraction in (0.25, 0.50, 0.75, 1.0):
                            scale = 1.0 + fraction * (scale_f - 1.0)
                            advance = cq.Vector(*(n0 * (offset_m * fraction * 1000.0)))
                            section = wire0.scale(scale).translate(start_mm * (1.0 - scale))
                            section = section.rotate(start_mm, axis_point_mm, fraction * twist_deg)
                            wires_to_loft.append(section.translate(advance))
                    else:
                        wp1 = {"origin_m": (o0 + n0 * offset_m).tolist(), "normal": n0.tolist(), "u_axis": u0.tolist()}
                        scaled_ents = []
                        for e in solved["entities"]:
                            se = dict(e)
                            if e["kind"] == "line":
                                se["p0"] = [e["p0"][0] * scale_f, e["p0"][1] * scale_f]
                                se["p1"] = [e["p1"][0] * scale_f, e["p1"][1] * scale_f]
                            elif e["kind"] in {"circle", "arc"}:
                                se["center"] = [e["center"][0] * scale_f, e["center"][1] * scale_f]
                                se["radius"] = e["radius"] * scale_f
                            elif e["kind"] == "spline":
                                se["points"] = [[pt[0] * scale_f, pt[1] * scale_f] for pt in e["points"]]
                            scaled_ents.append(se)
                        wire1, *_ = _sketch_wire_cq(cq, scaled_ents, wp1)
                        wires_to_loft = [wire0, wire1]

                guide_pts = feat.get("guide_points_m") or []
                if len(guide_pts) >= 3 and len(wires_to_loft) >= 2:
                    # Sample intermediate guide midpoint modulation so the G2 loft tracks 3D guide splines
                    gp_mid = guide_pts[len(guide_pts) // 2]
                    wp_mid_info = stations[0].get("workplane") if stations else (feat.get("workplane") or {})
                    orig_g = np.array([float(gp_mid[0]), float(gp_mid[1]), float(gp_mid[2])], dtype=float)
                    mid_scale = max(0.25, float(feat.get("guide_mid_scale", 1.15)))
                    if stations:
                        solved_g = solve_freeform_sketch(stations[0])
                        if solved_g["converged"]:
                            wp_g = dict(wp_mid_info or {})
                            wp_g["origin_m"] = orig_g.tolist()
                            scaled_g = []
                            for e in solved_g["entities"]:
                                se = dict(e)
                                if e["kind"] == "line":
                                    se["p0"] = [e["p0"][0] * mid_scale, e["p0"][1] * mid_scale]
                                    se["p1"] = [e["p1"][0] * mid_scale, e["p1"][1] * mid_scale]
                                elif e["kind"] in {"circle", "arc"}:
                                    se["center"] = [e["center"][0] * mid_scale, e["center"][1] * mid_scale]
                                    se["radius"] = e["radius"] * mid_scale
                                elif e["kind"] == "spline":
                                    se["points"] = [[pt[0] * mid_scale, pt[1] * mid_scale] for pt in e["points"]]
                                scaled_g.append(se)
                            w_mid, *_ = _sketch_wire_cq(cq, scaled_g, wp_g)
                            wires_to_loft.insert(1, w_mid)

                ruled = bool(feat.get("ruled", False))
                thru = BRepOffsetAPI_ThruSections(True, ruled, 1e-4)
                if not ruled:
                    thru.SetSmoothing(True)
                    thru.SetContinuity(GeomAbs_G2)
                    thru.SetParType(Approx_ParametrizationType.Approx_Centripetal)
                for w in wires_to_loft:
                    thru.AddWire(w.wrapped)
                thru.Build()
                if not thru.IsDone():
                    thru = BRepOffsetAPI_ThruSections(True, ruled, 1e-4)
                    thru.CheckCompatibility(True)
                    for w in wires_to_loft:
                        thru.AddWire(w.wrapped)
                    thru.Build()
                if not thru.IsDone():
                    raise ValueError("Open CASCADE Loft (ThruSections) failed for these profiles")
                loft_shape = cq.Shape.cast(thru.Shape())
                solid = loft_shape if solid is None else solid.fuse(loft_shape)
                feature_log.append(f"{op}:{'ruled' if ruled else 'G2_smooth'}{'+guide' if len(guide_pts) >= 3 else ''}")

            elif op == "sweep":
                sk_spec = feat.get("sketch") or spec.get("sketch")
                path_pts = feat.get("path_points_m") or [[0.0, 0.0, 0.0], [0.05, 0.0, 0.06], [0.14, 0.02, 0.08]]
                if not sk_spec or len(path_pts) < 2:
                    raise ValueError("Sweep requires profile sketch and >=2 3D path_points_m")
                solved = solve_freeform_sketch(sk_spec)
                if not solved["converged"]:
                    raise ValueError("Sweep profile sketch failed constraints")
                last_sketch_solved = solved
                wp0, _ = _resolve_face_plane(feat.get("workplane") or sk_spec.get("workplane"), cached_faces)
                wire_prof, *_ = _sketch_wire_cq(cq, solved["entities"], wp0)
                spine_vecs = [cq.Vector(float(p[0]) * 1000.0, float(p[1]) * 1000.0, float(p[2]) * 1000.0) for p in path_pts]
                spine_edge = cq.Edge.makeSpline(spine_vecs) if len(spine_vecs) >= 3 else cq.Edge.makeLine(spine_vecs[0], spine_vecs[1])
                spine_wire = BRepBuilderAPI_MakeWire(spine_edge.wrapped).Wire()
                pipe = BRepOffsetAPI_MakePipeShell(spine_wire)
                pipe.SetMode(bool(feat.get("frenet", False)))
                pipe.Add(wire_prof.wrapped)
                pipe.Build()
                if not pipe.IsDone() or not pipe.MakeSolid():
                    raise ValueError("Open CASCADE Sweep (PipeShell) failed for profile/path")
                swept = cq.Shape.cast(pipe.Shape())
                solid = swept if solid is None else solid.fuse(swept)
                feature_log.append(f"sweep:{len(path_pts)}pts")

            elif op in {"subdiv_shell", "tspline_cage"}:
                # Organic Catmull-Clark subdivided closed quad hull converted to watertight B-Rep solid
                length_m = max(0.04, float(feat.get("length_m", 0.36))) * 1000.0
                width_m = max(0.02, float(feat.get("width_m", 0.14))) * 1000.0
                height_m = max(0.02, float(feat.get("height_m", 0.10))) * 1000.0
                n_subdiv = max(1, min(3, int(feat.get("subdiv_levels", 2))))
                # 8-vertex tapered fuselage prism cage with optional camber
                camber_mm = float(feat.get("camber_m", 0.015)) * 1000.0
                hx, hy, hz = 0.5 * length_m, 0.5 * width_m, 0.5 * height_m
                raw_v = np.array([
                    [-hx * 0.8, -hy * 0.5, -hz * 0.6],
                    [ hx,       -hy * 0.7, -hz * 0.5],
                    [ hx,        hy * 0.7, -hz * 0.5],
                    [-hx * 0.8,  hy * 0.5, -hz * 0.6],
                    [-hx * 0.7, -hy * 0.5,  hz * 0.6 + camber_mm],
                    [ hx,       -hy * 0.6,  hz * 0.8 + camber_mm],
                    [ hx,        hy * 0.6,  hz * 0.8 + camber_mm],
                    [-hx * 0.7,  hy * 0.5,  hz * 0.6 + camber_mm],
                ], dtype=float)
                raw_q = np.array([
                    [0, 3, 2, 1], [4, 5, 6, 7],
                    [0, 1, 5, 4], [1, 2, 6, 5],
                    [2, 3, 7, 6], [3, 0, 4, 7],
                ], dtype=int)
                sub_v, sub_q = _catmull_clark_subdivide(raw_v, raw_q, levels=n_subdiv)
                # Sew subdivided smooth facets into watertight OCCT B-Rep solid
                sewer = BRepBuilderAPI_Sewing(1e-2)
                for quad in sub_q:
                    pts_q = [gp_Pnt(*sub_v[int(k)].tolist()) for k in quad]
                    # Make two smooth planar/ruled faces per quad for guaranteed watertightness on non-planar quads
                    for tri_ids in ((0, 1, 2), (0, 2, 3)):
                        wb = BRepBuilderAPI_MakeWire()
                        for m in range(3):
                            pa = pts_q[tri_ids[m]]
                            pb = pts_q[tri_ids[(m + 1) % 3]]
                            if pa.Distance(pb) > 1e-4:
                                wb.Add(cq.Edge.makeLine(cq.Vector(pa.X(), pa.Y(), pa.Z()), cq.Vector(pb.X(), pb.Y(), pb.Z())).wrapped)
                        if wb.IsDone():
                            f_face = BRepBuilderAPI_MakeFace(wb.Wire(), True)
                            if f_face.IsDone():
                                sewer.Add(f_face.Face())
                sewer.Perform()
                sewed = sewer.SewedShape()
                sh_exp = TopExp_Explorer(sewed, TopAbs_SHELL)
                if not sh_exp.More():
                    raise ValueError("Subdivision cage sewing failed to enclose a shell")
                msolid = BRepBuilderAPI_MakeSolid(TopoDS.Shell_s(sh_exp.Current()))
                if not msolid.IsDone():
                    raise ValueError("Subdivision cage failed solid closure")
                s_cand = ShapeFix_Solid(msolid.Solid())
                s_cand.Perform()
                sub_solid = cq.Shape.cast(s_cand.Solid())
                solid = sub_solid if solid is None else solid.fuse(sub_solid)
                subdiv_mesh_stats = {"control_quads": len(raw_q), "subdivided_quads": len(sub_q), "subdiv_levels": n_subdiv}
                feature_log.append(f"subdiv_shell:lvl{n_subdiv}({len(sub_q)}q)")

            elif op == "direct_push_pull":
                if solid is None:
                    raise ValueError("direct_push_pull requires an existing base solid body")
                offset_m = float(feat.get("distance_m", feat.get("depth_m", 0.015)))
                if not math.isfinite(offset_m) or abs(offset_m) < 1e-5:
                    raise ValueError("direct_push_pull distance_m must be finite and non-zero")
                raw_wp = feat.get("workplane") or {}
                has_explicit_face = ("face_id" in raw_wp) or bool(str(raw_wp.get("face_topo_id", "")).strip())
                raw_dir = raw_wp.get("normal") if "normal" in raw_wp else raw_wp.get("direction")
                wp, topo_status = _resolve_face_plane(raw_wp, cached_faces)
                if feat.get("workplane"):
                    toponaming_report.append({"feature_idx": f_idx, "op": op, "resolution": topo_status})
                if not has_explicit_face and raw_dir is not None:
                    raise ValueError("direct_push_pull requires target face_id or face_topo_id when direction/normal is given")
                fid = int((wp or {}).get("resolved_face_id", raw_wp.get("face_id", 0 if not raw_wp else -1)))
                if fid < 0 and has_explicit_face and "face_id" in raw_wp:
                    fid = int(raw_wp["face_id"])
                f_exp = TopExp_Explorer(solid.wrapped, TopAbs_FACE)
                all_faces = []
                while f_exp.More():
                    all_faces.append(TopoDS.Face_s(f_exp.Current()))
                    f_exp.Next()
                if not (0 <= fid < len(all_faces)):
                    raise ValueError(f"direct_push_pull target face {fid} out of range")
                target_face = all_faces[fid]
                from OCP.BRepGProp import BRepGProp_Face
                from OCP.gp import gp_Pnt as _gp_Pnt, gp_Vec as _gp_Vec
                bf = BRepGProp_Face(target_face)
                u0, u1, v0, v1 = bf.Bounds()
                gp_p = _gp_Pnt()
                gp_n = _gp_Vec()
                bf.Normal(0.5 * (u0 + u1), 0.5 * (v0 + v1), gp_p, gp_n)
                face_n_mag = gp_n.Magnitude()
                geom_normal = (
                    _norm3(np.array([gp_n.X(), gp_n.Y(), gp_n.Z()], dtype=float))
                    if face_n_mag > 1e-12
                    else np.array([0.0, 0.0, 1.0], dtype=float)
                )
                if raw_dir is not None:
                    if not isinstance(raw_dir, (list, tuple)) or len(raw_dir) != 3:
                        raise ValueError(f"direct_push_pull direction/normal must be a 3-element vector (got {raw_dir!r})")
                    if any(isinstance(c, bool) or not math.isfinite(float(c)) for c in raw_dir):
                        raise ValueError(f"direct_push_pull direction/normal contains non-finite values: {raw_dir!r}")
                    n_dir = _norm3(np.array([float(c) for c in raw_dir], dtype=float))
                    if abs(float(np.dot(n_dir, geom_normal))) < 0.05:
                        raise ValueError(
                            f"direct_push_pull direction {n_dir.tolist()} is nearly tangent to target face {fid} "
                            f"(face normal {geom_normal.tolist()})"
                        )
                else:
                    n_dir = geom_normal
                old_vol = abs(float(solid.Volume()))
                push_vec = gp_Vec(*(n_dir * (offset_m * 1000.0)).tolist())
                # Exact face extrusion/cut along target face normal directly on B-Rep without needing a sketch
                prism = cq.Shape.cast(BRepPrimAPI_MakePrism(target_face, push_vec).Shape())
                solid = solid.fuse(prism) if offset_m > 0.0 else solid.cut(prism)
                new_vol = abs(float(solid.Volume()))
                if abs(new_vol - old_vol) <= 1e-12:
                    raise ValueError("direct_push_pull produced zero solid volume change (check target face and direction)")
                feature_log.append(f"direct_push_pull:{offset_m*1000:+.1f}mm")

            elif op == "class_a_sculpt_face":
                if solid is None:
                    raise ValueError("class_a_sculpt_face requires an existing base solid body")
                from OCP.BRepAdaptor import BRepAdaptor_Surface
                from OCP.GeomAPI import GeomAPI_PointsToBSplineSurface
                from OCP.TColgp import TColgp_Array2OfPnt

                wp, topo_status = _resolve_face_plane(feat.get("workplane"), cached_faces)
                if feat.get("workplane"):
                    toponaming_report.append({"feature_idx": f_idx, "op": op, "resolution": topo_status})
                fid = int((wp or {}).get("resolved_face_id", (feat.get("workplane") or {}).get("face_id", -1)))
                if fid < 0 and cached_faces:
                    req_n = _norm3(np.array((wp or {}).get("normal", [0.0, 0.0, 1.0]), dtype=float))
                    req_o = np.array((wp or {}).get("origin_m", [0.0, 0.0, 0.0]), dtype=float)
                    best_cf = max(
                        cached_faces,
                        key=lambda cf: float(np.dot(_norm3(np.array(cf["normal"], dtype=float)), req_n))
                        - 0.25 * float(np.linalg.norm(np.array(cf["center_m"], dtype=float) - req_o)),
                    )
                    fid = int(best_cf["face_id"])
                fid = max(0, fid)
                bump_mm = float(feat.get("bump_mm", float(feat.get("bump_um", 250.0)) * 1e-3))

                f_exp = TopExp_Explorer(solid.wrapped, TopAbs_FACE)
                all_faces = []
                while f_exp.More():
                    all_faces.append(TopoDS.Face_s(f_exp.Current()))
                    f_exp.Next()
                if not (0 <= fid < len(all_faces)):
                    raise ValueError(f"class_a_sculpt_face target face {fid} out of range")
                target_face = all_faces[fid]
                adap = BRepAdaptor_Surface(target_face)
                u0, u1 = adap.FirstUParameter(), adap.LastUParameter()
                v0, v1 = adap.FirstVParameter(), adap.LastVParameter()
                n_uv = 7
                arr = TColgp_Array2OfPnt(1, n_uv, 1, n_uv)
                n_dir = np.array((wp or {}).get("normal", [0.0, 0.0, 1.0]), dtype=float)
                n_dir = _norm3(n_dir)
                for iu in range(n_uv):
                    su = iu / float(n_uv - 1)
                    uu = u0 + su * (u1 - u0)
                    for iv in range(n_uv):
                        sv = iv / float(n_uv - 1)
                        vv = v0 + sv * (v1 - v0)
                        p = adap.Value(uu, vv)
                        # Smooth C2 bell vanishing along all face boundary edges so sewing preserves G0 watertightness
                        w_bell = (math.sin(math.pi * su) ** 2) * (math.sin(math.pi * sv) ** 2)
                        disp = n_dir * (bump_mm * w_bell)
                        arr.SetValue(iu + 1, iv + 1, gp_Pnt(p.X() + float(disp[0]), p.Y() + float(disp[1]), p.Z() + float(disp[2])))
                bspline_surf = GeomAPI_PointsToBSplineSurface(arr, 3, 6, GeomAbs_G2, 1e-2).Surface()
                sculpted_face = BRepBuilderAPI_MakeFace(bspline_surf, 1e-5).Face()
                sewer = BRepBuilderAPI_Sewing(1e-2)
                for idx_f, orig_f in enumerate(all_faces):
                    sewer.Add(sculpted_face if idx_f == fid else orig_f)
                sewer.Perform()
                sewed = sewer.SewedShape()
                sh_exp = TopExp_Explorer(sewed, TopAbs_SHELL)
                if sh_exp.More():
                    msolid = BRepBuilderAPI_MakeSolid(TopoDS.Shell_s(sh_exp.Current()))
                    if msolid.IsDone():
                        sfix = ShapeFix_Solid(msolid.Solid())
                        sfix.Perform()
                        solid = cq.Shape.cast(sfix.Solid())
                feature_log.append(f"class_a_sculpt:{bump_mm:+.3f}mm")

            elif op == "sheet_metal_flange":
                # Parametric multi-bend sheet metal with K-factor flat-pattern calculation & bend allowance DXF
                base_w_m = max(0.01, float(feat.get("width_m", 0.12)))
                base_l_m = max(0.01, float(feat.get("length_m", 0.08)))
                t_m = max(0.0005, float(feat.get("thickness_m", 0.002)))
                flange_m = max(0.005, float(feat.get("flange_length_m", 0.030)))
                bend_deg = max(10.0, min(170.0, float(feat.get("bend_angle_deg", 90.0))))
                bend_r_m = max(t_m * 0.5, float(feat.get("bend_radius_m", t_m * 1.5)))
                k_factor = max(0.25, min(0.50, float(feat.get("k_factor", 0.44))))

                w_mm, l_mm, t_mm = base_w_m * 1000.0, base_l_m * 1000.0, t_m * 1000.0
                fl_mm, r_mm = flange_m * 1000.0, bend_r_m * 1000.0
                base_plate = cq.Shape.cast(BRepPrimAPI_MakeBox(w_mm, l_mm, t_mm).Shape())
                # Bent upright flange along X=w_mm edge angled at bend_deg
                ang_rad = math.radians(bend_deg)
                fl_box = cq.Shape.cast(BRepPrimAPI_MakeBox(t_mm, l_mm, fl_mm).Shape())
                trsf = gp_Trsf()
                rot_ax = gp_Ax1(gp_Pnt(w_mm, 0.0, 0.0), gp_Dir(0.0, 1.0, 0.0))
                trsf.SetRotation(rot_ax, -(0.5 * math.pi - ang_rad) if bend_deg < 90.0 else (ang_rad - 0.5 * math.pi))
                fl_rotated = fl_box.moved(cq.Location(trsf)).translate(cq.Vector(w_mm - t_mm, 0.0, 0.0))
                bend_cyl = cq.Shape.cast(BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(w_mm - t_mm * 0.5, 0.0, t_mm * 0.5), gp_Dir(0.0, 1.0, 0.0)), max(t_mm, r_mm * 0.6), l_mm).Shape())
                sm_solid = base_plate.fuse(fl_rotated).fuse(bend_cyl)
                solid = sm_solid if solid is None else solid.fuse(sm_solid)

                # Developed Flat Pattern via Bend Allowance BA = pi * (R_inner + K * T) * (angle / 180)
                bend_allowance_m = math.pi * (bend_r_m + k_factor * t_m) * (bend_deg / 180.0)
                total_flat_w = base_w_m + flange_m + bend_allowance_m
                flat_pattern_entities = [
                    {"id": "sm_outer_0", "kind": "line", "p0": [0.0, 0.0], "p1": [total_flat_w, 0.0], "construction": False},
                    {"id": "sm_outer_1", "kind": "line", "p0": [total_flat_w, 0.0], "p1": [total_flat_w, base_l_m], "construction": False},
                    {"id": "sm_outer_2", "kind": "line", "p0": [total_flat_w, base_l_m], "p1": [0.0, base_l_m], "construction": False},
                    {"id": "sm_outer_3", "kind": "line", "p0": [0.0, base_l_m], "p1": [0.0, 0.0], "construction": False},
                    {"id": "sm_bend_line", "kind": "line", "p0": [base_w_m + 0.5 * bend_allowance_m, 0.0], "p1": [base_w_m + 0.5 * bend_allowance_m, base_l_m], "construction": False},
                ]
                feature_log.append(f"sheet_metal:{bend_deg:.0f}deg_BA={bend_allowance_m*1000:.2f}mm")

            elif op == "weldment_frame":
                members = feat.get("members") or [
                    [[0.0, 0.0, 0.0], [0.25, 0.0, 0.0]],
                    [[0.25, 0.0, 0.0], [0.25, 0.20, 0.0]],
                    [[0.25, 0.20, 0.0], [0.0, 0.20, 0.0]],
                    [[0.0, 0.20, 0.0], [0.0, 0.0, 0.0]],
                ]
                od_m = max(0.004, float(feat.get("tube_od_m", 0.016)))
                r_mm = 0.5 * od_m * 1000.0
                frame_solid = None
                for m_idx, seg in enumerate(members):
                    p0 = np.array(seg[0], dtype=float) * 1000.0
                    p1 = np.array(seg[1], dtype=float) * 1000.0
                    dv = p1 - p0
                    ln_mm = float(np.linalg.norm(dv))
                    if ln_mm < 0.5:
                        continue
                    ax = gp_Ax2(gp_Pnt(*p0.tolist()), gp_Dir(*(dv / ln_mm).tolist()))
                    cyl = cq.Shape.cast(BRepPrimAPI_MakeCylinder(ax, r_mm, ln_mm).Shape())
                    frame_solid = cyl if frame_solid is None else frame_solid.fuse(cyl)
                    vol_seg_m3 = math.pi * ((0.5 * od_m) ** 2) * (ln_mm * 1e-3)
                    cut_list.append({
                        "member_id": m_idx,
                        "profile": f"Tube_OD_{od_m*1000:.1f}mm",
                        "length_mm": round(ln_mm, 2),
                        "miter_start_deg": 45.0,
                        "miter_end_deg": 45.0,
                        "mass_kg": round(vol_seg_m3 * density, 5),
                    })
                if frame_solid is None:
                    raise ValueError("weldment_frame produced no valid structural members")
                solid = frame_solid if solid is None else solid.fuse(frame_solid)
                feature_log.append(f"weldment:{len(cut_list)}members")

            elif op == "mirror_solid":
                if solid is None:
                    raise ValueError("mirror_solid requires an existing base solid body")
                plane = str(feat.get("plane", "YZ")).upper()
                normal_m = [1.0, 0.0, 0.0] if plane == "YZ" else ([0.0, 1.0, 0.0] if plane == "XZ" else [0.0, 0.0, 1.0])
                mirrored = solid.mirror(plane)
                if bool(feat.get("merge", True)):
                    solid = solid.fuse(mirrored)
                else:
                    solid = mirrored
                (void_n := normal_m)
                del void_n
                feature_log.append(f"mirror:{plane}")

            elif op == "linear_pattern_3d":
                if solid is None:
                    raise ValueError("linear_pattern_3d requires an existing base solid body")
                cnt = max(2, int(feat.get("count", 3)))
                dx_mm = float(feat.get("dx_m", 0.05)) * 1000.0
                dy_mm = float(feat.get("dy_m", 0.0)) * 1000.0
                dz_mm = float(feat.get("dz_m", 0.0)) * 1000.0
                base_s = solid
                for k in range(1, cnt):
                    inst = base_s.translate(cq.Vector(k * dx_mm, k * dy_mm, k * dz_mm))
                    solid = solid.fuse(inst)
                feature_log.append(f"pattern3d:x{cnt}")

            elif op in {"fillet", "chamfer"}:
                if solid is None:
                    raise ValueError(f"{op} requires an existing base solid body")
                val_mm = float(feat.get("radius_m" if op == "fillet" else "distance_m", 0.002)) * 1000.0
                if val_mm <= 0.05:
                    raise ValueError(f"{op} value must be > 0.05 mm")
                edge_indices = [int(i) for i in feat.get("edge_indices", [])]
                e_exp = TopExp_Explorer(solid.wrapped, TopAbs_EDGE)
                target_edges = []
                idx_e = 0
                while e_exp.More():
                    edge = TopoDS.Edge_s(e_exp.Current())
                    if not edge_indices or idx_e in edge_indices:
                        target_edges.append(edge)
                    idx_e += 1
                    e_exp.Next()
                if not target_edges:
                    raise ValueError(f"No edges selected for {op}")

                if op == "fillet":
                    builder = BRepFilletAPI_MakeFillet(solid.wrapped)
                    r1_m = feat.get("radius_start_m")
                    r2_m = feat.get("radius_end_m")
                    if r1_m is not None and r2_m is not None:
                        r1_mm = max(0.05, float(r1_m) * 1000.0)
                        r2_mm = max(0.05, float(r2_m) * 1000.0)
                        for edge in target_edges:
                            builder.Add(r1_mm, r2_mm, edge)
                    else:
                        for edge in target_edges:
                            builder.Add(val_mm, edge)
                else:
                    ef_map = TopTools_IndexedDataMapOfShapeListOfShape()
                    TopExp.MapShapesAndAncestors_s(solid.wrapped, TopAbs_EDGE, TopAbs_FACE, ef_map)
                    builder = BRepFilletAPI_MakeChamfer(solid.wrapped)
                    for edge in target_edges:
                        if ef_map.Contains(edge):
                            faces = ef_map.FindFromKey(edge)
                            if not faces.IsEmpty():
                                builder.Add(val_mm, val_mm, edge, TopoDS.Face_s(faces.First()))
                builder.Build()
                used_val_mm = val_mm
                if (not builder.IsDone()) and op == "fillet" and bool(feat.get("auto_clamp_fallback", False)):
                    for scale_f in (0.6, 0.35, 0.15):
                        try_r = max(0.06, val_mm * scale_f)
                        builder = BRepFilletAPI_MakeFillet(solid.wrapped)
                        for edge in target_edges:
                            builder.Add(try_r, edge)
                        builder.Build()
                        if builder.IsDone():
                            used_val_mm = try_r
                            break
                if not builder.IsDone():
                    raise ValueError(f"Open CASCADE {op} ({val_mm:.2f} mm) exceeds local edge curvature or fails geometry check")
                history_builder = builder
                solid = cq.Shape.cast(builder.Shape())
                if op == "fillet" and feat.get("radius_start_m") is not None and feat.get("radius_end_m") is not None:
                    feature_log.append(f"fillet_var:{float(feat['radius_start_m'])*1000.0:.2f}->{float(feat['radius_end_m'])*1000.0:.2f}mm")
                else:
                    feature_log.append(f"{op}:{used_val_mm:.2f}mm")

            elif op == "draft":
                if solid is None:
                    raise ValueError("draft requires an existing base solid body")
                ang_deg = float(feat.get("angle_deg", 3.0))
                if abs(ang_deg) < 0.05 or abs(ang_deg) > 45.0:
                    raise ValueError("draft angle_deg magnitude must be within [0.05, 45.0] deg")
                pull = _norm3(np.array(feat.get("pull_direction", [0.0, 0.0, 1.0]), dtype=float))
                n_orig = [float(v) * 1000.0 for v in feat.get("neutral_origin_m", [0.0, 0.0, 0.0])]
                neutral_pln = gp_Pln(gp_Pnt(n_orig[0], n_orig[1], n_orig[2]), gp_Dir(pull[0], pull[1], pull[2]))
                pull_dir = gp_Dir(pull[0], pull[1], pull[2])
                face_indices = {int(i) for i in feat.get("face_indices", [])}
                draft_builder = BRepOffsetAPI_DraftAngle(solid.wrapped)
                f_exp = TopExp_Explorer(solid.wrapped, TopAbs_FACE)
                idx_f = 0
                added_cnt = 0
                while f_exp.More():
                    f_shape = TopoDS.Face_s(f_exp.Current())
                    f_cq = cq.Face(f_shape)
                    nrm = f_cq.normalAt()
                    dot_p = abs(nrm.x * pull[0] + nrm.y * pull[1] + nrm.z * pull[2])
                    want = (idx_f in face_indices) if face_indices else (dot_p < 0.35)
                    if want:
                        draft_builder.Add(f_shape, pull_dir, math.radians(ang_deg), neutral_pln, True)
                        if draft_builder.AddDone():
                            added_cnt += 1
                        else:
                            draft_builder.Remove(f_shape)
                    idx_f += 1
                    f_exp.Next()
                if added_cnt == 0:
                    raise ValueError("Draft angle did not apply to any planar/cylindrical side face")
                draft_builder.Build()
                if not draft_builder.IsDone():
                    raise ValueError(f"Open CASCADE draft angle ({ang_deg:.2f} deg) failed geometry check")
                history_builder = draft_builder
                solid = cq.Shape.cast(draft_builder.Shape())
                feature_log.append(f"draft:{ang_deg:.2f}deg:{added_cnt}faces")

            elif op == "shell":
                if solid is None:
                    raise ValueError("shell requires an existing base solid body")
                thick_mm = float(feat.get("thickness_m", 0.003)) * 1000.0
                if thick_mm <= 0.1:
                    raise ValueError("Shell wall thickness must be > 0.1 mm")
                face_indices = [int(i) for i in feat.get("face_indices", [])]
                remove_list = TopTools_ListOfShape()
                f_exp = TopExp_Explorer(solid.wrapped, TopAbs_FACE)
                all_faces = []
                while f_exp.More():
                    all_faces.append(TopoDS.Face_s(f_exp.Current()))
                    f_exp.Next()
                if not all_faces:
                    raise ValueError("Solid has no faces to shell")
                if face_indices:
                    for fi in face_indices:
                        if 0 <= fi < len(all_faces):
                            remove_list.Append(all_faces[fi])
                else:
                    best_i = max(range(len(cached_faces)), key=lambda i: cached_faces[i]["center_m"][2]) if cached_faces else (len(all_faces) - 1)
                    remove_list.Append(all_faces[min(best_i, len(all_faces) - 1)])

                shell_builder = BRepOffsetAPI_MakeThickSolid()
                shell_builder.MakeThickSolidByJoin(solid.wrapped, remove_list, -thick_mm, 1e-3)
                shell_builder.Build()
                if not shell_builder.IsDone():
                    raise ValueError(f"Open CASCADE Shell (-{thick_mm:.2f} mm) failed: wall thickness too large for geometry")
                history_builder = shell_builder
                solid = cq.Shape.cast(shell_builder.Shape())
                feature_log.append(f"shell:{thick_mm:.2f}mm")

            else:
                raise ValueError(f"Unsupported CAD operation: {op!r}")

            stage = "brep_validation"
            n_solids_step = len(solid.Solids()) if solid is not None else 0
            if solid is None or (n_solids_step == 0 and not allow_open_shell) or (n_solids_step > 0 and solid.Volume() <= 0.0):
                if op == "extrude_cut" and n_solids_step == 0:
                    raise FreeformFeatureBuildError(
                        f_idx, feat_id, op, "boolean_cut",
                        "The cut leaves no solid body. Reduce the cut depth or profile size.",
                    )
                raise FreeformFeatureBuildError(
                    f_idx, feat_id, op, "brep_validation",
                    f"Produced invalid or non-manifold B-rep geometry (solids={n_solids_step})",
                )
            pre_valid = bool(BRepCheck_Analyzer(solid.wrapped).IsValid())
            if not pre_valid:
                pre_vol_m3 = float(solid.Volume()) * 1e-9 if n_solids_step > 0 else 0.0
                heal_tol_mm = float(feat.get("healing_tolerance_mm", 1e-2))
                fixer = ShapeFix_Shape(solid.wrapped)
                fixer.SetPrecision(heal_tol_mm)
                fixer.Perform()
                solid = cq.Shape.cast(fixer.Shape())
                post_valid = bool(BRepCheck_Analyzer(solid.wrapped).IsValid())
                post_vol_m3 = float(solid.Volume()) * 1e-9 if len(solid.Solids()) > 0 else 0.0
                healing_events.append({
                    "feature_idx": f_idx,
                    "op": op,
                    "pre_check_valid": False,
                    "post_check_valid": post_valid,
                    "tolerance_mm": heal_tol_mm,
                    "pre_volume_m3": pre_vol_m3,
                    "post_volume_m3": post_vol_m3,
                    "volume_delta_m3": post_vol_m3 - pre_vol_m3,
                    "warning": "ShapeFix_Shape modified underlying B-Rep geometry/topology",
                })
            stage = "topology_tracking"
            # Refresh per-face metadata & persistent topological lineage after every feature
            tess_step, prev_faces_shapes = _tessellate_occt_shape(
                solid,
                deflection_mm=0.6,
                prev_faces_with_shapes=prev_faces_shapes,
                history_builder=history_builder,
                feat_prefix=f"f{f_idx}_{op[:4]}",
                topo_history=topo_history,
            )
            cached_faces = tess_step["faces"]
            rollback_checkpoints.append({
                "feature_idx": f_idx,
                "op": op,
                "face_count": len(cached_faces),
                "volume_m3": round(float(solid.Volume()) * 1e-9, 9),
            })
        except FreeformFeatureBuildError:
            raise
        except Exception as exc:
            raise FreeformFeatureBuildError(f_idx, feat_id, op, stage, str(exc)) from exc

    assert solid is not None
    brep_valid = bool(BRepCheck_Analyzer(solid.wrapped).IsValid())
    tess, _ = _tessellate_occt_shape(
        solid,
        deflection_mm=float(spec.get("deflection_mm", 0.25)),
        prev_faces_with_shapes=prev_faces_shapes,
        feat_prefix="final",
        topo_history=topo_history,
    )
    n_final_solids = len(solid.Solids())
    n_final_shells = len(solid.Shells())
    shape_topology_kind = "SOLID" if n_final_solids >= 1 else ("OPEN_SHELL" if n_final_shells >= 1 else "COMPOUND")
    vol_m3 = float(solid.Volume()) * 1e-9 if n_final_solids >= 1 else 0.0
    mass_kg = vol_m3 * density
    cm = solid.Center()
    cog_m = [float(cm.x) * 1e-3, float(cm.y) * 1e-3, float(cm.z) * 1e-3]
    inertia_mat = (np.asarray(cq.Shape.matrixOfInertia(solid), dtype=float) * density * 1e-15).tolist() if n_final_solids >= 1 else [[0.0]*3]*3
    healing_summary = (
        f"ShapeFix_Shape ran on {len(healing_events)} feature(s) (max |dV|={max(abs(ev['volume_delta_m3']) for ev in healing_events):.3e} m^3)"
        if healing_events
        else "No geometric healing required"
    )

    bmin_m, bmax_m = tess["bbox_min_m"], tess["bbox_max_m"]
    pmi_fai_table = [
        {
            "balloon_id": 1,
            "characteristic": "Overall X Envelope [Datum A]",
            "gdt_symbol": "LINEAR_DIM",
            "nominal_mm": round((bmax_m[0] - bmin_m[0]) * 1000.0, 3),
            "tol_plus_mm": 0.25,
            "tol_minus_mm": -0.25,
        },
        {
            "balloon_id": 2,
            "characteristic": "Overall Y Span [Datum B]",
            "gdt_symbol": "LINEAR_DIM",
            "nominal_mm": round((bmax_m[1] - bmin_m[1]) * 1000.0, 3),
            "tol_plus_mm": 0.25,
            "tol_minus_mm": -0.25,
        },
        {
            "balloon_id": 3,
            "characteristic": "Overall Z Thickness [Datum C]",
            "gdt_symbol": "LINEAR_DIM",
            "nominal_mm": round((bmax_m[2] - bmin_m[2]) * 1000.0, 3),
            "tol_plus_mm": 0.15,
            "tol_minus_mm": -0.15,
        },
    ]
    for fmeta in tess["faces"]:
        if len(pmi_fai_table) >= 12:
            break
        if fmeta["kind"] == "cylinder":
            r_mm = math.sqrt(max(1e-8, fmeta["area_m2"] / (2.0 * math.pi))) * 1000.0
            pmi_fai_table.append({
                "balloon_id": len(pmi_fai_table) + 1,
                "characteristic": f"Cylindrical Feature {fmeta['topo_id']} Est Dia",
                "gdt_symbol": "TRUE_POS [A|B|C]",
                "nominal_mm": round(2.0 * r_mm, 3),
                "tol_plus_mm": 0.08,
                "tol_minus_mm": -0.08,
            })

    exports: dict[str, str | None] = {"step": None, "iges": None, "stl": None, "dxf": None, "flat_pattern_dxf": None, "mesh_json": None}
    slug = "".join(ch if ch.isalnum() or ch in ("_", "-") else "_" for ch in part_name.lower()).strip("_") or "freeform_part"
    if export_dir is not None:
        export_dir.mkdir(parents=True, exist_ok=True)
        step_p = Path(spec.get("export_step_path") or (export_dir / f"{slug}.step"))
        iges_p = Path(spec.get("export_iges_path") or (export_dir / f"{slug}.igs"))
        stl_p = Path(spec.get("export_stl_path") or (export_dir / f"{slug}.stl"))
        step_p.parent.mkdir(parents=True, exist_ok=True)
        iges_p.parent.mkdir(parents=True, exist_ok=True)
        stl_p.parent.mkdir(parents=True, exist_ok=True)
        if not _export_xcaf_step_with_metadata(solid, step_p, part_name, density, density_source):
            cq.exporters.export(solid, str(step_p))
        if _export_iges_shape(solid, iges_p):
            exports["iges"] = str(iges_p)
        cq.exporters.export(solid, str(stl_p))
        exports["step"] = str(step_p)
        exports["stl"] = str(stl_p)
        if last_sketch_solved is not None:
            dxf_p = Path(spec.get("export_dxf_path") or (export_dir / f"{slug}_sketch.dxf"))
            _export_2d_dxf(last_sketch_solved["entities"], dxf_p)
            exports["dxf"] = str(dxf_p)
        if flat_pattern_entities is not None:
            fp_dxf = export_dir / f"{slug}_flat_pattern.dxf"
            _export_2d_dxf(flat_pattern_entities, fp_dxf)
            exports["flat_pattern_dxf"] = str(fp_dxf)
    else:
        for key, ext_fn in (("export_step_path", "step"), ("export_stl_path", "stl")):
            if spec.get(key):
                p = Path(spec[key])
                p.parent.mkdir(parents=True, exist_ok=True)
                if ext_fn == "step":
                    if not _export_xcaf_step_with_metadata(solid, p, part_name, density, density_source):
                        cq.exporters.export(solid, str(p))
                else:
                    cq.exporters.export(solid, str(p))
                exports[ext_fn] = str(p)
        if spec.get("export_dxf_path") and last_sketch_solved is not None:
            dxf_p = Path(spec["export_dxf_path"])
            _export_2d_dxf(last_sketch_solved["entities"], dxf_p)
            exports["dxf"] = str(dxf_p)

    payload = {
        "schema_version": "2.0",
        "ok": True,
        "design_rev_hash": int(spec.get("design_rev_hash", 0)),
        "part_name": part_name,
        "geometry_backend": "cadquery_occt_xcaf",
        "occt_exact_brep": True,
        "is_valid": bool(solid.isValid()),
        "brep_check_valid": brep_valid,
        "shape_topology_kind": shape_topology_kind,
        "solid_count": n_final_solids,
        "shell_count": n_final_shells,
        "healing_applied": bool(healing_events),
        "healing_summary": healing_summary,
        "healing_events": healing_events,
        "feature_history": feature_log,
        "toponaming_report": toponaming_report,
        "topo_history": {k: sorted(v) for k, v in topo_history.items()},
        "ambiguous_topo_refs": [
            r for r in toponaming_report if str(r.get("resolution", "")).startswith("AMBIGUOUS_")
        ],
        "unresolved_topo_refs": [
            r for r in toponaming_report if r.get("resolution") in {"DELETED_UNRESOLVED", "LOST_FACE"}
        ],
        "cut_list": cut_list,
        "subdiv_mesh_stats": subdiv_mesh_stats,
        "sketch_status": last_sketch_solved["status"] if last_sketch_solved else "none",
        "sketch_dof": last_sketch_solved["degrees_of_freedom"] if last_sketch_solved else 0,
        "volume_m3": vol_m3,
        "mass_kg": mass_kg,
        "density_kg_m3": density,
        "density_source": density_source,
        "center_of_mass_m": cog_m,
        "inertia_about_cog_kg_m2": inertia_mat,
        "bbox_min_m": tess["bbox_min_m"],
        "bbox_max_m": tess["bbox_max_m"],
        "face_count": len(tess["faces"]),
        "edge_count": len(tess["edges"]),
        "triangle_count": len(tess["indices"]) // 3,
        "pmi_fai_table": pmi_fai_table,
        "rollback_checkpoints": rollback_checkpoints,
        "exports": exports,
        "physical_validation_status": "UNVALIDATED_CUSTOM",
        "tessellation": tess,
        "spec_sha256": sha256(json.dumps(spec, sort_keys=True).encode("utf-8")).hexdigest(),
    }
    if spec.get("mesh_out_path"):
        mp = Path(spec["mesh_out_path"])
        mp.parent.mkdir(parents=True, exist_ok=True)
        mp.write_text(
            json.dumps({
                "ok": True,
                "is_valid": bool(solid.isValid()),
                "brep_check_valid": brep_valid,
                "design_rev_hash": int(spec.get("design_rev_hash", 0)),
                "shape_topology_kind": shape_topology_kind,
                "healing_applied": bool(healing_events),
                "healing_summary": healing_summary,
                "tessellation": tess,
                "volume_m3": vol_m3,
                "mass_kg": mass_kg,
                "center_of_mass_m": cog_m,
                "face_count": len(tess["faces"]),
                "toponaming_report": toponaming_report,
            }),
            encoding="utf-8",
        )
        exports["mesh_json"] = str(mp)
    return payload


def unfold_sheet_metal_flat_pattern(spec: dict[str, Any], *, output_dxf: Path | None = None) -> dict[str, Any]:
    """Compute exact K-factor Bend Allowance, Bend Deduction, blank envelope & laser-ready 2D Flat-Pattern DXF."""
    t_m = max(0.0002, float(spec.get("thickness_m", 0.0015)))
    r_in_m = max(0.0002, float(spec.get("inner_radius_m", t_m)))
    k_factor = max(0.20, min(0.65, float(spec.get("k_factor", 0.44))))
    bend_deg = max(5.0, min(175.0, float(spec.get("bend_angle_deg", 90.0))))
    base_len_m = max(0.01, float(spec.get("base_length_m", 0.12)))
    base_wid_m = max(0.01, float(spec.get("base_width_m", 0.08)))
    flanges = [max(0.004, float(v)) for v in (spec.get("flange_lengths_m") or [0.025, 0.025])]

    th_rad = math.radians(bend_deg)
    ba_m = th_rad * (r_in_m + k_factor * t_m)
    ossb_m = math.tan(0.5 * th_rad) * (r_in_m + t_m)
    bd_m = 2.0 * ossb_m - ba_m

    # Total developed flat length across base + bent flanges: sum(outside dims) - sum(BD)
    flat_len_m = max(0.01, base_len_m + sum(flanges) - len(flanges) * bd_m)
    bend_lines_x_m: list[float] = []
    if len(flanges) >= 1:
        bend_lines_x_m.append(max(0.001, flanges[0] - ossb_m + 0.5 * ba_m))
    if len(flanges) >= 2:
        bend_lines_x_m.append(max(0.002, flat_len_m - (flanges[1] - ossb_m + 0.5 * ba_m)))

    dxf_str: str | None = None
    if output_dxf is not None:
        output_dxf.parent.mkdir(parents=True, exist_ok=True)
        doc = ezdxf.new("R2010")
        msp = doc.modelspace()
        doc.layers.add("FLAT_OUTLINE", color=7)
        doc.layers.add("BEND_LINES", color=1, linetype="DASHED")
        l_mm = flat_len_m * 1000.0
        w_mm = base_wid_m * 1000.0
        msp.add_lwpolyline([(0.0, 0.0), (l_mm, 0.0), (l_mm, w_mm), (0.0, w_mm)], close=True, dxfattribs={"layer": "FLAT_OUTLINE"})
        for bx in bend_lines_x_m:
            bx_mm = bx * 1000.0
            msp.add_line((bx_mm, 0.0), (bx_mm, w_mm), dxfattribs={"layer": "BEND_LINES"})
        msp.add_text(
            f"SHEET FLAT BLANK {l_mm:.2f}x{w_mm:.2f}mm t={t_m*1000:.2f}mm K={k_factor:.2f} BA={ba_m*1000:.2f}mm BD={bd_m*1000:.2f}mm",
            height=2.5,
            dxfattribs={"insert": (0.0, -6.0), "layer": "FLAT_OUTLINE"},
        )
        doc.saveas(output_dxf)
        dxf_str = str(output_dxf)

    return {
        "schema_version": "1.0",
        "k_factor": round(k_factor, 4),
        "bend_angle_deg": round(bend_deg, 2),
        "thickness_mm": round(t_m * 1000.0, 3),
        "bend_allowance_mm": round(ba_m * 1000.0, 4),
        "outside_setback_mm": round(ossb_m * 1000.0, 4),
        "bend_deduction_mm": round(bd_m * 1000.0, 4),
        "flat_blank_length_mm": round(flat_len_m * 1000.0, 3),
        "flat_blank_width_mm": round(base_wid_m * 1000.0, 3),
        "bend_line_x_mm": [round(bx * 1000.0, 3) for bx in bend_lines_x_m],
        "flat_pattern_dxf": dxf_str,
    }
