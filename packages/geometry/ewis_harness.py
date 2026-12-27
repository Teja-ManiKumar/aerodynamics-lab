"""Preliminary EWIS routing and electrical screening, OCCT cable sweeps, and nailboard exports."""

from __future__ import annotations

import math
from pathlib import Path
from tempfile import NamedTemporaryFile
from typing import Any
from xml.sax.saxutils import escape

_ROUTE_CLEARANCE_M = 0.006

# AWG silicone copper database: (conductor R ohm/m @20C, mass g/m, base free-air ampacity A, insulated OD mm)
_AWG_TABLE: dict[int, tuple[float, float, float, float]] = {
    10: (0.0033, 55.0, 50.0, 4.9),
    12: (0.0053, 36.0, 35.0, 4.1),
    14: (0.0086, 23.0, 22.0, 3.4),
    16: (0.0137, 15.0, 14.0, 2.8),
    18: (0.0219, 9.6, 9.0, 2.3),
    20: (0.0348, 6.4, 6.0, 1.9),
    22: (0.0552, 4.2, 4.0, 1.6),
    24: (0.0880, 2.8, 2.5, 1.3),
    26: (0.1400, 1.9, 1.5, 1.1),
}


def _nearest_awg(awg: int) -> tuple[int, tuple[float, float, float, float]]:
    best = min(_AWG_TABLE.keys(), key=lambda k: abs(k - int(awg)))
    return best, _AWG_TABLE[best]


def _dist3(a: list[float], b: list[float]) -> float:
    return math.sqrt((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2)


def _point_m(value: Any, field: str) -> list[float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{field} must contain three finite coordinates in meters")
    point = [float(v) for v in value]
    if not all(math.isfinite(v) for v in point):
        raise ValueError(f"{field} must contain three finite coordinates in meters")
    return point


def _segment_hits_box(p0: list[float], p1: list[float], box: dict[str, Any], margin: float) -> bool:
    """Intersect the segment's closed parameter interval with all three box slabs."""
    enter, leave = 0.0, 1.0
    for a, b, c, extent in zip(p0, p1, box["center_m"], box["half_extents_m"], strict=True):
        delta = b - a
        lower, upper = c - extent - margin, c + extent + margin
        if delta == 0.0:
            if a < lower or a > upper:
                return False
            continue
        at_lower, at_upper = sorted(((lower - a) / delta, (upper - a) / delta))
        enter, leave = max(enter, at_lower), min(leave, at_upper)
        if enter > leave:
            return False
    return True


def _route_around_obstacles(
    pts: list[list[float]], keepouts: list[dict[str, Any]], margin: float
) -> tuple[list[list[float]], int]:
    """Try offset lanes and keep only detours whose every segment clears every box."""
    routed = [pts[0]]
    detours = 0
    for a, b in zip(pts, pts[1:]):
        blocking = [box for box in keepouts if _segment_hits_box(a, b, box, margin)]
        if not blocking:
            routed.append(b)
            continue
        best = [a, b]
        best_length = math.inf
        for axis, side in ((2, 1), (2, -1), (1, 1), (1, -1), (0, 1), (0, -1)):
            edge = max(side * box["center_m"][axis] + box["half_extents_m"][axis] for box in blocking)
            # Check the actual exchanged waypoint coordinates.
            lane = round(side * (edge + margin + 0.012), 5)
            start, end = a.copy(), b.copy()
            start[axis] = end[axis] = lane
            trial = [a]
            for p in (start, end, b):
                if p != trial[-1]:
                    trial.append(p)
            segments = list(zip(trial, trial[1:]))
            if any(_segment_hits_box(u, v, box, margin) for box in keepouts for u, v in segments):
                continue
            length = sum(_dist3(u, v) for u, v in segments)
            if length < best_length:
                best, best_length = trial, length
        if math.isfinite(best_length):
            detours += 1
        routed.extend(best[1:])
    return routed, detours


def _min_turn_radius_m(pts: list[list[float]]) -> float:
    """Circumradius across consecutive triplets along a 3D polyline."""
    if len(pts) < 3:
        return 9.99
    min_r = 9.99
    for i in range(1, len(pts) - 1):
        a, b, c = pts[i - 1], pts[i], pts[i + 1]
        ab = _dist3(a, b)
        bc = _dist3(b, c)
        ac = _dist3(a, c)
        s = 0.5 * (ab + bc + ac)
        area_sq = max(0.0, s * (s - ab) * (s - bc) * (s - ac))
        area = math.sqrt(area_sq)
        if area > 1e-12:
            r = (ab * bc * ac) / (4.0 * area)
            min_r = min(min_r, r)
        elif ab > 1e-5 and bc > 1e-5:
            # Collinear reverse fold
            dot = sum((b[k] - a[k]) * (c[k] - b[k]) for k in range(3)) / (ab * bc)
            if dot < -0.5:
                min_r = min(min_r, 0.002)
    return min_r


def evaluate_ewis_harness(spec: dict[str, Any]) -> dict[str, Any]:
    """Route 3D multi-branch EWIS wires, compute bundle OD/derating/voltage drop, and check bend & EMI rules."""
    nodes_raw = spec.get("nodes", [])
    wires_raw = spec.get("wires", [])
    keepouts = [
        {
            "id": str(box.get("id", index)),
            "center_m": _point_m(box.get("center_m", [0.0, 0.0, 0.0]), "keepout center_m"),
            "half_extents_m": _point_m(box.get("half_extents_m", [0.02, 0.02, 0.02]), "keepout half_extents_m"),
        }
        for index, box in enumerate(spec.get("keepout_boxes", []))
    ]
    if any(extent <= 0.0 for box in keepouts for extent in box["half_extents_m"]):
        raise ValueError("Keepout half extents must be positive")
    ambient_c = float(spec.get("ambient_temp_c", 25.0))
    altitude_m = float(spec.get("altitude_m", 0.0))
    slack_pct = max(0.0, float(spec.get("slack_pct", 5.0)))
    min_bend_ratio = max(3.0, float(spec.get("min_bend_ratio", 6.0)))

    node_map = {str(n["id"]): n for n in nodes_raw}
    n_cond = max(1, len(wires_raw))
    bundle_k = 1.0 if n_cond <= 2 else max(0.42, min(1.0, n_cond ** -0.22))
    temp_k = math.sqrt(max(0.20, min(1.15, (180.0 - ambient_c) / 155.0)))
    alt_k = max(0.65, min(1.0, 1.0 - max(0.0, altitude_m) * 1.1e-5))
    derating_factor = bundle_k * temp_k * alt_k
    cu_temp_scale = 1.0 + 0.00393 * max(-40.0, ambient_c - 20.0)

    routed_wires: list[dict[str, Any]] = []
    sum_d_sq_mm2 = 0.0
    total_mass_kg = 0.0
    total_length_m = 0.0
    worst_drop_v = 0.0
    all_ampacity_ok = True
    all_bend_ok = True
    all_route_clearance_ok = True
    detour_count = 0
    has_hv_power = False
    has_unshielded_sensitive = False
    emi_warnings: list[str] = []

    for w in wires_raw:
        wid = str(w.get("id", f"W{len(routed_wires) + 1}"))
        fn = str(w["from_node"])
        tn = str(w["to_node"])
        if fn not in node_map or tn not in node_map:
            raise ValueError(f"Wire {wid} references missing connector node ({fn!r} -> {tn!r})")
        pts = [_point_m(node_map[fn]["pos_m"], "connector pos_m")]
        for vn in w.get("via_nodes", []):
            if str(vn) in node_map:
                pts.append(_point_m(node_map[str(vn)]["pos_m"], "connector pos_m"))
            elif isinstance(vn, (list, tuple)) and len(vn) == 3:
                pts.append(_point_m(vn, "via point"))
            else:
                raise ValueError(f"Wire {wid} references an unknown via node")
        pts.append(_point_m(node_map[tn]["pos_m"], "connector pos_m"))
        pts = [[round(coord, 5) for coord in p] for p in pts]

        awg, (r_m, g_m, amp_base, od_mm) = _nearest_awg(int(w.get("awg", 16)))
        margin = _ROUTE_CLEARANCE_M + od_mm * 0.0005
        routed_pts, d_cnt = _route_around_obstacles(pts, keepouts, margin)
        conflicts = [
            box["id"] for box in keepouts
            if any(_segment_hits_box(a, b, box, margin) for a, b in zip(routed_pts, routed_pts[1:]))
        ]
        all_route_clearance_ok = all_route_clearance_ok and not conflicts
        detour_count += d_cnt
        geom_len_m = sum(_dist3(routed_pts[k], routed_pts[k + 1]) for k in range(len(routed_pts) - 1))
        cut_len_m = geom_len_m * (1.0 + slack_pct * 0.01)

        current_a = abs(float(w.get("current_a", 2.0)))
        signal_cls = str(w.get("signal_class", "PWM_SIGNAL")).upper()
        shielded = bool(w.get("shielded", False))
        amp_derated = amp_base * derating_factor
        v_drop = current_a * (r_m * cu_temp_scale) * cut_len_m
        mass_kg = (g_m * 0.001) * cut_len_m * (1.18 if shielded else 1.0)
        amp_ok = current_a <= amp_derated * 1.05
        all_ampacity_ok = all_ampacity_ok and amp_ok

        min_r_m = _min_turn_radius_m(routed_pts)
        req_r_m = max(0.003, (od_mm * 0.001) * min_bend_ratio)
        bend_ok = min_r_m >= req_r_m * 0.99
        all_bend_ok = all_bend_ok and bend_ok

        if signal_cls == "POWER_HV" or current_a >= 10.0:
            has_hv_power = True
        if signal_cls in {"CAN_BUS", "PWM_SIGNAL", "ANALOG", "RF_COAX"} and not shielded:
            has_unshielded_sensitive = True

        sum_d_sq_mm2 += od_mm ** 2
        total_mass_kg += mass_kg
        total_length_m += cut_len_m
        worst_drop_v = max(worst_drop_v, v_drop)

        routed_wires.append({
            "id": wid,
            "from": f"{fn}:{w.get('from_pin', '1')}",
            "to": f"{tn}:{w.get('to_pin', '1')}",
            "awg": awg,
            "signal_class": signal_cls,
            "shielded": shielded,
            "current_a": round(current_a, 2),
            "ampacity_derated_a": round(amp_derated, 2),
            "ampacity_ok": amp_ok,
            "geom_length_m": round(geom_len_m, 4),
            "cut_length_mm": round(cut_len_m * 1000.0, 1),
            "voltage_drop_v": round(v_drop, 4),
            "mass_kg": round(mass_kg, 5),
            "min_bend_radius_mm": round(min_r_m * 1000.0, 2),
            "req_bend_radius_mm": round(req_r_m * 1000.0, 2),
            "bend_radius_ok": bend_ok,
            "route_clearance_ok": not conflicts,
            "keepout_conflicts": conflicts,
            "waypoints_m": routed_pts,
        })

    if not wires_raw:
        return {
            "schema_version": "1.0",
            "evaluated_harness_present": False,
            "compliance_status": "NOT_EVALUATED_EMPTY_HARNESS",
            "wire_count": 0,
            "node_count": len(nodes_raw),
            "bundle_od_mm": 0.0,
            "derating_factor": None,
            "total_cut_length_m": 0.0,
            "total_harness_mass_kg": 0.0,
            "worst_voltage_drop_v": None,
            "obstacle_detours": 0,
            "all_ampacity_ok": False,
            "all_bend_radius_ok": False,
            "all_route_clearance_ok": False,
            "emi_compliant": False,
            "emi_warnings": ["No evaluable wires in harness; compliance not established."],
            "wires": [],
        }

    bundle_od_mm = math.sqrt(sum_d_sq_mm2) * 1.15 if sum_d_sq_mm2 > 0.0 else 0.0
    if has_hv_power and has_unshielded_sensitive:
        emi_warnings.append("EMI screen: Unshielded signal lines co-bundled with >=10A power without physical separator")

    return {
        "schema_version": "1.0",
        "evaluated_harness_present": True,
        "compliance_status": (
            "SCREEN_PASS_UNVALIDATED"
            if (all_ampacity_ok and all_bend_ok and all_route_clearance_ok and len(emi_warnings) == 0)
            else "NON_COMPLIANT"
        ),
        "wire_count": len(routed_wires),
        "node_count": len(nodes_raw),
        "bundle_od_mm": round(bundle_od_mm, 2),
        "derating_factor": round(derating_factor, 4),
        "total_cut_length_m": round(total_length_m, 4),
        "total_harness_mass_kg": round(total_mass_kg, 5),
        "worst_voltage_drop_v": round(worst_drop_v, 4),
        "obstacle_detours": detour_count,
        "all_ampacity_ok": all_ampacity_ok,
        "all_bend_radius_ok": all_bend_ok,
        "all_route_clearance_ok": all_route_clearance_ok,
        "keepout_boxes": keepouts,
        "bend_screen_basis": "WAYPOINT_CIRCUMRADIUS_PRELIMINARY",
        "physical_validation_status": "UNVALIDATED_CUSTOM",
        "emi_compliant": len(emi_warnings) == 0,
        "emi_warnings": emi_warnings,
        "wires": routed_wires,
    }


def build_ewis_3d_bundle_step(harness_eval: dict[str, Any], step_path: Path) -> bool:
    """Export the polyline's OCCT cable envelope with round joints for engineering review."""
    import cadquery as cq

    wires = harness_eval.get("wires", [])
    if not wires or harness_eval.get("all_route_clearance_ok") is False:
        return False
    obstacles = []
    for box in harness_eval.get("keepout_boxes", []):
        center, extents = box["center_m"], box["half_extents_m"]
        origin = cq.Vector(*(1000 * (a - b) for a, b in zip(center, extents, strict=True)))
        obstacles.append(cq.Solid.makeBox(*(2000 * b for b in extents), origin))
    solids = []
    for w in wires:
        pts = w.get("waypoints_m", [])
        if len(pts) < 2:
            return False
        r_mm = _nearest_awg(int(w.get("awg", 16)))[1][3] * 0.5
        vecs = [cq.Vector(*(coord * 1000 for coord in p)) for p in pts]
        spans = []
        for a, b in zip(vecs, vecs[1:]):
            offset = b - a
            if offset.Length == 0:
                return False
            spans.append(cq.Solid.makeCylinder(r_mm, offset.Length, a, offset))
        joints = [cq.Solid.makeSphere(r_mm, at, angleDegrees1=-90) for at in vecs[1:-1]]
        cable = spans[0].fuse(*spans[1:], *joints) if len(spans) > 1 else spans[0]
        if not cable.isValid() or len(cable.Solids()) != 1:
            return False
        if any(cable.distance(obstacle) <= 1000 * _ROUTE_CLEARANCE_M for obstacle in obstacles):
            return False
        solids.append(cable)
    comp = cq.Compound.makeCompound(solids)
    step_path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=step_path.parent, suffix=".step", delete=False) as file:
        temporary = Path(file.name)
    try:
        cq.exporters.export(comp, str(temporary))
        if not temporary.stat().st_size:
            return False
        temporary.replace(step_path)
        return True
    finally:
        temporary.unlink(missing_ok=True)


def export_ewis_nailboard_svg_dxf(harness_eval: dict[str, Any], out_dir: Path, stem: str = "ewis_nailboard") -> dict[str, str]:
    """Export draft 2D wire schedules for engineering review."""
    import ezdxf

    out_dir.mkdir(parents=True, exist_ok=True)
    svg_path = out_dir / f"{stem}.svg"
    dxf_path = out_dir / f"{stem}.dxf"
    wires = harness_eval.get("wires", [])
    warning = "UNVALIDATED CUSTOM HARNESS — NOT FOR MANUFACTURE"
    clearance = "Clearance screen passed" if harness_eval.get("all_route_clearance_ok") else "Route clearance unresolved"

    # SVG manufacturing formboard
    h_svg = max(420, 140 + 42 * len(wires))
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="980" height="{h_svg}" viewBox="0 0 980 {h_svg}">',
        f'  <rect width="980" height="{h_svg}" fill="#ffffff" stroke="#0f172a" stroke-width="2"/>',
        '  <text x="24" y="34" font-family="monospace" font-size="16" font-weight="bold" fill="#0f172a">EWIS HARNESS ROUTE &amp; FROM-TO WIRE SCHEDULE — ENGINEERING PREVIEW</text>',
        f'  <text x="24" y="76" font-family="monospace" font-size="12">{warning} | {clearance}</text>',
        f'  <text x="24" y="56" font-family="monospace" font-size="12" fill="#334155">Bundle OD: {harness_eval.get("bundle_od_mm")} mm | Derating: {harness_eval.get("derating_factor")} | Total Mass: {harness_eval.get("total_harness_mass_kg")} kg | EMI: {"OK" if harness_eval.get("emi_compliant") else "WARN"}</text>',
    ]
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    doc.layers.add("HARNESS_BRANCH", color=1)
    doc.layers.add("CONNECTOR", color=3)
    doc.layers.add("FROM_TO_TABLE", color=7)
    msp.add_text(f"{warning} | {clearance}", height=4.5, dxfattribs={"layer": "FROM_TO_TABLE", "insert": (0.0, 14.0)})

    for idx, w in enumerate(wires):
        y = 100 + idx * 38
        cut_mm = float(w["cut_length_mm"])
        span_px = max(140.0, min(420.0, cut_mm * 0.45))
        x0, x1 = 150.0, 150.0 + span_px
        col = "#dc2626" if "POWER" in w["signal_class"] else "#1d4ed8"
        lines.append(f'  <line x1="{x0}" y1="{y}" x2="{x1}" y2="{y}" stroke="{col}" stroke-width="3"/>')
        lines.append(f'  <rect x="{x0 - 115}" y="{y - 10}" width="110" height="20" fill="#e2e8f0" stroke="#0f172a"/>')
        lines.append(f'  <text x="{x0 - 110}" y="{y + 4}" font-family="monospace" font-size="10">{escape(w["from"])}</text>')
        lines.append(f'  <rect x="{x1 + 5}" y="{y - 10}" width="110" height="20" fill="#e2e8f0" stroke="#0f172a"/>')
        lines.append(f'  <text x="{x1 + 10}" y="{y + 4}" font-family="monospace" font-size="10">{escape(w["to"])}</text>')
        lbl = f'{w["id"]} | {w["awg"]}AWG {w["signal_class"]} | L={cut_mm:.0f}mm | dV={w["voltage_drop_v"]:.3f}V'
        lines.append(f'  <text x="{0.5*(x0+x1)-90}" y="{y - 8}" font-family="monospace" font-size="10" fill="#0f172a">{escape(lbl)}</text>')

        yd = -idx * 30.0
        msp.add_line((0.0, yd), (cut_mm, yd), dxfattribs={"layer": "HARNESS_BRANCH"})
        msp.add_circle((0.0, yd), radius=4.0, dxfattribs={"layer": "CONNECTOR"})
        msp.add_circle((cut_mm, yd), radius=4.0, dxfattribs={"layer": "CONNECTOR"})
        msp.add_text(lbl, height=4.5, dxfattribs={"layer": "FROM_TO_TABLE", "insert": (10.0, yd + 6.0)})

    lines.append("</svg>")
    svg_path.write_text("\n".join(lines), encoding="utf-8")
    doc.saveas(str(dxf_path))
    return {"svg": str(svg_path), "dxf": str(dxf_path)}
