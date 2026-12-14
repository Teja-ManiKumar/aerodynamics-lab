"""3D EWIS Harness Routing, SAE AS50881 Ampacity/EMI Checks, OCCT 3D Cable Sweep, and Nailboard SVG/DXF Export."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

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


def _segment_hits_box(p0: list[float], p1: list[float], box_center: list[float], half_ext: list[float], margin: float = 0.006) -> bool:
    for s in (0.15, 0.30, 0.50, 0.70, 0.85):
        p = [p0[k] + s * (p1[k] - p0[k]) for k in range(3)]
        if all(abs(p[k] - box_center[k]) <= half_ext[k] + margin for k in range(3)):
            return True
    return False


def _route_around_obstacles(pts: list[list[float]], keepouts: list[dict[str, Any]]) -> tuple[list[list[float]], int]:
    """Insert orthogonal clearance detour waypoints whenever a chord crosses an airframe/battery keepout zone."""
    routed: list[list[float]] = [list(pts[0])]
    detours = 0
    for idx in range(len(pts) - 1):
        a = routed[-1]
        b = list(pts[idx + 1])
        mid_detours: list[list[float]] = []
        for kb in keepouts:
            c = [float(v) for v in kb.get("center_m", [0.0, 0.0, 0.0])]
            he = [float(v) for v in kb.get("half_extents_m", [0.02, 0.02, 0.02])]
            if _segment_hits_box(a, b, c, he):
                # Offset along +Z over box top (or +Y sideways if smaller detour)
                mid = [0.5 * (a[k] + b[k]) for k in range(3)]
                dz_up = (c[2] + he[2] + 0.012) - mid[2]
                dy_side = (c[1] + he[1] + 0.012) - mid[1]
                det = list(mid)
                if abs(dz_up) <= abs(dy_side):
                    det[2] = c[2] + he[2] + 0.012
                else:
                    det[1] = c[1] + he[1] + 0.012
                mid_detours.append(det)
                detours += 1
        routed.extend(mid_detours)
        routed.append(b)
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
    keepouts = spec.get("keepout_boxes", [])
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
        pts = [[float(v) for v in node_map[fn]["pos_m"]]]
        for vn in w.get("via_nodes", []):
            if str(vn) in node_map:
                pts.append([float(v) for v in node_map[str(vn)]["pos_m"]])
            elif isinstance(vn, (list, tuple)) and len(vn) == 3:
                pts.append([float(v) for v in vn])
        pts.append([float(v) for v in node_map[tn]["pos_m"]])

        routed_pts, d_cnt = _route_around_obstacles(pts, keepouts)
        detour_count += d_cnt
        geom_len_m = sum(_dist3(routed_pts[k], routed_pts[k + 1]) for k in range(len(routed_pts) - 1))
        cut_len_m = geom_len_m * (1.0 + slack_pct * 0.01)

        awg, (r_m, g_m, amp_base, od_mm) = _nearest_awg(int(w.get("awg", 16)))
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
            "waypoints_m": [[round(c, 5) for c in pt] for pt in routed_pts],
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
            "emi_compliant": False,
            "emi_warnings": ["No evaluable wires in harness; compliance not established."],
            "wires": [],
        }

    bundle_od_mm = math.sqrt(sum_d_sq_mm2) * 1.15 if sum_d_sq_mm2 > 0.0 else 0.0
    if has_hv_power and has_unshielded_sensitive:
        emi_warnings.append("AS50881 EMI: Unshielded signal lines co-bundled with >=10A HV power without physical separator")

    return {
        "schema_version": "1.0",
        "evaluated_harness_present": True,
        "compliance_status": (
            "COMPLIANT"
            if (all_ampacity_ok and all_bend_ok and len(emi_warnings) == 0)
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
        "emi_compliant": len(emi_warnings) == 0,
        "emi_warnings": emi_warnings,
        "wires": routed_wires,
    }


def build_ewis_3d_bundle_step(harness_eval: dict[str, Any], step_path: Path) -> bool:
    """Build exact 3D OCCT swept cable solid conduits along routed EWIS waypoints and export STEP."""
    import cadquery as cq
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeWire
    from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipeShell

    wires = harness_eval.get("wires", [])
    if not wires:
        return False
    comp = None
    for w in wires:
        pts = w.get("waypoints_m", [])
        if len(pts) < 2:
            continue
        r_mm = max(0.8, 0.5 * (1.2 + 0.12 * (26 - int(w.get("awg", 16)))))
        vecs = [cq.Vector(p[0] * 1000.0, p[1] * 1000.0, p[2] * 1000.0) for p in pts]
        edge = cq.Edge.makeSpline(vecs) if len(vecs) >= 3 else cq.Edge.makeLine(vecs[0], vecs[1])
        spine = BRepBuilderAPI_MakeWire(edge.wrapped).Wire()
        tangent = (vecs[1] - vecs[0]).normalized()
        pln = cq.Plane(origin=vecs[0], normal=tangent)
        prof = cq.Workplane(pln).circle(r_mm).wire().val()
        pipe = BRepOffsetAPI_MakePipeShell(spine)
        pipe.SetMode(True)
        pipe.Add(prof.wrapped)
        pipe.Build()
        if pipe.IsDone() and pipe.MakeSolid():
            c_solid = cq.Shape.cast(pipe.Shape())
            comp = c_solid if comp is None else comp.fuse(c_solid)
    if comp is None:
        return False
    step_path.parent.mkdir(parents=True, exist_ok=True)
    cq.exporters.export(comp, str(step_path))
    return step_path.exists()


def export_ewis_nailboard_svg_dxf(harness_eval: dict[str, Any], out_dir: Path, stem: str = "ewis_nailboard") -> dict[str, str]:
    """Export flattened 2D manufacturing EWIS formboard drawing (.svg) and DXF (.dxf) with cut-list table."""
    import ezdxf

    out_dir.mkdir(parents=True, exist_ok=True)
    svg_path = out_dir / f"{stem}.svg"
    dxf_path = out_dir / f"{stem}.dxf"
    wires = harness_eval.get("wires", [])

    # SVG manufacturing formboard
    h_svg = max(420, 140 + 42 * len(wires))
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="980" height="{h_svg}" viewBox="0 0 980 {h_svg}">',
        f'  <rect width="980" height="{h_svg}" fill="#ffffff" stroke="#0f172a" stroke-width="2"/>',
        '  <text x="24" y="34" font-family="monospace" font-size="16" font-weight="bold" fill="#0f172a">EWIS HARNESS NAILBOARD &amp; FROM-TO WIRE SCHEDULE (SAE AS50881)</text>',
        f'  <text x="24" y="56" font-family="monospace" font-size="12" fill="#334155">Bundle OD: {harness_eval.get("bundle_od_mm")} mm | Derating: {harness_eval.get("derating_factor")} | Total Mass: {harness_eval.get("total_harness_mass_kg")} kg | EMI: {"OK" if harness_eval.get("emi_compliant") else "WARN"}</text>',
    ]
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    doc.layers.add("HARNESS_BRANCH", color=1)
    doc.layers.add("CONNECTOR", color=3)
    doc.layers.add("FROM_TO_TABLE", color=7)

    for idx, w in enumerate(wires):
        y = 100 + idx * 38
        cut_mm = float(w["cut_length_mm"])
        span_px = max(140.0, min(420.0, cut_mm * 0.45))
        x0, x1 = 150.0, 150.0 + span_px
        col = "#dc2626" if "POWER" in w["signal_class"] else "#1d4ed8"
        lines.append(f'  <line x1="{x0}" y1="{y}" x2="{x1}" y2="{y}" stroke="{col}" stroke-width="3"/>')
        lines.append(f'  <rect x="{x0 - 115}" y="{y - 10}" width="110" height="20" fill="#e2e8f0" stroke="#0f172a"/>')
        lines.append(f'  <text x="{x0 - 110}" y="{y + 4}" font-family="monospace" font-size="10">{w["from"]}</text>')
        lines.append(f'  <rect x="{x1 + 5}" y="{y - 10}" width="110" height="20" fill="#e2e8f0" stroke="#0f172a"/>')
        lines.append(f'  <text x="{x1 + 10}" y="{y + 4}" font-family="monospace" font-size="10">{w["to"]}</text>')
        lbl = f'{w["id"]} | {w["awg"]}AWG {w["signal_class"]} | L={cut_mm:.0f}mm | dV={w["voltage_drop_v"]:.3f}V'
        lines.append(f'  <text x="{0.5*(x0+x1)-90}" y="{y - 8}" font-family="monospace" font-size="10" fill="#0f172a">{lbl}</text>')

        yd = -idx * 30.0
        msp.add_line((0.0, yd), (cut_mm, yd), dxfattribs={"layer": "HARNESS_BRANCH"})
        msp.add_circle((0.0, yd), radius=4.0, dxfattribs={"layer": "CONNECTOR"})
        msp.add_circle((cut_mm, yd), radius=4.0, dxfattribs={"layer": "CONNECTOR"})
        msp.add_text(lbl, height=4.5, dxfattribs={"layer": "FROM_TO_TABLE", "insert": (10.0, yd + 6.0)})

    lines.append("</svg>")
    svg_path.write_text("\n".join(lines), encoding="utf-8")
    doc.saveas(str(dxf_path))
    return {"svg": str(svg_path), "dxf": str(dxf_path)}
