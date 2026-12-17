"""DFM Analyzer, Cutting-Force/Deflection/Chatter Physics, Clamp Clearance & 3/5-Axis CNC ISO G-Code Post-Processor."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

# Stock material specific cutting energy Kc (N/mm^2 = MPa) & machinability recommendations
_STOCK_DB: dict[str, dict[str, float]] = {
    "AL_6061_T6": {"kc_mpa": 720.0, "vc_m_min": 240.0, "fz_mm": 0.065, "max_power_kw": 3.5},
    "TI_6AL_4V": {"kc_mpa": 1950.0, "vc_m_min": 55.0, "fz_mm": 0.035, "max_power_kw": 2.2},
    "CFRP_LAMINATE": {"kc_mpa": 380.0, "vc_m_min": 160.0, "fz_mm": 0.045, "max_power_kw": 1.8},
    "STEEL_4340": {"kc_mpa": 2400.0, "vc_m_min": 75.0, "fz_mm": 0.040, "max_power_kw": 4.0},
}


def analyze_dfm_manufacturability(spec: dict[str, Any]) -> dict[str, Any]:
    """Audit part geometry for CNC internal corner traps, L/D pocket chatter, thin walls, draft & additive overhangs."""
    tool_dia_mm = max(1.0, float(spec.get("tool_diameter_mm", 6.0)))
    tool_r_mm = 0.5 * tool_dia_mm
    min_fillet_mm = float(spec.get("min_internal_radius_mm", 3.5))
    pocket_depth_mm = max(0.0, float(spec.get("pocket_depth_mm", 14.0)))
    min_wall_mm = float(spec.get("min_wall_thickness_mm", 2.0))
    draft_deg = float(spec.get("mold_draft_deg", 2.0))
    max_overhang_deg = float(spec.get("additive_overhang_deg", 30.0))

    findings: list[str] = []
    if min_fillet_mm < tool_r_mm * 1.04:
        findings.append(f"DFM-CNC-01: Internal corner radius {min_fillet_mm:.2f}mm < {tool_r_mm*1.04:.2f}mm relief for D={tool_dia_mm:.1f}mm endmill")
    ld_ratio = pocket_depth_mm / tool_dia_mm
    if ld_ratio > 4.0:
        findings.append(f"DFM-CNC-02: Pocket depth/dia ratio L/D={ld_ratio:.2f} > 4.0 risks chatter/tool deflection")
    if min_wall_mm < 1.2:
        findings.append(f"DFM-CNC-03: Thin wall {min_wall_mm:.2f}mm < 1.20mm minimum for distortion-free aerospace milling")
    if draft_deg < 1.0:
        findings.append(f"DFM-MOLD-04: Composite tool draft angle {draft_deg:.1f}deg < 1.0deg risks part lock in cure mold")
    if max_overhang_deg > 45.0:
        findings.append(f"DFM-AM-05: Overhang {max_overhang_deg:.1f}deg > 45deg requires sacrificial LPBF/FDM support structures")

    return {
        "schema_version": "1.0",
        "dfm_passed": len(findings) == 0,
        "pocket_ld_ratio": round(ld_ratio, 2),
        "recommended_max_tool_dia_mm": round(max(1.0, 2.0 * min_fillet_mm / 1.05), 2),
        "finding_count": len(findings),
        "findings": findings,
    }


def evaluate_machining_physics(spec: dict[str, Any]) -> dict[str, Any]:
    """Compute spindle RPM, feedrate, cutting force, spindle power, endmill deflection, scallop Ra & chatter safety."""
    mat_key = str(spec.get("stock_material", "AL_6061_T6")).upper()
    if mat_key not in _STOCK_DB:
        raise ValueError(f"Unsupported CNC stock material: {mat_key!r}")
    m = _STOCK_DB[mat_key]

    tool_d_mm = max(1.0, float(spec.get("tool_diameter_mm", 6.0)))
    tool_r_mm = 0.5 * tool_d_mm
    flutes = max(1, int(spec.get("flutes", 3)))
    stickout_mm = max(tool_d_mm * 2.0, float(spec.get("tool_stickout_mm", 24.0)))
    ap_mm = max(0.2, float(spec.get("axial_doc_mm", 2.5)))
    ae_mm = max(0.2, float(spec.get("stepover_mm", 1.8)))
    spindle_rpm = int(spec.get("spindle_rpm", round((1000.0 * m["vc_m_min"]) / (math.pi * tool_d_mm))))
    spindle_rpm = max(1500, min(28000, spindle_rpm))
    fz_mm = float(spec.get("chipload_mm", m["fz_mm"]))
    feed_mm_min = int(round(spindle_rpm * flutes * fz_mm))

    mrr_cm3_min = (ap_mm * ae_mm * feed_mm_min) * 1e-3
    kc_eff = m["kc_mpa"] * (0.35 + 0.65 * min(1.0, ae_mm / tool_d_mm))
    fc_n = kc_eff * ap_mm * fz_mm * math.sqrt(min(1.0, ae_mm / tool_d_mm))
    vc_actual = math.pi * tool_d_mm * spindle_rpm * 1e-3
    spindle_kw = (fc_n * vc_actual) / 60000.0

    # Carbide endmill cantilever deflection: E=600 GPa, I=pi*(0.8*d)^4 / 64 (effective flute core)
    d_eff_m = (0.8 * tool_d_mm) * 1e-3
    i_m4 = math.pi * (d_eff_m ** 4) / 64.0
    defl_m = (fc_n * ((stickout_mm * 1e-3) ** 3)) / (3.0 * 600e9 * max(1e-16, i_m4))
    defl_um = defl_m * 1e6

    # Ball/bullnose scallop roughness Ra (um)
    scallop_ra_um = ((ae_mm * ae_mm) / (8.0 * max(0.5, tool_r_mm))) * 1000.0

    # Chatter stability screen: compare tooth passing freq against cantilever carbide natural freq
    f_tooth_hz = (flutes * spindle_rpm) / 60.0
    f_tool_nat_hz = max(400.0, 2.2e5 * (tool_d_mm / (stickout_mm ** 2)))
    chatter_ratio = f_tooth_hz / f_tool_nat_hz
    chatter_risk = (defl_um > 45.0) or (stickout_mm / tool_d_mm > 5.0) or (spindle_kw > m["max_power_kw"])

    return {
        "schema_version": "1.0",
        "stock_material": mat_key,
        "spindle_rpm": spindle_rpm,
        "feed_mm_min": feed_mm_min,
        "mrr_cm3_min": round(mrr_cm3_min, 2),
        "cutting_force_n": round(fc_n, 1),
        "spindle_power_kw": round(spindle_kw, 3),
        "tool_deflection_um": round(defl_um, 2),
        "scallop_ra_um": round(scallop_ra_um, 2),
        "tooth_freq_hz": round(f_tooth_hz, 1),
        "tool_natural_hz": round(f_tool_nat_hz, 1),
        "chatter_freq_ratio": round(chatter_ratio, 3),
        "chatter_or_power_risk": chatter_risk,
    }


def generate_cam_toolpath_and_gcode(spec: dict[str, Any], output_path: Path | None = None) -> dict[str, Any]:
    """Simulate rectangular CAM examples and screen supplied clamp cylinders."""
    part_name = str(spec.get("part_name", "AerospacePart")).strip() or "AerospacePart"
    if not part_name.isprintable():
        raise ValueError("Invalid CAM part name for a single-line comment")
    comment_name = part_name.translate(str.maketrans("()", "[]"))
    strategy = str(spec.get("strategy", "adaptive_pocket_3axis")).lower()
    if strategy not in {"adaptive_pocket_3axis", "contour_2_5d_g41", "five_axis_swarf_ac"}:
        raise ValueError("Unsupported CAM strategy")

    def dimension(value: object, key: str, minimum: float | None = None) -> float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{key} must be numeric")
        result = float(value)
        if not math.isfinite(result) or (minimum is not None and result < minimum):
            raise ValueError(f"Unsupported {key}")
        return result

    chord_mm = dimension(spec.get("chord_mm", 140.0), "chord_mm", 20.0)
    span_mm = dimension(spec.get("span_mm", 90.0), "span_mm", 20.0)
    depth_mm = dimension(spec.get("cut_depth_mm", 6.0), "cut_depth_mm", 1.0)
    ap_mm = dimension(spec.get("axial_doc_mm", 2.0), "axial_doc_mm", 0.5)
    tool_d_mm = dimension(spec.get("tool_diameter_mm", 6.0), "tool_diameter_mm", 1.5)
    stepover_mm = dimension(spec.get("stepover_mm", 0.35 * tool_d_mm), "stepover_mm", 0.5)
    safe_z_mm = dimension(spec.get("safe_z_mm", 25.0), "safe_z_mm", 0.0)
    clamp_height_mm = dimension(spec.get("clamp_height_mm", 14.0), "clamp_height_mm", 0.0)
    clamps = spec.get("fixture_clamps", [])
    holes = spec.get("holes", [])
    if not isinstance(clamps, list) or not isinstance(holes, list):
        raise ValueError("fixture_clamps and holes must be lists")
    if tool_d_mm >= min(span_mm, chord_mm) or stepover_mm > tool_d_mm:
        raise ValueError("Unsupported tool diameter or stepover for this stock")
    if max(span_mm, chord_mm) / stepover_mm > 100000 or depth_mm / ap_mm > 100000:
        raise ValueError("CAM preview exceeds step budget")
    n_z_steps = max(1, int(math.ceil(depth_mm / ap_mm)))
    rings = max(1, math.ceil((max(chord_mm, span_mm) - tool_d_mm) / (2.0 * stepover_mm)))
    steps = n_z_steps * (20 + 5 * rings) + 3 * len(holes)
    if steps > 500000 or steps * len(clamps) > 2000000:
        raise ValueError("CAM preview exceeds work budget")
    for feature in clamps + holes:
        if not isinstance(feature, dict):
            raise ValueError("Invalid fixture clamp or hole")
        for key in ("x_mm", "y_mm"):
            dimension(feature.get(key), key)
    for clamp in clamps:
        dimension(clamp.get("radius_mm", 10.0), "radius_mm", 0.001)
        dimension(clamp.get("height_mm", clamp_height_mm), "height_mm", 0.0)
    for hole in holes:
        dimension(hole.get("depth_mm", depth_mm), "depth_mm", 0.001)
    for field in ("chipload_mm", "spindle_rpm", "flutes", "tool_stickout_mm"):
        if field in spec:
            dimension(spec[field], field, 1e-9)
    if "flutes" in spec and (float(spec["flutes"]) < 1 or not float(spec["flutes"]).is_integer()):
        raise ValueError("Invalid flute count")
    phys = evaluate_machining_physics({
        **spec, "axial_doc_mm": min(ap_mm, depth_mm), "stepover_mm": stepover_mm, "tool_diameter_mm": tool_d_mm,
    })
    if phys["feed_mm_min"] <= 0:
        raise ValueError("Invalid feed for CAM preview")
    dfm = analyze_dfm_manufacturability({**spec, "pocket_depth_mm": depth_mm, "tool_diameter_mm": tool_d_mm})
    rpm = phys["spindle_rpm"]
    feed = phys["feed_mm_min"]
    plunge_feed = max(80, feed // 4)

    lines: list[str] = [
        "(SIMULATION EXAMPLE ONLY - rectangular fixture - machine setup unverified)",
        f"(AerodynamicsLab CAM Post-Processor v2 | Part: {comment_name} | Strategy: {strategy})",
        f"(Stock: {phys['stock_material']} | D={tool_d_mm:.1f}mm | MRR={phys['mrr_cm3_min']} cm3/min | Defl={phys['tool_deflection_um']} um)",
        "G21 G90 G17 G40 G80 (Metric, Absolute, XY, Cancel Comp/Cycles)",
        "T01 M06",
        f"S{rpm} M03 M08 (Spindle CW + Flood/Mist Coolant)",
        f"G00 Z{safe_z_mm:.3f}",
    ]

    collision_alerts: list[str] = []
    highest = max([clamp_height_mm, *(float(c.get("height_mm", clamp_height_mm)) for c in clamps)])
    if safe_z_mm <= highest + 2.0:
        collision_alerts.append(f"Safe rapid plane Z={safe_z_mm:.1f}mm has insufficient clearance over the {highest:.1f}mm clamp envelope")

    def _check_segment_clamps(ax: float, ay: float, az: float, bx: float, by: float, bz: float, margin: float = 0.0) -> None:
        dx, dy = bx - ax, by - ay
        seg_l2 = dx * dx + dy * dy
        for idx_c, cl in enumerate(clamps):
            cx, cy = float(cl["x_mm"]), float(cl["y_mm"])
            cr = float(cl.get("radius_mm", 10.0)) + 0.5 * tool_d_mm + margin
            ch = float(cl.get("height_mm", clamp_height_mm))
            t = max(0.0, min(1.0, ((cx - ax) * dx + (cy - ay) * dy) / seg_l2)) if seg_l2 > 1e-9 else 0.0
            px, py, pz = ax + t * dx, ay + t * dy, az + t * (bz - az)
            if min(az, bz, pz) <= ch and math.hypot(px - cx, py - cy) <= cr:
                msg = f"Toolpath hits fixture clamp #{idx_c} near ({px:.1f}, {py:.1f}, {pz:.1f})"
                if msg not in collision_alerts:
                    collision_alerts.append(msg)

    total_path_mm = 0.0
    last_xyz = (0.0, 0.0, safe_z_mm)

    def _move(code: str, x: float, y: float, z: float | None = None, f: int | None = None, a_deg: float | None = None, c_deg: float | None = None) -> None:
        nonlocal total_path_mm, last_xyz
        nz = last_xyz[2] if z is None else z
        dist = math.sqrt((x - last_xyz[0]) ** 2 + (y - last_xyz[1]) ** 2 + (nz - last_xyz[2]) ** 2)
        total_path_mm += dist
        _check_segment_clamps(last_xyz[0], last_xyz[1], last_xyz[2], x, y, nz)
        cmd = f"{code} X{x:.3f} Y{y:.3f}"
        if z is not None:
            cmd += f" Z{z:.3f}"
        if a_deg is not None and c_deg is not None:
            cmd += f" A{a_deg:.3f} C{c_deg:.3f}"
        if f is not None:
            cmd += f" F{f}"
        lines.append(cmd)
        last_xyz = (x, y, nz)

    if strategy == "five_axis_swarf_ac":
        lines.append("G43.4 H01 (5-Axis TCPC Active)")
        n_rows = max(4, int(math.ceil(span_mm / stepover_mm)))
        for r in range(n_rows + 1):
            y = min(span_mm, r * stepover_mm)
            x0, x1 = (0.0, chord_mm) if (r % 2 == 0) else (chord_mm, 0.0)
            a_tilt = 8.0 * math.sin(math.pi * y / span_mm)
            c_rot = 4.0 * math.cos(math.pi * y / span_mm)
            _move("G01", x0, y, -depth_mm * 0.5, plunge_feed, a_tilt, c_rot)
            _move("G01", x1, y, -depth_mm * 0.5, feed, a_tilt, c_rot)
    elif strategy == "contour_2_5d_g41":
        for zs in range(1, n_z_steps + 1):
            z_cur = -min(depth_mm, zs * ap_mm)
            _move("G00", -8.0, -8.0, safe_z_mm)
            _move("G01", -8.0, -8.0, z_cur, plunge_feed)
            lines.append("G41 D01 (Cutter Radius Compensation Left)")
            _move("G01", 0.0, 0.0, z_cur, feed)
            _move("G01", chord_mm, 0.0, z_cur, feed)
            _move("G01", chord_mm, span_mm, z_cur, feed)
            _move("G01", 0.0, span_mm, z_cur, feed)
            _move("G01", 0.0, 0.0, z_cur, feed)
            _move("G40 G01", -6.0, -6.0, z_cur)
            _move("G00", -6.0, -6.0, safe_z_mm)
    else:
        # Adaptive pocket 3-axis with helical ramp entry & inward offset spiral
        r_helix = min(0.4 * tool_d_mm, 2.5)
        cx0, cy0 = 0.5 * chord_mm, 0.5 * span_mm
        for zs in range(1, n_z_steps + 1):
            z_prev = 2.0
            z_cur = -min(depth_mm, zs * ap_mm)
            _move("G00", cx0 + r_helix, cy0, safe_z_mm)
            _move("G00", cx0 + r_helix, cy0, z_prev)
            lines.append(f"G02 X{cx0 + r_helix:.3f} Y{cy0:.3f} Z{z_cur:.3f} I{-r_helix:.3f} J0.000 F{plunge_feed} (Helical Ramp Entry)")
            # Sweep helical arc chords through clamp collision detector
            n_arc_chk = 16
            total_path_mm += math.hypot(math.tau * r_helix, z_cur - z_prev)
            sagitta = r_helix * (1.0 - math.cos(math.pi / n_arc_chk))
            ax_p, ay_p, az_p = cx0 + r_helix, cy0, z_prev
            for ak in range(1, n_arc_chk + 1):
                th = -2.0 * math.pi * (ak / n_arc_chk)
                bx_p = cx0 + r_helix * math.cos(th)
                by_p = cy0 + r_helix * math.sin(th)
                bz_p = z_prev + (z_cur - z_prev) * (ak / n_arc_chk)
                # Arc length is analytic. Fixture proximity uses chords with
                # the maximum sagitta added to the swept tool envelope.
                _check_segment_clamps(ax_p, ay_p, az_p, bx_p, by_p, bz_p, sagitta)
                ax_p, ay_p, az_p = bx_p, by_p, bz_p
            last_xyz = (cx0 + r_helix, cy0, z_cur)
            # Expanding rectangular spiral passes outward to pocket boundary
            for k in range(1, rings + 1):
                hx = min(0.5 * chord_mm - tool_d_mm * 0.5, k * stepover_mm)
                hy = min(0.5 * span_mm - tool_d_mm * 0.5, k * stepover_mm)
                _move("G01", cx0 - hx, cy0 - hy, z_cur, feed)
                _move("G01", cx0 + hx, cy0 - hy, z_cur, feed)
                _move("G01", cx0 + hx, cy0 + hy, z_cur, feed)
                _move("G01", cx0 - hx, cy0 + hy, z_cur, feed)
                _move("G01", cx0 - hx, cy0 - hy, z_cur, feed)
            _move("G00", last_xyz[0], last_xyz[1], safe_z_mm)

    if holes:
        _move("G00", last_xyz[0], last_xyz[1], safe_z_mm)
        lines.append("(Peck Drilling Cycle G83 for Mounting Holes)")
        for hl in holes:
            hx, hy = float(hl["x_mm"]), float(hl["y_mm"])
            hz = -abs(float(hl.get("depth_mm", depth_mm)))
            # Rapid traverse to safe Z above hole + plunge + retract must all clear clamps
            _check_segment_clamps(last_xyz[0], last_xyz[1], last_xyz[2], hx, hy, safe_z_mm)
            _check_segment_clamps(hx, hy, safe_z_mm, hx, hy, hz)
            _check_segment_clamps(hx, hy, hz, hx, hy, safe_z_mm)
            total_path_mm += math.sqrt((hx - last_xyz[0]) ** 2 + (hy - last_xyz[1]) ** 2 + (safe_z_mm - last_xyz[2]) ** 2)
            total_path_mm += 2.0 * abs(safe_z_mm - hz)
            last_xyz = (hx, hy, safe_z_mm)
            lines.append(f"G83 X{hx:.3f} Y{hy:.3f} Z{hz:.3f} R3.000 Q{min(3.0, ap_mm):.3f} F{plunge_feed}")
        lines.append("G80")

    _move("G00", last_xyz[0], last_xyz[1], safe_z_mm)
    lines.append("M05 M09")
    _move("G00", 0.0, 0.0)
    lines.append("M30")
    gcode = "\n".join(lines) + "\n"
    if collision_alerts:
        output_path = None
    if output_path is not None:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(gcode, encoding="utf-8")

    est_cycle_min = (total_path_mm / max(100.0, float(feed))) * 1.15
    return {
        "schema_version": "1.0",
        "part_name": part_name,
        "strategy": strategy,
        "axis_mode": "5-Axis (X,Y,Z,A,C)" if strategy == "five_axis_swarf_ac" else "3-Axis (X,Y,Z)",
        "line_count": len(lines),
        "total_path_mm": round(total_path_mm, 1),
        "estimated_cycle_time_min": round(est_cycle_min, 2),
        "collision_free": len(collision_alerts) == 0,  # Legacy field, limited to the scope below.
        "fixture_data_supplied": bool(clamps),
        "machine_clearance_verified": False,
        "collision_scope": "Screening against supplied cylindrical clamps only. No holder, machine or stock simulation.",
        "classification": "SIMULATION_EXAMPLE_ONLY",
        "export_status": "REFUSED_CLAMP_CONFLICT" if collision_alerts else ("PREVIEW_WRITTEN" if output_path else "IN_MEMORY"),
        "nominal_pocket_mm": {"chord": chord_mm, "span": span_mm, "depth": depth_mm},
        "collision_alerts": collision_alerts,
        "machining_physics": phys,
        "dfm_audit": dfm,
        "gcode_preview": lines[:14],
        "output_path": str(output_path) if output_path else None,
    }
