"""Open-source aerospace ecosystem bridges:
- OpenVSP (.vsp3) XML geometry reader & exporter
- XFOIL / XFLR5 (.pol) airfoil polar parser & formatter
- ArduPilot / PX4 (.param & telemetry .csv) parser & validator
- Betaflight Blackbox decoded CSV analyzer
- ParaView (.pvd) transient multi-timestep VTK collection exporter
"""

from __future__ import annotations

import csv
import io
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any
from xml.sax.saxutils import escape


def _find_parm_val(elem: ET.Element, parm_name: str, default: float = 0.0) -> float:
    for node in elem.iter(parm_name):
        val = node.attrib.get("Value")
        if val is not None:
            try:
                return float(val)
            except ValueError:
                pass
        if node.text:
            try:
                return float(node.text.strip())
            except ValueError:
                pass
    return default


def parse_openvsp_vsp3(xml_text: str) -> dict[str, Any]:
    """Parse an OpenVSP .vsp3 XML file into structured aerospace geometry metadata."""
    root = ET.fromstring(xml_text)
    components: list[dict[str, Any]] = []
    wing_span_total = 0.0
    wing_area_total = 0.0
    fuselage_len_max = 0.0
    prop_diam_max = 0.0

    for geom in root.iter("Geom"):
        gbase = geom.find("GeomBase")
        name = "Unnamed"
        type_name = "Unknown"
        if gbase is not None:
            name = (gbase.findtext("Name") or "Unnamed").strip()
            type_name = (gbase.findtext("TypeName") or "Unknown").strip()
        else:
            name = (geom.findtext("Name") or "Unnamed").strip()
            type_name = (geom.findtext("TypeName") or geom.attrib.get("Type", "Unknown")).strip()

        xloc = _find_parm_val(geom, "X_Location", 0.0)
        yloc = _find_parm_val(geom, "Y_Location", 0.0)
        zloc = _find_parm_val(geom, "Z_Location", 0.0)
        comp: dict[str, Any] = {
            "name": name,
            "type": type_name,
            "location_m": [xloc, yloc, zloc],
        }
        t_low = type_name.lower()
        if "wing" in t_low:
            span = _find_parm_val(geom, "TotalSpan", _find_parm_val(geom, "Span", 0.0))
            area = _find_parm_val(geom, "TotalArea", _find_parm_val(geom, "Area", 0.0))
            if span <= 0.0:
                sec_span = sum(_find_parm_val(xs, "Span", 0.0) for xs in geom.iter("XSec"))
                span = 2.0 * sec_span if sec_span > 0.0 else 0.0
            sweep = _find_parm_val(geom, "Sweep", 0.0)
            root_c = _find_parm_val(geom, "Root_Chord", 0.0)
            tip_c = _find_parm_val(geom, "Tip_Chord", 0.0)
            if area <= 0.0 and span > 0.0 and (root_c + tip_c) > 0.0:
                area = 0.5 * (root_c + tip_c) * span
            wing_span_total = max(wing_span_total, span)
            wing_area_total += area
            comp.update({"span_m": span, "area_m2": area, "sweep_deg": sweep, "root_chord_m": root_c, "tip_chord_m": tip_c})
        elif "fuselage" in t_low or "pod" in t_low:
            length = _find_parm_val(geom, "Length", 0.0)
            diam = _find_parm_val(geom, "FineRatio", 0.0)
            fuselage_len_max = max(fuselage_len_max, length)
            comp.update({"length_m": length, "fineness": diam})
        elif "prop" in t_low:
            diam = _find_parm_val(geom, "Diameter", 0.0)
            blades = int(round(_find_parm_val(geom, "NumBlade", 2.0)))
            prop_diam_max = max(prop_diam_max, diam)
            comp.update({"diameter_m": diam, "num_blades": blades})
        components.append(comp)

    ar = (wing_span_total * wing_span_total / wing_area_total) if wing_area_total > 1e-9 else 0.0
    return {
        "valid": len(components) > 0,
        "format": "OpenVSP_vsp3",
        "component_count": len(components),
        "components": components,
        "wing_span_m": round(wing_span_total, 6),
        "wing_area_m2": round(wing_area_total, 6),
        "aspect_ratio": round(ar, 4),
        "fuselage_length_m": round(fuselage_len_max, 6),
        "prop_diameter_m": round(prop_diam_max, 6),
    }


def export_openvsp_vsp3(spec: dict[str, Any]) -> str:
    """Export an Aerodynamics Lab vehicle config as valid OpenVSP .vsp3 XML."""
    name = escape(str(spec.get("name", "AerolabVehicle")))
    span = float(spec.get("wingspan_m", 2.0))
    root_c = float(spec.get("root_chord_m", 0.28))
    tip_c = float(spec.get("tip_chord_m", 0.16))
    sweep = float(spec.get("sweep_deg", 12.0))
    area = 0.5 * (root_c + tip_c) * span
    fuse_len = float(spec.get("fuselage_length_m", 1.35))
    prop_d = float(spec.get("prop_diameter_m", 0.38))
    blades = int(spec.get("prop_blades", 2))

    return (
        '<?xml version="1.0"?>\n'
        '<Vsp_Geometry>\n'
        '  <Version>5</Version>\n'
        '  <Vehicle>\n'
        f'    <ParmContainer><Name>{name}</Name></ParmContainer>\n'
        '    <Geom>\n'
        '      <GeomBase><Name>MainWing</Name><TypeName>Wing</TypeName></GeomBase>\n'
        '      <ParmContainer>\n'
        '        <XForm><X_Location Value="0.35"/><Y_Location Value="0.0"/><Z_Location Value="0.05"/></XForm>\n'
        f'        <WingGeom><TotalSpan Value="{span:.6f}"/><TotalArea Value="{area:.6f}"/></WingGeom>\n'
        f'        <XSecCurve><Sweep Value="{sweep:.4f}"/><Root_Chord Value="{root_c:.6f}"/><Tip_Chord Value="{tip_c:.6f}"/></XSecCurve>\n'
        '      </ParmContainer>\n'
        '    </Geom>\n'
        '    <Geom>\n'
        '      <GeomBase><Name>Fuselage</Name><TypeName>Fuselage</TypeName></GeomBase>\n'
        '      <ParmContainer>\n'
        '        <XForm><X_Location Value="0.0"/><Y_Location Value="0.0"/><Z_Location Value="0.0"/></XForm>\n'
        f'        <FuselageGeom><Length Value="{fuse_len:.6f}"/></FuselageGeom>\n'
        '      </ParmContainer>\n'
        '    </Geom>\n'
        '    <Geom>\n'
        '      <GeomBase><Name>MainProp</Name><TypeName>Propeller</TypeName></GeomBase>\n'
        '      <ParmContainer>\n'
        f'        <PropGeom><Diameter Value="{prop_d:.6f}"/><NumBlade Value="{blades}"/></PropGeom>\n'
        '      </ParmContainer>\n'
        '    </Geom>\n'
        '  </Vehicle>\n'
        '</Vsp_Geometry>\n'
    )


def parse_xfoil_polar(pol_text: str) -> dict[str, Any]:
    """Parse an XFOIL / XFLR5 ASCII .pol polar table into verified aerodynamic summary."""
    mach = 0.0
    re_num = 0.0
    ncrit = 9.0
    airfoil = "Unknown"
    rows: list[dict[str, float]] = []

    for raw in pol_text.splitlines():
        s = raw.strip()
        if not s:
            continue
        if "Calculated polar for:" in s:
            airfoil = s.split("Calculated polar for:", 1)[1].strip()
            continue
        m_mach = re.search(r"Mach\s*=\s*([0-9eE.+-]+)", s)
        if m_mach:
            mach = float(m_mach.group(1))
        m_re = re.search(r"Re\s*=\s*([0-9.]+)\s*(?:e\s*([+-]?\d+))?", s, re.IGNORECASE)
        if m_re:
            base = float(m_re.group(1))
            exp = int(m_re.group(2)) if m_re.group(2) else 0
            re_num = base * (10.0 ** exp)
        m_nc = re.search(r"Ncrit\s*=\s*([0-9.]+)", s)
        if m_nc:
            ncrit = float(m_nc.group(1))
        if s[0] in "-+0123456789." and not s.startswith("---"):
            parts = s.split()
            if len(parts) >= 4:
                try:
                    alpha = float(parts[0])
                    cl = float(parts[1])
                    cd = float(parts[2])
                    cdp = float(parts[3])
                    cm = float(parts[4]) if len(parts) >= 5 else 0.0
                    top_xtr = float(parts[5]) if len(parts) >= 6 else 1.0
                    bot_xtr = float(parts[6]) if len(parts) >= 7 else 1.0
                    rows.append(
                        {
                            "alpha_deg": alpha,
                            "cl": cl,
                            "cd": cd,
                            "cdp": cdp,
                            "cm": cm,
                            "top_xtr": top_xtr,
                            "bot_xtr": bot_xtr,
                        }
                    )
                except ValueError:
                    continue

    if not rows:
        return {"valid": False, "airfoil": airfoil, "points": 0}

    rows.sort(key=lambda r: r["alpha_deg"])
    best_cl = max(rows, key=lambda r: r["cl"])
    min_cd = min(rows, key=lambda r: r["cd"])
    best_ld = max(rows, key=lambda r: r["cl"] / max(1e-6, r["cd"]))
    return {
        "valid": True,
        "airfoil": airfoil,
        "mach": mach,
        "reynolds": re_num,
        "ncrit": ncrit,
        "points": len(rows),
        "cl_max": best_cl["cl"],
        "alpha_stall_deg": best_cl["alpha_deg"],
        "cd_min": min_cd["cd"],
        "ld_max": round(best_ld["cl"] / max(1e-6, best_ld["cd"]), 4),
        "alpha_ld_max_deg": best_ld["alpha_deg"],
        "rows": rows,
    }


def format_xfoil_polar(
    name: str,
    re_num: float,
    mach: float,
    rows: list[dict[str, float]],
    ncrit: float = 9.0,
) -> str:
    """Format an XFOIL-compatible ASCII .pol polar table."""
    exp = int(math.floor(math.log10(max(1.0, re_num))))
    mant = re_num / (10.0 ** exp)
    lines = [
        f" Calculated polar for: {name}",
        "",
        " 1 1 Reynolds number fixed          Mach number fixed",
        f" xtrf =   1.000 (top)        1.000 (bottom)",
        f" Mach =   {mach:6.3f}     Re =   {mant:6.3f} e {exp:d}     Ncrit =   {ncrit:5.3f}",
        "",
        "  alpha    CL        CD       CDp       CM     Top_Xtr  Bot_Xtr",
        " ------ -------- --------- --------- -------- -------- --------",
    ]
    for r in rows:
        lines.append(
            f" {r['alpha_deg']:6.3f} {r['cl']:8.4f} {r['cd']:9.5f} {r.get('cdp', r['cd'] * 0.4):9.5f}"
            f" {r.get('cm', 0.0):8.4f} {r.get('top_xtr', 0.5):8.4f} {r.get('bot_xtr', 0.8):8.4f}"
        )
    return "\n".join(lines) + "\n"


def parse_ardupilot_param(param_text: str) -> dict[str, Any]:
    """Parse ArduPilot / MissionPlanner / PX4 .param configuration text."""
    params: dict[str, float] = {}
    for raw in param_text.splitlines():
        s = raw.strip()
        if not s or s.startswith("#") or s.startswith("//"):
            continue
        sep = "," if "," in s else None
        parts = [p.strip() for p in (s.split(sep) if sep else s.split())]
        if len(parts) >= 2:
            try:
                params[parts[0]] = float(parts[1])
            except ValueError:
                continue

    roll_pid = {
        "P": params.get("ATC_RAT_RLL_P", params.get("MC_ROLLRATE_P", 0.0)),
        "I": params.get("ATC_RAT_RLL_I", params.get("MC_ROLLRATE_I", 0.0)),
        "D": params.get("ATC_RAT_RLL_D", params.get("MC_ROLLRATE_D", 0.0)),
    }
    pitch_pid = {
        "P": params.get("ATC_RAT_PIT_P", params.get("MC_PITCHRATE_P", 0.0)),
        "I": params.get("ATC_RAT_PIT_I", params.get("MC_PITCHRATE_I", 0.0)),
        "D": params.get("ATC_RAT_PIT_D", params.get("MC_PITCHRATE_D", 0.0)),
    }
    yaw_pid = {
        "P": params.get("ATC_RAT_YAW_P", params.get("MC_YAWRATE_P", 0.0)),
        "I": params.get("ATC_RAT_YAW_I", params.get("MC_YAWRATE_I", 0.0)),
        "D": params.get("ATC_RAT_YAW_D", params.get("MC_YAWRATE_D", 0.0)),
    }
    return {
        "valid": len(params) > 0,
        "format": "ArduPilot_PX4_Param",
        "param_count": len(params),
        "roll_rate_pid": roll_pid,
        "pitch_rate_pid": pitch_pid,
        "yaw_rate_pid": yaw_pid,
        "params": params,
    }


def parse_px4_log_csv(csv_text: str) -> dict[str, Any]:
    """Parse PX4 ULog CSV export / ArduPilot DataFlash CSV telemetry rows."""
    reader = csv.DictReader(io.StringIO(csv_text.strip()))
    if not reader.fieldnames:
        return {"valid": False, "rows": 0}
    fields = [f.strip() for f in reader.fieldnames]
    rows = []
    for row in reader:
        parsed = {}
        for k, v in row.items():
            if k is None or v is None:
                continue
            try:
                parsed[k.strip()] = float(v.strip())
            except ValueError:
                pass
        if parsed:
            rows.append(parsed)
    if not rows:
        return {"valid": False, "rows": 0}

    alt_key = next((k for k in ("alt", "z", "altitude_m", "local_pos_z") if k in rows[0]), None)
    max_alt = max((abs(r[alt_key]) for r in rows if alt_key in r), default=0.0)
    t_key = next((k for k in ("timestamp", "time_s", "TimeUS") if k in rows[0]), None)
    dur_s = 0.0
    if t_key:
        vals = [r[t_key] for r in rows if t_key in r]
        if vals:
            scale = 1e-6 if ("US" in t_key or max(vals) > 1e5) else 1.0
            dur_s = (max(vals) - min(vals)) * scale
    return {
        "valid": True,
        "format": "PX4_ArduPilot_CSV",
        "columns": fields,
        "rows": len(rows),
        "duration_s": round(dur_s, 4),
        "max_altitude_m": round(max_alt, 4),
    }


def parse_betaflight_blackbox_csv(csv_text: str) -> dict[str, Any]:
    """Parse decoded Betaflight Blackbox CSV logs (loop rate, gyro RMS, motors, vbat)."""
    lines = [ln for ln in csv_text.splitlines() if ln.strip()]
    header_idx = 0
    for idx, ln in enumerate(lines):
        if "loopIteration" in ln or "gyroADC" in ln:
            header_idx = idx
            break
    body = "\n".join(lines[header_idx:])
    reader = csv.DictReader(io.StringIO(body))
    if not reader.fieldnames:
        return {"valid": False, "samples": 0}

    times_us: list[float] = []
    gyro_sq_sum = 0.0
    gyro_peak = 0.0
    motor_keys = [f for f in reader.fieldnames if f and "motor[" in f]
    motor_max = 0.0
    vbat_min = 1e9
    n = 0

    for r in reader:
        clean = {k.strip().strip('"'): v.strip().strip('"') for k, v in r.items() if k and v is not None}
        t_val = clean.get("time (us)") or clean.get("time")
        if t_val is not None:
            try:
                times_us.append(float(t_val))
            except ValueError:
                pass
        for g_key in ("gyroADC[0]", "gyroADC[1]", "gyroADC[2]"):
            if g_key in clean:
                try:
                    gv = abs(float(clean[g_key]))
                    gyro_sq_sum += gv * gv
                    gyro_peak = max(gyro_peak, gv)
                except ValueError:
                    pass
        for mk in motor_keys:
            mk_c = mk.strip().strip('"')
            if mk_c in clean:
                try:
                    motor_max = max(motor_max, float(clean[mk_c]))
                except ValueError:
                    pass
        for vk in ("vbatLatest (V)", "vbatLatest"):
            if vk in clean:
                try:
                    vb = float(clean[vk])
                    if vb > 1.0:
                        vbat_min = min(vbat_min, vb)
                except ValueError:
                    pass
        n += 1

    if n == 0:
        return {"valid": False, "samples": 0}

    loop_hz = 0.0
    if len(times_us) >= 2 and times_us[-1] > times_us[0]:
        dt_avg = (times_us[-1] - times_us[0]) / max(1, len(times_us) - 1)
        if dt_avg > 0.0:
            loop_hz = 1.0e6 / dt_avg

    return {
        "valid": True,
        "format": "Betaflight_Blackbox_CSV",
        "samples": n,
        "loop_rate_hz": round(loop_hz, 2),
        "gyro_rms_dps": round(math.sqrt(gyro_sq_sum / max(1, 3 * n)), 4),
        "gyro_peak_dps": round(gyro_peak, 4),
        "motor_max_cmd": round(motor_max, 2),
        "vbat_min_v": round(vbat_min if vbat_min < 1e8 else 0.0, 3),
    }


def export_paraview_pvd(
    timesteps_and_files: list[tuple[float, str]],
    pvd_path: Path | None = None,
) -> str:
    """Generate a ParaView .pvd XML collection referencing transient VTK/VTU/VTP files."""
    lines = [
        '<?xml version="1.0"?>',
        '<VTKFile type="Collection" version="0.1" byte_order="LittleEndian">',
        '  <Collection>',
    ]
    for t_val, fname in timesteps_and_files:
        safe_f = escape(str(fname))
        lines.append(f'    <DataSet timestep="{float(t_val):.6f}" group="" part="0" file="{safe_f}"/>')
    lines.extend(["  </Collection>", "</VTKFile>"])
    xml_out = "\n".join(lines) + "\n"
    if pvd_path is not None:
        pvd_path.parent.mkdir(parents=True, exist_ok=True)
        pvd_path.write_text(xml_out, encoding="utf-8")
    return xml_out
