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
from xml.sax.saxutils import escape, quoteattr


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
    """Summarize supplied samples only. A maximum in a polar does not establish stall."""
    meta: dict[str, float | None] = {"mach": None, "reynolds": None, "ncrit": None}
    airfoil = "Unknown"
    rows: list[dict[str, float]] = []
    keys = ["alpha_deg", "cl", "cd", "cdp", "cm"]
    names = {"alpha": "alpha_deg", "CL": "cl", "CD": "cd", "CDp": "cdp", "CM": "cm",
             "Top_Xtr": "top_xtr", "Bot_Xtr": "bot_xtr"}
    try:
        for raw in pol_text.splitlines():
            s = raw.strip()
            if not s or s.startswith("--") or "Reynolds number" in s:
                continue
            if s.startswith("Calculated polar for:"):
                airfoil = s.split(":", 1)[1].strip()
                continue
            if s.startswith(("Mach", "Re ", "Re=", "Ncrit")):
                header = re.sub(r"(?<=\d)\s*[eE]\s*(?=[+-]?\d)", "e", s)
                for label, key in (("Mach", "mach"), ("Re", "reynolds"), ("Ncrit", "ncrit")):
                    match = re.search(rf"\b{label}\s*=\s*(\S+)", header)
                    if match:
                        value = float(match[1])
                        if not math.isfinite(value) or value < 0 or (key == "reynolds" and not value):
                            raise ValueError("Invalid polar metadata")
                        meta[key] = value
                continue
            if s.startswith("alpha "):
                labels = s.split()
                if labels[:3] != ["alpha", "CL", "CD"] or len(set(labels)) != len(labels):
                    raise ValueError("Unsupported polar columns")
                keys = [names.get(key, key) for key in labels]
                continue
            if s[0] not in "-+0123456789." and not s.lower().startswith(("nan", "inf")):
                continue
            values = list(map(float, s.split()))
            if len(values) < len(keys) or not all(map(math.isfinite, values)):
                raise ValueError("Missing or invalid polar row")
            if values[2] <= 0 or not math.isfinite(values[1] / values[2]):
                raise ValueError("Unsupported drag")
            rows.append(dict(zip(keys, values)))
    except (ValueError, OverflowError) as exc:
        return {"valid": False, "airfoil": airfoil, "points": 0, "error": str(exc)}
    if not rows:
        return {"valid": False, "airfoil": airfoil, "points": 0, "error": "No valid polar rows found"}

    best_cl = max(rows, key=lambda r: r["cl"])
    best_ld = max(rows, key=lambda r: r["cl"] / r["cd"])
    return {
        "valid": True, "airfoil": airfoil, **meta, "points": len(rows),
        "cl_max": best_cl["cl"], "alpha_at_cl_max_deg": best_cl["alpha_deg"],
        "alpha_stall_deg": None, "cd_min": min(r["cd"] for r in rows),
        "ld_max": best_ld["cl"] / best_ld["cd"], "alpha_ld_max_deg": best_ld["alpha_deg"],
        "rows": rows,
    }


def format_xfoil_polar(
    name: str,
    re_num: float,
    mach: float,
    rows: list[dict[str, float]],
    ncrit: float = 9.0,
) -> str:
    """Write a polar subset. Omit unavailable columns without inventing aerodynamic values."""
    if not rows or re_num <= 0 or not all(math.isfinite(x) and x >= 0 for x in (re_num, mach, ncrit)):
        raise ValueError("Invalid polar conditions")
    if "\n" in name or "\r" in name:
        raise ValueError("Expected a single-line airfoil name")
    keys = ["alpha_deg", "cl", "cd"]
    labels = ["alpha", "CL", "CD"]
    for key, label in (("cdp", "CDp"), ("cm", "CM"), ("top_xtr", "Top_Xtr"), ("bot_xtr", "Bot_Xtr")):
        if any(key in row for row in rows):
            keys.append(key)
            labels.append(label)
    lines = [
        f" Calculated polar for: {name}",
        " 1 1 Reynolds number fixed          Mach number fixed",
        f" Mach = {mach:.17g}     Re = {re_num:.17g}     Ncrit = {ncrit:.17g}",
        "  " + "   ".join(labels),
        " ------ -------- ---------",
    ]
    for row in rows:
        if not all(k in row and math.isfinite(row[k]) for k in keys):
            raise ValueError("Incomplete polar column")
        if row["cd"] <= 0 or not math.isfinite(row["cl"] / row["cd"]):
            raise ValueError("Unsupported drag")
        lines.append(" " + " ".join(f"{row[k]:.17g}" for k in keys))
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


def _flight_rows(text: str, blackbox: bool) -> tuple[list[str], list[dict[str, str]], float]:
    """One decoded time base per file. PX4 timestamp and ArduPilot TimeUS are in µs."""
    reader = csv.reader(io.StringIO(text), strict=True, skipinitialspace=True)
    fields: list[str] = []
    for row in reader:
        if not row or row[0].startswith("#"):
            continue
        if not blackbox or "loopIteration" in (key.strip() for key in row):
            fields = [key.strip() for key in row]
            break
    if len(fields) < 2 or len(fields) != len(set(fields)) or "" in fields:
        raise ValueError("Missing or duplicate column")
    scales = {"timestamp": 1e-6, "TimeUS": 1e-6, "time_s": 1.0, "time (us)": 1e-6}
    if blackbox:
        scales["time"] = 1e-6
    clock, = (key for key in fields if key in scales)
    rows = []
    previous = -1.0
    for values in reader:
        if not values:
            continue
        row = dict(zip(fields, values, strict=True))
        stamp = float(row[clock])
        if not math.isfinite(stamp) or stamp < 0 or stamp <= previous:
            raise ValueError("Invalid timestamp sequence")
        rows.append(row)
        previous = stamp
    if len(rows) < 2:
        raise ValueError("Insufficient samples")
    duration = (previous - float(rows[0][clock])) * scales[clock]
    if not duration > 0 or not math.isfinite((len(rows) - 1) / duration):
        raise ValueError("Unsupported sample interval")
    return fields, rows, duration


def _samples(rows: list[dict[str, str]], key: str) -> list[float]:
    values = [float(row[key]) for row in rows]
    if not all(map(math.isfinite, values)):
        raise ValueError("Nonfinite signal")
    return values


def parse_px4_log_csv(csv_text: str) -> dict[str, Any]:
    """Summarize single-stream decoded PX4/ArduPilot data without guessing axis signs."""
    try:
        fields, rows, duration = _flight_rows(csv_text, False)
        key = next((k for k in ("alt", "Alt", "altitude_m") if k in fields), None)
        altitude = max(_samples(rows, key)) if key else None
    except (csv.Error, ValueError, OverflowError) as exc:
        return {"valid": False, "rows": 0, "error": str(exc)}
    return {
        "valid": True,
        "format": "PX4_ArduPilot_CSV",
        "columns": fields,
        "rows": len(rows),
        "duration_s": duration,
        "max_altitude_m": altitude,
    }


def parse_betaflight_blackbox_csv(csv_text: str) -> dict[str, Any]:
    """Decoded CSV subset. Optional channels without the required units stay unavailable."""
    try:
        fields, rows, duration = _flight_rows(csv_text, True)
        axes = ["gyroADC[0]", "gyroADC[1]", "gyroADC[2]"]
        samples = [v for key in axes if key in fields for v in _samples(rows, key)]
        motors = [v for key in fields if key.startswith("motor[") for v in _samples(rows, key)]
        battery = min(_samples(rows, "vbatLatest (V)")) if "vbatLatest (V)" in fields else None
        if battery is not None and battery < 0:
            raise ValueError("Negative battery voltage")
        rms = math.sqrt(math.fsum(v * v for v in samples) / len(samples)) if samples else None
        if rms is not None and not math.isfinite(rms):
            raise ValueError("RMS overflow")
    except (csv.Error, ValueError, OverflowError) as exc:
        return {"valid": False, "samples": 0, "error": str(exc)}
    return {
        "valid": True,
        "format": "Betaflight_Blackbox_CSV",
        "samples": len(rows),
        "duration_s": duration,
        "loop_rate_hz": (len(rows) - 1) / duration,
        "gyro_rms_dps": rms,
        "gyro_peak_dps": max(map(abs, samples), default=None),
        "motor_max_cmd": max(motors, default=None),
        "vbat_min_v": battery,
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
        t = float(t_val)
        if not math.isfinite(t) or not isinstance(fname, str) or not fname or any(ord(ch) < 32 for ch in fname):
            raise ValueError("ParaView collection entries require finite times and nonempty file names without controls")
        lines.append(f'    <DataSet timestep="{t:.17g}" group="" part="0" file={quoteattr(fname)}/>')
    lines.extend(["  </Collection>", "</VTKFile>"])
    xml_out = "\n".join(lines) + "\n"
    if pvd_path is not None:
        pvd_path.parent.mkdir(parents=True, exist_ok=True)
        pvd_path.write_text(xml_out, encoding="utf-8")
    return xml_out
