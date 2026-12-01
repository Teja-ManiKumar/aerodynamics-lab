"""ECAD-MCAD Co-Design: IDF 3.0 (.emn/.emp) Importer/Exporter, 3D OCCT PCB Builder, Keepout & Enclosure DRC."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any


def parse_idf_emn_emp(emn_text: str, emp_text: str = "") -> dict[str, Any]:
    """Parse IDF 3.0 board outline (.emn) and electrical package definitions (.emp) into SI CAD spec."""
    section = ""
    board_thickness_mm = 1.6
    outline_mm: list[list[float]] = []
    holes: list[dict[str, Any]] = []
    placements: list[dict[str, Any]] = []
    keepouts: list[dict[str, Any]] = []
    pkg_defs: dict[str, dict[str, float]] = {}

    # Parse EMP package geometry heights/sizes
    cur_pkg: str | None = None
    emp_pts: list[tuple[float, float]] = []
    emp_h = 2.0
    for raw_line in emp_text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        if line == ".ELECTRICAL":
            cur_pkg = "__NEXT__"
            emp_pts = []
            emp_h = 2.0
            continue
        if line == ".END_ELECTRICAL":
            if cur_pkg and cur_pkg != "__NEXT__" and emp_pts:
                xs = [p[0] for p in emp_pts]
                ys = [p[1] for p in emp_pts]
                pkg_defs[cur_pkg] = {
                    "width_mm": max(1.0, max(xs) - min(xs)),
                    "length_mm": max(1.0, max(ys) - min(ys)),
                    "height_mm": max(0.5, emp_h),
                }
            cur_pkg = None
            continue
        toks = line.split()
        if cur_pkg == "__NEXT__":
            cur_pkg = toks[0]
            if len(toks) >= 4:
                emp_h = float(toks[3])
        elif cur_pkg:
            if len(toks) >= 3:
                emp_pts.append((float(toks[1]), float(toks[2])))

    # Parse EMN board & component placement
    lines = [ln.strip() for ln in emn_text.splitlines() if ln.strip() and not ln.strip().startswith("#")]
    i = 0
    while i < len(lines):
        line = lines[i]
        if line.startswith("."):
            if line.startswith(".END_"):
                section = ""
            else:
                section = line
            i += 1
            continue
        toks = line.split()
        if section == ".BOARD_OUTLINE":
            if len(toks) == 1:
                board_thickness_mm = float(toks[0])
            elif len(toks) >= 3:
                outline_mm.append([float(toks[1]), float(toks[2])])
        elif section == ".DRILLED_HOLES" and len(toks) >= 3:
            holes.append({"diam_mm": float(toks[0]), "x_mm": float(toks[1]), "y_mm": float(toks[2])})
        elif section in {".PLACE_KEEPOUT", ".ROUTE_KEEPOUT"} and len(toks) >= 3:
            keepouts.append({"x_mm": float(toks[1]), "y_mm": float(toks[2])})
        elif section == ".PLACEMENT" and len(toks) >= 3:
            pkg = toks[0]
            refdes = toks[2] if len(toks) >= 3 else f"U{len(placements) + 1}"
            if i + 1 < len(lines) and not lines[i + 1].startswith("."):
                ptoks = lines[i + 1].split()
                i += 1
                x_mm = float(ptoks[0])
                y_mm = float(ptoks[1])
                rot_deg = float(ptoks[3]) if len(ptoks) >= 4 else 0.0
                side = ptoks[4].upper() if len(ptoks) >= 5 else "TOP"
            else:
                x_mm, y_mm, rot_deg, side = 0.0, 0.0, 0.0, "TOP"
            dims = pkg_defs.get(pkg, {"width_mm": 8.0, "length_mm": 8.0, "height_mm": 2.4})
            placements.append({
                "refdes": refdes,
                "package": pkg,
                "x_mm": x_mm,
                "y_mm": y_mm,
                "rot_deg": rot_deg,
                "side": side,
                "width_mm": dims["width_mm"],
                "length_mm": dims["length_mm"],
                "height_mm": dims["height_mm"],
                "power_w": 0.25,
            })
        i += 1

    return {
        "schema_version": "1.0",
        "board_thickness_mm": board_thickness_mm,
        "outline_mm": outline_mm,
        "holes": holes,
        "components": placements,
        "keepout_points_mm": keepouts,
    }


def export_idf_emn_emp(spec: dict[str, Any], out_dir: Path, stem: str = "flight_controller") -> dict[str, str]:
    """Export clean IDF 3.0 .emn board/placement and .emp package files."""
    out_dir.mkdir(parents=True, exist_ok=True)
    emn_path = out_dir / f"{stem}.emn"
    emp_path = out_dir / f"{stem}.emp"

    w_mm = float(spec.get("board_width_mm", 84.0))
    h_mm = float(spec.get("board_length_mm", 44.0))
    t_mm = float(spec.get("board_thickness_mm", 1.6))
    outline = spec.get("outline_mm") or [[-0.5 * w_mm, -0.5 * h_mm], [0.5 * w_mm, -0.5 * h_mm],
                                        [0.5 * w_mm, 0.5 * h_mm], [-0.5 * w_mm, 0.5 * h_mm]]
    holes = spec.get("holes", [])
    comps = spec.get("components", [])

    emn_lines = [
        ".HEADER",
        "BOARD_FILE 3.0 \"AerodynamicsLab ECAD\" 2026/12/01.00:00:00 1",
        f"{stem}.emn MM",
        ".END_HEADER",
        ".BOARD_OUTLINE",
        f"{t_mm:.3f}",
    ]
    for pt in outline:
        emn_lines.append(f"0 {float(pt[0]):.3f} {float(pt[1]):.3f} 0")
    emn_lines.append(f"0 {float(outline[0][0]):.3f} {float(outline[0][1]):.3f} 0")
    emn_lines.append(".END_BOARD_OUTLINE")
    emn_lines.append(".DRILLED_HOLES")
    for hole in holes:
        emn_lines.append(f"{float(hole['diam_mm']):.3f} {float(hole['x_mm']):.3f} {float(hole['y_mm']):.3f} NPTH BOARD")
    emn_lines.append(".END_DRILLED_HOLES")
    emn_lines.append(".PLACEMENT")
    for c in comps:
        pkg = str(c.get("package", "QFP_64"))
        ref = str(c.get("refdes", "U1"))
        emn_lines.append(f"{pkg} {pkg} {ref}")
        emn_lines.append(f"{float(c.get('x_mm', 0.0)):.3f} {float(c.get('y_mm', 0.0)):.3f} 0.000 {float(c.get('rot_deg', 0.0)):.2f} {str(c.get('side', 'TOP')).upper()} PLACED")
    emn_lines.append(".END_PLACEMENT")
    emn_path.write_text("\n".join(emn_lines) + "\n", encoding="utf-8")

    emp_lines = [".HEADER", "LIBRARY_FILE 3.0 \"AerodynamicsLab ECAD\" 2026/12/01.00:00:00 1", ".END_HEADER"]
    seen_pkgs: set[str] = set()
    for c in comps:
        pkg = str(c.get("package", "QFP_64"))
        if pkg in seen_pkgs:
            continue
        seen_pkgs.add(pkg)
        pw = 0.5 * float(c.get("width_mm", 8.0))
        pl = 0.5 * float(c.get("length_mm", 8.0))
        ph = float(c.get("height_mm", 2.2))
        emp_lines.extend([
            ".ELECTRICAL",
            f"{pkg} {pkg} MM {ph:.3f}",
            f"0 {-pw:.3f} {-pl:.3f} 0",
            f"0 {pw:.3f} {-pl:.3f} 0",
            f"0 {pw:.3f} {pl:.3f} 0",
            f"0 {-pw:.3f} {pl:.3f} 0",
            f"0 {-pw:.3f} {-pl:.3f} 0",
            ".END_ELECTRICAL",
        ])
    emp_path.write_text("\n".join(emp_lines) + "\n", encoding="utf-8")
    return {"emn": str(emn_path), "emp": str(emp_path)}


def build_ecad_pcb_occt(spec: dict[str, Any], export_dir: Path | None = None) -> dict[str, Any]:
    """Build exact 3D OCCT PCB + drilled holes + components, run MCAD keepout/enclosure DRC, and export XCAF STEP."""
    import cadquery as cq
    from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopLoc import TopLoc_Location
    from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_DocumentTool
    from OCP.gp import gp_Trsf, gp_Vec

    board_name = str(spec.get("board_name", "Flight_Controller_PCB")).strip() or "Flight_Controller_PCB"
    t_mm = max(0.4, float(spec.get("board_thickness_mm", 1.6)))
    w_mm = max(10.0, float(spec.get("board_width_mm", 84.0)))
    h_mm = max(10.0, float(spec.get("board_length_mm", 44.0)))
    outline = spec.get("outline_mm") or [[-0.5 * w_mm, -0.5 * h_mm], [0.5 * w_mm, -0.5 * h_mm],
                                        [0.5 * w_mm, 0.5 * h_mm], [-0.5 * w_mm, 0.5 * h_mm]]
    holes = spec.get("holes", [])
    comps = spec.get("components", [])
    enclosure_top_z_mm = float(spec.get("enclosure_top_clearance_mm", 18.0))
    enclosure_bot_z_mm = float(spec.get("enclosure_bot_clearance_mm", 8.0))

    pts = [(float(p[0]), float(p[1])) for p in outline]
    board_solid = cq.Workplane("XY").polyline(pts).close().extrude(t_mm).val()
    for hl in holes:
        r_hl = 0.5 * max(0.5, float(hl.get("diam_mm", 3.2)))
        cx, cy = float(hl["x_mm"]), float(hl["y_mm"])
        cyl = cq.Workplane("XY").center(cx, cy).circle(r_hl).extrude(t_mm + 2.0).translate(cq.Vector(0, 0, -1.0)).val()
        board_solid = board_solid.cut(cyl)

    # 3D ECAD-MCAD DRC checks
    drc_violations: list[str] = []
    total_power_w = 0.0
    xs_o = [p[0] for p in pts]
    ys_o = [p[1] for p in pts]
    bx0, bx1, by0, by1 = min(xs_o), max(xs_o), min(ys_o), max(ys_o)
    board_area_cm2 = max(0.1, ((bx1 - bx0) * (by1 - by0)) * 0.01)

    for idx, c in enumerate(comps):
        ref = str(c.get("refdes", f"U{idx+1}"))
        cx, cy = float(c.get("x_mm", 0.0)), float(c.get("y_mm", 0.0))
        cw, cl = float(c.get("width_mm", 8.0)), float(c.get("length_mm", 8.0))
        ch = float(c.get("height_mm", 2.4))
        side = str(c.get("side", "TOP")).upper()
        total_power_w += max(0.0, float(c.get("power_w", 0.2)))

        if cx - 0.5 * cw < bx0 or cx + 0.5 * cw > bx1 or cy - 0.5 * cl < by0 or cy + 0.5 * cl > by1:
            drc_violations.append(f"{ref}: overhangs PCB outline edge")
        if side == "TOP" and ch > enclosure_top_z_mm:
            drc_violations.append(f"{ref}: height {ch:.1f}mm exceeds top enclosure {enclosure_top_z_mm:.1f}mm")
        if side == "BOTTOM" and ch > enclosure_bot_z_mm:
            drc_violations.append(f"{ref}: height {ch:.1f}mm exceeds bottom enclosure {enclosure_bot_z_mm:.1f}mm")
        for h_idx, hl in enumerate(holes):
            keep_r = 0.5 * float(hl.get("diam_mm", 3.2)) + 1.2
            if math.hypot(cx - float(hl["x_mm"]), cy - float(hl["y_mm"])) < keep_r + 0.5 * min(cw, cl):
                drc_violations.append(f"{ref}: intrudes on mounting hole #{h_idx} keepout")
        for j in range(idx + 1, len(comps)):
            c2 = comps[j]
            if str(c2.get("side", "TOP")).upper() != side:
                continue
            if (abs(cx - float(c2.get("x_mm", 0.0))) < 0.5 * (cw + float(c2.get("width_mm", 8.0))) - 0.2 and
                    abs(cy - float(c2.get("y_mm", 0.0))) < 0.5 * (cl + float(c2.get("length_mm", 8.0))) - 0.2):
                drc_violations.append(f"{ref} overlaps {c2.get('refdes', f'U{j+1}')} on {side}")

    # Build XCAF assembly STEP
    step_path: str | None = None
    if export_dir is not None:
        export_dir.mkdir(parents=True, exist_ok=True)
        doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
        shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
        color_tool = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
        root_lbl = shape_tool.NewShape()
        TDataStd_Name.Set_s(root_lbl, TCollection_ExtendedString(board_name))

        fr4_lbl = shape_tool.AddShape(board_solid.wrapped, False)
        TDataStd_Name.Set_s(fr4_lbl, TCollection_ExtendedString("FR4_Substrate"))
        color_tool.SetColor(fr4_lbl, Quantity_Color(0.08, 0.38, 0.18, Quantity_TOC_RGB), XCAFDoc_ColorGen)
        shape_tool.AddComponent(root_lbl, fr4_lbl, TopLoc_Location(gp_Trsf()))

        for idx, c in enumerate(comps):
            ref = str(c.get("refdes", f"U{idx+1}"))
            cw = max(1.0, float(c.get("width_mm", 8.0)))
            cl = max(1.0, float(c.get("length_mm", 8.0)))
            ch = max(0.5, float(c.get("height_mm", 2.4)))
            cx, cy = float(c.get("x_mm", 0.0)), float(c.get("y_mm", 0.0))
            side = str(c.get("side", "TOP")).upper()
            cz = (t_mm + 0.5 * ch) if side == "TOP" else (-0.5 * ch)
            c_box = cq.Workplane("XY").box(cw, cl, ch).val()
            clbl = shape_tool.AddShape(c_box.wrapped, False)
            TDataStd_Name.Set_s(clbl, TCollection_ExtendedString(f"{ref}_{c.get('package', 'IC')}"))
            color_tool.SetColor(clbl, Quantity_Color(0.15, 0.16, 0.19, Quantity_TOC_RGB), XCAFDoc_ColorGen)
            trsf = gp_Trsf()
            trsf.SetTranslationPart(gp_Vec(cx, cy, cz))
            shape_tool.AddComponent(root_lbl, clbl, TopLoc_Location(trsf))

        shape_tool.UpdateAssemblies()
        sp = export_dir / f"{board_name.lower()}.step"
        writer = STEPCAFControl_Writer()
        writer.SetNameMode(True)
        writer.SetColorMode(True)
        writer.Transfer(doc, STEPControl_AsIs)
        if int(writer.Write(str(sp))) == 1:
            step_path = str(sp)

    return {
        "schema_version": "1.0",
        "board_name": board_name,
        "board_thickness_mm": t_mm,
        "hole_count": len(holes),
        "component_count": len(comps),
        "total_power_w": round(total_power_w, 3),
        "power_density_w_cm2": round(total_power_w / board_area_cm2, 4),
        "drc_passed": len(drc_violations) == 0,
        "drc_violations": drc_violations,
        "step_path": step_path,
    }
