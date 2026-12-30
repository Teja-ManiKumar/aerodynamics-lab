"""2D Engineering Drawings (OCCT HLR Visible/Hidden, Section A-A + Cross-Hatch, BOM Balloons, GD&T) & 3D MBD PMI."""

from __future__ import annotations

import json
import math
from html import escape
from pathlib import Path
from typing import Any


def _sample_wire_polylines(occt_shape, *, is_3d_view: bool = False, view_dir=(0, 0, 1)) -> list[list[tuple[float, float]]]:
    """Discretize OCCT HLR or Section edges into 2D polylines in mm."""
    if occt_shape is None or occt_shape.IsNull():
        return []
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRepLib import BRepLib
    from OCP.GCPnts import GCPnts_UniformDeflection
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    BRepLib.BuildCurves3d_s(occt_shape)
    polylines: list[list[tuple[float, float]]] = []
    exp = TopExp_Explorer(occt_shape, TopAbs_EDGE)
    while exp.More():
        edge = TopoDS.Edge_s(exp.Current())
        exp.Next()
        try:
            adapt = BRepAdaptor_Curve(edge)
            disc = GCPnts_UniformDeflection(adapt, 0.25)
            if not disc.IsDone() or disc.NbPoints() < 2:
                continue
            pts: list[tuple[float, float]] = []
            for k in range(1, disc.NbPoints() + 1):
                p = disc.Value(k)
                pts.append((float(p.X()), float(p.Y())))
            if len(pts) >= 2:
                polylines.append(pts)
        except Exception:
            continue
    _ = (is_3d_view, view_dir)
    return polylines


def _hlr_project_shape(solid_wrapped, dir_xyz: tuple[float, float, float], xdir_xyz: tuple[float, float, float]) -> dict[str, Any]:
    """Compute exact Open CASCADE Hidden Line Removal visible & hidden curves for a view."""
    from OCP.HLRAlgo import HLRAlgo_Projector
    from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

    ax = gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(*dir_xyz), gp_Dir(*xdir_xyz))
    algo = HLRBRep_Algo()
    algo.Add(solid_wrapped)
    algo.Projector(HLRAlgo_Projector(ax))
    algo.Update()
    algo.Hide()
    h = HLRBRep_HLRToShape(algo)

    vis = _sample_wire_polylines(h.VCompound()) + _sample_wire_polylines(h.OutLineVCompound())
    hid = _sample_wire_polylines(h.HCompound()) + _sample_wire_polylines(h.OutLineHCompound())
    all_pts = [pt for pl in vis + hid for pt in pl]
    if not all_pts:
        return {"visible": [], "hidden": [], "bbox": [0.0, 0.0, 1.0, 1.0]}
    xs = [p[0] for p in all_pts]
    ys = [p[1] for p in all_pts]
    return {"visible": vis, "hidden": hid, "bbox": [min(xs), min(ys), max(xs), max(ys)]}


def _section_cut_shape(solid_wrapped, plane_y_mm: float = 0.0) -> dict[str, Any]:
    """Compute exact OCCT planar section A-A and ANSI 45-degree cross-hatch segments."""
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
    from OCP.GCPnts import GCPnts_UniformDeflection
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    from OCP.gp import gp_Ax3, gp_Dir, gp_Pln, gp_Pnt

    pln = gp_Pln(gp_Ax3(gp_Pnt(0.0, float(plane_y_mm), 0.0), gp_Dir(0.0, 1.0, 0.0), gp_Dir(1.0, 0.0, 0.0)))
    sec = BRepAlgoAPI_Section(solid_wrapped, pln, True)
    sec.Build()
    curves: list[list[tuple[float, float]]] = []
    if sec.IsDone():
        exp = TopExp_Explorer(sec.Shape(), TopAbs_EDGE)
        while exp.More():
            edge = TopoDS.Edge_s(exp.Current())
            exp.Next()
            try:
                adapt = BRepAdaptor_Curve(edge)
                disc = GCPnts_UniformDeflection(adapt, 0.3)
                if disc.IsDone() and disc.NbPoints() >= 2:
                    pts = [(float(disc.Value(k).X()), float(disc.Value(k).Z())) for k in range(1, disc.NbPoints() + 1)]
                    curves.append(pts)
            except Exception:
                continue
    all_pts = [p for pl in curves for p in pl]
    if not all_pts:
        return {"curves": [], "hatch": [], "bbox": [-20.0, -10.0, 20.0, 10.0]}
    x0, x1 = min(p[0] for p in all_pts), max(p[0] for p in all_pts)
    z0, z1 = min(p[1] for p in all_pts), max(p[1] for p in all_pts)
    # 45-degree ANSI cross-hatch inside section bounding band clipped cleanly by ray parity
    hatch: list[list[tuple[float, float]]] = []
    segs = [(pl[i], pl[i + 1]) for pl in curves for i in range(len(pl) - 1)]
    step = max(2.5, (x1 - x0) / 14.0)
    span = (x1 - x0) + (z1 - z0)
    c_val = x0 - z1
    while c_val <= x1 - z0:
        # Line z = x - c_val -> sample intersections with section segments
        hits_x: list[float] = []
        for (ax, az), (bx, bz) in segs:
            fa = az - (ax - c_val)
            fb = bz - (bx - c_val)
            if (fa <= 0.0 < fb) or (fb <= 0.0 < fa):
                t = fa / (fa - fb)
                hits_x.append(ax + t * (bx - ax))
        hits_x.sort()
        for k in range(0, len(hits_x) - 1, 2):
            xa, xb = hits_x[k], hits_x[k + 1]
            if xb - xa > 0.4:
                hatch.append([(xa, xa - c_val), (xb, xb - c_val)])
        c_val += step
    _ = span
    return {"curves": curves, "hatch": hatch, "bbox": [x0, z0, x1, z1]}


def build_mbd_pmi_metadata(spec: dict[str, Any], bbox_min_mm: list[float], bbox_max_mm: list[float]) -> dict[str, Any]:
    """Generate structured ASME Y14.5 / ISO 1101 / STEP AP242 semantic MBD PMI dataset."""
    dx = max(1.0, bbox_max_mm[0] - bbox_min_mm[0])
    dy = max(1.0, bbox_max_mm[1] - bbox_min_mm[1])
    dz = max(1.0, bbox_max_mm[2] - bbox_min_mm[2])
    tol_pct = float(spec.get("mfg_tolerance_pct", 0.25))
    return {
        "schema_version": "1.0",
        "standard": "ASME Y14.5-2018 / ISO 1101 / STEP AP242 Semantic PMI",
        "datums": [
            {"label": "A", "feature": "Primary Mounting Plane (-Z)", "anchor_mm": [0.5 * (bbox_min_mm[0] + bbox_max_mm[0]), 0.5 * (bbox_min_mm[1] + bbox_max_mm[1]), bbox_min_mm[2]]},
            {"label": "B", "feature": "Center Reference Axis (Z)", "anchor_mm": [0.0, 0.0, 0.5 * (bbox_min_mm[2] + bbox_max_mm[2])]},
            {"label": "C", "feature": "Forward Alignment Edge (+X)", "anchor_mm": [bbox_max_mm[0], 0.0, 0.5 * (bbox_min_mm[2] + bbox_max_mm[2])]},
        ],
        "feature_control_frames": [
            {"id": "PMI_1", "symbol": "FLATNESS", "tolerance_mm": round(max(0.02, dx * 0.0005), 3), "datums": [], "target": "Datum A Mounting Surface"},
            {"id": "PMI_2", "symbol": "PERPENDICULARITY", "tolerance_mm": round(max(0.03, dz * 0.001), 3), "datums": ["A"], "target": "Bore / Motor Mount Axis"},
            {"id": "PMI_3", "symbol": "POSITION_MMC", "tolerance_mm": round(max(0.05, 0.10 * (tol_pct / 0.25)), 3), "datums": ["A", "B", "C"], "target": "Fastener Hole Pattern"},
            {"id": "PMI_4", "symbol": "PROFILE_SURFACE", "tolerance_mm": round(max(0.08, 0.15 * (tol_pct / 0.25)), 3), "datums": ["A", "B"], "target": "Outer Aerodynamic Loft"},
        ],
        "overall_dimensions_mm": {"length_x": round(dx, 3), "width_y": round(dy, 3), "height_z": round(dz, 3)},
    }


def export_engineering_drawing_mbd(spec: dict[str, Any], out_dir: Path, stem: str = "engineering_drawing") -> dict[str, Any]:
    """Generate HLR 4-view + Section A-A + Cross-Hatch + BOM Balloons + GD&T + MBD PMI (.svg, .dxf, .json)."""
    import cadquery as cq
    import ezdxf

    out_dir.mkdir(parents=True, exist_ok=True)
    title = str(spec.get("title", spec.get("part_name", "Aerodynamics Lab Component"))).strip() or "Component"
    dwg_no = str(spec.get("drawing_number", "DWG-AL-001"))
    rev = str(spec.get("revision", "A"))

    if "step_path" in spec:
        step = Path(spec["step_path"])
        if not step.is_file():
            raise FileNotFoundError(f"Drawing STEP input is missing: {step}")
        source = "STEP"
        solid = cq.importers.importStep(str(step)).val()
    elif spec.get("features"):
        source = "FREEFORM_CAD"
        from geometry.freeform_cad import build_freeform_cad_model
        ff_spec = dict(spec)
        ff_spec.setdefault("part_name", title)
        ff_spec.setdefault("density_source", "DRAWING_SOURCE")
        res_ff = build_freeform_cad_model(ff_spec, export_dir=out_dir / "_hlr_tmp")
        solid = cq.importers.importStep(res_ff["exports"]["step"]).val()
    else:
        source = "EXAMPLE_DRILLED_BLOCK"
        w = float(spec.get("width_mm", 90.0))
        d = float(spec.get("depth_mm", 60.0))
        h = float(spec.get("height_mm", 28.0))
        solid = cq.Workplane("XY").box(w, d, h).faces(">Z").hole(14.0).val()

    bb = solid.BoundingBox()
    bmin_mm = [float(bb.xmin), float(bb.ymin), float(bb.zmin)]
    bmax_mm = [float(bb.xmax), float(bb.ymax), float(bb.zmax)]

    views = {
        "TOP (THIRD ANGLE)": _hlr_project_shape(solid.wrapped, (0.0, 0.0, 1.0), (1.0, 0.0, 0.0)),
        "FRONT": _hlr_project_shape(solid.wrapped, (0.0, -1.0, 0.0), (1.0, 0.0, 0.0)),
        "RIGHT SIDE": _hlr_project_shape(solid.wrapped, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
        "ISOMETRIC": _hlr_project_shape(solid.wrapped, (1.0, -1.0, 1.0), (1.0, 1.0, 0.0)),
    }
    section_aa = _section_cut_shape(solid.wrapped, plane_y_mm=0.5 * (bmin_mm[1] + bmax_mm[1]))
    pmi = build_mbd_pmi_metadata(spec, bmin_mm, bmax_mm)

    pmi.update(geometry_source=source, qualification="ILLUSTRATIVE_ONLY")
    scope = f'{source.replace("_", " ")} | ILLUSTRATIVE PMI ONLY | NOT FOR MANUFACTURE'
    bom_items = spec.get("bom_items") or [
        {"item": 1, "part": title, "qty": 1, "material": spec.get("material", "Unspecified")},
    ]
    revisions = spec.get("revisions") or []

    # Build multi-layer DXF R2010
    dxf_doc = ezdxf.new("R2010")
    msp = dxf_doc.modelspace()
    if "DASHED" not in dxf_doc.linetypes:
        dxf_doc.linetypes.add("DASHED", pattern=[0.6, 0.4, -0.2])
    for lname, col, lt in (
        ("VISIBLE", 7, "CONTINUOUS"),
        ("HIDDEN", 4, "DASHED"),
        ("SECTION_CUT", 1, "CONTINUOUS"),
        ("HATCH", 8, "CONTINUOUS"),
        ("DIM_GDT", 3, "CONTINUOUS"),
        ("BALLOONS", 2, "CONTINUOUS"),
        ("BOM_TABLE", 5, "CONTINUOUS"),
        ("TITLE_BLOCK", 6, "CONTINUOUS"),
    ):
        dxf_doc.layers.add(lname, color=col, linetype=lt)

    view_offsets = {
        "TOP (THIRD ANGLE)": (120.0, 220.0),
        "FRONT": (120.0, 100.0),
        "RIGHT SIDE": (280.0, 100.0),
        "ISOMETRIC": (280.0, 220.0),
    }

    # Build SVG Sheet (1400 x 960)
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1400" height="960" viewBox="0 0 1400 960">',
        '  <rect width="1400" height="960" fill="#fcfdfe"/>',
        '  <rect x="18" y="18" width="1364" height="924" fill="none" stroke="#0f172a" stroke-width="2.5"/>',
    ]

    def _emit_proj(name: str, data: dict[str, Any], cx_svg: float, cy_svg: float, max_box: float = 220.0) -> None:
        bx0, by0, bx1, by1 = data["bbox"]
        span = max(1e-3, bx1 - bx0, by1 - by0)
        sc = max_box / span
        mx, my = 0.5 * (bx0 + bx1), 0.5 * (by0 + by1)
        ox_dxf, oy_dxf = view_offsets.get(name, (420.0, 180.0))
        svg.append(f'  <text x="{cx_svg - 115}" y="{cy_svg - 125}" font-family="monospace" font-size="12" font-weight="bold" fill="#0f172a">{name}</text>')
        for layer, curves, stroke, sw, dash in (
            ("HIDDEN", data.get("hidden", []), "#64748b", "1.0", ' stroke-dasharray="5,3"'),
            ("VISIBLE", data.get("visible", []), "#0f172a", "1.7", ""),
            ("SECTION_CUT", data.get("curves", []), "#b91c1c", "2.0", ""),
            ("HATCH", data.get("hatch", []), "#94a3b8", "0.9", ""),
        ):
            for pl in curves:
                pts_str = " ".join(f"{cx_svg + (p[0] - mx) * sc:.2f},{cy_svg - (p[1] - my) * sc:.2f}" for p in pl)
                svg.append(f'  <polyline points="{pts_str}" fill="none" stroke="{stroke}" stroke-width="{sw}"{dash}/>')
                for k in range(len(pl) - 1):
                    msp.add_line((ox_dxf + pl[k][0] - mx, oy_dxf + pl[k][1] - my),
                                 (ox_dxf + pl[k + 1][0] - mx, oy_dxf + pl[k + 1][1] - my),
                                 dxfattribs={"layer": layer})

    _emit_proj("TOP (THIRD ANGLE)", views["TOP (THIRD ANGLE)"], 210.0, 210.0)
    _emit_proj("FRONT", views["FRONT"], 210.0, 500.0)
    _emit_proj("RIGHT SIDE", views["RIGHT SIDE"], 540.0, 500.0)
    _emit_proj("ISOMETRIC", views["ISOMETRIC"], 540.0, 210.0)
    _emit_proj("SECTION A-A (HATCHED)", section_aa, 860.0, 210.0, max_box=210.0)

    # Numbered BOM Balloons pointing onto Front / Isometric views
    for b_idx, b_item in enumerate(bom_items[:6]):
        bx = 470.0 + b_idx * 42.0
        by = 345.0
        svg.append(f'  <line x1="{bx}" y1="{by}" x2="{bx - 22}" y2="{by + 45}" stroke="#dc2626" stroke-width="1.2"/>')
        svg.append(f'  <circle cx="{bx}" cy="{by}" r="12" fill="#ffffff" stroke="#dc2626" stroke-width="1.8"/>')
        svg.append(f'  <text x="{bx - 4}" y="{by + 4}" font-family="monospace" font-size="11" font-weight="bold" fill="#dc2626">{escape(str(b_item["item"]))}</text>')
        msp.add_circle((bx * 0.25, by * 0.25), radius=4.0, dxfattribs={"layer": "BALLOONS"})
        msp.add_text(str(b_item["item"]), height=3.5, dxfattribs={"layer": "BALLOONS", "insert": (bx * 0.25 - 1.5, by * 0.25 - 1.5)})

    # GD&T Feature Control Frames
    svg.append('  <text x="740" y="400" font-family="monospace" font-size="13" font-weight="bold" fill="#0f172a">ISO 1101 / ASME Y14.5 GD&amp;T &amp; MBD PMI</text>')
    for p_idx, fcf in enumerate(pmi["feature_control_frames"]):
        fy = 415 + p_idx * 34
        dstr = " | ".join(fcf["datums"]) if fcf["datums"] else "-"
        txt = f'[{fcf["symbol"]} | {fcf["tolerance_mm"]:.3f} | {dstr}] {fcf["target"]}'
        svg.append(f'  <rect x="740" y="{fy}" width="590" height="26" fill="#ffffff" stroke="#0f172a"/>')
        svg.append(f'  <text x="750" y="{fy + 17}" font-family="monospace" font-size="11" fill="#0f172a">{txt}</text>')
        msp.add_text(txt, height=3.2, dxfattribs={"layer": "DIM_GDT", "insert": (10.0, -30.0 - p_idx * 10.0)})

    # BOM Table
    svg.append('  <text x="740" y="575" font-family="monospace" font-size="13" font-weight="bold" fill="#0f172a">BILL OF MATERIALS (BOM)</text>')
    for b_idx, b_item in enumerate(bom_items[:6]):
        by = 590 + b_idx * 24
        row_t = f'#{b_item["item"]} | QTY {b_item["qty"]} | {b_item["part"]} | {b_item["material"]}'
        svg.append(f'  <rect x="740" y="{by}" width="590" height="22" fill="#f8fafc" stroke="#cbd5e1"/>')
        svg.append(f'  <text x="750" y="{by + 15}" font-family="monospace" font-size="11" fill="#1e293b">{escape(row_t)}</text>')
        msp.add_text(row_t, height=3.0, dxfattribs={"layer": "BOM_TABLE", "insert": (10.0, -90.0 - b_idx * 8.0)})

    # Revision Block & Title Block
    msp.add_text(scope, height=3.5, dxfattribs={"layer": "TITLE_BLOCK", "insert": (10.0, -150.0)})
    rev_str = f'REV {revisions[-1]["rev"]} ({revisions[-1]["date"]}): {revisions[-1]["desc"]}' if revisions else f"REV {rev}"
    svg.append('  <rect x="18" y="760" width="1364" height="182" fill="#f1f5f9" stroke="#0f172a" stroke-width="2"/>')
    svg.append(f'  <text x="36" y="792" font-family="monospace" font-size="17" font-weight="bold" fill="#0f172a">AERODYNAMICS LAB - 2D ENGINEERING DRAWING &amp; MBD PMI ({escape(dwg_no)} REV {escape(rev)})</text>')
    svg.append(f'  <text x="36" y="822" font-family="monospace" font-size="13" fill="#1e293b">TITLE: {escape(title)} | PROJECTION: ISO THIRD-ANGLE | ENVELOPE: {pmi["overall_dimensions_mm"]["length_x"]:.2f} x {pmi["overall_dimensions_mm"]["width_y"]:.2f} x {pmi["overall_dimensions_mm"]["height_z"]:.2f} mm</text>')
    svg.append(f'  <text x="36" y="852" font-family="monospace" font-size="12" fill="#334155">{escape(rev_str)} | UNITS: SI MILLIMETERS | DATUMS: A / B / C</text>')
    svg.append(f'  <text x="36" y="890" font-family="monospace" font-size="16" font-weight="bold" fill="#991b1b">{scope}</text>')
    svg.append("</svg>")

    svg_path = out_dir / f"{stem}.svg"
    dxf_path = out_dir / f"{stem}.dxf"
    pmi_path = out_dir / f"{stem}_mbd_pmi.json"
    svg_path.write_text("\n".join(svg), encoding="utf-8")
    dxf_doc.saveas(str(dxf_path))
    pmi_path.write_text(json.dumps(pmi, indent=2), encoding="utf-8")

    return {
        "schema_version": "1.0",
        "drawing_number": dwg_no,
        "revision": rev,
        "svg_path": str(svg_path),
        "dxf_path": str(dxf_path),
        "mbd_pmi_json": str(pmi_path),
        "views_visible_edge_counts": {k: len(v["visible"]) for k, v in views.items()},
        "views_hidden_edge_counts": {k: len(v["hidden"]) for k, v in views.items()},
        "section_cut_curves": len(section_aa["curves"]),
        "section_hatch_lines": len(section_aa["hatch"]),
        "bom_count": len(bom_items),
        "pmi": pmi,
    }
