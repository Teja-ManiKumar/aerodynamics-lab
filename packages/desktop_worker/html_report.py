"""Self-contained traceable HTML engineering report generator with inline SVG charts and provenance stamps."""

from __future__ import annotations

from datetime import datetime, timezone
from hashlib import sha256
import html
import json
import math
from pathlib import Path
from typing import Any


def _svg_line_chart(title: str, xs: list[float], ys: list[float], color: str = "#2563eb", y_label: str = "") -> str:
    if len(xs) < 2 or len(xs) != len(ys):
        return f"<div class='card'><h4>{html.escape(title)}</h4><p class='muted'>Insufficient curve samples.</p></div>"
    w, h, pad = 420, 175, 28
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(ys), max(ys)
    if xmax - xmin < 1e-9:
        xmax = xmin + 1.0
    if ymax - ymin < 1e-9:
        ymax = ymin + 1.0
    pts: list[str] = []
    for x, y in zip(xs, ys):
        px = pad + ((x - xmin) / (xmax - xmin)) * (w - 2 * pad)
        py = (h - pad) - ((y - ymin) / (ymax - ymin)) * (h - 2 * pad)
        pts.append(f"{px:.1f},{py:.1f}")
    poly = " ".join(pts)
    return (
        f"<div class='card'><h4>{html.escape(title)}</h4>"
        f"<svg viewBox='0 0 {w} {h}' width='100%' height='{h}' xmlns='http://www.w3.org/2000/svg'>"
        f"<rect x='0' y='0' width='{w}' height='{h}' fill='#f8fafc' rx='6'/>"
        f"<line x1='{pad}' y1='{h - pad}' x2='{w - pad}' y2='{h - pad}' stroke='#cbd5e1'/>"
        f"<line x1='{pad}' y1='{pad}' x2='{pad}' y2='{h - pad}' stroke='#cbd5e1'/>"
        f"<polyline fill='none' stroke='{color}' stroke-width='2.4' points='{poly}'/>"
        f"<text x='{pad}' y='{pad - 8}' font-size='11' fill='#475569'>{html.escape(y_label)} [{ymin:.3g}..{ymax:.3g}]</text>"
        f"<text x='{w - 95}' y='{h - 8}' font-size='11' fill='#475569'>x: [{xmin:.2g}..{xmax:.2g}]</text>"
        f"</svg></div>"
    )


def generate_traceable_html_report(spec: dict[str, Any], output_html: Path) -> dict[str, Any]:
    """Export a standalone zero-dependency HTML engineering verification report with provenance stamp."""
    output_html.parent.mkdir(parents=True, exist_ok=True)
    project_name = str(spec.get("name", spec.get("project_name", "Aerodynamics Lab Design")))
    family = str(spec.get("aircraft_family", spec.get("family", "Unavailable")))
    # The caller can supply observations, never grant physical acceptance.
    status_tag = "DEVELOPMENT"
    ts = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    def finite(value: Any, field: str) -> float:
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
            raise ValueError(f"{field} requires finite numbers")
        return float(value)

    def metric(field: str, digits: int, unit: str = "") -> str:
        value = spec.get(field, spec.get("total_mass_kg") if field == "mass_kg" else None)
        if value is None:
            return "Unavailable"
        return f"{finite(value, field):.{digits}f}{unit}"

    def series(x: str, y: str) -> tuple[list[float], list[float]]:
        xs, ys = spec.get(x, []), spec.get(y, [])
        if not isinstance(xs, (list, tuple)) or not isinstance(ys, (list, tuple)) or len(xs) != len(ys):
            raise ValueError(f"{x} and {y} require paired samples")
        return [finite(v, x) for v in xs], [finite(v, y) for v in ys]

    alphas, cls = series("curve_alpha_deg", "curve_cl")
    psd_f, psd_g = series("psd_freq_hz", "psd_g2_hz")
    spec_digest = sha256(json.dumps(spec, sort_keys=True, allow_nan=False).encode("utf-8")).hexdigest()
    vv_rows = spec.get("vv_rows", [])
    if not isinstance(vv_rows, (list, tuple)) or any(
        not isinstance(row, (list, tuple)) or len(row) != 3 for row in vv_rows
    ):
        raise ValueError("Verification rows require check, status and observation")
    rows_html = "\n".join(
        f"<tr><td>{html.escape(str(r[0]))}</td><td><span class='badge'>{html.escape(str(r[1]))}</span></td><td>{html.escape(str(r[2]))}</td></tr>"
        for r in vv_rows
    )

    if not rows_html:
        rows_html = '<tr><td colspan="3">No verification records supplied</td></tr>'

    doc = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<title>{html.escape(project_name)} — Aerodynamics Lab Engineering Report</title>
<style>
  body {{ font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; margin: 28px auto; max-width: 1020px; color: #0f172a; background: #ffffff; }}
  h1, h2 {{ margin: 0 0 8px 0; }}
  .banner {{ background: #eff6ff; border-left: 5px solid #2563eb; padding: 14px 18px; border-radius: 6px; margin-bottom: 20px; }}
  .warn {{ background: #fffbeb; border-left: 5px solid #d97706; padding: 12px 16px; border-radius: 6px; margin: 16px 0; font-size: 14px; }}
  .grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(210px, 1fr)); gap: 12px; margin: 16px 0; }}
  .charts {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(380px, 1fr)); gap: 16px; margin: 16px 0; }}
  .card {{ border: 1px solid #e2e8f0; border-radius: 8px; padding: 14px; background: #f8fafc; }}
  .metric {{ font-size: 22px; font-weight: 700; color: #1e40af; }}
  .muted {{ color: #64748b; font-size: 13px; }}
  table {{ width: 100%; border-collapse: collapse; margin-top: 10px; }}
  th, td {{ border: 1px solid #cbd5e1; padding: 8px 10px; text-align: left; font-size: 14px; }}
  th {{ background: #f1f5f9; }}
  tbody td {{ overflow-wrap: anywhere; vertical-align: top; }}
  tbody td:nth-child(3) {{ white-space: pre-wrap; }}
  .badge {{ background: #e2e8f0; color: #334155; padding: 2px 8px; border-radius: 999px; font-weight: 600; font-size: 12px; }}
  code {{ background: #f1f5f9; padding: 2px 6px; border-radius: 4px; font-size: 12px; }}
</style>
</head>
<body>
  <div class="banner">
    <h1>{html.escape(project_name)} — Traceable Engineering Report</h1>
    <div class="muted">Family: <b>{html.escape(family)}</b> | Generated UTC: <code>{ts}</code> | Spec SHA-256: <code>{spec_digest}</code></div>
  </div>
  <div class="warn">
    <b>Epistemic Classification: {html.escape(status_tag)}</b> — Values and checks are caller-supplied screening data. This report grants no physical validation or airworthiness certification.
  </div>
  <div class="grid">
    <div class="card"><div class="muted">Total mass</div><div class="metric">{metric("mass_kg", 3, " kg")}</div></div>
    <div class="card"><div class="muted">Wingspan / speed</div><div class="metric">{metric("wingspan_m", 2, " m")} / {metric("airspeed_m_s", 1, " m/s")}</div></div>
    <div class="card"><div class="muted">Lift / drag coefficients</div><div class="metric">{metric("cl", 3)} / {metric("cd", 4)}</div></div>
    <div class="card"><div class="muted">Structural screening estimate (FoS)</div><div class="metric">{metric("structural_fos", 2, "x")}</div></div>
  </div>
  <div class="charts">
    {_svg_line_chart("Aerodynamic Polar (CL vs Alpha deg)", [float(x) for x in alphas], [float(y) for y in cls], "#2563eb", "CL")}
    {_svg_line_chart("Random Vibration PSD Response (g^2/Hz)", [float(x) for x in psd_f], [float(y) for y in psd_g], "#dc2626", "PSD")}
  </div>
  <h2>Supplied verification records</h2>
  <table>
    <thead><tr><th>Check / Benchmark</th><th>Status</th><th>Observed Result</th></tr></thead>
    <tbody>{rows_html}</tbody>
  </table>
</body>
</html>
"""
    output_html.write_bytes(doc.encode("utf-8"))
    return {
        "schema_version": "1.0",
        "report_path": str(output_html),
        "report_sha256": sha256(doc.encode("utf-8")).hexdigest(),
        "spec_sha256": spec_digest,
        "validation_status": status_tag,
        "size_bytes": len(doc.encode("utf-8")),
    }
