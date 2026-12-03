"""Offline Physical Bench/Flight Telemetry Ingestion, Holdout Audit & NASA-STD-7009 V&V Dossier Exporter."""

from __future__ import annotations

import csv
from hashlib import sha256
import io
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

DEFAULT_SAMPLE_CSV = """t_s,measured,predicted
0.0,12.10,12.00
0.5,14.85,14.90
1.0,18.20,18.05
1.5,21.40,21.50
2.0,22.05,22.00
2.5,22.10,22.00
3.0,21.92,22.00
3.5,22.04,22.00
4.0,21.95,22.00
4.5,22.08,22.00
"""


def ingest_and_audit_physical_evidence(spec: dict[str, Any], *, out_dir: Path | None = None) -> dict[str, Any]:
    """Ingest flight/bench CSV telemetry, check provenance/clock/holdout gates, compute V&V errors & seal dossier."""
    raw_csv = spec.get("csv_text")
    csv_path_val = spec.get("csv_path")
    has_external_csv = False
    if raw_csv is not None and str(raw_csv).strip():
        csv_text = str(raw_csv)
        has_external_csv = True
    elif csv_path_val is not None and str(csv_path_val).strip():
        csv_text = Path(str(csv_path_val)).read_text(encoding="utf-8")
        has_external_csv = bool(csv_text.strip())
    else:
        csv_text = DEFAULT_SAMPLE_CSV

    dataset_kind = str(spec.get("dataset_kind", "reported_physical_measurements" if has_external_csv else "built_in_example_sample")).strip()
    partition_role = str(spec.get("partition_role", "holdout" if has_external_csv else "demo_only")).strip().lower()
    channel = str(spec.get("channel", "airspeed_m_s")).strip()
    tol_abs = max(1e-6, float(spec.get("tolerance_abs", 1.0)))
    max_gap_s = max(0.01, float(spec.get("max_sample_gap_s", 1.0)))
    min_holdout_samples = max(3, int(spec.get("min_holdout_samples", 8)))
    lower_limit = spec.get("physical_min_limit")
    upper_limit = spec.get("physical_max_limit")
    reviewer_signoff = str(spec.get("external_reviewer_signoff", "")).strip()

    csv_sha256 = sha256(csv_text.encode("utf-8")).hexdigest()
    reader = csv.DictReader(io.StringIO(csv_text.strip()))
    ts: list[float] = []
    meas: list[float] = []
    pred: list[float] = []
    for row in reader:
        t_val = float(row["t_s"])
        m_val = float(row["measured"])
        p_val = float(row["predicted"])
        if not (math.isfinite(t_val) and math.isfinite(m_val) and math.isfinite(p_val)):
            raise ValueError("Nonfinite measurement or prediction value in telemetry CSV")
        ts.append(t_val)
        meas.append(m_val)
        pred.append(p_val)

    n = len(ts)
    blockers: list[str] = []
    limit_breaches: list[str] = []
    if n < 2:
        raise ValueError("Telemetry CSV must contain at least 2 samples")

    dt_arr = np.diff(np.asarray(ts, dtype=float))
    monotonic_clock = bool(np.all(dt_arr > 0.0))
    observed_max_gap_s = float(np.max(dt_arr))

    m_arr = np.asarray(meas, dtype=float)
    p_arr = np.asarray(pred, dtype=float)
    err = m_arr - p_arr
    abs_err = np.abs(err)
    mae = float(np.mean(abs_err))
    rmse = float(np.sqrt(np.mean(err * err)))
    max_abs_err = float(np.max(abs_err))
    within_tol_pct = float(np.mean(abs_err <= tol_abs) * 100.0)
    ss_res = float(np.sum(err * err))
    ss_tot = float(np.sum((m_arr - float(np.mean(m_arr))) ** 2))
    r2 = 1.0 - ss_res / max(1e-12, ss_tot) if ss_tot > 1e-12 else 1.0

    if lower_limit is not None and float(np.min(m_arr)) < float(lower_limit):
        limit_breaches.append(f"Measured {channel} min {float(np.min(m_arr)):.3f} < limit {float(lower_limit):.3f}")
    if upper_limit is not None and float(np.max(m_arr)) > float(upper_limit):
        limit_breaches.append(f"Measured {channel} max {float(np.max(m_arr)):.3f} > limit {float(upper_limit):.3f}")

    non_signoff_blockers: list[str] = []
    if not has_external_csv:
        non_signoff_blockers.append("No external telemetry CSV provided; built-in example CSV cannot grant physical acceptance")
    if not monotonic_clock:
        non_signoff_blockers.append("Non-monotonic telemetry timestamps")
    if observed_max_gap_s > max_gap_s:
        non_signoff_blockers.append(f"Telemetry sample gap {observed_max_gap_s:.3f}s exceeds budget {max_gap_s:.3f}s")
    if dataset_kind != "reported_physical_measurements":
        non_signoff_blockers.append(f"Dataset kind {dataset_kind!r} is non-physical; synthetic or demo runs cannot authorize acceptance")
    if partition_role != "holdout":
        non_signoff_blockers.append(f"Partition role {partition_role!r} is not independent holdout")
    if n < min_holdout_samples:
        non_signoff_blockers.append(f"Sample count {n} < required holdout minimum {min_holdout_samples}")
    if max_abs_err > tol_abs * 1.5 or within_tol_pct < 90.0:
        non_signoff_blockers.append(f"Holdout tolerance coverage {within_tol_pct:.1f}% or max_abs_err {max_abs_err:.3f} out of bounds")

    blockers.extend(non_signoff_blockers)
    if not reviewer_signoff:
        blockers.append("Awaiting external physical reviewer sign-off for acceptance")

    if limit_breaches or (max_abs_err > tol_abs * 1.5) or (within_tol_pct < 90.0):
        verdict = "FAIL"
    elif non_signoff_blockers:
        verdict = "INCONCLUSIVE"
    elif not blockers and reviewer_signoff:
        verdict = "PASS_PHYSICALLY_VERIFIED_WITH_SIGNOFF"
    else:
        verdict = "HOLDOUT_WITHIN_TOLERANCE_AWAITING_REVIEW"

    dossier: dict[str, Any] = {
        "schema_version": "1.0",
        "standard": "NASA-STD-7009_ASME_VV20_Offline_Evidence",
        "channel": channel,
        "dataset_kind": dataset_kind,
        "partition_role": partition_role,
        "external_csv_supplied": has_external_csv,
        "source_csv_sha256": csv_sha256,
        "samples": n,
        "monotonic_clock": monotonic_clock,
        "max_gap_s": round(observed_max_gap_s, 4),
        "mae": round(mae, 5),
        "rmse": round(rmse, 5),
        "max_abs_err": round(max_abs_err, 5),
        "r_squared": round(r2, 5),
        "within_tolerance_pct": round(within_tol_pct, 2),
        "limit_breaches": limit_breaches,
        "blockers": blockers,
        "verdict": verdict,
        "physical_validation_accepted": bool(
            verdict == "PASS_PHYSICALLY_VERIFIED_WITH_SIGNOFF" and len(blockers) == 0 and len(limit_breaches) == 0
        ),
    }
    canonical = json.dumps(dossier, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    dossier["dossier_sha256"] = sha256(canonical).hexdigest()

    if out_dir is not None:
        out_dir.mkdir(parents=True, exist_ok=True)
        j_path = out_dir / "physical_vv_dossier.json"
        md_path = out_dir / "physical_vv_dossier.md"
        j_path.write_text(json.dumps(dossier, indent=2) + "\n", encoding="utf-8")
        md = (
            f"# Physical Evidence V&V Dossier (`{channel}`)\n\n"
            f"- **Verdict:** `{verdict}`\n"
            f"- **Provenance:** `{dataset_kind}` (`{partition_role}`)\n"
            f"- **Source CSV SHA-256:** `{csv_sha256}`\n"
            f"- **Metrics:** Samples={n}, RMSE={rmse:.4f}, MAE={mae:.4f}, MaxErr={max_abs_err:.4f}, WithinTol={within_tol_pct:.1f}%\n"
            f"- **Blockers:** {', '.join(blockers) if blockers else 'None'}\n"
            f"- **Dossier Digest:** `{dossier['dossier_sha256']}`\n"
        )
        md_path.write_text(md, encoding="utf-8")
        dossier["json_path"] = str(j_path)
        dossier["markdown_path"] = str(md_path)
    return dossier
