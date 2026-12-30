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
    """Ingest flight/bench CSV telemetry, check provenance/clock/holdout gates, compute V&V errors & seal dossier.

    Physical-validation acceptance cannot be granted inside this offline software helper
    without independently authenticated custody, traceable calibration, pre-reveal registration,
    frozen simulation provenance binding, and externally authenticated reviewer approval (§49-57).
    """
    raw_csv = spec.get("csv_text")
    csv_path_val = spec.get("csv_path")
    has_external_csv = False
    raw_bytes_sha256: str | None = None
    source_form = "built_in_example_sample"
    if raw_csv is not None and str(raw_csv).strip():
        csv_text = str(raw_csv)
        has_external_csv = True
        source_form = "inline_csv_text_not_original_file"
    elif csv_path_val is not None and str(csv_path_val).strip():
        raw_bytes = Path(str(csv_path_val)).read_bytes()
        raw_bytes_sha256 = sha256(raw_bytes).hexdigest()
        csv_text = raw_bytes.decode("utf-8")
        has_external_csv = bool(csv_text.strip())
        source_form = "local_file_raw_bytes"
    else:
        csv_text = DEFAULT_SAMPLE_CSV

    if has_external_csv:
        dataset_kind = str(spec.get("dataset_kind", "unverified_supplied_csv")).strip()
        partition_role = str(spec.get("partition_role", "unspecified")).strip().lower()
    else:
        dataset_kind, partition_role = "built_in_example_sample", "demo_only"
    channel = str(spec.get("channel", "airspeed_m_s")).strip()
    tol_abs = max(1e-6, float(spec.get("tolerance_abs", 1.0)))
    max_gap_s = max(0.01, float(spec.get("max_sample_gap_s", 1.0)))
    min_holdout_samples = max(3, int(spec.get("min_holdout_samples", 8)))
    lower_limit = spec.get("physical_min_limit")
    upper_limit = spec.get("physical_max_limit")
    reviewer_signoff = str(spec.get("external_reviewer_signoff", "")).strip()

    # Central prospective acceptance prerequisites (§52-57)
    custody_verified = bool(spec.get("custody_verified", False))
    calibration_verified = bool(spec.get("calibration_verified", False))
    prereg_id = str(spec.get("preregistration_id", "")).strip()
    prereg_before_reveal = bool(spec.get("preregistration_before_reveal", False))
    frozen_pred_sha = str(spec.get("frozen_prediction_sha256", "")).strip()
    prediction_modified_post_reveal = bool(spec.get("prediction_modified_post_reveal", False))
    model_id = str(spec.get("model_id", "")).strip()
    geometry_compatible = bool(spec.get("geometry_compatible", True))
    units_verified = bool(spec.get("units_verified", True))
    uncertainty_verified = bool(spec.get("uncertainty_verified", False))
    policy_approved = bool(spec.get("acceptance_policy_approved", False))
    required_channels = list(spec.get("required_channels", []) or [])
    present_channels = set(str(c) for c in (spec.get("present_channels", [channel]) or [channel]))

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
    err = p_arr - m_arr
    abs_err = np.abs(err)
    mae = float(np.mean(abs_err))
    rmse = float(np.sqrt(np.mean(err * err)))
    bias = float(np.mean(err))
    max_abs_err = float(np.max(abs_err))
    within_tol_pct = float(np.mean(abs_err <= tol_abs) * 100.0)
    ss_res = float(np.sum(err * err))
    ss_tot = float(np.sum((m_arr - float(np.mean(m_arr))) ** 2))
    if ss_tot > 1e-12:
        r2: float | None = 1.0 - ss_res / ss_tot
        r2_status = "DEFINED"
    else:
        r2 = None
        r2_status = "UNDEFINED_CONSTANT_REFERENCE"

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
        non_signoff_blockers.append(f"Dataset kind {dataset_kind!r} is non-physical; synthetic or unverified inputs cannot authorize acceptance")
    if partition_role != "holdout":
        non_signoff_blockers.append(f"Partition role {partition_role!r} is not independent holdout")
    if n < min_holdout_samples:
        non_signoff_blockers.append(f"Sample count {n} < required holdout minimum {min_holdout_samples}")
    if max_abs_err > tol_abs * 1.5 or within_tol_pct < 90.0:
        non_signoff_blockers.append(f"Holdout tolerance coverage {within_tol_pct:.1f}% or max_abs_err {max_abs_err:.3f} out of bounds")
    if not custody_verified:
        non_signoff_blockers.append("Independent physical source custody not verified")
    if not calibration_verified:
        non_signoff_blockers.append("Traceable instrument calibration evidence missing")
    if not prereg_id or not prereg_before_reveal:
        non_signoff_blockers.append("Prospective pre-reveal registration missing")
    if not frozen_pred_sha or not model_id or prediction_modified_post_reveal:
        non_signoff_blockers.append("Frozen simulation prediction identity missing or modified post-reveal")
    if not geometry_compatible:
        non_signoff_blockers.append("Incompatible experiment geometry")
    if not units_verified:
        non_signoff_blockers.append("Channel unit compatibility unverified")
    if any(ch not in present_channels for ch in required_channels):
        non_signoff_blockers.append("Required telemetry channels missing")
    if not uncertainty_verified:
        non_signoff_blockers.append("Combined validation uncertainty unverified")
    if not policy_approved:
        non_signoff_blockers.append("Acceptance policy PROSPECTIVE_PENDING_OWNER_AND_QUALIFIED_REVIEW")

    # Offline CSV ingestion can never cryptographically authenticate real-world custody or reviewer identity (§50, §56)
    non_signoff_blockers.append("UNAUTHENTICATED_SOFTWARE_GATE: offline CSV helper cannot independently authenticate custody, blindness, or external reviewer authority")

    blockers.extend(non_signoff_blockers)
    if not reviewer_signoff:
        blockers.append("Awaiting external physical reviewer sign-off for acceptance")

    numeric_bounds_ok = (max_abs_err <= tol_abs * 1.5) and (within_tol_pct >= 90.0) and (not limit_breaches)
    if limit_breaches or (max_abs_err > tol_abs * 1.5) or (within_tol_pct < 90.0):
        verdict = "FAIL"
    elif (
        has_external_csv
        and monotonic_clock
        and observed_max_gap_s <= max_gap_s
        and dataset_kind == "reported_physical_measurements"
        and partition_role == "holdout"
        and n >= min_holdout_samples
        and numeric_bounds_ok
    ):
        verdict = (
            "COMPARISON_WITHIN_TOLERANCE_UNAUTHENTICATED_EXTERNAL_EVIDENCE"
            if reviewer_signoff
            else "HOLDOUT_WITHIN_TOLERANCE_AWAITING_REVIEW"
        )
    else:
        verdict = "INCONCLUSIVE"

    dossier: dict[str, Any] = {
        "schema_version": "2.0",
        "standard": "NASA-STD-7009_ASME_VV20_Offline_Evidence",
        "channel": channel,
        "dataset_kind": dataset_kind,
        "partition_role": partition_role,
        "source_form": source_form,
        "external_csv_supplied": has_external_csv,
        "raw_file_bytes_sha256": raw_bytes_sha256,
        "source_csv_sha256": csv_sha256,
        "reported_reviewer_identity": reviewer_signoff or None,
        "reviewer_authentication_status": "UNAUTHENTICATED_STRING_ONLY",
        "samples": n,
        "monotonic_clock": monotonic_clock,
        "max_gap_s": round(observed_max_gap_s, 4),
        "mae": round(mae, 5),
        "rmse": round(rmse, 5),
        "bias": round(bias, 5),
        "max_abs_err": round(max_abs_err, 5),
        "r_squared": (round(r2, 5) if r2 is not None else None),
        "r_squared_status": r2_status,
        "within_tolerance_pct": round(within_tol_pct, 2),
        "numerical_comparison_passed": bool(numeric_bounds_ok and monotonic_clock),
        "limit_breaches": limit_breaches,
        "blockers": blockers,
        "verdict": verdict,
        "physical_validation_accepted": False,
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
