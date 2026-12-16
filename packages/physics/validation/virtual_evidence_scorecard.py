"""Unified Virtual-vs-Real Evidence Scorecard across numerical parity, benchmarks, and custom envelopes."""

from __future__ import annotations

import math
from typing import Any


def compute_virtual_evidence_scorecard(
    *,
    vehicle_family: str,
    cpp_mass_kg: float,
    python_mass_kg: float,
    clearance_ok: bool,
    mach: float,
    alpha_deg: float,
    has_custom_modified_part: bool = False,
    benchmark_twin_percent: float | None = None,
) -> dict[str, Any]:
    """Classify virtual vs physical confidence transparently without overclaiming."""
    for name, val in (
        ("cpp_mass_kg", cpp_mass_kg),
        ("python_mass_kg", python_mass_kg),
        ("mach", mach),
        ("alpha_deg", alpha_deg),
    ):
        if isinstance(val, bool) or not math.isfinite(val):
            raise ValueError(f"{name} must be finite")
    if cpp_mass_kg <= 0.0 or python_mass_kg <= 0.0:
        raise ValueError(f"cpp_mass_kg ({cpp_mass_kg}) and python_mass_kg ({python_mass_kg}) must be strictly positive")
    if mach < 0.0:
        raise ValueError(f"mach ({mach}) must be non-negative")
    if benchmark_twin_percent is not None:
        if isinstance(benchmark_twin_percent, bool) or not math.isfinite(benchmark_twin_percent):
            raise ValueError("benchmark_twin_percent must be finite")
        if benchmark_twin_percent < 0.0 or benchmark_twin_percent > 100.0:
            raise ValueError(f"benchmark_twin_percent ({benchmark_twin_percent}) must lie in [0, 100]")

    mass_rel_diff = abs(cpp_mass_kg - python_mass_kg) / python_mass_kg
    numerical_parity_pass = mass_rel_diff <= 1e-6

    envelope_failures: list[str] = []
    if not clearance_ok:
        envelope_failures.append("rotor_tip_clearance_below_minimum")
    if mach > 0.30:
        envelope_failures.append(f"incompressible_mach_exceeded:{mach:.3f}>0.30")
    if abs(alpha_deg) > 14.0:
        envelope_failures.append(f"stall_envelope_exceeded:|alpha|={abs(alpha_deg):.2f}>14.0")

    if envelope_failures:
        overall_status = "FAIL"
    elif has_custom_modified_part:
        overall_status = "UNVALIDATED_CUSTOM"
    elif numerical_parity_pass:
        overall_status = "DEVELOPMENT"
    else:
        overall_status = "INCONCLUSIVE"

    return {
        "schema_version": "2.0",
        "vehicle_family": vehicle_family,
        "no_universal_confidence_score": True,
        "verification_axis": {
            "cpp_python_mass_rel_diff": mass_rel_diff,
            "implementation_parity_pass": numerical_parity_pass,
            "note": "C++/Python agreement is cross-implementation verification only, not physical validation.",
        },
        "validation_axis": {
            "pinned_benchmark_status": "DEVELOPMENT",
            "independent_validation_accepted": False,
            "external_campaigns_accepted": "0/20",
        },
        "applicability_axis": {
            "envelope_failures": envelope_failures,
            "custom_modification_present": has_custom_modified_part,
        },
        "numerical_verification": {
            "cpp_python_mass_rel_diff": mass_rel_diff,
            "parity_pass": numerical_parity_pass,
        },
        "pinned_benchmark_status": "DEVELOPMENT",
        "benchmark_twin_percent": benchmark_twin_percent,
        "benchmark_twin_percent_source": "supplied_unlinked" if benchmark_twin_percent is not None else "none",
        "envelope_failures": envelope_failures,
        "custom_modification_present": has_custom_modified_part,
        "physical_acceptance_granted": False,
        "overall_status": overall_status,
    }
