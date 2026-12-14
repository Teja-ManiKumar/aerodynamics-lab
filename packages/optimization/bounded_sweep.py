"""P0A-035: Deterministic bounded parameter sweeps preserving constraints, seeds, and infeasible candidates."""

from __future__ import annotations

from hashlib import sha256
import json
import math
from typing import Any

from aeroforge_schemas.design import DroneDesign
from optimization.batch import CandidateResult, pareto_front, run_grid
from physics.propulsion.loader import ComponentLibrary
from physics.structures.materials import MaterialProps

SUPPORTED_SWEEP_AXES = frozenset({"battery_capacity_ah", "rotor_count", "arm_length_m", "payload_kg"})
SUPPORTED_CONSTRAINTS = frozenset({"max_mass_kg", "min_structural_margin", "min_endurance_s"})

PARETO_CAVEATS = [
    "Pareto frontier ranks modeled candidates over (mass_kg down, endurance_s up) only.",
    "Model-based exploration over reduced-order equations; not global optimality outside the evaluated grid.",
    "Optimization over modeled equations retains all failed/infeasible/censored candidates and does NOT validate physical flightworthiness.",
]


def _canon_hash(data: Any) -> str:
    return sha256(json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")).hexdigest()


def run_bounded_sweep(
    design: DroneDesign,
    library: ComponentLibrary,
    grid_spec: dict[str, list[Any]],
    *,
    material: MaterialProps | None = None,
    constraints: dict[str, float] | None = None,
    seed: int = 42,
    max_endurance_s: float = 24 * 3600.0,
) -> dict[str, Any]:
    """Run an exhaustive bounded grid sweep retaining feasible, infeasible, invalid, missing-data, and censored candidates."""
    unknown_axes = sorted(set(grid_spec) - SUPPORTED_SWEEP_AXES)
    if unknown_axes:
        raise ValueError(f"Unrecognised sweep grid axes: {unknown_axes!r}")
    for key in SUPPORTED_SWEEP_AXES:
        vals = grid_spec.get(key)
        if not vals:
            raise ValueError(f"Sweep grid missing non-empty axis {key!r}")

    constraints = dict(constraints or {})
    unknown_constraints = sorted(set(constraints) - SUPPORTED_CONSTRAINTS)
    if unknown_constraints:
        raise ValueError(f"Unrecognised sweep constraints: {unknown_constraints!r}")
    for c_key, c_val in constraints.items():
        if c_val is not None and not (isinstance(c_val, (int, float)) and not isinstance(c_val, bool) and math.isfinite(float(c_val))):
            raise ValueError(f"Constraint {c_key!r} must be finite, got {c_val!r}")

    max_mass_kg = constraints.get("max_mass_kg")
    min_margin = constraints.get("min_structural_margin")
    min_endurance_s = constraints.get("min_endurance_s")

    raw_results = run_grid(design, library, grid_spec, material=material, max_endurance_s=max_endurance_s)
    enriched: list[CandidateResult] = []
    for cand in raw_results:
        extra_flags = list(cand.flags)
        feasible = cand.feasible
        cstatus = cand.candidate_status
        if feasible and cand.mass_kg is not None and max_mass_kg is not None and cand.mass_kg > float(max_mass_kg):
            feasible = False
            cstatus = "INFEASIBLE"
            extra_flags.append(f"constraint_mass_exceeded: {cand.mass_kg:.3f} > {float(max_mass_kg):.3f} kg")
        if feasible and min_margin is not None and (cand.structural_margin is None or cand.structural_margin < float(min_margin)):
            feasible = False
            cstatus = "INFEASIBLE"
            extra_flags.append("constraint_structural_margin_below_min")
        if feasible and min_endurance_s is not None and (
            cand.endurance_to_warning_s is None or cand.endurance_to_warning_s < float(min_endurance_s)
        ):
            feasible = False
            cstatus = "INFEASIBLE"
            extra_flags.append("constraint_endurance_below_min")
        enriched.append(
            CandidateResult(
                params=dict(cand.params),
                mass_kg=cand.mass_kg,
                hover_thrust_per_rotor_n=cand.hover_thrust_per_rotor_n,
                hover_current_total_a=cand.hover_current_total_a,
                hover_power_w=cand.hover_power_w,
                v_bus_v=cand.v_bus_v,
                endurance_to_warning_s=cand.endurance_to_warning_s,
                structural_margin=cand.structural_margin,
                feasible=feasible,
                flags=extra_flags,
                candidate_status=cstatus,
                endurance_censored=cand.endurance_censored,
                endurance_horizon_s=cand.endurance_horizon_s,
            )
        )

    front = pareto_front(enriched)
    rows = [c.as_row() for c in enriched]
    front_rows = [c.as_row() for c in front]
    infeasible_rows = [r for r in rows if not r["feasible"]]
    invalid_or_unsupported = [r for r in rows if r["candidate_status"] in ("INVALID_CANDIDATE", "UNSUPPORTED_OR_MISSING_DATA")]
    censored_rows = [r for r in rows if r["endurance_censored"]]

    summary = {
        "schema_version": "1.0",
        "seed": int(seed),
        "constraints": constraints,
        "grid_spec": grid_spec,
        "total_candidates": len(rows),
        "feasible_count": len(rows) - len(infeasible_rows),
        "infeasible_count": len(infeasible_rows),
        "invalid_or_unsupported_count": len(invalid_or_unsupported),
        "censored_count": len(censored_rows),
        "candidates": rows,
        "pareto_frontier": front_rows,
        "caveats": PARETO_CAVEATS,
        "model_exploration_only": True,
        "physical_validation_status": "UNVALIDATED",
    }
    summary["candidates_sha256"] = _canon_hash({"rows": rows, "front": front_rows, "seed": int(seed), "constraints": constraints})
    return summary
