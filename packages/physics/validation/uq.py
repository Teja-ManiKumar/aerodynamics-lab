"""Uncertainty quantification (M7): Monte Carlo over declared parameter
uncertainties for the static-hover endurance and hover point.

Sampled parameters (each with its provenance-backed range):
  - battery capacity ±10 % (pack clones; mass scales with capacity —
    estimated relations, flagged),
  - battery internal resistance ±50 % (flagged estimate),
  - thrust table ±3 % (dataset uncertainty from manufacturer report MN.00011).
    EXACT equivalence used: uncertain delivered thrust at fixed required lift
    is identical to holding mass/thrust_factor with the nominal table — so
    the sampler evaluates the nominal dataset at the equivalent mass,
  - motor mass ±2 % (sourced; shifts total carried mass).

Deterministic seeding (traceable). The report carries best estimate, std,
5/95 percentiles, and a one-at-a-time sensitivity ranking so the user knows
WHICH measurement would most reduce uncertainty.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any, Callable

import numpy as np

from aeroforge_schemas.design import DroneDesign
from physics.constants import STANDARD_GRAVITY
from physics.propulsion.battery import BatteryPack, PowertrainError
from physics.propulsion.dataset import OutOfEnvelopeError, PowertrainDataset
from physics.propulsion.loader import ComponentLibrary
from physics.propulsion.powertrain import StaticPowertrain
from physics.propulsion.esc import Esc

THRUST_UNCERTAINTY = 0.03    # dataset source uncertainty (MN.00011)
CAPACITY_UNCERTAINTY = 0.10
RESISTANCE_UNCERTAINTY = 0.50  # flagged estimate
MOTOR_MASS_UNCERTAINTY = 0.02

# (name, sample-key) pairs for the Monte Carlo and the sensitivity edges.
PARAMETERS = [
    ("battery_capacity", "capacity_factor", CAPACITY_UNCERTAINTY),
    ("battery_resistance", "resistance_factor", RESISTANCE_UNCERTAINTY),
    ("thrust", "thrust_factor", THRUST_UNCERTAINTY),
    ("motor_mass", "motor_mass_factor", MOTOR_MASS_UNCERTAINTY),
]


def _round_opt(v: float | None, ndigits: int = 3) -> float | None:
    return None if v is None else round(v, ndigits)


@dataclass
class UQResult:
    quantity: str
    unit: str
    n_samples: int
    best_estimate: float | None
    mean: float | None
    std: float | None
    p05: float | None
    p95: float | None
    sensitivities: dict[str, dict] = field(default_factory=dict)
    notes: list[str] = field(default_factory=list)
    n_requested: int = 0
    n_evaluated: int = 0
    n_feasible: int = 0
    n_infeasible: int = 0
    n_unsupported: int = 0
    n_numerical_failure: int = 0
    n_censored: int = 0
    n_missing: int = 0
    p_feasible_model: float | None = None
    p_feasible_or_censored_model: float | None = None
    statistics_scope: str = "CONDITIONAL_ON_FEASIBLE_UNCENSORED_SAMPLES"
    distribution_status: str = "MODEL_PARAMETER_SAMPLING_ONLY"
    censored_at_s: float | None = None

    def summary(self) -> dict[str, Any]:
        return {
            "quantity": self.quantity,
            "unit": self.unit,
            "n_samples": self.n_samples,
            "n_requested": self.n_requested,
            "n_evaluated": self.n_evaluated,
            "n_feasible": self.n_feasible,
            "n_infeasible": self.n_infeasible,
            "n_unsupported": self.n_unsupported,
            "n_numerical_failure": self.n_numerical_failure,
            "n_censored": self.n_censored,
            "n_missing": self.n_missing,
            "p_feasible_model": _round_opt(self.p_feasible_model, 6),
            "p_feasible_or_censored_model": _round_opt(self.p_feasible_or_censored_model, 6),
            "feasibility_definition": "N_feasible / N_evaluated under model-only sampling; not physical reliability.",
            "statistics_scope": self.statistics_scope,
            "distribution_status": self.distribution_status,
            "censored_at_s": self.censored_at_s,
            "best_estimate": _round_opt(self.best_estimate, 3),
            "mean": _round_opt(self.mean, 3),
            "std": _round_opt(self.std, 3),
            "p05": _round_opt(self.p05, 3),
            "p95": _round_opt(self.p95, 3),
            "sensitivities": self.sensitivities,
            "notes": self.notes,
        }


class EnduranceSampler:
    """Static-hover endurance as a function of the uncertain parameters."""

    def __init__(self, design: DroneDesign, library: ComponentLibrary,
                 max_duration_s: float = 24 * 3600.0) -> None:
        if design.powertrain is None:
            raise ValueError("UQ needs a design with a powertrain block")
        motor = library.motor(design.powertrain.motor_id)
        prop = library.propeller(design.powertrain.propeller_id)
        self.battery_spec = library.battery(design.powertrain.battery_id)
        esc_spec = library.esc(design.powertrain.esc_id)
        dataset = PowertrainDataset(motor, prop.motor_test_data_key or prop.id)
        self.powertrain = StaticPowertrain(dataset, Esc(esc_spec),
                                           BatteryPack(self.battery_spec),
                                           units=len(design.rotors))
        self.units = len(design.rotors)
        self.max_duration_s = max_duration_s

        self.mass_non_motor = float(
            sum(p.mass_kg for p in design.parts if not p.name.startswith("motor_"))
        )
        self.motor_mass = motor.mass_kg if motor.mass_kg is not None else 0.0
        self.n_motors = max(
            sum(1 for p in design.parts if p.name.startswith("motor_")), self.units
        )

    def evaluate(
        self,
        capacity_factor: float = 1.0,
        resistance_factor: float = 1.0,
        thrust_factor: float = 1.0,
        motor_mass_factor: float = 1.0,
    ) -> dict[str, Any]:
        factors = (capacity_factor, resistance_factor, thrust_factor, motor_mass_factor)
        if not all(math.isfinite(float(x)) for x in factors) or capacity_factor <= 0.0 or resistance_factor < 0.0 or thrust_factor <= 0.0 or motor_mass_factor < 0.0:
            return {"feasible": False, "outcome": "unsupported", "endurance_s": None, "power_w": None, "reason": "invalid_sample_factor"}
        spec = self.battery_spec.model_copy(update={
            "capacity_ah": self.battery_spec.capacity_ah * capacity_factor,
            "mass_kg": (self.battery_spec.mass_kg * capacity_factor
                        if self.battery_spec.mass_kg is not None else None),
            "internal_resistance_ohm": (
                self.battery_spec.internal_resistance_ohm * resistance_factor
                if self.battery_spec.internal_resistance_ohm is not None else None
            ),
        })
        from physics.propulsion.dataset import PowertrainDataset as _PD

        dataset = self.powertrain.dataset
        assert isinstance(dataset, _PD)
        powertrain = StaticPowertrain(dataset, self.powertrain.esc,
                                      BatteryPack(spec), units=self.units)
        mass = self.mass_non_motor + self.motor_mass * motor_mass_factor * self.n_motors
        if not math.isfinite(mass) or mass <= 0.0:
            return {"feasible": False, "outcome": "unsupported", "endurance_s": None, "power_w": None, "reason": "nonpositive_mass"}
        # Thrust uncertainty: identical to hovering mass/thrust_factor with the
        # nominal table (exact equivalence for the static case).
        mass_eff = mass / thrust_factor
        try:
            res = powertrain.static_hover(mass_eff, max_duration_s=self.max_duration_s, dt_s=30.0)
        except OutOfEnvelopeError as exc:
            msg = str(exc).lower()
            outcome = "infeasible" if ("thrust" in msg or "hover" in msg) else "unsupported"
            return {"feasible": False, "outcome": outcome, "endurance_s": None, "power_w": None, "reason": str(exc)}
        except PowertrainError as exc:
            msg = str(exc).lower()
            outcome = "numerical_failure" if "did not converge" in msg else "infeasible"
            return {"feasible": False, "outcome": outcome, "endurance_s": None, "power_w": None, "reason": str(exc)}
        except (ValueError, ZeroDivisionError, FloatingPointError) as exc:
            return {"feasible": False, "outcome": "unsupported", "endurance_s": None, "power_w": None, "reason": str(exc)}

        power_w = res.hover_point.total_power_w
        if not math.isfinite(power_w) or (res.endurance_to_warning_s is not None and not math.isfinite(res.endurance_to_warning_s)):
            return {"feasible": False, "outcome": "numerical_failure", "endurance_s": None, "power_w": None, "reason": "nonfinite_hover_output"}
        if res.endurance_to_warning_s is None:
            if res.limit_issues:
                return {"feasible": False, "outcome": "infeasible", "endurance_s": None, "power_w": power_w, "reason": "; ".join(res.limit_issues)}
            return {
                "feasible": True,
                "outcome": "censored",
                "endurance_s": None,
                "censored_at_s": self.max_duration_s,
                "power_w": power_w,
                "reason": "right_censored_at_max_duration",
            }
        if res.limit_issues:
            return {"feasible": False, "outcome": "infeasible", "endurance_s": None, "power_w": power_w, "reason": "; ".join(res.limit_issues)}
        return {
            "feasible": True,
            "outcome": "feasible",
            "endurance_s": float(res.endurance_to_warning_s),
            "power_w": float(power_w),
        }


def _classify_sample_outcome(r: dict[str, Any] | None) -> tuple[str, float | None]:
    if not isinstance(r, dict):
        return "missing_result", None
    raw_outcome = r.get("outcome")
    raw_end = r.get("endurance_s")
    if raw_outcome in ("infeasible", "unsupported", "numerical_failure", "censored", "missing_result"):
        return str(raw_outcome), (None if raw_end is None else float(raw_end))
    if not bool(r.get("feasible", False)):
        return "infeasible", None
    if raw_end is None:
        return ("censored" if r.get("censored_at_s") is not None else "missing_result"), None
    val = float(raw_end)
    if not math.isfinite(val) or val < 0.0:
        return "numerical_failure", None
    return "feasible", val


def monte_carlo_endurance(
    design: DroneDesign | None,
    library: ComponentLibrary | None,
    n_samples: int = 200,
    seed: int = 42,
    sample_evaluator: Callable[..., dict[str, Any]] | None = None,
) -> UQResult:
    if n_samples < 1:
        raise ValueError("n_samples must be >= 1")
    if sample_evaluator is None:
        if design is None or library is None:
            raise ValueError("design and library are required unless sample_evaluator is provided")
        sampler = EnduranceSampler(design, library)
        eval_fn = sampler.evaluate
        max_dur_s = sampler.max_duration_s
    else:
        eval_fn = sample_evaluator
        max_dur_s = None

    rng = np.random.default_rng(seed)

    base = eval_fn()
    base_outcome, base_val = _classify_sample_outcome(base)
    samples: list[float] = []
    counts = {
        "feasible": 0,
        "infeasible": 0,
        "unsupported": 0,
        "numerical_failure": 0,
        "censored": 0,
        "missing_result": 0,
    }
    censored_horizon: float | None = max_dur_s
    for _ in range(n_samples):
        kwargs = {
            key: float(1.0 + rng.uniform(-unc, unc))
            for _name, key, unc in PARAMETERS
        }
        r = eval_fn(**kwargs)
        outcome, val = _classify_sample_outcome(r)
        counts[outcome] = counts.get(outcome, 0) + 1
        if outcome == "censored" and isinstance(r, dict) and r.get("censored_at_s") is not None:
            censored_horizon = float(r["censored_at_s"])
        if outcome == "feasible" and val is not None:
            samples.append(val)
    arr = np.array(samples, dtype=float)
    n_eval = sum(counts.values())
    n_feas = counts["feasible"]
    n_cens = counts["censored"]

    # One-at-a-time sensitivities at the parameter edges without zero-filling failures.
    sens: dict[str, dict[str, Any]] = {}
    for name, key, unc in PARAMETERS:
        lo = eval_fn(**{key: 1.0 - unc})
        hi = eval_fn(**{key: 1.0 + unc})
        lo_out, e_lo = _classify_sample_outcome(lo)
        hi_out, e_hi = _classify_sample_outcome(hi)
        sens[name] = {
            "endurance_low_s": round(e_lo, 3) if (lo_out == "feasible" and e_lo is not None) else None,
            "endurance_high_s": round(e_hi, 3) if (hi_out == "feasible" and e_hi is not None) else None,
            "delta_s": round(abs(e_hi - e_lo), 3) if (lo_out == "feasible" and hi_out == "feasible" and e_lo is not None and e_hi is not None) else None,
            "low_outcome": lo_out,
            "high_outcome": hi_out,
            "status": "AVAILABLE" if (lo_out == "feasible" and hi_out == "feasible" and e_lo is not None and e_hi is not None) else "UNAVAILABLE_EDGE_FAILURE_OR_CENSORED",
        }

    notes = [
        f"thrust table ±{THRUST_UNCERTAINTY:.0%} (dataset uncertainty, MN.00011)",
        f"battery capacity ±{CAPACITY_UNCERTAINTY:.0%}; resistance "
        f"±{RESISTANCE_UNCERTAINTY:.0%} (capacity/R flagged estimated — "
        "expected dominant uncertainty source)",
        f"motor mass ±{MOTOR_MASS_UNCERTAINTY:.0%} (sourced)",
        "deterministic seeding; static-hover endurance to the 3.5 V/cell warning",
        "conditional statistics cover finite uncensored feasible samples only; p_feasible_model = N_feasible / N_evaluated under model assumptions",
        "required hover thrust uses STANDARD_GRAVITY = "
        f"{STANDARD_GRAVITY} m/s² (site-specific g differs negligibly)",
    ]
    return UQResult(
        quantity="hover endurance (to 3.5 V/cell warning)",
        unit="s",
        n_samples=n_feas,
        n_requested=n_samples,
        n_evaluated=n_eval,
        n_feasible=n_feas,
        n_infeasible=counts["infeasible"],
        n_unsupported=counts["unsupported"],
        n_numerical_failure=counts["numerical_failure"],
        n_censored=n_cens,
        n_missing=counts["missing_result"],
        p_feasible_model=(n_feas / n_eval) if n_eval > 0 else None,
        p_feasible_or_censored_model=((n_feas + n_cens) / n_eval) if n_eval > 0 else None,
        statistics_scope=("CONDITIONAL_ON_FEASIBLE_UNCENSORED_SAMPLES" if n_feas > 0 else "UNAVAILABLE_ZERO_FEASIBLE_SAMPLES"),
        distribution_status="MODEL_PARAMETER_SAMPLING_ONLY",
        censored_at_s=(censored_horizon if n_cens > 0 else None),
        best_estimate=base_val if (base_outcome == "feasible") else None,
        mean=float(arr.mean()) if len(arr) else None,
        std=float(arr.std()) if len(arr) else None,
        p05=float(np.percentile(arr, 5)) if len(arr) else None,
        p95=float(np.percentile(arr, 95)) if len(arr) else None,
        sensitivities=sens,
        notes=notes,
    )
