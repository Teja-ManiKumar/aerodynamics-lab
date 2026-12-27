"""Uncertainty quantification (M7): Monte Carlo over declared parameter
uncertainties for the static-hover endurance and hover point.

Sampled parameters (each with its provenance-backed range):
  - battery capacity ±10 % (pack clones; the mass of declared "battery"
    parts scales with capacity under an estimated relation),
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
    n_cancelled: int = 0
    n_unknown: int = 0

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
            "n_cancelled": self.n_cancelled,
            "n_unknown": self.n_unknown,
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
        self.battery_part_mass_kg = sum(p.mass_kg for p in design.parts if p.name == "battery")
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
        mass = (
            self.mass_non_motor
            + self.battery_part_mass_kg * (capacity_factor - 1.0)
            + self.motor_mass * motor_mass_factor * self.n_motors
        )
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
    # Legacy evaluators omit the label. An explicit failure takes precedence
    # over any stale success flag or output left by an interrupted evaluation.
    raw_outcome = r.get("outcome", "feasible")
    raw_end = r.get("endurance_s")
    if not isinstance(raw_outcome, str):
        return "unknown", None
    if raw_outcome in ("cancelled", "canceled"):
        return "cancelled", None
    if raw_outcome in ("infeasible", "unsupported", "numerical_failure", "missing_result"):
        return raw_outcome, None
    if raw_outcome == "censored" or (
        "outcome" not in r and raw_end is None and r.get("censored_at_s") is not None
    ):
        if r.get("feasible") is False:
            return "unknown", None
        horizon = r.get("censored_at_s")
        if horizon is None:
            return "censored", None
        try:
            limit = float(horizon)
        except (ValueError, TypeError, OverflowError):
            return "numerical_failure", None
        if not math.isfinite(limit) or limit < 0:
            return "numerical_failure", None
        return "censored", limit
    if raw_outcome != "feasible":
        return "unknown", None
    feasible = r.get("feasible")
    if not isinstance(feasible, (bool, np.bool_)):
        return "missing_result", None
    if not feasible:
        return "infeasible", None
    if raw_end is None:
        return "missing_result", None
    try:
        val = float(raw_end)
    except (ValueError, TypeError, OverflowError):
        return "numerical_failure", None
    if not math.isfinite(val) or val < 0.0:
        return "numerical_failure", None
    return "feasible", val


def monte_carlo_endurance(
    design: DroneDesign | None,
    library: ComponentLibrary | None,
    n_samples: int = 200,
    seed: int = 42,
    sample_evaluator: Callable[..., dict[str, Any] | None] | None = None,
) -> UQResult:
    if n_samples < 1:
        raise ValueError("n_samples must be >= 1")
    if sample_evaluator is None:
        if design is None or library is None:
            raise ValueError("design and library are required unless sample_evaluator is provided")
        sampler = EnduranceSampler(design, library)
        eval_fn = sampler.evaluate
    else:
        eval_fn = sample_evaluator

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
        "cancelled": 0,
        "unknown": 0,
    }
    censored_horizon: float | None = None
    for _ in range(n_samples):
        kwargs = {
            key: float(1.0 + rng.uniform(-unc, unc))
            for _name, key, unc in PARAMETERS
        }
        r = eval_fn(**kwargs)
        outcome, val = _classify_sample_outcome(r)
        counts[outcome] += 1
        if outcome == "censored":
            # A single reported horizon is meaningful only if all limits agree.
            if counts["censored"] == 1:
                censored_horizon = val
            elif censored_horizon != val:
                censored_horizon = None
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
        "The built-in sampler scales mass for design parts named 'battery' with pack capacity "
        "(estimated relation). With no such part, the capacity sweep holds design mass fixed.",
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
        n_cancelled=counts["cancelled"],
        n_unknown=counts["unknown"],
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


@dataclass(frozen=True)
class UncertaintyQuantity:
    """Explicit uncertainty provenance contract (§38)."""

    quantity: str
    units: str
    reference_value: float
    distribution_kind: str  # "normal" | "uniform" | "interval" | "correlated_normal"
    distribution_params: dict[str, float]
    source: str
    applicability: str
    correlation_assumptions: str
    data_quality: str
    provenance_kind: str  # "measured" | "estimated" | "synthetic"
    epistemic_only: bool = False


def _correlations(covariance: np.ndarray, std: np.ndarray) -> np.ndarray:
    # Divide by the larger standard deviation first to avoid forming a product
    # that can underflow or overflow for otherwise representable input scales.
    with np.errstate(over="ignore"):
        return covariance / np.maximum.outer(std, std) / np.minimum.outer(std, std)


def validate_covariance_matrix(cov: np.ndarray | list[list[float]], expected_dim: int) -> np.ndarray:
    """Validate finiteness, square shape, symmetry, and positive semidefiniteness (§40)."""
    mat = np.asarray(cov, dtype=float)
    if expected_dim < 1 or mat.shape != (expected_dim, expected_dim):
        raise ValueError(f"Covariance matrix must be non-empty with shape ({expected_dim}, {expected_dim}), got {mat.shape}")
    if not np.all(np.isfinite(mat)):
        raise ValueError("Covariance matrix contains nonfinite entries")

    variance = np.diag(mat)
    if np.any(variance < 0.0):
        raise ValueError("Covariance matrix contains negative variances")
    active = variance > 0.0
    if np.any(mat[~active, :] != 0.0) or np.any(mat[:, ~active] != 0.0):
        raise ValueError("An input with zero variance must have zero covariance")
    if not np.any(active):
        return mat.copy()

    # Apply numerical tolerances to dimensionless correlations. A single scale
    # for covariance entries can hide invalid directions when inputs use different units.
    std = np.sqrt(variance[active])
    corr = _correlations(mat[np.ix_(active, active)], std)
    if np.any(np.abs(corr) > 1.0 + 1e-12):
        raise ValueError("Covariance implies a correlation outside [-1, 1]")
    if not np.allclose(corr, corr.T, atol=1e-12, rtol=1e-12):
        raise ValueError("Covariance matrix is not symmetric")
    minimum_eigenvalue = float(np.linalg.eigvalsh(0.5 * (corr + corr.T))[0])
    if minimum_eigenvalue < -1e-11:
        raise ValueError(f"Covariance matrix is not positive semidefinite (min correlation eigenvalue={minimum_eigenvalue:.3e})")
    symmetric = mat + 0.5 * (mat.T - mat)
    lower = np.tril_indices(expected_dim, -1)
    symmetric[lower] = symmetric.T[lower]
    return symmetric


def propagate_linear_covariance_uncertainty(
    mean_x: np.ndarray | list[float],
    cov_x: np.ndarray | list[list[float]],
    y_fn: Callable[[np.ndarray], np.ndarray | float],
    *,
    jacobian: np.ndarray | list[list[float]] | None = None,
    fd_step: float = 1e-6,
) -> dict[str, Any]:
    """First-order GUM (JCGM 100 / NIST TN 1297) linear covariance propagation Sigma_y = J Sigma_x J^T (§40-42)."""
    x0 = np.asarray(mean_x, dtype=float).reshape(-1)
    d = len(x0)
    if d < 1 or not np.all(np.isfinite(x0)):
        raise ValueError("mean_x must be non-empty and finite")
    if fd_step <= 0.0 or not math.isfinite(fd_step):
        raise ValueError("fd_step must be positive and finite")
    sym_cov = validate_covariance_matrix(cov_x, d)

    y0 = np.atleast_1d(np.asarray(y_fn(x0), dtype=float)).reshape(-1)
    m = len(y0)
    if m < 1 or not np.all(np.isfinite(y0)):
        raise ValueError("Model evaluation at nominal mean_x produced nonfinite output")

    if jacobian is not None:
        J = np.asarray(jacobian, dtype=float)
        if J.shape != (m, d) or not np.all(np.isfinite(J)):
            raise ValueError(f"Provided Jacobian must be finite with shape ({m}, {d})")
    else:
        J = np.zeros((m, d), dtype=float)
        for j in range(d):
            h = fd_step * max(1.0, abs(float(x0[j])))
            xp = x0.copy()
            xm = x0.copy()
            xp[j] += h
            xm[j] -= h
            yp = np.atleast_1d(np.asarray(y_fn(xp), dtype=float)).reshape(-1)
            ym = np.atleast_1d(np.asarray(y_fn(xm), dtype=float)).reshape(-1)
            if yp.shape != (m,) or ym.shape != (m,) or not (np.all(np.isfinite(yp)) and np.all(np.isfinite(ym))):
                raise ValueError(f"Central difference sensitivity failed at input index {j}")
            J[:, j] = (yp - ym) / (2.0 * h)

    cov_y = J @ sym_cov @ J.T
    cov_y = 0.5 * (cov_y + cov_y.T)
    diag_y = np.maximum(0.0, np.diag(cov_y))
    std_y = np.sqrt(diag_y)
    return {
        "method": "FIRST_ORDER_GUM_JCGM_100",
        "mean_y": y0.tolist(),
        "cov_y": cov_y.tolist(),
        "std_y": std_y.tolist(),
        "jacobian": J.tolist(),
        "linearization_warning": "First-order linearization only; invalid across discontinuities or vanishing local derivatives.",
    }


def summarize_outcome_accounting(n_success: int, n_failed: int, n_unresolved: int) -> dict[str, Any]:
    """Explicit conditional rate and unresolved bounds without equating bounds to confidence intervals (§45)."""
    if min(n_success, n_failed, n_unresolved) < 0:
        raise ValueError("Outcome counts must be non-negative")
    n_req = n_success + n_failed + n_unresolved
    n_res = n_success + n_failed
    cond = (n_success / n_res) if n_res > 0 else None
    se_cond = math.sqrt(cond * (1.0 - cond) / n_res) if (cond is not None and n_res > 0) else None
    return {
        "n_requested": n_req,
        "n_resolved": n_res,
        "n_success": n_success,
        "n_failed": n_failed,
        "n_unresolved": n_unresolved,
        "conditional_success_fraction": cond,
        "bernoulli_standard_error_conditional": se_cond,
        "unresolved_lower_bound": (n_success / n_req) if n_req > 0 else None,
        "unresolved_upper_bound": ((n_success + n_unresolved) / n_req) if n_req > 0 else None,
        "interpretation": "OUTCOME_ACCOUNTING_BOUNDS_NOT_CONFIDENCE_INTERVAL_OR_PHYSICAL_RELIABILITY",
    }


def compute_independent_variance_sensitivities(
    means: np.ndarray | list[float],
    stds: np.ndarray | list[float],
    y_scalar_fn: Callable[[np.ndarray], float],
    *,
    is_correlated: bool = False,
    n_samples: int = 4096,
    seed: int = 42,
) -> dict[str, Any]:
    """First-order variance-based sensitivity indices for independent Gaussian inputs (§43)."""
    if is_correlated:
        raise ValueError("Independent Sobol variance indices are inapplicable to correlated inputs without covariance-aware decomposition")
    m_arr = np.asarray(means, dtype=float).reshape(-1)
    s_arr = np.asarray(stds, dtype=float).reshape(-1)
    if len(m_arr) != len(s_arr) or np.any(s_arr < 0.0) or not (np.all(np.isfinite(m_arr)) and np.all(np.isfinite(s_arr))):
        raise ValueError("means and non-negative stds must align and be finite")
    rng = np.random.default_rng(seed)
    d = len(m_arr)
    A = rng.normal(m_arr, s_arr, size=(n_samples, d))
    B = rng.normal(m_arr, s_arr, size=(n_samples, d))
    yA = np.array([float(y_scalar_fn(row)) for row in A], dtype=float)
    yB = np.array([float(y_scalar_fn(row)) for row in B], dtype=float)
    if not (np.all(np.isfinite(yA)) and np.all(np.isfinite(yB))):
        raise ValueError("Variance sensitivity requires finite model outputs")
    var_y = float(np.var(np.concatenate([yA, yB])))
    s1: list[float | None] = []
    if var_y <= 0.0 or not math.isfinite(var_y):
        s1 = [None for _ in range(d)]
    else:
        # Center the covariance estimator so a change of output origin cancels
        # even with a finite sample and the same random draws.
        centered_yB = yB - np.mean(yB)
        for i in range(d):
            ABi = A.copy()
            ABi[:, i] = B[:, i]
            yABi = np.array([float(y_scalar_fn(row)) for row in ABi], dtype=float)
            if not np.all(np.isfinite(yABi)):
                raise ValueError("Variance sensitivity requires finite model outputs for hybrid inputs")
            v_i = float(np.mean(centered_yB * (yABi - yA)))
            s1.append(max(0.0, min(1.0, v_i / var_y)))
    return {
        "rng": "numpy.random.PCG64",
        "seed": seed,
        "n_samples": n_samples,
        "mean_y": float(np.mean(yA)),
        "var_y": var_y,
        "first_order_indices": s1,
        "independent_inputs_assumed": True,
    }


def compute_validation_comparison_metrics(
    predicted: np.ndarray | list[float],
    measured: np.ndarray | list[float],
    *,
    u_num: float = 0.0,
    u_input: float = 0.0,
    u_meas: float = 0.0,
    cov_matrix: np.ndarray | list[list[float]] | None = None,
    q_pred_wxyz: list[float] | np.ndarray | None = None,
    q_meas_wxyz: list[float] | np.ndarray | None = None,
) -> dict[str, Any]:
    """Compute ASME V&V 20 comparison error E = S - D, u_val, multivariate d^2, and shortest quaternion angle (§58-64)."""
    for nm, uv in (("u_num", u_num), ("u_input", u_input), ("u_meas", u_meas)):
        if not math.isfinite(float(uv)) or float(uv) < 0.0:
            raise ValueError(f"{nm} must be finite and non-negative")
    s_arr = np.asarray(predicted, dtype=float).reshape(-1)
    d_arr = np.asarray(measured, dtype=float).reshape(-1)
    if s_arr.shape != d_arr.shape or s_arr.size == 0 or not (np.all(np.isfinite(s_arr)) and np.all(np.isfinite(d_arr))):
        raise ValueError("predicted and measured must match in shape, be non-empty, and be finite")

    e_vec = s_arr - d_arr
    u_val = math.sqrt(float(u_num) ** 2 + float(u_input) ** 2 + float(u_meas) ** 2)
    mahalanobis_d2: float | None = None
    if cov_matrix is not None:
        cov = validate_covariance_matrix(cov_matrix, len(e_vec))
        std = np.sqrt(np.diag(cov))
        if np.any(std == 0.0):
            raise ValueError("Singular validation covariance matrix with zero variance")
        corr = _correlations(cov, std)
        cond = float(np.linalg.cond(corr))
        if not math.isfinite(cond) or cond > 1e10:
            raise ValueError(f"Singular or poorly conditioned validation correlation matrix (cond={cond:.3e})")
        try:
            factor = np.linalg.cholesky(corr)
        except np.linalg.LinAlgError as exc:
            raise ValueError("Validation correlation matrix must be positive definite") from exc
        with np.errstate(over="ignore", invalid="ignore"):
            whitened = np.linalg.solve(factor, e_vec / std)
            mahalanobis_d2 = float(whitened @ whitened)
        if not math.isfinite(mahalanobis_d2):
            raise ValueError("Validation covariance distance is not finite")

    quat_angle_rad: float | None = None
    quat_angle_deg: float | None = None
    if q_pred_wxyz is not None and q_meas_wxyz is not None:
        q1 = np.asarray(q_pred_wxyz, dtype=float).reshape(4)
        q2 = np.asarray(q_meas_wxyz, dtype=float).reshape(4)
        n1, n2 = float(np.linalg.norm(q1)), float(np.linalg.norm(q2))
        if n1 <= 1e-12 or n2 <= 1e-12 or not (np.all(np.isfinite(q1)) and np.all(np.isfinite(q2))):
            raise ValueError("Quaternions must be non-zero and finite")
        dot = min(1.0, max(0.0, abs(float(np.dot(q1 / n1, q2 / n2)))))
        quat_angle_rad = 2.0 * math.acos(dot)
        quat_angle_deg = math.degrees(quat_angle_rad)

    return {
        "comparison_errors": e_vec.tolist(),
        "mae": float(np.mean(np.abs(e_vec))),
        "rmse": float(np.sqrt(np.mean(e_vec * e_vec))),
        "bias": float(np.mean(e_vec)),
        "u_val": u_val,
        "mahalanobis_d2": mahalanobis_d2,
        "quaternion_geodesic_rad": quat_angle_rad,
        "quaternion_geodesic_deg": quat_angle_deg,
        "physical_validation_accepted": False,
    }
