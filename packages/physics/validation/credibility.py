"""M9 Phase 9 — strict credibility gate.

Every engineering result receives exactly one of four statuses:

  VALIDATED_FOR_THIS_DECISION   independent physical evidence demonstrates
      sufficient predictive accuracy within the applicable operating envelope
  PROMISING_FURTHER_EVIDENCE_REQUIRED  the model functions, but independent
      validation / uncertainty / applicability evidence is insufficient
  FAILED_ENGINEERING_REQUIREMENTS  the predicted system violates specified
      performance or safety requirements
  INCONCLUSIVE  the model or available evidence cannot support a reliable
      conclusion

No result may receive VALIDATED_FOR_THIS_DECISION merely because software
tests pass, manufacturer tables are reproduced, or Monte Carlo runs complete.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any


class Status(str, Enum):
    VALIDATED_FOR_THIS_DECISION = "VALIDATED_FOR_THIS_DECISION"
    PROMISING = "PROMISING_FURTHER_EVIDENCE_REQUIRED"
    FAILED = "FAILED_ENGINEERING_REQUIREMENTS"
    INCONCLUSIVE = "INCONCLUSIVE"


class ImplementationStatus(str, Enum):
    IMPLEMENTED = "implemented"
    UNSUPPORTED = "unsupported"
    INVALID_INPUT = "invalid_input"
    EXECUTION_FAILED = "execution_failed"
    EXECUTION_COMPLETED = "execution_completed"


class NumericalStatus(str, Enum):
    CONVERGED = "converged"
    NOT_CONVERGED = "not_converged"
    NUMERICALLY_VERIFIED = "numerically_verified_for_selected_fixtures"
    SPATIAL_INCOMPLETE = "spatial_qualification_incomplete"
    TEMPORAL_INCOMPLETE = "temporal_qualification_incomplete"
    DIAGNOSTIC_UNAVAILABLE = "required_diagnostic_unavailable"


class PhysicalEvidenceStatus(str, Enum):
    ANALYTICAL_REFERENCE_ONLY = "analytical_reference_only"
    SYNTHETIC_BENCHMARK = "synthetic_benchmark"
    DEVELOPMENT_COMPARISON = "development_comparison"
    CALIBRATION_EVIDENCE = "calibration_evidence"
    INDEPENDENT_CONFIRMATORY = "independent_confirmatory_evidence"
    VALIDATION_INCOMPLETE = "physical_validation_incomplete"
    ACCEPTED_WITHIN_DOMAIN = "accepted_within_specified_validated_domain"


class EngineeringDecisionStatus(str, Enum):
    SUPPORTED_WITHIN_DOMAIN = "supported_within_a_qualified_intended_use"
    EXPLORATORY_ONLY = "exploratory_only"
    INCONCLUSIVE = "inconclusive"
    MODELED_LIMIT_EXCEEDED = "modelled_limit_exceeded"
    OUTSIDE_MODEL_DOMAIN = "outside_applicable_model_domain"


def propagate_upstream_qualification(
    *,
    upstream_statuses: dict[str, str] | None = None,
    unverified_items: list[str] | None = None,
    iterative_converged: bool = True,
    discretization_verified: bool = True,
    diagnostics_available: bool = True,
    independent_validation_accepted: bool = False,
    limit_exceeded: bool = False,
    outside_domain: bool = False,
    unsupported_reason: str | None = None,
) -> dict[str, Any]:
    """Propagate upstream evidence/provenance constraints so downstream runs cannot self-promote."""
    upstream = dict(upstream_statuses or {})
    limitations: list[str] = []
    has_unqualified_upstream = False
    for discipline, tag in upstream.items():
        up_norm = str(tag).strip().upper()
        if any(k in up_norm for k in ("UNQUALIFIED", "UNVALIDATED", "UNVERIFIED", "DEVELOPMENT", "EXPLORATORY", "OPEN", "INCOMPLETE", "UNSUPPORTED", "OUTSIDE")):
            has_unqualified_upstream = True
            limitations.append(f"upstream:{discipline}={tag}")
    if unverified_items:
        has_unqualified_upstream = True
        limitations.extend(f"unverified:{item}" for item in unverified_items)

    if unsupported_reason:
        impl = ImplementationStatus.UNSUPPORTED
        num = NumericalStatus.DIAGNOSTIC_UNAVAILABLE
        phys = PhysicalEvidenceStatus.VALIDATION_INCOMPLETE
        dec = EngineeringDecisionStatus.OUTSIDE_MODEL_DOMAIN
    elif limit_exceeded:
        impl = ImplementationStatus.EXECUTION_COMPLETED
        num = NumericalStatus.CONVERGED if iterative_converged else NumericalStatus.NOT_CONVERGED
        phys = PhysicalEvidenceStatus.DEVELOPMENT_COMPARISON if has_unqualified_upstream else PhysicalEvidenceStatus.VALIDATION_INCOMPLETE
        dec = EngineeringDecisionStatus.MODELED_LIMIT_EXCEEDED
    elif outside_domain:
        impl = ImplementationStatus.EXECUTION_COMPLETED
        num = NumericalStatus.CONVERGED if iterative_converged else NumericalStatus.NOT_CONVERGED
        phys = PhysicalEvidenceStatus.VALIDATION_INCOMPLETE
        dec = EngineeringDecisionStatus.OUTSIDE_MODEL_DOMAIN
    else:
        impl = ImplementationStatus.EXECUTION_COMPLETED
        if not diagnostics_available:
            num = NumericalStatus.DIAGNOSTIC_UNAVAILABLE
        elif not iterative_converged:
            num = NumericalStatus.NOT_CONVERGED
        elif not discretization_verified:
            num = NumericalStatus.SPATIAL_INCOMPLETE
        else:
            num = NumericalStatus.CONVERGED
        if independent_validation_accepted and not has_unqualified_upstream and diagnostics_available and iterative_converged and discretization_verified:
            phys = PhysicalEvidenceStatus.ACCEPTED_WITHIN_DOMAIN
            dec = EngineeringDecisionStatus.SUPPORTED_WITHIN_DOMAIN
        elif has_unqualified_upstream or not diagnostics_available:
            phys = PhysicalEvidenceStatus.DEVELOPMENT_COMPARISON if upstream else PhysicalEvidenceStatus.VALIDATION_INCOMPLETE
            dec = EngineeringDecisionStatus.INCONCLUSIVE if not diagnostics_available else EngineeringDecisionStatus.EXPLORATORY_ONLY
        else:
            phys = PhysicalEvidenceStatus.VALIDATION_INCOMPLETE
            dec = EngineeringDecisionStatus.EXPLORATORY_ONLY

    return {
        "implementation_status": impl.value,
        "numerical_status": num.value,
        "physical_evidence_status": phys.value,
        "engineering_decision_status": dec.value,
        "upstream_constraints": upstream,
        "propagated_limitations": limitations,
        "promoted_to_validated": bool(independent_validation_accepted and not has_unqualified_upstream and diagnostics_available and iterative_converged and discretization_verified),
    }


@dataclass
class CredibilityVerdict:
    capability: str
    status: Status
    basis: str
    independent_evidence: list[str] = field(default_factory=list)
    missing_evidence: list[str] = field(default_factory=list)
    measured_prediction_error: str | None = None
    validated_envelope: str | None = None

    def summary(self) -> dict:
        return {
            "status": self.status.value,
            "basis": self.basis,
            "independent_evidence": self.independent_evidence,
            "missing_evidence": self.missing_evidence,
            "measured_prediction_error": self.measured_prediction_error,
            "validated_envelope": self.validated_envelope,
        }


def gate(capability: str, *, independent_evidence: list[str] | None = None,
         has_known_model_gaps: bool = False, independent_error_within_tolerance: bool | None = None,
         functional: bool = True) -> CredibilityVerdict:
    """Apply the credibility gate from declared evidence facts.

    Rules:
    - This software-only gate cannot verify external experiment or reviewer
      identity; it therefore NEVER emits VALIDATED_FOR_THIS_DECISION.
    - Reported independent datasets, favorable tolerances and manufacturer
      reproductions remain PROMISING pending separate authentic physical review.
    - Anything reproducing only its own calibration data stays PROMISING.
    - A functional model with known gaps that matter for the decision is
      PROMISING (not INCONCLUSIVE) when its applicability limits are stated.
    - A non-functional or refuted model is FAILED / INCONCLUSIVE.
    """
    independent_evidence = independent_evidence or []
    if not functional:
        return CredibilityVerdict(
            capability, Status.INCONCLUSIVE,
            basis="model cannot support a conclusion in its current state")
    # A string identifier and caller-declared 'error within tolerance'
    # are not cryptographically traceable independent experiments. Until
    # externally authenticated physical review exists, NEVER emit VALIDATED.
    if independent_evidence or independent_error_within_tolerance is not None:
        return CredibilityVerdict(
            capability, Status.PROMISING,
            basis="reported external evidence or error criteria were supplied "
                  "but their measurement-chain authenticity, frozen blind "
                  "holdout status, applicability and independent review "
                  "cannot be established by this software helper",
            independent_evidence=independent_evidence,
            missing_evidence=[
                "independently authenticated original physical records",
                "predeclared blind comparison and uncertainty coverage",
                "qualified independent review for the engineering decision",
            ])
    return CredibilityVerdict(
        capability, Status.PROMISING,
        basis="functions and is verified in software, but no independent "
              "physical validation evidence exists yet",
        missing_evidence=["independent physical validation dataset"])
