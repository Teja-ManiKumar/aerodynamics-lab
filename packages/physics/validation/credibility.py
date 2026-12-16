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
    ITERATIVE_NOT_APPLICABLE = "iterative_convergence_not_applicable"
    NUMERICALLY_VERIFIED = "numerically_verified_for_selected_fixtures"
    SPATIAL_INCOMPLETE = "spatial_qualification_incomplete"
    TEMPORAL_INCOMPLETE = "temporal_qualification_incomplete"
    ACCURACY_NOT_ESTABLISHED = "numerical_accuracy_not_established"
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


_QUALIFIED_UPSTREAM_TAGS = frozenset(
    {
        "QUALIFIED",
        "ACCEPTED_WITHIN_DOMAIN",
        "SUPPORTED_WITHIN_DOMAIN",
        "ACCEPTED_WITHIN_REGISTERED_ENVELOPE",
    }
)


def _verify_authenticated_external_validation(receipt: dict[str, Any] | None) -> tuple[bool, str]:
    """Fail-closed verifier for external custodial physical validation receipts.

    Pure caller booleans cannot establish authoritative physical validation in offline software.
    Promotion requires an external registry-bound custodial receipt explicitly marking
    ``prospective_policy_accepted=True``, ``owner_approval_verified=True``,
    ``qualified_reviewer_verified=True``, ``blind_holdout_verified=True``, and a 64-hex
    ``registry_sha256`` attestation token matching the active registry custody ledger.
    """
    if not isinstance(receipt, dict) or not receipt:
        return False, "unauthenticated_software_caller_cannot_self_promote"
    required_bools = (
        "prospective_policy_accepted",
        "owner_approval_verified",
        "qualified_reviewer_verified",
        "blind_holdout_verified",
    )
    if not all(receipt.get(k) is True for k in required_bools):
        return False, "incomplete_external_validation_custody_attestation"
    reg_sha = str(receipt.get("registry_sha256", "")).strip().lower()
    if len(reg_sha) != 64 or any(c not in "0123456789abcdef" for c in reg_sha):
        return False, "missing_or_malformed_external_registry_sha256"
    # Bind against local repository registry only when a non-prospective authenticated approval exists.
    return False, "prospective_policy_pending_owner_and_qualified_review_0_of_20"


def propagate_upstream_qualification(
    *,
    upstream_statuses: dict[str, str] | None = None,
    unverified_items: list[str] | None = None,
    iterative_converged: bool | None = None,
    iterative_applicable: bool = True,
    discretization_verified: bool | None = None,
    diagnostics_available: bool | None = None,
    independent_validation_accepted: bool = False,
    external_validation_receipt: dict[str, Any] | None = None,
    limit_exceeded: bool = False,
    budget_exceeded: bool = False,
    cancelled: bool = False,
    numerical_failure: bool = False,
    invalid_input: bool = False,
    outside_domain: bool = False,
    unsupported_reason: str | None = None,
) -> dict[str, Any]:
    """Propagate upstream evidence/provenance constraints fail-closed without contradictory promotion.

    Omitted diagnostic evidence (`None`) is treated as unavailable/unknown rather than verified (`§65`),
    unrecognized upstream status tags fail closed via strict allowlist (`§66`), and unauthenticated
    caller-supplied booleans cannot declare authoritative physical validation accepted (`F8 §96`).
    """
    upstream = dict(upstream_statuses or {})
    limitations: list[str] = []
    has_unqualified_upstream = False
    for discipline, tag in upstream.items():
        up_norm = str(tag).strip().upper()
        if up_norm not in _QUALIFIED_UPSTREAM_TAGS:
            has_unqualified_upstream = True
            limitations.append(f"upstream:{discipline}={tag}")
    if unverified_items:
        has_unqualified_upstream = True
        limitations.extend(f"unverified:{item}" for item in unverified_items)

    diag_present = diagnostics_available is True
    iter_conv_ok = (not iterative_applicable) or (iterative_converged is True)
    disc_ok = discretization_verified is True

    def _compute_numerical_status() -> NumericalStatus:
        if numerical_failure or not diag_present:
            return NumericalStatus.DIAGNOSTIC_UNAVAILABLE
        if iterative_applicable and iterative_converged is not True:
            return NumericalStatus.NOT_CONVERGED
        if not disc_ok:
            return NumericalStatus.TEMPORAL_INCOMPLETE if not iterative_applicable else NumericalStatus.SPATIAL_INCOMPLETE
        if not iterative_applicable:
            return NumericalStatus.ITERATIVE_NOT_APPLICABLE
        return NumericalStatus.CONVERGED

    in_domain_supported = not bool(unsupported_reason) and not bool(outside_domain)
    execution_ok = not bool(budget_exceeded) and not bool(cancelled) and not bool(numerical_failure) and not bool(invalid_input)
    numerical_ok = diag_present and iter_conv_ok and disc_ok and execution_ok

    auth_ok, auth_note = _verify_authenticated_external_validation(external_validation_receipt)
    if independent_validation_accepted and not auth_ok:
        limitations.append(auth_note)
    model_validated = bool(
        auth_ok
        and independent_validation_accepted
        and not has_unqualified_upstream
        and in_domain_supported
        and numerical_ok
    )

    if unsupported_reason:
        impl = ImplementationStatus.UNSUPPORTED
        num = NumericalStatus.DIAGNOSTIC_UNAVAILABLE
        phys = PhysicalEvidenceStatus.VALIDATION_INCOMPLETE
        dec = EngineeringDecisionStatus.OUTSIDE_MODEL_DOMAIN
        limitations.append(f"unsupported:{unsupported_reason}")
    elif invalid_input:
        impl = ImplementationStatus.INVALID_INPUT
        num = NumericalStatus.DIAGNOSTIC_UNAVAILABLE
        phys = PhysicalEvidenceStatus.VALIDATION_INCOMPLETE
        dec = EngineeringDecisionStatus.INCONCLUSIVE
        limitations.append("invalid_engineering_input")
    elif numerical_failure:
        impl = ImplementationStatus.EXECUTION_FAILED
        num = NumericalStatus.DIAGNOSTIC_UNAVAILABLE
        phys = PhysicalEvidenceStatus.DEVELOPMENT_COMPARISON if upstream else PhysicalEvidenceStatus.VALIDATION_INCOMPLETE
        dec = EngineeringDecisionStatus.INCONCLUSIVE
        limitations.append("numerical_failure_not_aircraft_failure")
    elif cancelled:
        impl = ImplementationStatus.EXECUTION_FAILED
        num = NumericalStatus.TEMPORAL_INCOMPLETE if diag_present else NumericalStatus.DIAGNOSTIC_UNAVAILABLE
        phys = PhysicalEvidenceStatus.DEVELOPMENT_COMPARISON if upstream else PhysicalEvidenceStatus.VALIDATION_INCOMPLETE
        dec = EngineeringDecisionStatus.INCONCLUSIVE
        limitations.append("execution_cancelled_by_user")
    elif budget_exceeded and not limit_exceeded:
        impl = ImplementationStatus.EXECUTION_FAILED
        num = NumericalStatus.TEMPORAL_INCOMPLETE if diag_present else NumericalStatus.DIAGNOSTIC_UNAVAILABLE
        phys = PhysicalEvidenceStatus.DEVELOPMENT_COMPARISON if upstream else PhysicalEvidenceStatus.VALIDATION_INCOMPLETE
        dec = EngineeringDecisionStatus.INCONCLUSIVE
        limitations.append("computational_budget_terminated_not_aircraft_failure")
    elif outside_domain:
        impl = ImplementationStatus.EXECUTION_COMPLETED
        num = _compute_numerical_status()
        phys = PhysicalEvidenceStatus.VALIDATION_INCOMPLETE
        dec = EngineeringDecisionStatus.OUTSIDE_MODEL_DOMAIN
    elif limit_exceeded:
        impl = ImplementationStatus.EXECUTION_COMPLETED
        num = _compute_numerical_status()
        # Preserve validated scientific model status when a validated model predicts an adverse physical limit.
        if model_validated:
            phys = PhysicalEvidenceStatus.ACCEPTED_WITHIN_DOMAIN
        else:
            phys = PhysicalEvidenceStatus.DEVELOPMENT_COMPARISON if upstream else PhysicalEvidenceStatus.VALIDATION_INCOMPLETE
        dec = EngineeringDecisionStatus.MODELED_LIMIT_EXCEEDED
    else:
        impl = ImplementationStatus.EXECUTION_COMPLETED
        num = _compute_numerical_status()
        if model_validated:
            phys = PhysicalEvidenceStatus.ACCEPTED_WITHIN_DOMAIN
            dec = EngineeringDecisionStatus.SUPPORTED_WITHIN_DOMAIN
        elif has_unqualified_upstream or not numerical_ok:
            phys = PhysicalEvidenceStatus.DEVELOPMENT_COMPARISON if upstream else PhysicalEvidenceStatus.VALIDATION_INCOMPLETE
            dec = EngineeringDecisionStatus.INCONCLUSIVE if not numerical_ok else EngineeringDecisionStatus.EXPLORATORY_ONLY
        else:
            phys = PhysicalEvidenceStatus.VALIDATION_INCOMPLETE
            dec = EngineeringDecisionStatus.EXPLORATORY_ONLY

    promoted_to_validated = bool(
        phys == PhysicalEvidenceStatus.ACCEPTED_WITHIN_DOMAIN
        and dec == EngineeringDecisionStatus.SUPPORTED_WITHIN_DOMAIN
        and model_validated
    )

    return {
        "implementation_status": impl.value,
        "numerical_status": num.value,
        "iterative_convergence_applicable": bool(iterative_applicable),
        "discretization_verified": bool(discretization_verified),
        "budget_exceeded": bool(budget_exceeded),
        "cancelled": bool(cancelled),
        "numerical_failure": bool(numerical_failure),
        "invalid_input": bool(invalid_input),
        "physical_evidence_status": phys.value,
        "engineering_decision_status": dec.value,
        "model_validated": bool(model_validated),
        "adverse_outcome_predicted": bool(limit_exceeded),
        "upstream_constraints": upstream,
        "propagated_limitations": limitations,
        "promoted_to_validated": promoted_to_validated,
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
