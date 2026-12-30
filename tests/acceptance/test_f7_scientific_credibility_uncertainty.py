"""Phase F7 verification: Scientific Credibility, Numerical Accuracy and Uncertainty."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from physics.validation.credibility import (
    EngineeringDecisionStatus,
    NumericalStatus,
    PhysicalEvidenceStatus,
    propagate_upstream_qualification,
)
from physics.validation.physical_evidence_pipeline import ingest_and_audit_physical_evidence
from physics.validation.uq import (
    UncertaintyQuantity,
    compute_independent_variance_sensitivities,
    compute_validation_comparison_metrics,
    propagate_linear_covariance_uncertainty,
    summarize_outcome_accounting,
    validate_covariance_matrix,
)
from physics.validation.virtual_evidence_scorecard import compute_virtual_evidence_scorecard


def test_correlated_linear_uncertainty_fixture_and_covariance_guards() -> None:
    # §41: Y = 2*X + 3*Z, E[X]=10, E[Z]=4, u_X=0.5, u_Z=0.2, rho_XZ=0.5
    cov_xz = 0.5 * 0.5 * 0.2  # 0.05
    cov = [[0.25, cov_xz], [cov_xz, 0.04]]
    res = propagate_linear_covariance_uncertainty(
        [10.0, 4.0],
        cov,
        lambda xz: 2.0 * xz[0] + 3.0 * xz[1],
    )
    assert res["mean_y"][0] == pytest.approx(32.0, abs=1e-12)
    assert res["cov_y"][0][0] == pytest.approx(1.96, abs=1e-8)
    assert res["std_y"][0] == pytest.approx(1.4, abs=1e-8)

    res_exact_j = propagate_linear_covariance_uncertainty(
        [10.0, 4.0],
        cov,
        lambda xz: 2.0 * xz[0] + 3.0 * xz[1],
        jacobian=[[2.0, 3.0]],
    )
    assert res_exact_j["cov_y"][0][0] == pytest.approx(1.96, abs=1e-12)
    assert res_exact_j["std_y"][0] == pytest.approx(1.4, abs=1e-12)

    # Independent & negatively correlated variations
    res_ind = propagate_linear_covariance_uncertainty([10.0, 4.0], [[0.25, 0.0], [0.0, 0.04]], lambda xz: 2.0 * xz[0] + 3.0 * xz[1])
    assert res_ind["cov_y"][0][0] == pytest.approx(1.36, abs=1e-8)
    res_neg = propagate_linear_covariance_uncertainty([10.0, 4.0], [[0.25, -0.05], [-0.05, 0.04]], lambda xz: 2.0 * xz[0] + 3.0 * xz[1])
    assert res_neg["cov_y"][0][0] == pytest.approx(0.76, abs=1e-8)

    # Invalid covariances rejected
    with pytest.raises(ValueError):
        validate_covariance_matrix([[1.0, 0.5], [0.0, 1.0]], 2)  # asymmetric
    with pytest.raises(ValueError):
        validate_covariance_matrix([[1.0, 2.0], [2.0, 1.0]], 2)  # non-PSD
    with pytest.raises(ValueError):
        validate_covariance_matrix([[1.0, math.nan], [math.nan, 1.0]], 2)  # nonfinite

    # Explicit uncertainty contract
    uq_spec = UncertaintyQuantity(
        quantity="rho_xz_fixture",
        units="dimensionless",
        reference_value=10.0,
        distribution_kind="correlated_normal",
        distribution_params={"mean": 10.0, "std": 0.5, "rho": 0.5},
        source="SYNTHETIC_F7_FIXTURE_SEC41",
        applicability="linear_model_only",
        correlation_assumptions="Gaussian joint covariance",
        data_quality="synthetic_verification_only",
        provenance_kind="synthetic",
    )
    assert uq_spec.provenance_kind == "synthetic"


@pytest.mark.parametrize("covariance", [
    [[1e-18, 2e-18], [2e-18, 1e-18]],
    [[1e18, 2.0], [2.0, 1e-18]],
    [[0.0, 1e-18], [1e-18, 1e-18]],
])
def test_uncertainty_refuses_impossible_covariance_in_any_units(covariance: list[list[float]]) -> None:
    with pytest.raises(ValueError):
        propagate_linear_covariance_uncertainty([0.0, 0.0], covariance, lambda x: x[0] - x[1])


def test_uncertainty_accepts_rescaled_valid_covariance_and_deterministic_input() -> None:
    # Y = 1e-9 X + 1e9 Z + W, Var(X)=1e18, Var(Z)=1e-18, Corr(X,Z)=0.5, W deterministic.
    covariance = [[1e18, 0.5, 0.0], [0.5, 1e-18, 0.0], [0.0, 0.0, 0.0]]
    result = propagate_linear_covariance_uncertainty(
        [0.0, 0.0, 2.0], covariance, lambda x: 1e-9 * x[0] + 1e9 * x[1] + x[2],
        jacobian=[[1e-9, 1e9, 1.0]],
    )
    assert result["cov_y"][0][0] == pytest.approx(3.0, abs=1e-12)
    assert result["mean_y"][0] == 2.0


def test_validation_comparison_rejects_negative_variance() -> None:
    with pytest.raises(ValueError):
        compute_validation_comparison_metrics([1.0], [0.0], cov_matrix=[[-1e-18]])


def test_covariance_rejects_jointly_impossible_pairwise_correlations() -> None:
    # Each pair has an admissible correlation, but the joint matrix has eigenvalue -0.8e-18.
    covariance = [[1e-18, 9e-19, 9e-19], [9e-19, 1e-18, -9e-19], [9e-19, -9e-19, 1e-18]]
    with pytest.raises(ValueError):
        validate_covariance_matrix(covariance, 3)


def test_validation_covariance_distance_is_invariant_to_independent_unit_scales() -> None:
    # E=[1, 1] in standard-deviation units, correlation 0.5 gives (1 + 1 - 1) / 0.75.
    unit_covariance = compute_validation_comparison_metrics([1.0, 1.0], [0.0, 0.0],
                                                            cov_matrix=[[1.0, 0.5], [0.5, 1.0]])
    scaled_covariance = compute_validation_comparison_metrics([1e9, 1e-9], [0.0, 0.0],
                                                              cov_matrix=[[1e18, 0.5], [0.5, 1e-18]])
    assert unit_covariance["mahalanobis_d2"] == pytest.approx(4.0 / 3.0, abs=1e-12)
    assert scaled_covariance["mahalanobis_d2"] == pytest.approx(4.0 / 3.0, abs=1e-12)
    with pytest.raises(ValueError):
        compute_validation_comparison_metrics([1.0, 0.0], [0.0, 0.0], cov_matrix=[[1.0, 0.0], [0.0, 0.0]])


def test_variance_sensitivity_nonlinear_failure_and_outcome_accounting() -> None:
    # §43: Y = X1 + X2, Var(X1)=1, Var(X2)=3 => S1 = 0.25, S2 = 0.75
    sens = compute_independent_variance_sensitivities(
        [0.0, 0.0],
        [1.0, math.sqrt(3.0)],
        lambda x: float(x[0] + x[1]),
        n_samples=20000,
        seed=42,
    )
    assert sens["first_order_indices"][0] == pytest.approx(0.25, abs=0.03)
    assert sens["first_order_indices"][1] == pytest.approx(0.75, abs=0.03)
    with pytest.raises(ValueError):
        compute_independent_variance_sensitivities([0.0, 0.0], [1.0, 1.0], lambda x: float(x[0] + x[1]), is_correlated=True)

    # §47: Y = X^2, X ~ N(0,1): first-order linearization at X=0 gives 0 variance, Monte Carlo captures Var(Y) ~ 2
    lin = propagate_linear_covariance_uncertainty([0.0], [[1.0]], lambda x: x[0] ** 2)
    assert lin["std_y"][0] == pytest.approx(0.0, abs=1e-12)
    rng = np.random.default_rng(123)
    x_mc = rng.normal(0.0, 1.0, size=60000)
    y_mc = x_mc ** 2
    assert float(np.mean(y_mc)) == pytest.approx(1.0, abs=0.03)
    assert float(np.var(y_mc)) == pytest.approx(2.0, abs=0.08)

    # §45: 70 success, 10 fail, 20 unresolved -> 87.5% conditional, [0.70, 0.90] bounds
    acct = summarize_outcome_accounting(70, 10, 20)
    assert acct["conditional_success_fraction"] == pytest.approx(0.875, abs=1e-12)
    assert acct["unresolved_lower_bound"] == pytest.approx(0.70, abs=1e-12)
    assert acct["unresolved_upper_bound"] == pytest.approx(0.90, abs=1e-12)


@pytest.mark.parametrize(("offset", "scale"), [(1e6, 1.0), (0.0, 1e-12)])
def test_variance_sensitivity_is_independent_of_output_units(offset: float, scale: float) -> None:
    def additive(x: np.ndarray) -> float:
        return float(x[0] + math.sqrt(3.0) * x[1])

    args = ([0.0, 0.0], [1.0, 1.0])
    settings = {"n_samples": 16384, "seed": 1729}
    reference = compute_independent_variance_sensitivities(*args, additive, **settings)
    transformed = compute_independent_variance_sensitivities(
        *args, lambda x: offset + scale * additive(x), **settings,
    )
    assert reference["first_order_indices"] == pytest.approx([0.25, 0.75], abs=0.04)
    assert transformed["first_order_indices"] == pytest.approx(reference["first_order_indices"], abs=1e-8)
    assert transformed["var_y"] == pytest.approx(scale**2 * reference["var_y"], rel=1e-8, abs=0)


def test_variance_sensitivity_refuses_nonfinite_hybrid_output() -> None:
    n_samples, seed = 8, 1729
    rng = np.random.default_rng(seed)
    a = rng.normal(size=(n_samples, 2))
    b = rng.normal(size=(n_samples, 2))

    def hybrid_failure(x: np.ndarray) -> float:
        if x[0] == b[0, 0] and x[1] == a[0, 1]:
            return math.nan
        return float(x[0] + x[1])

    with pytest.raises(ValueError, match="finite model outputs"):
        compute_independent_variance_sensitivities(
            [0.0, 0.0], [1.0, 1.0], hybrid_failure, n_samples=n_samples, seed=seed,
        )


def test_validation_comparison_uncertainty_and_constant_reference_r2() -> None:
    # §60: S=10.2, D=10.0, u_num=0.05, u_input=0.10, u_meas=0.20 => E=0.20, u_val=sqrt(0.0525)=0.229128785
    cmp_m = compute_validation_comparison_metrics(
        [10.2],
        [10.0],
        u_num=0.05,
        u_input=0.10,
        u_meas=0.20,
        q_pred_wxyz=[1.0, 0.0, 0.0, 0.0],
        q_meas_wxyz=[-math.cos(0.1), 0.0, 0.0, -math.sin(0.1)],  # q vs -q antipodal equivalence, 0.2 rad = 11.459 deg
    )
    assert cmp_m["comparison_errors"][0] == pytest.approx(0.20, abs=1e-12)
    assert cmp_m["u_val"] == pytest.approx(math.sqrt(0.0525), abs=1e-9)
    assert cmp_m["quaternion_geodesic_rad"] == pytest.approx(0.2, abs=1e-9)
    assert cmp_m["physical_validation_accepted"] is False

    # §62: Constant reference series must return r_squared=None & UNDEFINED_CONSTANT_REFERENCE
    const_csv = "t_s,measured,predicted\n" + "\n".join(f"{i * 0.5},10.0,10.0" for i in range(10))
    const_res = ingest_and_audit_physical_evidence({"csv_text": const_csv})
    assert const_res["r_squared"] is None
    assert const_res["r_squared_status"] == "UNDEFINED_CONSTANT_REFERENCE"


def test_physical_evidence_15_negative_controls_and_credibility_allowlist(tmp_path: Path) -> None:
    good_rows = [f"{i * 0.5},{10.0 + 0.5 * i},{10.0 + 0.5 * i}" for i in range(10)]
    perfect_csv = "t_s,measured,predicted\n" + "\n".join(good_rows)
    csv_file = tmp_path / "holdout.csv"
    csv_file.write_bytes(perfect_csv.encode("utf-8"))

    # §57 negative controls: none can grant physical_validation_accepted=True
    neg_specs = [
        {"csv_text": perfect_csv},  # 1 & 3: caller defaults omitted (dataset_kind & partition_role must NOT auto-pass)
        {"csv_path": str(csv_file), "dataset_kind": "reported_physical_measurements", "partition_role": "holdout", "external_reviewer_signoff": "Local Reviewer"},  # 2 & 5
        {"csv_text": perfect_csv, "dataset_kind": "DEVELOPMENT", "partition_role": "holdout"},  # 4: development campaign
        {"csv_text": perfect_csv, "dataset_kind": "reported_physical_measurements", "partition_role": "holdout", "custody_verified": True, "calibration_verified": True, "preregistration_before_reveal": False},  # 6
        {"csv_text": perfect_csv, "dataset_kind": "reported_physical_measurements", "partition_role": "holdout", "prediction_modified_post_reveal": True, "model_id": "m1"},  # 7
        {"csv_text": perfect_csv, "dataset_kind": "reported_physical_measurements", "partition_role": "holdout", "model_id": ""},  # 8
        {"csv_text": perfect_csv, "dataset_kind": "reported_physical_measurements", "partition_role": "holdout", "calibration_verified": False},  # 9
        {"csv_text": perfect_csv, "dataset_kind": "reported_physical_measurements", "partition_role": "holdout", "geometry_compatible": False},  # 10
        {"csv_text": "t_s,measured,predicted\n1.0,10,10\n0.5,11,11\n", "dataset_kind": "reported_physical_measurements", "partition_role": "holdout"},  # 11: non-monotonic timestamps
        {"csv_text": perfect_csv, "dataset_kind": "reported_physical_measurements", "partition_role": "holdout", "units_verified": False},  # 12
        {"csv_text": perfect_csv, "dataset_kind": "reported_physical_measurements", "partition_role": "holdout", "required_channels": ["airspeed_m_s", "aoa_deg"]},  # 13
        {"csv_text": perfect_csv, "dataset_kind": "reported_physical_measurements", "partition_role": "holdout", "uncertainty_verified": False},  # 14
        {"csv_text": perfect_csv, "dataset_kind": "reported_physical_measurements", "partition_role": "holdout", "acceptance_policy_approved": False, "external_reviewer_signoff": "Signed", "custody_verified": True, "calibration_verified": True, "preregistration_id": "REG-1", "preregistration_before_reveal": True, "frozen_prediction_sha256": "a" * 64, "model_id": "m1", "uncertainty_verified": True},  # 15
    ]
    for sp in neg_specs:
        out = ingest_and_audit_physical_evidence(sp)
        assert out["physical_validation_accepted"] is False
        assert out["verdict"] != "PASS_PHYSICALLY_VERIFIED_WITH_SIGNOFF"

    # §54 raw file bytes hashed directly when csv_path supplied vs inline text
    file_out = ingest_and_audit_physical_evidence({"csv_path": str(csv_file)})
    assert file_out["source_form"] == "local_file_raw_bytes"
    assert file_out["raw_file_bytes_sha256"] is not None
    txt_out = ingest_and_audit_physical_evidence({"csv_text": perfect_csv})
    assert txt_out["source_form"] == "inline_csv_text_not_original_file"
    assert txt_out["raw_file_bytes_sha256"] is None

    # §65-68: omitted diagnostics & unrecognized upstream tags must NEVER auto-promote
    omitted = propagate_upstream_qualification(independent_validation_accepted=True)
    assert omitted["numerical_status"] == NumericalStatus.DIAGNOSTIC_UNAVAILABLE.value
    assert omitted["promoted_to_validated"] is False

    unknown_up = propagate_upstream_qualification(
        upstream_statuses={"aero": "SYNTHETIC_DRAFT_UNKNOWN"},
        iterative_converged=True,
        discretization_verified=True,
        diagnostics_available=True,
        independent_validation_accepted=True,
    )
    assert unknown_up["physical_evidence_status"] == PhysicalEvidenceStatus.DEVELOPMENT_COMPARISON.value
    assert unknown_up["engineering_decision_status"] == EngineeringDecisionStatus.EXPLORATORY_ONLY.value
    assert unknown_up["promoted_to_validated"] is False

    sc = compute_virtual_evidence_scorecard(
        vehicle_family="Multirotor",
        cpp_mass_kg=3.5,
        python_mass_kg=3.5,
        clearance_ok=True,
        mach=0.05,
        alpha_deg=2.0,
    )
    assert sc["no_universal_confidence_score"] is True
    assert sc["physical_acceptance_granted"] is False
