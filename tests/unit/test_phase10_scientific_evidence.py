"""Original Phase 10 regression suite: Scientific Evidence, V&V Integrity, Invention Provenance & UQ Accounting."""

from __future__ import annotations

import json
import math
from pathlib import Path
import struct

import pytest

from aeroforge_schemas.design import DroneDesign
from aeroforge_schemas.project import import_legacy_project
from physics.autonomy.hil_serial import _MAVLINK_REGISTRY, encode_mavlink_v2, mavlink_crc
from physics.dynamics.universal_inventor import synthesize_and_test_invention
from physics.propulsion.loader import ComponentLibrary
from physics.scenarios.desktop_runner import run_authoritative_desktop_simulation
from physics.validation.credibility import (
    EngineeringDecisionStatus,
    ImplementationStatus,
    NumericalStatus,
    PhysicalEvidenceStatus,
    propagate_upstream_qualification,
)
from physics.validation.report import generate_vv_report, render_markdown
from physics.validation.uq import EnduranceSampler, monte_carlo_endurance

REPO_ROOT = Path(__file__).resolve().parents[2]


def _independent_x25_crc16(frame_body_plus_extra: bytes) -> int:
    """Bit-by-bit ITU-T V.42 / X.25 CRC-16 reference polynomial (0x8408, init 0xFFFF)."""
    crc = 0xFFFF
    for b in frame_body_plus_extra:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0x8408
            else:
                crc >>= 1
    return crc


# 1. Governance & canonical registry metadata (Section 21)
def test_registry_license_and_repository_reconciled() -> None:
    reg = json.loads((REPO_ROOT / "data" / "registry.json").read_text(encoding="utf-8"))
    assert reg["repository"] == "https://github.com/Teja-ManiKumar/aerodynamics-lab"
    assert reg["project_license"].startswith("Elastic-2.0")
    assert len(reg["sources"]) == 70
    assert len(reg["campaigns"]) == 20
    assert all(c["policy_role"] == "DEVELOPMENT" for c in reg["campaigns"])
    assert reg["accepted_physical_validation_count"] == 0 if "accepted_physical_validation_count" in reg else True


# 2. Invention evidence integrity cases (Section 4)
def test_invention_authoritative_evidence_integrity() -> None:
    # Zero rotors must remain zero rotors
    zero_res = synthesize_and_test_invention(
        {
            "name": "GliderZeroRotors",
            "experiment_mode": "authoritative_project",
            "document_revision": 4,
            "geometry_revision": "rev-zero-4",
            "engineering_input_sha256": "abc123",
            "document_identity": {"doc_uuid": "doc-1", "geometry_revision": "rev-zero-4"},
            "fuselage_mass_kg": 1.2,
            "surfaces": [{"id": "main_wing", "pos_m": [0.0, 0.0, 0.0], "area_m2": 0.4, "span_m": 1.8, "mass_kg": 0.5}],
            "effectors": [],
        }
    )
    assert zero_res["effector_count"] == 0
    assert zero_res["status"] == "NO_CONTROL_EFFECTORS"
    assert zero_res["document_revision"] == 4
    assert zero_res["geometry_revision"] == "rev-zero-4"

    # Missing propulsion operating data must fail closed rather than substituting 50 N or weight-scaled thrust
    missing_prop = synthesize_and_test_invention(
        {
            "name": "MissingMotorDataQuad",
            "experiment_mode": "authoritative_project",
            "document_revision": 5,
            "geometry_revision": "rev-miss-5",
            "fuselage_mass_kg": 1.4,
            "surfaces": [],
            "effectors": [
                {
                    "id": "r0",
                    "kind": "rotor",
                    "pos_m": [0.3, 0.25, 0.02],
                    "force_dir": [0.0, 0.0, 1.0],
                    "mass_kg": 0.1,
                    "propulsion_data_available": False,
                    "data_source": "MISSING_PROPULSION_OPERATING_DATA",
                    "model_id": "unknown_motor",
                }
            ],
        }
    )
    assert missing_prop["status"] == "MISSING_PROPULSION_OPERATING_DATA"
    assert missing_prop["physical_model_available"] is False
    assert missing_prop["propulsion_feasibility_available"] is False
    assert missing_prop["trim_feasible"] is False
    assert missing_prop["scientific_qualification"] == "UNAVAILABLE_MISSING_PROPULSION_DATA"

    # Asymmetric rotors preserve position, orientation, model_id, data_source & revision
    asym = synthesize_and_test_invention(
        {
            "name": "AsymmetricPreserved",
            "experiment_mode": "authoritative_project",
            "document_revision": 9,
            "geometry_revision": "rev-asym-9",
            "fuselage_mass_kg": 1.2,
            "payload_mass_kg": 0.3,
            "surfaces": [],
            "effectors": [
                {"id": "r_front", "kind": "rotor", "pos_m": [0.48, 0.05, 0.03], "force_dir": [0.05, 0.0, 0.99875], "min_force_n": 0.0, "max_force_n": 24.5, "mass_kg": 0.103, "yaw_torque_per_n": -0.025, "data_source": "DEVELOPMENT_BENCH_NOMINAL", "model_id": "motor_mn3508_kv380"},
                {"id": "r_rl", "kind": "rotor", "pos_m": [-0.30, 0.40, 0.01], "force_dir": [0.0, 0.04, 0.9992], "min_force_n": 0.0, "max_force_n": 24.5, "mass_kg": 0.103, "yaw_torque_per_n": 0.025, "data_source": "DEVELOPMENT_BENCH_NOMINAL", "model_id": "motor_mn3508_kv380"},
                {"id": "r_rr", "kind": "rotor", "pos_m": [-0.28, -0.37, 0.01], "force_dir": [0.0, -0.04, 0.9992], "min_force_n": 0.0, "max_force_n": 24.5, "mass_kg": 0.103, "yaw_torque_per_n": -0.025, "data_source": "DEVELOPMENT_BENCH_NOMINAL", "model_id": "motor_mn3508_kv380"},
            ],
            "duration_s": 0.5,
        }
    )
    eff_ids = {c["id"]: c for c in asym["component_identities"] if c.get("kind") == "rotor"}
    assert eff_ids["r_front"]["pos_m"] == [0.48, 0.05, 0.03]
    assert math.isclose(eff_ids["r_rl"]["force_dir"][1], 0.04, abs_tol=1e-9)
    assert eff_ids["r_front"]["model_id"] == "motor_mn3508_kv380"
    assert eff_ids["r_front"]["data_source"] == "DEVELOPMENT_BENCH_NOMINAL"
    assert asym["document_revision"] == 9 and asym["geometry_revision"] == "rev-asym-9"


@pytest.mark.parametrize("limit", [10.0, 40.0, 89.0])
def test_invention_shared_thrust_ceiling(limit: float) -> None:
    effectors = [
        {"id": f"rotor_{i}", "kind": "rotor", "pos_m": [x, y, 0.0],
         "force_dir": [0.0, 0.0, 1.0], "mass_kg": 0.1, "min_force_n": 0.0,
         "max_force_n": 24.5, "yaw_torque_per_n": spin * 0.025}
        for i, (x, y, spin) in enumerate([
            (0.3, 0.3, 1), (-0.3, 0.3, -1), (-0.3, -0.3, 1), (0.3, -0.3, -1)])
    ]
    spec = {"name": "SharedLimitQuad", "experiment_mode": "authoritative_project",
            "fuselage_mass_kg": 3.0, "effectors": effectors, "surfaces": [],
            "airspeed_m_s": 0.0, "duration_s": 0.5,
            "declared_total_propulsion_thrust_limit_n": limit}
    result = synthesize_and_test_invention(spec)
    assert result["status"] == "COMPLETED_REDUCED_ORDER_EXPLORATION"
    assert result["declared_total_propulsion_thrust_limit_n"] == limit
    assert result["max_allocated_propulsion_n"] <= limit + 1e-8
    assert sum(result["effector_trim_commands"]) <= limit + 0.002
    assert all(command <= 24.5 for command in result["effector_trim_commands"])
    assert result["trim_feasible"] == (limit >= 40.0)
    if limit == 10.0:
        assert result["max_allocated_propulsion_n"] == pytest.approx(10.0)
        for invalid in (-1, 0, True, float("nan")):
            rejected = synthesize_and_test_invention({**spec, "declared_total_propulsion_thrust_limit_n": invalid})
            assert rejected["status"] == "UNSUPPORTED_DECLARED_TOTAL_PROPULSION_LIMIT"
        effectors[0]["min_force_n"] = -1.0
        rejected = synthesize_and_test_invention(spec)
        assert rejected["status"] == "UNSUPPORTED_DECLARED_TOTAL_PROPULSION_LIMIT"


# 3. All 10 Monte Carlo UQ outcome accounting fixtures (Section 16)
def test_uq_zero_feasible_does_not_zero_pad() -> None:
    res = monte_carlo_endurance(
        None,
        None,
        n_samples=12,
        seed=5,
        sample_evaluator=lambda **_k: {"feasible": False, "outcome": "infeasible", "endurance_s": None, "power_w": None},
    )
    assert res.n_requested == 12
    assert res.n_evaluated == 12
    assert res.n_feasible == 0
    assert res.n_infeasible == 12
    assert res.p_feasible_model == 0.0
    assert res.best_estimate is None
    assert res.mean is None and res.std is None and res.p05 is None and res.p95 is None
    assert res.statistics_scope == "UNAVAILABLE_ZERO_FEASIBLE_SAMPLES"
    for edge in res.sensitivities.values():
        assert edge["endurance_low_s"] is None
        assert edge["endurance_high_s"] is None
        assert edge["delta_s"] is None


def test_uq_all_censored_and_mixed_outcomes() -> None:
    # Right-censored samples preserved separately from uncensored endurance and failures
    cens = monte_carlo_endurance(
        None,
        None,
        n_samples=8,
        seed=1,
        sample_evaluator=lambda **_k: {"feasible": True, "outcome": "censored", "endurance_s": None, "censored_at_s": 86400.0},
    )
    assert cens.n_censored == 8
    assert cens.n_feasible == 0
    assert cens.censored_at_s == 86400.0
    assert cens.p_feasible_model == 0.0
    assert cens.p_feasible_or_censored_model == 1.0
    assert cens.mean is None

    # Mixed feasible / infeasible / unsupported / numerical_failure / missing_result
    seq = iter([
        {"feasible": True, "outcome": "feasible", "endurance_s": 500.0},  # base
        {"feasible": True, "outcome": "feasible", "endurance_s": 400.0},
        {"feasible": False, "outcome": "infeasible", "endurance_s": None},
        {"feasible": False, "outcome": "unsupported", "endurance_s": None},
        {"feasible": False, "outcome": "numerical_failure", "endurance_s": None},
        {"feasible": True, "outcome": "missing_result", "endurance_s": None},
        {"feasible": True, "outcome": "feasible", "endurance_s": 600.0},
    ])
    edge_outcomes = [
        {"feasible": True, "outcome": "feasible", "endurance_s": 480.0},
        {"feasible": False, "outcome": "infeasible", "endurance_s": None},
    ] * 4

    def _mixed_eval(**kwargs):
        if kwargs:
            # First 6 are Monte Carlo samples; subsequent 8 are sensitivity edges
            try:
                return next(seq)
            except StopIteration:
                return edge_outcomes.pop(0)
        return next(seq)

    mixed = monte_carlo_endurance(None, None, n_samples=6, seed=3, sample_evaluator=_mixed_eval)
    assert mixed.n_requested == 6
    assert mixed.n_evaluated == 6
    assert mixed.n_feasible == 2
    assert mixed.n_infeasible == 1
    assert mixed.n_unsupported == 1
    assert mixed.n_numerical_failure == 1
    assert mixed.n_missing == 1
    assert math.isclose(mixed.p_feasible_model or 0.0, 2.0 / 6.0, rel_tol=1e-9)
    assert math.isclose(mixed.mean or 0.0, 500.0, rel_tol=1e-9)
    for s in mixed.sensitivities.values():
        assert s["delta_s"] is None
        assert s["status"] == "UNAVAILABLE_EDGE_FAILURE_OR_CENSORED"


def test_endurance_accounts_for_unresolved_outcomes_without_using_residual_values() -> None:
    nominal = {"feasible": True, "endurance_s": 120.0}
    unresolved = {"feasible": True, "endurance_s": 999.0}
    samples = iter([
        nominal,
        {**unresolved, "outcome": "cancelled"},
        {**unresolved, "outcome": "canceled"},
        {**unresolved, "outcome": "unrecognized"},
        {"outcome": "unsupported", "endurance_s": "unavailable"},
        {"outcome": "numerical_failure"},
        {"outcome": "infeasible"},
        {"outcome": "censored", "feasible": True, "censored_at_s": 40.0},
        None,
    ])

    def evaluate(**kwargs):
        return next(samples, nominal) if kwargs else nominal

    result = monte_carlo_endurance(None, None, n_samples=9, sample_evaluator=evaluate)
    summary = result.summary()
    assert summary["n_requested"] == summary["n_evaluated"] == 9
    assert summary["n_cancelled"] == 2
    assert summary["n_unknown"] == 1
    assert all(summary[key] == 1 for key in (
        "n_feasible", "n_infeasible", "n_unsupported", "n_numerical_failure", "n_censored", "n_missing",
    ))
    assert result.mean == result.p05 == result.p95 == 120.0
    assert result.p_feasible_model == pytest.approx(1 / 9)
    assert result.p_feasible_or_censored_model == pytest.approx(2 / 9)


def test_endurance_censoring_has_no_common_horizon_for_mixed_limits() -> None:
    samples = iter([20.0, 40.0, 40.0, math.nan, "invalid"])

    def evaluate(**kwargs):
        return {"outcome": "censored", "feasible": True, "censored_at_s": next(samples, 20.0) if kwargs else 20.0}

    result = monte_carlo_endurance(None, None, n_samples=5, sample_evaluator=evaluate)
    assert result.n_censored == 3 and result.n_numerical_failure == 2
    assert result.censored_at_s is None
    assert result.mean is None and result.p_feasible_or_censored_model == pytest.approx(3 / 5)


@pytest.mark.parametrize("outcome", ["cancelled", "unknown", "incomplete"])
def test_unresolved_status_overrides_success_flag_for_nominal_sample_and_edges(outcome: str) -> None:
    result = monte_carlo_endurance(
        None, None, n_samples=2,
        sample_evaluator=lambda **_kwargs: {"outcome": outcome, "feasible": True, "endurance_s": 800.0},
    )
    assert result.best_estimate is None and result.mean is None
    assert result.n_feasible == 0 and result.p_feasible_or_censored_model == 0.0
    assert all(edge["delta_s"] is None for edge in result.sensitivities.values())


def test_uq_single_sample_determinism_invalid_inputs_and_markdown() -> None:
    single = monte_carlo_endurance(
        None,
        None,
        n_samples=1,
        seed=2,
        sample_evaluator=lambda **_k: {"feasible": True, "outcome": "feasible", "endurance_s": 725.0},
    )
    assert single.n_feasible == 1 and single.std == 0.0
    assert single.mean == 725.0 and single.p05 == 725.0 and single.p95 == 725.0
    assert single.distribution_status == "MODEL_PARAMETER_SAMPLING_ONLY"

    with pytest.raises(ValueError):
        monte_carlo_endurance(None, None, n_samples=0, seed=1, sample_evaluator=lambda **_k: {})

    lib = ComponentLibrary(REPO_ROOT / "data" / "components")
    design = DroneDesign.model_validate_json((REPO_ROOT / "data" / "designs" / "quad_mn3508_6s.json").read_text(encoding="utf-8"))
    sampler = EnduranceSampler(design, lib)
    bad_sample = sampler.evaluate(thrust_factor=-0.5)
    assert bad_sample["feasible"] is False and bad_sample["outcome"] == "unsupported"

    # Markdown report gracefully renders unavailable UQ without crashing on None
    rep = generate_vv_report(design, lib, uq_samples=10, uq_seed=7)
    rep["uncertainty"] = monte_carlo_endurance(
        None, None, n_samples=3, sample_evaluator=lambda **_kwargs: {"outcome": "cancelled"},
    ).summary()
    assert "cancelled=3, censored=0, missing=0, unknown=0" in render_markdown(rep)
    rep["uncertainty"]["mean"] = None
    rep["uncertainty"]["best_estimate"] = None
    rep["uncertainty"]["sensitivities"]["battery_resistance"]["delta_s"] = None
    rep["uncertainty"]["sensitivities"]["battery_resistance"]["endurance_low_s"] = None
    md = render_markdown(rep)
    assert "UNAVAILABLE" in md


# 4. Upstream-to-downstream propagation & multi-axis distinction (Sections 5, 19)
def test_upstream_qualification_prevents_downstream_self_promotion() -> None:
    verdict = propagate_upstream_qualification(
        upstream_statuses={"cfd_wing": "OPEN_DRAG_AND_MOMENT", "material_arm": "UNVERIFIED_ESTIMATE"},
        iterative_converged=True,
        discretization_verified=True,
        diagnostics_available=True,
        independent_validation_accepted=True,  # must NOT promote when upstream is unqualified!
    )
    assert verdict["implementation_status"] == ImplementationStatus.EXECUTION_COMPLETED.value
    assert verdict["numerical_status"] == NumericalStatus.CONVERGED.value
    assert verdict["physical_evidence_status"] == PhysicalEvidenceStatus.DEVELOPMENT_COMPARISON.value
    assert verdict["engineering_decision_status"] == EngineeringDecisionStatus.EXPLORATORY_ONLY.value
    assert verdict["promoted_to_validated"] is False

    # End-to-end authoritative desktop simulation output must expose multi_axis_evidence and never claim validated
    raw = json.loads((REPO_ROOT / "data" / "designs" / "quad_mn3508_6s.json").read_text(encoding="utf-8"))
    proj = import_legacy_project(raw)
    proj.experiment.parameters["duration_s"] = 0.08
    proj.experiment.parameters["upstream_evidence"] = {"aero_drag": "REDUCED_ORDER_UNQUALIFIED"}
    sim = run_authoritative_desktop_simulation(proj)
    assert sim["physical_validation_status"] == "unvalidated"
    assert sim["multi_axis_evidence"]["promoted_to_validated"] is False
    assert sim["multi_axis_evidence"]["engineering_decision_status"] in (
        EngineeringDecisionStatus.EXPLORATORY_ONLY.value,
        EngineeringDecisionStatus.INCONCLUSIVE.value,
    )


# 5. Independent MAVLink v2 X.25 CRC-16/MCRF4XX golden bytes parity (Section 18)
def test_mavlink_independent_x25_golden_bytes() -> None:
    # Exact precomputed ITU-T 0x8408 wire packets
    hb_pay = struct.pack("<IBBBBB", 0, 2, 12, 81, 4, 3)
    hb_frame = encode_mavlink_v2(0, hb_pay, _MAVLINK_REGISTRY[0][0], seq=1, sys_id=1, comp_id=1)
    expected_hb = bytes([
        0xFD, 0x09, 0x00, 0x00, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x02, 0x0C, 0x51, 0x04, 0x03,
        0x0B, 0xFA,
    ])
    assert hb_frame == expected_hb
    assert _independent_x25_crc16(expected_hb[1:-2] + bytes([50])) == 0xFA0B
    assert mavlink_crc(expected_hb[1:-2], 50) == 0xFA0B

    att_pay = bytes([0x10, 0x20, 0x30, 0x40, 0x55])
    att_frame = encode_mavlink_v2(30, att_pay, _MAVLINK_REGISTRY[30][0], seq=17, sys_id=1, comp_id=1)
    expected_att = bytes([
        0xFD, 0x05, 0x00, 0x00, 0x11, 0x01, 0x01, 0x1E, 0x00, 0x00,
        0x10, 0x20, 0x30, 0x40, 0x55,
        0xCC, 0xFE,
    ])
    assert att_frame == expected_att
    assert _independent_x25_crc16(expected_att[1:-2] + bytes([39])) == 0xFECC
    assert mavlink_crc(expected_att[1:-2], 39) != mavlink_crc(expected_att[1:-2], 50)
