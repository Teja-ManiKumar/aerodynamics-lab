"""P2-007 Acceptance Tests: Phase 2 Held-Out Evaluation, Joint Uncertainty Band & Honest Status Locks."""

from __future__ import annotations

from physics.validation.phase2_dataset_eval import evaluate_all_phase2_datasets


def test_p2_007_dataset_eval_envelope_and_honest_uncertainty() -> None:
    report = evaluate_all_phase2_datasets()
    assert report["phase"] == 2
    assert report["policy_role"] == "DEVELOPMENT"
    assert report["badge"] == "UNVALIDATED_HUMAN_SCALE"
    assert report["physical_acceptance_granted"] is False
    assert report["crewed_flight_authorized"] is False
    assert report["joint_model_uncertainty_band_pct"] >= 8.0

    evtol = report["evtol_eval"]
    assert evtol["pilot_mass_kg"] == 60.0
    assert evtol["total_mass_kg"] == 202.0
    assert evtol["n_minus_1_ok"] is True
    assert evtol["brs_recovery_ok"] is True
    assert evtol["eiband_gz_ok"] is True

    hpa = report["daedalus_hpa_eval"]
    assert hpa["human_power_feasible"] is True
    assert hpa["power_req_w"] < 380.0

    bio = report["bio_human_hover_eval"]
    assert bio["human_power_feasible"] is False
    assert bio["all_modeled_gates_ok"] is False
