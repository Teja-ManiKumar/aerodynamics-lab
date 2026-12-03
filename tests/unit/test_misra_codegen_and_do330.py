from pathlib import Path
import json

from packages.physics.autonomy.misra_codegen import (
    AttitudeState,
    MisraControlGains,
    audit_misra_c2012_rules,
    generate_misra_c_attitude_controller,
    python_reference_attitude_step,
    verify_sil_compiled_equivalence,
)
from scripts.generate_do330_qual_kit import build_do330_qualification_bundle, write_do330_kit


def test_misra_static_rules_and_traceability():
    files = generate_misra_c_attitude_controller()
    audit = audit_misra_c2012_rules(files["aero_fc_attitude.h"], files["aero_fc_attitude.c"])
    assert audit["passed"], audit["violations"]
    assert audit["trace_reqs"] == [
        "REQ-FC-001",
        "REQ-FC-002",
        "REQ-FC-003",
        "REQ-FC-004",
        "REQ-FC-005",
        "REQ-FC-006",
    ]


def test_anti_windup_and_torque_saturation():
    gains = MisraControlGains(
        kp_theta=10.0,
        kd_q=0.5,
        ki_theta=2.0,
        max_integral_rad_s=0.15,
        max_torque_nm=1.25,
        dt_s=0.05,
    )
    state = AttitudeState()
    last_torque = 0.0
    for _ in range(50):
        last_torque, fault = python_reference_attitude_step(state, 0.0, 0.0, 1.0, 0.0, gains)
        assert fault == 0
    assert abs(state.integral_rad_s - 0.15) < 1e-12
    assert abs(last_torque - 1.25) < 1e-12

    nan_torque, nan_fault = python_reference_attitude_step(state, float("nan"), 0.0, 0.2, 0.0, gains)
    assert nan_torque == 0.0
    assert nan_fault == 1


def test_sil_compiled_equivalence_and_nan_fail_closed():
    res = verify_sil_compiled_equivalence(n_steps=200)
    assert res["status"] == "SIL_VERIFIED_DEVELOPMENT"
    assert res["n_steps"] == 200
    assert res["max_abs_torque_err_nm"] < 1e-11
    assert res["max_abs_theta_err_rad"] < 1e-11
    assert res["nan_fail_closed_ok"] is True
    assert abs(res["final_theta_rad"] - 0.25) < 0.05


def test_do330_qual_kit_generation(tmp_path: Path):
    bundle = build_do330_qualification_bundle()
    assert bundle["epistemic_status"] == "USER_ENVIRONMENT_QUALIFICATION_TEMPLATE"
    assert "NOT FAA/EASA pre-certified" in bundle["certification_disclaimer"]
    req_ids = {row["req_id"] for row in bundle["traceability_matrix"]}
    assert {"REQ-FC-001", "REQ-FC-006", "REQ-SOLVER-001"}.issubset(req_ids)

    json_path, md_path = write_do330_kit(tmp_path)
    assert json_path.exists() and md_path.exists()
    loaded = json.loads(json_path.read_text(encoding="utf-8"))
    assert len(loaded["traceability_matrix"]) == len(bundle["traceability_matrix"])


def test_control_graph_dag_fsm_compiler_sil_and_mcdc():
    from packages.physics.autonomy.control_block_compiler import (
        ControlBlock,
        ControlGraph,
        topological_order,
        verify_compiled_graph_sil_and_mcdc,
    )
    import pytest

    cyc = ControlGraph(
        name="bad_loop",
        dt_s=0.01,
        blocks=[ControlBlock("a", "gain", ("b",)), ControlBlock("b", "gain", ("a",))],
        output_block_id="a",
    )
    with pytest.raises(ValueError, match="Algebraic cycle"):
        topological_order(cyc)

    res = verify_compiled_graph_sil_and_mcdc()
    assert res["status"] == "GRAPH_SIL_MCDC_VERIFIED"
    assert res["misra_passed"] is True
    assert res["max_abs_sil_err"] < 1e-11
    assert res["mcdc_coverage_pct"] == 100.0
    assert res["blocks_compiled"] >= 15
    assert res["steps_verified"] >= 140
