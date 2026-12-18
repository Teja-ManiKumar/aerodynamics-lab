"""Phase F5 verification: Energy Systems, Electronics, Propulsion, Flight Dynamics and Control."""

from __future__ import annotations

import math

import numpy as np
import pytest

from geometry.ewis_harness import evaluate_ewis_harness
from physics.autonomy.ekf_estimator import run_ekf_fusion_verification
from physics.autonomy.hil_serial import decode_mavlink_v2_frame, encode_hil_actuator_controls
from physics.controller.eigen_lqr_bode import (
    evaluate_continuous_lti_stability,
    evaluate_discrete_lti_stability,
)
from physics.dynamics.mass_properties import Part, assemble_mass_properties
from physics.dynamics.rigid_body import RigidBody, make_state, unpack_state
from physics.integration.rk4 import rk4_step
from physics.propulsion.electrical_network import (
    ConductorSpec,
    DcLoadSpec,
    DcSourceSpec,
    solve_dc_electrical_network,
    solve_rc_series_transient,
)
from physics.propulsion.thevenin_battery import Thevenin2RcParams, simulate_thevenin_2rc_discharge


def test_series_parallel_and_rc_transient_electrical_fixtures() -> None:
    # §67 Series circuit: V=12 V, R1=2 Ohm, R2=4 Ohm -> R_tot=6 Ohm, I=2 A, V1=4 V, V2=8 V, P=24 W
    ser = solve_dc_electrical_network(
        sources=[DcSourceSpec(node="SRC", voltage_v=12.0), DcSourceSpec(node="GND", voltage_v=0.0)],
        conductors=[
            ConductorSpec(segment_id="R1", from_node="SRC", to_node="MID", length_m=2.0, area_m2=1.0, resistivity_ohm_m=1.0),
            ConductorSpec(segment_id="R2", from_node="MID", to_node="GND", length_m=4.0, area_m2=1.0, resistivity_ohm_m=1.0),
        ],
        loads=[],
    )
    assert ser["ok"] is True
    assert ser["node_voltages_v"]["MID"] == pytest.approx(8.0, abs=1e-10)
    assert ser["branches"][0]["current_a"] == pytest.approx(2.0, abs=1e-10)
    assert ser["branches"][0]["voltage_drop_v"] == pytest.approx(4.0, abs=1e-10)
    assert ser["branches"][0]["power_loss_w"] == pytest.approx(8.0, abs=1e-10)
    assert ser["branches"][1]["voltage_drop_v"] == pytest.approx(8.0, abs=1e-10)
    assert ser["branches"][1]["power_loss_w"] == pytest.approx(16.0, abs=1e-10)
    assert ser["p_sources_w"] == pytest.approx(24.0, abs=1e-10)
    assert ser["max_kcl_residual_a"] < 1e-11 and ser["power_balance_err_w"] < 1e-11

    # §68 Parallel circuit: V=12 V, R1=6 Ohm || R2=3 Ohm -> I1=2 A, I2=4 A, I_tot=6 A, P_tot=72 W
    par = solve_dc_electrical_network(
        sources=[DcSourceSpec(node="SRC", voltage_v=12.0), DcSourceSpec(node="GND", voltage_v=0.0)],
        conductors=[
            ConductorSpec(segment_id="R1", from_node="SRC", to_node="GND", length_m=6.0, area_m2=1.0, resistivity_ohm_m=1.0),
            ConductorSpec(segment_id="R2", from_node="SRC", to_node="GND", length_m=3.0, area_m2=1.0, resistivity_ohm_m=1.0),
        ],
        loads=[],
    )
    assert par["ok"] is True
    assert par["branches"][0]["current_a"] == pytest.approx(2.0, abs=1e-10)
    assert par["branches"][1]["current_a"] == pytest.approx(4.0, abs=1e-10)
    assert par["p_sources_w"] == pytest.approx(72.0, abs=1e-10)
    assert par["power_balance_err_w"] < 1e-11

    # §69 RC transient: R=1000 Ohm, C=0.001 F, V=5 V, tau=1 s, t=1 s -> Vc = 5*(1 - exp(-1))
    rc = solve_rc_series_transient(source_voltage_v=5.0, r_ohm=1000.0, c_f=0.001, duration_s=1.0, dt_s=0.05)
    assert rc["tau_s"] == pytest.approx(1.0)
    assert rc["final_vc_v"] == pytest.approx(5.0 * (1.0 - math.exp(-1.0)), abs=1e-9)
    assert rc["energy_balance_err_j"] < 1e-11

    # §77 negative electrical cases
    dup_seg = solve_dc_electrical_network(
        sources=[DcSourceSpec(node="SRC", voltage_v=12.0), DcSourceSpec(node="GND", voltage_v=0.0)],
        conductors=[
            ConductorSpec(segment_id="DUP", from_node="SRC", to_node="GND", length_m=2.0, area_m2=1.0, resistivity_ohm_m=1.0),
            ConductorSpec(segment_id="DUP", from_node="SRC", to_node="GND", length_m=4.0, area_m2=1.0, resistivity_ohm_m=1.0),
        ],
        loads=[],
    )
    assert dup_seg["ok"] is False and "duplicate" in dup_seg["error"]
    zero_only = solve_dc_electrical_network(sources=[DcSourceSpec(node="GND", voltage_v=0.0)], conductors=[], loads=[])
    assert zero_only["ok"] is False


def test_battery_charge_depletion_exact_substep_fixture() -> None:
    # §32 & §70: Q=0.01 Ah, z0=0.5, I=1 A -> exact depletion at 18.0 s, tested with non-aligned dt=5.0 s
    params = Thevenin2RcParams(
        capacity_ah=0.01,
        r0_ohm=0.05,
        r1_ohm=0.01,
        c1_f=10.0,
        r2_ohm=0.01,
        c2_f=10.0,
        ocv_full_v=12.6,
        ocv_empty_v=9.6,
        cutoff_voltage_v=8.0,
        thermal_cap_j_k=100.0,
        thermal_cond_w_k=0.0,
    )
    res_coarse = simulate_thevenin_2rc_discharge(params, current_profile_a=[1.0] * 10, dt_s=5.0, initial_soc=0.5)
    res_fine = simulate_thevenin_2rc_discharge(params, current_profile_a=[1.0] * 250, dt_s=0.1, initial_soc=0.5)
    assert res_coarse["status"] == "failed" and res_coarse["verdict"] == "FAIL"
    assert res_coarse["duration_s"] == pytest.approx(18.0, abs=1e-9)
    assert res_coarse["event_crossing_mode"] == "EXACT_ANALYTICAL_DEPLETION_SUBSTEP"
    assert res_coarse["charge_removed_ah"] == pytest.approx(0.005, abs=1e-12)
    assert res_coarse["cumulative_resistor_loss_j"] == pytest.approx(res_fine["cumulative_resistor_loss_j"], rel=1e-6)
    assert res_coarse["electrical_energy_balance_err_j"] < 1e-11
    assert res_coarse["thermal_energy_balance_err_j"] < 1e-11


def test_f5_mass_inertia_control_stability_ewis_and_protocol() -> None:
    # §20 Heterogeneous 2-object mass: 1 kg @ x=-0.2 m, 2 kg @ x=+0.2 m -> M=3 kg, xC=0.0666667 m
    p_a = Part(name="A", mass_kg=1.0, position_m=np.array([-0.2, 0.0, 0.0]), inertia_about_own_cog=np.eye(3) * 0.02)
    p_b = Part(name="B", mass_kg=2.0, position_m=np.array([0.2, 0.0, 0.0]), inertia_about_own_cog=np.eye(3) * 0.04)
    mp = assemble_mass_properties([p_a, p_b])
    assert mp.mass_kg == pytest.approx(3.0)
    assert mp.cog_m[0] == pytest.approx(0.2 / 3.0, abs=1e-12)

    # §72-74 Offset force + full off-diagonal SPD inertia tensor conservation
    inertia_full = np.array([[0.40, 0.08, -0.04], [0.08, 0.55, 0.05], [-0.04, 0.05, 0.70]])
    rb = RigidBody(mass_kg=2.0, inertia_about_cog=inertia_full)
    st = make_state(r_world=np.zeros(3), v_world=np.zeros(3), q_bw=np.array([1.0, 0.0, 0.0, 0.0]), omega_body=np.array([2.0, 0.0, 0.0]))
    t_initial = 0.5 * float(np.array([2.0, 0.0, 0.0]) @ inertia_full @ np.array([2.0, 0.0, 0.0]))
    for _ in range(100):
        st = rk4_step(lambda _t, x: rb.derivs(x, np.zeros(3), np.zeros(3), gravity=False), 0.0, st, 0.005)
    _, _, _, om_end = unpack_state(st)
    assert abs(om_end[1]) > 1e-3  # Off-diagonal Ixy couples angular velocity
    assert 0.5 * float(om_end @ inertia_full @ om_end) == pytest.approx(t_initial, abs=1e-9)

    # §75 Continuous & discrete LTI stability without masking unstable poles
    c_ok = evaluate_continuous_lti_stability([[-2.0, 0.0], [0.0, -3.0]])
    c_bad = evaluate_continuous_lti_stability([[1.0, 0.0], [0.0, -3.0]])
    assert c_ok["asymptotically_stable"] is True and c_ok["max_eig_real"] == pytest.approx(-2.0)
    assert c_bad["asymptotically_stable"] is False and c_bad["unstable"] is True and c_bad["max_eig_real"] == pytest.approx(1.0)
    d_ok = evaluate_discrete_lti_stability([[0.5, 0.1], [0.0, -0.8]])
    d_bad = evaluate_discrete_lti_stability([[1.05, 0.0], [0.0, 0.4]])
    assert d_ok["asymptotically_stable"] is True and d_bad["asymptotically_stable"] is False

    # §27/D14 empty harness refused; §76 synthetic EKF + corrupted MAVLink packet rejected
    empty_h = evaluate_ewis_harness({"nodes": [], "wires": []})
    assert empty_h["evaluated_harness_present"] is False and empty_h["all_ampacity_ok"] is False
    ekf_rep = run_ekf_fusion_verification(seed=7, duration_s=1.0, dt_s=0.01)
    assert ekf_rep["mean_ekf_err_m"] < ekf_rep["mean_raw_gps_err_m"]
    pkt = bytearray(encode_hil_actuator_controls([0.0] * 16))
    pkt[-1] ^= 0xFF
    with pytest.raises(ValueError):
        decode_mavlink_v2_frame(bytes(pkt))


def test_rc_representable_short_steps_and_unrepresentable_inputs() -> None:
    base = dict(source_voltage_v=5., r_ohm=1., c_f=1e-15, duration_s=1e-15, dt_s=1e-15)
    short = solve_rc_series_transient(**base)
    assert short["final_time_s"] == 1e-15
    assert short["final_vc_v"] == pytest.approx(5 * (1 - math.exp(-1)), abs=1e-13)
    fine = solve_rc_series_transient(**(base | dict(c_f=1., duration_s=1e-17)))
    assert fine["final_vc_v"] == pytest.approx(5e-17, rel=1e-12, abs=0)
    for invalid in (dict(dt_s=1e-310, duration_s=1e20), dict(c_f=1e-250, r_ohm=1e-200),
                    dict(c_f=1e200, r_ohm=1e200), dict(source_voltage_v=1e308)):
        with pytest.raises(ValueError):
            solve_rc_series_transient(**(base | invalid))


def test_thevenin_nearly_insulated_limit_and_tiny_intervals() -> None:
    pack = Thevenin2RcParams(thermal_cond_w_k=1e-22)
    loss = simulate_thevenin_2rc_discharge(pack, current_profile_a=[2.], dt_s=10.)
    assert loss["final_temp_c"] == pytest.approx(
        25. + loss["cumulative_resistor_loss_j"] / pack.thermal_cap_j_k, abs=1e-12, rel=0)
    assert loss["thermal_energy_balance_err_j"] < 1e-10
    tiny = simulate_thevenin_2rc_discharge(pack, current_profile_a=[1.], dt_s=1e-16)
    assert tiny["duration_s"] == 1e-16 and math.isfinite(tiny["final_voltage_v"])


def test_thevenin_remaining_charge_is_not_a_dimensionless_cutoff() -> None:
    pack = Thevenin2RcParams(capacity_ah=1e12, cutoff_voltage_v=10.)
    result = simulate_thevenin_2rc_discharge(
        pack, current_profile_a=[2.], dt_s=1., initial_soc=5e-13)
    assert result["status"] == "completed" and result["final_soc_pct"] > 0.
    assert result["charge_removed_ah"] == pytest.approx(2 / 3600, abs=1e-15)


@pytest.mark.parametrize("dt", [0.01, 0.1, 0.2, 0.3, 1.5, 3.0])
def test_thevenin_charge_endpoint_is_stable_across_grids(dt: float) -> None:
    pack = Thevenin2RcParams(capacity_ah=0.01, cutoff_voltage_v=8.)
    profile = [1.] * round(18 / dt)
    full = simulate_thevenin_2rc_discharge(pack, current_profile_a=profile, dt_s=dt, initial_soc=.5)
    assert full["event_crossing_mode"] == "EXACT_ANALYTICAL_DEPLETION_SUBSTEP"
    assert full["duration_s"] == 18. and full["final_soc_pct"] == 0.
    assert full["charge_removed_ah"] == 0.005
    remaining = simulate_thevenin_2rc_discharge(pack, current_profile_a=profile, dt_s=dt, initial_soc=.5 + 1e-13)
    assert remaining["status"] == "completed" and remaining["final_soc_pct"] > 0.


def test_thevenin_empty_at_start_has_finite_open_circuit_state() -> None:
    pack = Thevenin2RcParams()
    empty = simulate_thevenin_2rc_discharge(pack, current_profile_a=[2.], initial_soc=0.)
    assert empty["status"] == "failed" and empty["duration_s"] == 0.
    assert empty["final_voltage_v"] == pack.ocv_empty_v
    assert empty["times_s"] == [] and empty["charge_removed_ah"] == 0.
