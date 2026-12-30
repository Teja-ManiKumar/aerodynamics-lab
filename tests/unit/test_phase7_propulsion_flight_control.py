"""Original Phase 7 verification: propulsion, 2-RC energy balance, electrical KCL, flight/control & MAVLink golden fixtures."""

from __future__ import annotations

import math
from pathlib import Path
import struct

import numpy as np
import pytest

from physics.aerodynamics.axial_prop import AxialEnvelope, AxialEnvelopeError, AxialPropellerModel, PlaneKnots
from physics.aerodynamics.sixdof_fixed_wing import FixedWingAeroDerivatives, compute_fixed_wing_wrench_body
from physics.autonomy.ekf_estimator import EsEkf15
from physics.autonomy.gnc_autopilot_hil import run_autopilot_hil_sitl_cosim
from physics.autonomy.hil_serial import (
    decode_mavlink_v2_frame,
    encode_hil_actuator_controls,
    mavlink_crc,
    run_hil_bridge_probe,
)
from physics.controller.attitude import ControlTargets, QuadcopterController
from physics.controller.sensors import SensorConfig, SensorModel
from physics.controller.eigen_lqr_bode import compute_6dof_eigenmodes_and_lqr
from physics.dynamics.quadrotor import MultirotorPlant, Rotor
from physics.dynamics.rigid_body import RigidBody, make_state
from physics.integration.rk4 import rk4_step
from physics.propulsion.electrical_network import (
    COPPER_RESISTIVITY_20C_OHM_M,
    ConductorSpec,
    DcLoadSpec,
    DcMotorParams,
    DcSourceSpec,
    evaluate_motor_esc_operating_point,
    solve_dc_electrical_network,
)
from physics.propulsion.thevenin_battery import Thevenin2RcParams, simulate_thevenin_2rc_discharge


def test_thevenin_2rc_exact_energy_balance_and_analytical_limits() -> None:
    p = Thevenin2RcParams()

    # 1. At t=0+ unpolarized with constant 40 A: RC branches dissipate ~0 W, only R0 heats immediately.
    step0 = simulate_thevenin_2rc_discharge(p, current_profile_a=[40.0], dt_s=1e-4, ambient_temp_c=25.0)
    assert step0["p_loss_w"][0] == pytest.approx(40.0 ** 2 * p.r0_ohm, rel=1e-4)
    assert step0["electrical_energy_balance_err_j"] < 1e-9
    assert step0["thermal_energy_balance_err_j"] < 1e-9

    # 2. Steady polarization limit: after >> tau2 (~144s), total dissipation -> I^2 * (R0 + R1 + R2)
    p_steady = Thevenin2RcParams(r0_ohm=0.018, r1_ohm=0.008, c1_f=200.0, r2_ohm=0.012, c2_f=500.0, max_temp_c=150.0, cutoff_voltage_v=10.0)
    long_run = simulate_thevenin_2rc_discharge(p_steady, current_profile_a=[30.0] * 400, dt_s=0.25, ambient_temp_c=25.0)
    assert long_run["final_p_loss_w"] == pytest.approx(30.0 ** 2 * (p_steady.r0_ohm + p_steady.r1_ohm + p_steady.r2_ohm), rel=1e-5)
    assert long_run["electrical_energy_balance_err_j"] < 1e-9
    assert long_run["thermal_energy_balance_err_j"] < 1e-9

    # 3. Pulse load + zero-current relaxation obeys exponential decay v(t) = v0 * exp(-t/tau) & energy balance
    pulse = simulate_thevenin_2rc_discharge(
        p_steady, current_profile_a=[35.0] * 40 + [0.0] * 60, dt_s=0.1, ambient_temp_c=25.0
    )
    assert pulse["electrical_energy_balance_err_j"] < 1e-9
    assert pulse["thermal_energy_balance_err_j"] < 1e-9
    assert pulse["rc_stored_energy_j"] < simulate_thevenin_2rc_discharge(p_steady, current_profile_a=[35.0] * 40, dt_s=0.1, ambient_temp_c=25.0)["rc_stored_energy_j"]

    # 4. Timestep refinement preserves exact energy accounting across dt = 1.0, 0.1, 0.01
    for dt in (1.0, 0.1, 0.01):
        n = int(round(10.0 / dt))
        r = simulate_thevenin_2rc_discharge(p_steady, current_profile_a=[25.0] * n, dt_s=dt, ambient_temp_c=25.0)
        assert r["electrical_energy_balance_err_j"] < 1e-8
        assert r["thermal_energy_balance_err_j"] < 1e-8

    # 5. SOC depletion cutoff (high empty OCV so SOC hits 0 before voltage cutoff) fails closed
    p_soc_limit = Thevenin2RcParams(capacity_ah=0.02, ocv_full_v=25.0, ocv_empty_v=24.0, cutoff_voltage_v=18.0)
    exhausted = simulate_thevenin_2rc_discharge(p_soc_limit, current_profile_a=[10.0] * 200, dt_s=0.1)
    assert exhausted["status"] == "failed" and exhausted["verdict"] == "FAIL"
    assert "charge exhausted" in str(exhausted["abort_reason"]).lower()

    # 6. Invalid parameters refused
    with pytest.raises(ValueError):
        simulate_thevenin_2rc_discharge(Thevenin2RcParams(c1_f=0.0), current_profile_a=[10.0])
    with pytest.raises(ValueError):
        simulate_thevenin_2rc_discharge(p, current_profile_a=[10.0], ambient_temp_c=-300.0)


def test_axial_propeller_motor_esc_and_electrical_network() -> None:
    # Axial propeller signed equations, static vs cruise eta_prop, and envelope refusals
    knots_lo = PlaneKnots(((0.0, 0.10, 0.045), (0.5, 0.06, 0.035), (0.9, -0.02, 0.018)))
    knots_hi = PlaneKnots(((0.0, 0.104, 0.046), (0.5, 0.064, 0.036), (0.9, -0.016, 0.020)))
    env = AxialEnvelope(rpm_min=3000.0, rpm_max=6000.0, j_min=1e-9, j_max=0.9, provenance="synthetic_fixture")
    prop = AxialPropellerModel(((3000.0, knots_lo), (6000.0, knots_hi)), diameter_m=0.30, envelope=env)

    # Cruise positive thrust -> eta_prop = J * CT / CP
    pt_cruise = prop.evaluate(rpm=4500.0, axial_speed_m_s=11.25, air_density_kg_m3=1.225)
    assert pt_cruise.eta_prop == pytest.approx((pt_cruise.j * pt_cruise.ct) / pt_cruise.cp, rel=1e-12)
    assert pt_cruise.power_w == pytest.approx(2.0 * math.pi * pt_cruise.n_rev_s * pt_cruise.torque_n_m, rel=1e-12)

    # Windmilling CT < 0 -> eta_prop is None, negative thrust
    pt_wm = prop.evaluate(rpm=4500.0, axial_speed_m_s=20.0, air_density_kg_m3=1.225)
    assert pt_wm.thrust_n < 0.0 and pt_wm.eta_prop is None

    # Zero RPM or negative inflow refused
    with pytest.raises(AxialEnvelopeError):
        prop.evaluate(rpm=0.0, axial_speed_m_s=5.0, air_density_kg_m3=1.225)
    with pytest.raises(AxialEnvelopeError):
        prop.evaluate(rpm=4500.0, axial_speed_m_s=-2.0, air_density_kg_m3=1.225)

    # Lumped motor/ESC power conservation (steady & dynamic storage rate)
    motor = DcMotorParams(kv_rpm_per_v=380.0, winding_r_ohm=0.12, esc_r_ohm=0.015, no_load_current_a=0.6,
                          inductance_h=2e-4, rotor_inertia_kg_m2=1e-4, max_current_a=35.0, max_voltage_v=26.0)
    op = evaluate_motor_esc_operating_point(
        motor, v_bus_v=22.2, duty_cycle=0.80, omega_rad_s=620.0, di_dt_a_s=50.0, domega_dt_rad_s2=120.0
    )
    assert op["achieved_feasible"] is True
    assert op["power_balance_err_w"] < 1e-11
    # Excessive torque demand fails limits honestly
    over_tq = evaluate_motor_esc_operating_point(
        motor, v_bus_v=22.2, duty_cycle=0.80, omega_rad_s=620.0, required_shaft_torque_nm=10.0
    )
    assert over_tq["achieved_feasible"] is False
    assert any("torque_insufficient" in s for s in over_tq["limit_issues"])

    # Electrical KCL/KVL wiring network & conservation + disconnected/open negative cases
    seg_main = ConductorSpec(segment_id="W_MAIN", from_node="BATT", to_node="PDB", length_m=0.5, area_m2=3.31e-6,
                             resistivity_ohm_m=COPPER_RESISTIVITY_20C_OHM_M, max_current_a=60.0)
    seg_m1 = ConductorSpec(segment_id="W_M1", from_node="PDB", to_node="ESC1", length_m=0.4, area_m2=2.08e-6, max_current_a=30.0)
    net = solve_dc_electrical_network(
        sources=[DcSourceSpec(node="BATT", voltage_v=24.0)],
        conductors=[seg_main, seg_m1],
        loads=[DcLoadSpec(load_id="M1", node="ESC1", current_draw_a=20.0, min_voltage_v=19.0)],
    )
    assert net["ok"] is True
    assert net["max_kcl_residual_a"] < 1e-11
    assert net["power_balance_err_w"] < 1e-11
    assert net["node_voltages_v"]["ESC1"] < net["node_voltages_v"]["PDB"] < 24.0

    # Open circuit / disconnected source fail closed
    open_net = solve_dc_electrical_network(
        sources=[DcSourceSpec(node="BATT", voltage_v=24.0)],
        conductors=[seg_main],
        loads=[DcLoadSpec(load_id="FLOAT", node="ESC_ORPHAN", current_draw_a=5.0)],
    )
    assert open_net["ok"] is False and "open_circuit" in open_net["error"]
    no_src = solve_dc_electrical_network(sources=[], conductors=[seg_main], loads=[])
    assert no_src["ok"] is False and "disconnected_power_source" in no_src["error"]


def test_fixed_wing_controls_and_ekf_phase7_integrity() -> None:
    # Reversed flow u <= 0 in fixed-wing aerodynamic derivatives is rejected cleanly
    aero = FixedWingAeroDerivatives(wing_area_m2=0.40, wingspan_m=1.8, mean_chord_m=0.22)
    with pytest.raises(ValueError, match="Reversed"):
        compute_fixed_wing_wrench_body(
            aero, vel_body_m_s=np.array([-10.0, 0.0, 0.0]), omega_body_rad_s=np.zeros(3), rho_kg_m3=1.225, controls={}
        )

    # Negative static margin must expose instability and positive real eigenvalue
    ctl_neg = compute_6dof_eigenmodes_and_lqr(static_margin_frac=-0.15)
    assert ctl_neg["cm_alpha"] > 0.0
    assert ctl_neg["modes_stable"] is False
    assert ctl_neg["short_period"]["max_eig_real"] > 0.0
    assert ctl_neg["short_period"]["eigenpair_residual"] < 1e-11
    assert ctl_neg["lqr_gains"]["riccati_residual"] < 1e-9

    # Low gain without crossover returns None/nonfinite margins instead of fabricated defaults
    ctl_no_cross = compute_6dof_eigenmodes_and_lqr(airspeed_m_s=12.0, pid_kp=0.05, pid_ki=0.0, pid_kd=0.0)
    assert ctl_no_cross["bode_phase_margin_finite"] is False
    assert ctl_no_cross["bode_phase_margin_deg"] is None

    # 15-state ES-EKF attitude error update modifies quaternion when position innovation maps through q/v coupling
    ekf = EsEkf15()
    ekf.P[0, 6] = ekf.P[6, 0] = 0.05
    ekf.P[1, 7] = ekf.P[7, 1] = -0.05
    q_before = ekf.q.copy()
    ekf.update_gps_baro(np.array([1.0, -0.5, 0.0]), pos_std_m=0.2)
    assert not np.allclose(ekf.q, q_before)
    assert np.linalg.norm(ekf.q) == pytest.approx(1.0, abs=1e-12)


def test_mavlink_v2_independent_golden_packet_and_honest_hil() -> None:
    # Build independent MAVLink v2 frame for #93 HIL_ACTUATOR_CONTROLS using official <QQ16fB wire format
    time_usec = 987654321
    flags = 0x0000000100000002
    ch16 = [round(-0.75 + 0.1 * i, 3) for i in range(16)]
    mode = 192
    raw_payload = struct.pack("<QQ16fB", time_usec, flags, *ch16, mode).rstrip(b"\x00")
    hdr = struct.pack("<BBBBBBBHB", 0xFD, len(raw_payload), 0, 0, 7, 1, 1, 93 & 0xFFFF, (93 >> 16) & 0xFF)
    golden = hdr + raw_payload + struct.pack("<H", mavlink_crc(hdr[1:] + raw_payload, 47))

    # Encoder matches official byte layout bit-identically
    assert encode_hil_actuator_controls(ch16, time_usec=time_usec, flags=flags, mode=mode, seq=7) == golden
    dec = decode_mavlink_v2_frame(golden)
    assert dec["msg_id"] == 93 and dec["crc_ok"] is True
    assert dec["time_usec"] == time_usec and dec["flags"] == flags and dec["mode"] == mode
    assert len(dec["controls"]) == 16
    for i in range(16):
        assert dec["controls"][i] == pytest.approx(ch16[i], abs=1e-6)

    # Incompatible flags (e.g., MAVLink signed flag 0x01) must be rejected
    bad_hdr = bytearray(golden)
    bad_hdr[2] = 0x01
    with pytest.raises(ValueError, match="incompat_flags"):
        decode_mavlink_v2_frame(bytes(bad_hdr))

    # Static rx bytes passed to probe must NEVER assert physical_board_connected
    hb_payload = struct.pack("<IBBBBB", 0, 2, 12, 81, 4, 3)
    hb_hdr = struct.pack("<BBBBBBBHB", 0xFD, len(hb_payload), 0, 0, 0, 1, 1, 0, 0)
    hb_pkt = hb_hdr + hb_payload + struct.pack("<H", mavlink_crc(hb_hdr[1:] + hb_payload, 50))
    inj = run_hil_bridge_probe({"mode": "live_serial", "serial_rx_bytes": hb_pkt})
    assert inj["synthetic_heartbeat_crc_ok"] is True
    assert inj["physical_board_connected"] is False
    assert inj["mavlink_heartbeat_verified"] is False
    assert inj["evidence_classification"] == "synthetic_packet_injection"


@pytest.mark.parametrize("port_count", [0, 1])
def test_hil_probe_cannot_verify_transport_from_request_flags(monkeypatch, port_count: int) -> None:
    ports = [{"port": "fixture", "device": "simulated"}] * port_count
    monkeypatch.setattr("physics.autonomy.hil_serial.scan_serial_ports", lambda: ports)
    payload = struct.pack("<IBBBBB", 0, 2, 12, 81, 4, 3)
    header = struct.pack("<BBBBBBBHB", 0xFD, len(payload), 0, 0, 0, 1, 1, 0, 0)
    frame = header + payload + struct.pack("<H", mavlink_crc(header[1:] + payload, 50))
    result = run_hil_bridge_probe(
        {"mode": "live_serial", "serial_rx_bytes": frame, "_verified_live_serial_handle": True}
    )
    assert result["serial_ports_detected"] == ports
    assert result["synthetic_heartbeat_crc_ok"] is True
    assert result["physical_board_connected"] is False
    assert result["mavlink_heartbeat_verified"] is False
    assert result["evidence_classification"] == "synthetic_packet_injection"
    assert result["physical_validation_status"] == "UNVALIDATED_HIL_SOFTWARE_PROBE"
    assert "no live serial port I/O" in result["note"]


def test_integrated_synthetic_aircraft_system_experiment() -> None:
    # End-to-end Python coupled aircraft experiment: rotors + 6-DoF rigid body + PID controller + sensors + wire + 2-RC battery
    mass_kg = 2.0
    body = RigidBody(mass_kg=mass_kg, inertia_about_cog=np.diag([0.03, 0.03, 0.05]))
    rotors = [
        Rotor(np.array([0.22, 0.22, 0.0]), spin_direction=1),
        Rotor(np.array([-0.22, -0.22, 0.0]), spin_direction=1),
        Rotor(np.array([0.22, -0.22, 0.0]), spin_direction=-1),
        Rotor(np.array([-0.22, 0.22, 0.0]), spin_direction=-1),
    ]
    plant = MultirotorPlant(body=body, rotors=rotors, rotor_torque_per_thrust=0.015)
    ctrl = QuadcopterController(plant)
    sensor = SensorModel(SensorConfig(seed=99, sigma_position_m=0.02, sigma_rate_deg_s=0.3))
    targets = ControlTargets(altitude_m=3.0, position_xy=(0.0, 0.0))

    state = make_state(np.array([0.0, 0.0, 1.5]), np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]), np.zeros(3))
    dt = 0.01
    currents = []
    for k in range(50):
        meas = sensor.measure(state, k * dt)
        thrusts = ctrl.step(meas, targets, dt)
        total_t = float(np.sum(thrusts))
        currents.append(total_t * 1.35)
        f_b, t_b = plant.net_force_torque(state, thrusts)
        state = rk4_step(lambda _t, x: plant.body.derivs(x, f_b, t_b, gravity=True), k * dt, state, dt)
        state[6:10] /= np.linalg.norm(state[6:10])

    # Route computed total current through resistive wire + 2-RC battery and verify causal parameter propagation
    nom_batt = simulate_thevenin_2rc_discharge(Thevenin2RcParams(r0_ohm=0.018), current_profile_a=currents, dt_s=dt)
    deg_batt = simulate_thevenin_2rc_discharge(Thevenin2RcParams(r0_ohm=0.140), current_profile_a=currents, dt_s=dt)
    net = solve_dc_electrical_network(
        sources=[DcSourceSpec(node="BATT", voltage_v=nom_batt["final_voltage_v"])],
        conductors=[ConductorSpec(segment_id="BUS", from_node="BATT", to_node="PDB", length_m=0.4, area_m2=2.0e-6)],
        loads=[DcLoadSpec(load_id="ESC_ALL", node="PDB", current_draw_a=currents[-1])],
    )
    assert net["ok"] is True and net["power_balance_err_w"] < 1e-11
    assert state[2] > 1.6  # climbs toward 3.0 m
    assert nom_batt["electrical_energy_balance_err_j"] < 1e-9
    assert deg_batt["final_voltage_v"] < nom_batt["final_voltage_v"] - 1.5
    assert deg_batt["final_temp_c"] > nom_batt["final_temp_c"]
