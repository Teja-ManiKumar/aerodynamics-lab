"""Tests for 6-DoF Nonlinear Trim & 12-State Linearization/LQR, TECS+L1+Dryden Autopilot, 15-State ES-EKF & MAVLink v2 HIL Co-Sim."""

from __future__ import annotations

import json
import math
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from physics.autonomy import gnc_autopilot_hil as hil
from physics.autonomy.gnc_autopilot_hil import (
    ErrorStateEkf15,
    run_autopilot_hil_sitl_cosim,
    simulate_closed_loop_gnc_tecs_l1,
    solve_6dof_trim_and_linearize,
)
from physics.constants import STANDARD_GRAVITY

REPO_ROOT = Path(__file__).resolve().parents[2]


def test_6dof_nonlinear_trim_and_mimo_lqr() -> None:
    lvl = solve_6dof_trim_and_linearize(
        {"wingspan_m": 2.0, "wing_area_m2": 0.45, "mass_kg": 3.5, "airspeed_m_s": 22.0, "altitude_m": 150.0}
    )
    assert lvl["trim_converged"] is True
    assert lvl["trim_residual_norm"] < 1e-2
    assert -6.0 <= lvl["alpha_trim_deg"] <= 12.0
    assert abs(lvl["phi_trim_deg"]) < 0.5
    assert lvl["short_period_zeta"] > 0.2
    assert lvl["dutch_roll_zeta"] > 0.05
    assert lvl["flying_qualities_level"] in (1, 2)
    assert len(lvl["lqr_K_lon"]) == 2 and len(lvl["lqr_K_lon"][0]) == 4
    assert len(lvl["lqr_K_lat"]) == 2 and len(lvl["lqr_K_lat"][0]) == 4

    trn_left = solve_6dof_trim_and_linearize(
        {"wingspan_m": 2.0, "mass_kg": 3.5, "airspeed_m_s": 24.0, "turn_rate_deg_s": 12.0}
    )
    assert trn_left["trim_converged"] is True
    assert trn_left["phi_trim_deg"] < -20.0  # Left CCW turn (+Z_up) banks left wing down (< 0 right-down roll)

    trn_right = solve_6dof_trim_and_linearize(
        {"wingspan_m": 2.0, "mass_kg": 3.5, "airspeed_m_s": 24.0, "turn_rate_deg_s": -12.0}
    )
    assert trn_right["trim_converged"] is True
    assert trn_right["phi_trim_deg"] > 20.0  # Right turn (-Z_up) banks right wing down (> 0)


def test_closed_loop_tecs_l1_dryden_guidance() -> None:
    sim = simulate_closed_loop_gnc_tecs_l1(
        {
            "wingspan_m": 2.0,
            "mass_kg": 3.5,
            "target_airspeed_m_s": 22.0,
            "initial_altitude_m": 100.0,
            "target_altitude_m": 125.0,
            "wind_north_m_s": 2.0,
            "wind_west_m_s": -1.5,
            "dryden_sigma_m_s": 0.7,
            "duration_s": 14.0,
            "waypoints_xy": [[220.0, 0.0], [360.0, 120.0]],
        }
    )
    assert sim["gnc_stable"] is True
    assert sim["late_altitude_rms_m"] < 5.0
    assert sim["late_airspeed_rms_m_s"] < 3.0
    assert sim["min_altitude_m"] > 80.0
    assert sim["quaternion_norm_error"] < 1e-6
    assert sim["waypoints_reached"] >= 1


def test_15state_es_ekf_tracks_bias_and_hil_cosim() -> None:
    ekf = ErrorStateEkf15()
    rng = np.random.default_rng(123)
    bg_true = np.array([0.005, -0.004, 0.003])
    pos = np.zeros(3)
    vel = np.array([15.0, 0.0, 0.0])
    dt = 0.02
    for k in range(150):
        acc_true = np.array([0.5, 0.0, 0.0])
        pos = pos + vel * dt + 0.5 * acc_true * dt * dt
        vel = vel + acc_true * dt
        ekf.predict(acc_true + np.array([0.0, 0.0, STANDARD_GRAVITY]) + rng.normal(0.0, 0.04, 3), bg_true + rng.normal(0.0, 0.002, 3), dt)
        if k % 2 == 0:
            nis = ekf.update_gps_baro(pos + rng.normal(0.0, 0.4, 3), float(pos[2]) + float(rng.normal(0.0, 0.25)))
            assert nis >= 0.0
    assert float(np.linalg.norm(ekf.p - pos)) < 1.0

    hil_px4 = run_autopilot_hil_sitl_cosim(
        {"firmware_kind": "px4", "duration_s": 3.0, "target_altitude_m": 120.0, "target_airspeed_m_s": 22.0}
    )
    assert hil_px4["all_frames_crc_ok"] is True
    assert hil_px4["cosim_stable"] is True
    assert hil_px4["ekf_mean_pos_err_m"] < 1.5

    lost_link = run_autopilot_hil_sitl_cosim(
        {"firmware_kind": "ardupilot", "duration_s": 2.5, "inject_link_loss_s": 1.001}
    )
    same_steps = run_autopilot_hil_sitl_cosim({"firmware_kind": "ardupilot", "duration_s": 1.02})
    assert lost_link["executed_frames_crc_ok"] and not lost_link["all_frames_crc_ok"]
    assert lost_link["execution_status"] == "INCONCLUSIVE_LINK_LOSS"
    assert lost_link["final_time_s"] == lost_link["link_loss_at_s"] == 1.02
    assert lost_link["frames_crc_verified"] == 153
    assert lost_link["link_loss_failsafe_steps"] == 0 and not lost_link["cosim_stable"]
    assert (lost_link["final_altitude_m"], lost_link["final_airspeed_m_s"]) == (
        same_steps["final_altitude_m"], same_steps["final_airspeed_m_s"]
    )

    disconnected_at_launch = run_autopilot_hil_sitl_cosim({"duration_s": 2.0, "inject_link_loss_s": 0.0})
    assert disconnected_at_launch["steps_completed"] == disconnected_at_launch["frames_crc_verified"] == 0
    assert not disconnected_at_launch["executed_frames_crc_ok"]
    assert disconnected_at_launch["link_loss_at_s"] == disconnected_at_launch["final_time_s"] == 0.0
    assert disconnected_at_launch["ekf_mean_pos_err_m"] is None
    assert disconnected_at_launch["max_applied_sensor_delay_ms"] is None
    assert disconnected_at_launch["final_altitude_m"] == 110.0


def test_cli_section6_gnc_hil_roundtrips(tmp_path: Path) -> None:
    for cmd, payload, key in [
        ("gnc-trim-lqr", {"wingspan_m": 2.0, "airspeed_m_s": 22.0}, "flying_qualities_level"),
        ("gnc-tecs-l1-sim", {"target_airspeed_m_s": 22.0, "duration_s": 6.0}, "gnc_stable"),
        ("gnc-hil-cosim", {"firmware_kind": "px4", "duration_s": 2.0}, "all_frames_crc_ok"),
    ]:
        in_p = tmp_path / f"{cmd}.json"
        out_p = tmp_path / f"{cmd}.out.json"
        in_p.write_text(json.dumps(payload), encoding="utf-8")
        proc = subprocess.run(
            [sys.executable, str(REPO_ROOT / "scripts" / "lab_project.py"), cmd, str(in_p), str(out_p)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 0, proc.stderr
        data = json.loads(out_p.read_text(encoding="utf-8"))
        assert math.isfinite(1.0) and key in data


def test_hil_estimator_consumes_decoded_imu_in_body_frame_on_configured_tick(monkeypatch) -> None:
    encode_sensor = hil.encode_hil_sensor
    predictions = []

    def encode_fixture(**kwargs):
        index = kwargs["time_usec"] // 20_000
        return encode_sensor(**(kwargs | {
            "acc_m_s2": (index + 0.25, -2.0, -9.5),
            "gyro_rad_s": (0.125, -0.25, 0.5),
        }))

    def capture_predict(self, acceleration, angular_rate, dt):
        predictions.append((tuple(acceleration), tuple(angular_rate), dt))

    monkeypatch.setattr(hil, "encode_hil_sensor", encode_fixture)
    monkeypatch.setattr(ErrorStateEkf15, "predict", capture_predict)
    result = run_autopilot_hil_sitl_cosim({"inject_link_loss_s": 0.1, "sensor_delay_steps": 2})
    assert result["steps_completed"] == 5
    assert result["max_applied_sensor_delay_ms"] == 40.0
    assert result["sensor_delay_scope"] == "simulated_sample_age_at_completed_ticks"
    assert predictions == [
        ((index + 0.25, 2.0, 9.5), (0.125, 0.25, -0.5), 0.02)
        for index in (0, 0, 0, 1, 2)
    ]


@pytest.mark.parametrize(("fault", "stage"), [
    ("CRC", "sensor"), ("timestamp", "sensor"), ("missing_axes", "sensor"), ("nonfinite", "sensor"),
    ("heartbeat_message", "heartbeat"), ("actuator_sequence", "actuator"), ("actuator_range", "actuator"),
])
def test_hil_bad_wire_frame_stops_before_affected_plant_step(monkeypatch, fault, stage) -> None:
    encode_sensor = hil.encode_hil_sensor
    encode_actuator = hil.encode_hil_actuator_controls
    encode_frame = hil.encode_mavlink_v2
    reference = run_autopilot_hil_sitl_cosim({"inject_link_loss_s": 0.06})

    def encode_sensor_fault(**kwargs):
        if kwargs["time_usec"] != 60_000:
            return encode_sensor(**kwargs)
        if fault == "timestamp":
            return encode_sensor(**(kwargs | {"time_usec": 40_000}))
        if fault == "missing_axes":
            return encode_sensor(**(kwargs | {"fields_updated": 0x07}))
        frame = encode_sensor(**kwargs)
        if fault == "nonfinite":
            payload = bytearray(frame[10:-2])
            struct.pack_into("<f", payload, 8, float("nan"))
            return encode_frame(107, bytes(payload), 108, seq=kwargs["seq"])
        if fault == "CRC":
            return frame[:-1] + bytes([frame[-1] ^ 1])
        return frame

    def encode_actuator_fault(controls, **kwargs):
        if fault == "actuator_sequence" and kwargs["seq"] == 3:
            return encode_actuator(controls, **(kwargs | {"seq": 2}))
        if fault == "actuator_range" and kwargs["seq"] == 3:
            return encode_actuator([0.0, 0.0, -0.25, 0.0], **kwargs)
        return encode_actuator(controls, **kwargs)

    def encode_heartbeat_fault(msg_id, payload, crc_extra, **kwargs):
        if fault == "heartbeat_message" and msg_id == 0 and kwargs["seq"] == 3:
            return encode_frame(30, bytes(28), 39, **kwargs)
        return encode_frame(msg_id, payload, crc_extra, **kwargs)

    monkeypatch.setattr(hil, "encode_hil_sensor", encode_sensor_fault)
    monkeypatch.setattr(hil, "encode_hil_actuator_controls", encode_actuator_fault)
    monkeypatch.setattr(hil, "encode_mavlink_v2", encode_heartbeat_fault)
    result = run_autopilot_hil_sitl_cosim({})
    assert result["execution_status"] == "INCONCLUSIVE_INVALID_FRAME"
    assert result["invalid_frame_stage"] == stage
    assert result["steps_completed"] == reference["steps_completed"] == 3
    assert result["final_time_s"] == reference["final_time_s"] == 0.06
    for metric in ("frames_crc_verified", "final_altitude_m", "final_airspeed_m_s", "ekf_mean_nis",
                   "ekf_mean_pos_err_m", "ekf_final_bg_norm_rad_s", "actuator_saturated_steps"):
        assert result[metric] == reference[metric]
    assert not result["cosim_stable"]
