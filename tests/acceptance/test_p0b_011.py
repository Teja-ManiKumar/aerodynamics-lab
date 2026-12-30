"""P0B-011: Fixed-wing numerical convergence, geometry perturbation, trim, and frame consistency."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from geometry.fixed_wing_cad import ParametricWingSpec
from physics.aerodynamics.fixed_wing import compute_fixed_wing_cruise_trim, verify_fixed_wing_convergence
from physics.aerodynamics.sixdof_fixed_wing import (
    build_derivatives_from_wing,
    compute_fixed_wing_wrench_body,
    simulate_6dof_fixed_wing,
)
from physics.environment.isa_atmosphere import isa_atmosphere_1976

ROOT = Path(__file__).resolve().parents[2]


def test_p0b_011_convergence_perturbation_and_6dof_reproducibility(tmp_path):
    wing = ParametricWingSpec(name="VerifyWing", wingspan_m=1.9, root_chord_m=0.26, tip_chord_m=0.14)
    conv = verify_fixed_wing_convergence(wing, alpha_deg=4.0, airspeed_m_s=18.0)
    assert conv["refinement_monotone"] is True
    assert conv["span_sensitivity_ld_delta"] > 0.0

    trim = compute_fixed_wing_cruise_trim(wing, mass_kg=2.0, airspeed_m_s=18.0)
    assert trim["trim_feasible"] is True

    derivs = build_derivatives_from_wing(wing)
    direct = simulate_6dof_fixed_wing(aero=derivs, mass_kg=2.2, thrust_n=3.5, duration_s=1.0, dt_s=0.01)

    in_path = tmp_path / "sixdof_in.json"
    out_path = tmp_path / "sixdof_out.json"
    in_path.write_text(json.dumps({"wingspan_m": 1.9, "root_chord_m": 0.26, "tip_chord_m": 0.14, "mass_kg": 2.2, "thrust_n": 3.5, "duration_s": 1.0}), encoding="utf-8")
    subprocess.run(
        [sys.executable, str(ROOT / "scripts/lab_project.py"), "6dof-fixed-wing", str(in_path), str(out_path)],
        check=True,
        cwd=ROOT,
    )
    cli_6dof = json.loads(out_path.read_text(encoding="utf-8"))
    assert cli_6dof["final_position_m"][0] == pytest.approx(direct["final_position_m"][0], abs=1e-4)


def test_fixed_wing_worker_respects_requested_initial_state_and_controls(tmp_path):
    request = {
        "wingspan_m": 1.9, "root_chord_m": 0.26, "tip_chord_m": 0.14,
        "mass_kg": 2.8, "airspeed_m_s": 23.0, "initial_altitude_m": 85.0,
        "duration_s": 0.025, "dt_s": 0.006, "aileron_rad": 0.025,
        "rudder_rad": -0.03, "elevator_rad": 0.015, "thrust_n": 3.2,
        "inertia_diag_kg_m2": [0.09, 0.14, 0.18], "dihedral_deg": 5.0,
    }
    src, out = tmp_path / "input.json", tmp_path / "output.json"
    src.write_text(json.dumps(request), encoding="utf-8")
    subprocess.run([sys.executable, str(ROOT / "scripts/lab_project.py"), "6dof-fixed-wing",
                    str(src), str(out)], check=True, cwd=ROOT)
    actual = json.loads(out.read_text(encoding="utf-8"))
    wing = ParametricWingSpec(name="FixedWing", wingspan_m=1.9, root_chord_m=0.26,
                              tip_chord_m=0.14, dihedral_deg=5.0)
    expected = simulate_6dof_fixed_wing(
        aero=build_derivatives_from_wing(wing, airspeed_ref_m_s=23.0),
        mass_kg=2.8, initial_airspeed_m_s=23.0, initial_altitude_m=85.0,
        duration_s=0.025, dt_s=0.006, aileron_rad=0.025, rudder_rad=-0.03,
        elevator_rad=0.015, thrust_n=3.2, inertia_diag_kg_m2=(0.09, 0.14, 0.18),
    )
    assert actual["times_s"] == expected["times_s"]
    assert actual["effective_config"] == expected["effective_config"]
    assert actual["final_position_m"] == pytest.approx(expected["final_position_m"])


def test_fixed_wing_worker_retains_cross_axis_inertia(tmp_path):
    inertia = np.array([[0.09, 0.015, 0.02], [0.015, 0.14, 0.01], [0.02, 0.01, 0.18]])
    dt = 1e-6
    request = {
        "mass_kg": 2.8, "airspeed_m_s": 23.0, "initial_altitude_m": 85.0,
        "duration_s": dt, "dt_s": dt, "aileron_rad": 0.025,
        "rudder_rad": -0.03, "elevator_rad": 0.015, "thrust_n": 3.2,
        "inertia_tensor_kg_m2": inertia.tolist(),
    }
    src, out = tmp_path / "tensor-input.json", tmp_path / "tensor-output.json"
    src.write_text(json.dumps(request), encoding="utf-8")
    subprocess.run([sys.executable, str(ROOT / "scripts/lab_project.py"), "6dof-fixed-wing",
                    str(src), str(out)], check=True, cwd=ROOT)
    actual = json.loads(out.read_text(encoding="utf-8"))
    assert actual["effective_config"]["inertia_tensor_kg_m2"] == inertia.tolist()
    assert actual["effective_config"]["inertia_diag_kg_m2"] == np.diag(inertia).tolist()
    assert not any("inertia" in key for key in actual["estimated_defaults"])
    aero = build_derivatives_from_wing(ParametricWingSpec(name="FixedWing", wingspan_m=1.8,
                                           root_chord_m=0.26, tip_chord_m=0.14,
                                           dihedral_deg=2.0, twist_tip_deg=-2.0),
                                       airspeed_ref_m_s=23.0)
    _, torque, _ = compute_fixed_wing_wrench_body(
        aero, vel_body_m_s=np.array([23.0, 0.0, 0.0]), omega_body_rad_s=np.zeros(3),
        rho_kg_m3=isa_atmosphere_1976(85.0).density_kg_m3,
        controls={key: request[key] for key in ("aileron_rad", "elevator_rad", "rudder_rad", "thrust_n")},
    )
    # At rest, the gyroscopic term vanishes: torque = inertia × angular acceleration.
    acceleration = np.array(actual["telemetry"]["omega_body_rad_s"][-1]) / dt
    assert inertia @ acceleration == pytest.approx(torque, rel=2e-4, abs=1e-5)
    assert acceleration == pytest.approx(np.linalg.solve(inertia, torque), rel=2e-4)
    assert np.linalg.norm(acceleration - torque / np.diag(inertia)) > 0.1


def test_fixed_wing_worker_uses_project_wind_site_and_temperature(tmp_path):
    request = {
        "mass_kg": 2.8, "airspeed_m_s": 23.0, "initial_altitude_m": 85.0,
        "duration_s": 0.025, "dt_s": 0.006, "thrust_n": 3.5,
        "wind_x_m_s": 0.0, "wind_y_m_s": 0.0, "turbulence_pct": 20.0,
        "altitude_asl_m": 0.0, "oat_c": 15.0,
    }

    def run_case(case, **changes):
        src, out = tmp_path / f"{case}-input.json", tmp_path / f"{case}-output.json"
        src.write_text(json.dumps(dict(request, **changes)), encoding="utf-8")
        subprocess.run([sys.executable, str(ROOT / "scripts/lab_project.py"), "6dof-fixed-wing",
                        str(src), str(out)], check=True, cwd=ROOT)
        return json.loads(out.read_text(encoding="utf-8"))

    calm = run_case("calm")
    wind = run_case("wind", wind_x_m_s=-3.0, wind_y_m_s=4.0)
    high = run_case("high", altitude_asl_m=1800.0)
    warm = run_case("warm", oat_c=35.0)

    # Project wind plus the existing deterministic turbulence multiplier is
    # a uniform world-frame velocity. Air-relative states should be unchanged.
    delivered_wind = np.array([-3.3, 4.4, 0.0])
    assert wind["effective_config"]["wind_world_m_s"] == pytest.approx(delivered_wind)
    assert wind["effective_config"]["initial_airspeed_m_s"] == 23.0
    assert wind["times_s"] == calm["times_s"]
    t = np.asarray(calm["times_s"])
    for axis, pos, vel in zip(delivered_wind, ("x", "y", "z"), ("vx", "vy", "vz")):
        assert np.asarray(wind["telemetry"][pos]) - calm["telemetry"][pos] == pytest.approx(axis * t, abs=1e-10)
        assert np.asarray(wind["telemetry"][vel]) - calm["telemetry"][vel] == pytest.approx(axis, abs=1e-10)
    assert np.asarray(wind["telemetry"]["q_wxyz"]) == pytest.approx(np.asarray(calm["telemetry"]["q_wxyz"]))
    assert np.asarray(wind["telemetry"]["omega_body_rad_s"]) == pytest.approx(np.asarray(calm["telemetry"]["omega_body_rad_s"]))

    for case, site, offset in ((calm, 0.0, 0.0), (high, 1800.0, 0.0), (warm, 0.0, 20.0)):
        config = case["effective_config"]
        assert config["site_altitude_asl_m"] == site
        assert config["temperature_offset_k"] == offset
        atmosphere = isa_atmosphere_1976(site + 85.0, temperature_offset_k=offset)
        assert config["initial_air_density_kg_m3"] == pytest.approx(atmosphere.density_kg_m3)
        assert config["initial_air_temperature_k"] == pytest.approx(atmosphere.temperature_k)
        assert config["initial_air_pressure_pa"] == pytest.approx(atmosphere.pressure_pa)
        assert config["polar_reference_atmosphere"] == pytest.approx({
            "density_kg_m3": atmosphere.density_kg_m3,
            "dynamic_viscosity_pa_s": atmosphere.dynamic_viscosity_pa_s,
        })
        assert case["telemetry"]["z"][0] == 85.0
    assert high["final_velocity_m_s"][2] < calm["final_velocity_m_s"][2]
    assert warm["final_velocity_m_s"][2] < calm["final_velocity_m_s"][2]


@pytest.mark.parametrize("invalid", [
    {"mass_kg": float("nan")}, {"inertia_diag_kg_m2": (0.1, 0.0, 0.3)},
    {"elevator_rad": float("inf")}, {"initial_altitude_m": float("nan")},
    {"inertia_tensor_kg_m2": [[0.1, 0.01, 0.0], [0.0, 0.2, 0.0], [0.0, 0.0, 0.25]]},
    {"inertia_tensor_kg_m2": np.diag([0.1, 0.0, 0.1])},
    {"inertia_tensor_kg_m2": np.diag([0.1, 0.2, 0.4])},
    {"inertia_tensor_kg_m2": np.diag([0.1, 0.2, 0.25]), "inertia_diag_kg_m2": (0.1, 0.21, 0.25)},
    {"inertia_tensor_kg_m2": [0.1, 0.2, 0.25]},
    {"wind_world_m_s": (0.0, 0.0)},
    {"wind_world_m_s": (0.0, float("nan"), 0.0)},
    {"turbulence_pct": float("inf")}, {"turbulence_pct": -1.0}, {"turbulence_pct": 101.0},
    {"site_altitude_asl_m": float("nan")}, {"site_altitude_asl_m": 33000.0},
    {"temperature_offset_k": float("nan")},
])
def test_fixed_wing_unusable_inputs_refused(invalid):
    with pytest.raises(ValueError):
        simulate_6dof_fixed_wing(**invalid)
