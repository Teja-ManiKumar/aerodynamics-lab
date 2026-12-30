"""P0A-023 & P0A-025: Single double-precision authoritative desktop simulation runner with recorded fidelity and budgets."""

from __future__ import annotations

from hashlib import sha256
import math
import time
from typing import Any

import numpy as np

from aeroforge_schemas.project import EngineeringProject, LegacyMultirotorVehicle
from app.services.run_provenance import capture_provenance
from desktop_worker.environment_authoring import TestGroundSpec, validate_supported_environment
from desktop_worker.twin_comparison import compute_dual_digital_twin_metrics
from physics.aerodynamics.drag import AirframeDrag
from physics.constants import GF_TO_N, SEA_LEVEL_AIR_DENSITY, STANDARD_GRAVITY
from physics.dynamics.design_adapter import build_multirotor
from physics.dynamics.quaternion import normalize
from physics.dynamics.quadrotor import MultirotorPlant, Rotor
from physics.dynamics.rigid_body import RigidBody, make_state, normalize_state
from physics.environment.adverse_weather import (
    WindField,
    evaluate_icing_and_shedding,
    evaluate_rain_wet_effects,
    evaluate_spatial_turbulence,
)
from physics.integration.rk4 import rk4_step
from physics.propulsion.dataset import PowertrainDataset
from physics.propulsion.loader import ComponentLibrary
from physics.scenarios.mission_authoring import AltitudeSensor, MissionPlan, force_intervals, mission_intervals
from physics.validation.credibility import propagate_upstream_qualification

R_SPECIFIC_DRY_AIR = 287.058
COMPONENTS_DIR = __import__("pathlib").Path(__file__).resolve().parents[3] / "data" / "components"


def _resolve_max_total_thrust_n(motor_id: str | None, prop_id: str | None, n_rotors: int) -> float:
    if motor_id and prop_id and COMPONENTS_DIR.is_dir():
        lib = ComponentLibrary(COMPONENTS_DIR)
        motor = lib.motor(motor_id)
        prop = lib.propeller(prop_id)
        ds = PowertrainDataset(motor, prop.motor_test_data_key or prop.id)
        per_rotor_max = float(max(float(np.max(p.thrust_gf)) * GF_TO_N for p in ds.planes))
        return per_rotor_max * max(1, n_rotors)
    return max(4.0, n_rotors * 14.0)


def _extract_plant_and_limits(project: EngineeringProject) -> tuple[MultirotorPlant, dict[str, Any], list[str]]:
    params = dict(project.experiment.parameters or {})
    unverified: list[str] = []

    tg_raw = params.get("test_ground")
    if isinstance(tg_raw, dict):
        tg = TestGroundSpec.model_validate(tg_raw)
        validate_supported_environment(tg)
        wind = np.array(tg.wind_world_m_s, dtype=float)
        rho = float(tg.pressure_pa) / (R_SPECIFIC_DRY_AIR * float(tg.temperature_k))
    else:
        wind = np.array(project.environment.wind_world_m_s, dtype=float)
        rho = float(project.environment.pressure_pa) / (R_SPECIFIC_DRY_AIR * float(project.environment.temperature_k))

    layout_bom = params.get("layout_bom")
    if isinstance(layout_bom, dict) and layout_bom.get("mass_properties") and layout_bom.get("rotors"):
        mp = layout_bom["mass_properties"]
        body = RigidBody(
            mass_kg=float(mp["mass_kg"]),
            inertia_about_cog=np.array(mp["inertia_about_cog_kg_m2"], dtype=float),
        )
        cog = np.array(mp["cog_m"], dtype=float)
        rotors = [
            Rotor(position_m=np.array(r["position_m"], dtype=float) - cog, spin_direction=int(r.get("spin_direction", 1)))
            for r in layout_bom["rotors"]
        ]
        pt = layout_bom.get("powertrain") or {}
        max_thrust_total = _resolve_max_total_thrust_n(pt.get("motor_id"), pt.get("propeller_id"), len(rotors))
        if layout_bom.get("unverified_bom_items"):
            unverified.extend(str(item) for item in layout_bom["unverified_bom_items"])
        plant = MultirotorPlant(
            body=body,
            rotors=rotors,
            drag=AirframeDrag(cd_a_m2=0.06, rho_kg_m3=rho),
            rotor_torque_per_thrust=0.015,
            wind_world=wind,
        )
        limits = {"max_total_thrust_n": max_thrust_total, "min_bus_voltage_v": 19.2, "structural_margin_min": 2.0}
        return plant, limits, unverified

    if isinstance(project.vehicle, LegacyMultirotorVehicle):
        design = project.vehicle.snapshot
        base_plant, _ = build_multirotor(design)
        cd_a = float(base_plant.drag.cd_a_m2) if base_plant.drag is not None else 0.05
        max_total_thrust_n = _resolve_max_total_thrust_n(
            design.powertrain.motor_id if design.powertrain else None,
            design.powertrain.propeller_id if design.powertrain else None,
            len(base_plant.rotors),
        )
        plant = MultirotorPlant(
            body=base_plant.body,
            rotors=base_plant.rotors,
            drag=AirframeDrag(cd_a_m2=cd_a, rho_kg_m3=rho),
            rotor_torque_per_thrust=base_plant.rotor_torque_per_thrust,
            wind_world=wind,
        )
        limits = {"max_total_thrust_n": max_total_thrust_n, "min_bus_voltage_v": 19.2, "structural_margin_min": 2.0}
        return plant, limits, unverified

    raise ValueError("Unsupported vehicle for simulation: attach layout_bom or use a multirotor design")


def _mission_altitude_target(t_s: float, phases: list[dict[str, Any]], initial_z: float) -> float:
    if not phases:
        return initial_z
    elapsed = 0.0
    prev_z = initial_z
    for phase in phases:
        dur = float(phase.get("duration_s", 1.0))
        target = float(phase.get("target_altitude_m", prev_z))
        if t_s <= elapsed + dur:
            frac = max(0.0, min(1.0, (t_s - elapsed) / dur)) if dur > 0 else 1.0
            return prev_z + frac * (target - prev_z)
        elapsed += dur
        prev_z = target
    return prev_z


def run_authoritative_desktop_simulation(
    project_or_dict: EngineeringProject | dict[str, Any],
    *,
    dt_s: float | None = None,
    wall_budget_s: float = 30.0,
    step_budget: int = 20_000,
    verify_temporal_refinement: bool = False,
    cancel_check: Any = None,
) -> dict[str, Any]:
    """Run one double-precision RK4 integrator driving all desktop & offline telemetry."""
    started_perf = time.perf_counter()
    if wall_budget_s <= 0 or not math.isfinite(wall_budget_s):
        raise ValueError("wall_budget_s must be finite and > 0")
    if step_budget < 1:
        raise ValueError("step_budget must be >= 1")

    project = (
        EngineeringProject.model_validate_json(project_or_dict.canonical_bytes())
        if isinstance(project_or_dict, EngineeringProject)
        else EngineeringProject.model_validate(project_or_dict)
    )
    provenance = capture_provenance()
    params = dict(project.experiment.parameters or {})
    mission = MissionPlan.model_validate(params["mission"]) if "mission" in params else None

    requested_dt_s = float(dt_s if dt_s is not None else (mission.controller_dt_s if mission else 0.004))
    if requested_dt_s <= 0 or not math.isfinite(requested_dt_s):
        raise ValueError("dt_s must be finite and > 0")

    phases = [p.model_dump() for p in mission.phases] if mission else []
    duration_s = float(sum(float(p.get("duration_s", 0.0)) for p in phases)) if phases else float(params.get("duration_s", 1.0))
    if duration_s <= 0 or not math.isfinite(duration_s):
        raise ValueError("Simulation duration must be > 0")

    requested_steps = duration_s / requested_dt_s
    if not math.isfinite(requested_steps):
        raise ValueError("step_budget_exceeded: unrepresentable step count")
    # A rounded quotient just above an integer must not create an extra zero-length tick.
    steps = max(1, math.ceil(math.nextafter(requested_steps, 0.0)))
    if steps > step_budget:
        raise ValueError(f"step_budget_exceeded: requested {steps} steps > step_budget {step_budget}")

    plant, limits, unverified = _extract_plant_and_limits(project)
    base_wind = plant.wind_world.copy()
    wx_spec = params.get("adverse_weather") if isinstance(params.get("adverse_weather"), dict) else None
    wx_gusts = None
    wx_wind_times: np.ndarray | None = None
    wx_wind_field: WindField | None = None
    wx_dt_s = 0.25
    wx_end_policy = "hold_last"
    wx_mass_penalty_kg = 0.0
    wx_drag_mult = 1.0
    wx_thrust_cap_scale = 1.0
    wx_summary: dict[str, Any] | None = None
    if wx_spec is not None:
        wx_dt_s = float(wx_spec.get("dt_s", 0.25))
        if not math.isfinite(wx_dt_s) or wx_dt_s <= 0.0:
            raise ValueError("adverse_weather['dt_s'] must be finite and > 0")
        wx_end_policy = str(wx_spec.get("end_policy", "hold_last")).strip().lower()
        if wx_end_policy not in ("hold_last", "error", "zero"):
            raise ValueError(f"Unsupported adverse_weather end_policy {wx_end_policy!r}")
        wf_spec = wx_spec.get("wind_field")
        if isinstance(wf_spec, dict):
            wx_wind_field = WindField(
                mean_wind_ref_m_s=tuple(wf_spec.get("mean_wind_ref_m_s", (float(base_wind[0]), float(base_wind[1]), float(base_wind[2])))),  # type: ignore[arg-type]
                ref_height_m=float(wf_spec.get("ref_height_m", 10.0)),
                shear_exponent=float(wf_spec.get("shear_exponent", 0.0)),
                gust_peak_m_s=tuple(wf_spec.get("gust_peak_m_s", (0.0, 0.0, 0.0))),  # type: ignore[arg-type]
                gust_gradient_h_m=float(wf_spec.get("gust_gradient_h_m", 25.0)),
                gust_start_s=float(wf_spec.get("gust_start_s", 0.0)),
                gust_convect_speed_m_s=float(wf_spec.get("gust_convect_speed_m_s", 20.0)),
                turbulence_sigma_m_s=float(wf_spec.get("turbulence_sigma_m_s", 0.0)),
                turbulence_seed=int(wf_spec.get("turbulence_seed", params.get("seed", project.experiment.seed))),
            )
            turb_seed = wx_wind_field.turbulence_seed
            clock_mode = "continuous_wind_field_position_time"
        else:
            raw_n_samples = wx_spec.get("n_samples")
            wx_n_samples = int(raw_n_samples) if raw_n_samples is not None else max(64, int(math.ceil(duration_s / wx_dt_s)) + 2)
            turb = evaluate_spatial_turbulence(
                altitude_m=10.0,
                mean_wind_10m_m_s=(float(base_wind[0]), float(base_wind[1]), float(base_wind[2])),
                turbulence_intensity=float(wx_spec.get("turbulence_intensity", 0.15)),
                seed=int(params.get("seed", project.experiment.seed)),
                n_samples=wx_n_samples,
                dt_s=wx_dt_s,
            )
            wx_gusts = np.array(turb["gust_samples_m_s"], dtype=float)
            wx_wind_times = np.arange(len(wx_gusts), dtype=float) * wx_dt_s
            turb_seed = int(turb["seed"])
            clock_mode = "time_indexed_linear_interpolation"

        rain = evaluate_rain_wet_effects(rain_mm_h=float(wx_spec.get("rain_mm_h", 0.0)))
        icing = evaluate_icing_and_shedding(
            oat_c=float(wx_spec.get("oat_c", 15.0)),
            lwc_g_m3=float(wx_spec.get("lwc_g_m3", 0.0)),
            exposure_s=float(wx_spec.get("icing_exposure_s", 0.0)),
        )
        wx_mass_penalty_kg = float(icing["accreted_mass_kg"])
        wx_drag_mult = float(icing["drag_multiplier"]) * (1.0 + 2.5 * (rain["wet_cd0"] - 0.025))
        wx_thrust_cap_scale = max(0.65, rain["wet_cl_max"] / 1.45)
        if plant.drag is not None:
            plant.drag = AirframeDrag(cd_a_m2=plant.drag.cd_a_m2 * wx_drag_mult, rho_kg_m3=plant.drag.rho_kg_m3)
        plant.body = RigidBody(mass_kg=plant.body.mass_kg + wx_mass_penalty_kg, inertia_about_cog=plant.body.inertia_about_cog)
        wx_summary = {
            "rain": rain,
            "icing": icing,
            "turbulence_seed": turb_seed,
            "wind_clock": {
                "mode": clock_mode,
                "weather_dt_s": wx_dt_s,
                "flight_dt_s": requested_dt_s,
                "end_policy": wx_end_policy,
            },
            "caveat_status": "SUPPORTED_WITH_CAVEATS",
        }
        if icing.get("threshold_exceeded") or icing.get("verdict") in (
            "FAIL",
            "HEURISTIC_MASS_THRESHOLD_EXCEEDED_SCREENING_ONLY",
        ):
            unverified.append("SEVERE_ICE_ACCRETION_SCREENING_THRESHOLD_EXCEEDED")

    rho_scale = (plant.drag.rho_kg_m3 / SEA_LEVEL_AIR_DENSITY) if plant.drag is not None else 1.0
    disturbances = mission.disturbances if mission else []

    n_rotors = len(plant.rotors)
    hover_trim = plant.hover_trim(STANDARD_GRAVITY)
    max_per_rotor_n = (limits["max_total_thrust_n"] / max(1, n_rotors)) * rho_scale * wx_thrust_cap_scale
    initial_z = 2.0 if not phases else (float(phases[0].get("target_altitude_m", 2.0)) if phases[0].get("phase") == "hover" else 0.0)
    state = make_state(
        r_world=np.array([0.0, 0.0, initial_z], dtype=float),
        v_world=np.zeros(3, dtype=float),
        q_bw=np.array([1.0, 0.0, 0.0, 0.0], dtype=float),
        omega_body=np.zeros(3, dtype=float),
    )

    times = [0.0]
    heights = [initial_z]
    sensor = AltitudeSensor(mission, initial_z)
    states = [state.copy()]
    thrust_history = [hover_trim.copy()]
    voltage_history = [25.2]
    verdicts: dict[str, str] = {"propulsion": "NO_MODELED_LIMIT_BREACHED", "battery": "NO_MODELED_LIMIT_BREACHED"}
    abort_reason: str | None = None
    abort_kind: str | None = None
    max_quat_drift = 0.0
    t = 0.0
    last_step_dt = 0.0
    kp_z = 3.5 * plant.body.mass_kg
    kd_z = 4.0 * plant.body.mass_kg

    def advance(start: float, end: float, x: np.ndarray, thrust: np.ndarray, *, refine: bool = False) -> np.ndarray:
        for left, right, force in force_intervals(disturbances, start, end):
            acceleration = force / plant.body.mass_kg

            def derivative(_t: float, y: np.ndarray) -> np.ndarray:
                result = plant.derivs(y, thrust, gravity=True)
                result[3:6] += acceleration
                return result

            h = right - left
            if refine:
                h *= 0.5
                x = rk4_step(derivative, left, x, h)
                left += h
            x = rk4_step(derivative, left, x, h)
        return x

    for next_t, phase in mission_intervals(mission, duration_s, requested_dt_s, step_budget):
        if cancel_check is not None and bool(cancel_check()):
            abort_kind = "cancelled"
            abort_reason = "simulation_cancelled_by_caller"
            break
        if time.perf_counter() - started_perf > wall_budget_s:
            abort_kind = "budget_exceeded"
            abort_reason = f"wall_budget_exceeded: elapsed > {wall_budget_s}s"
            break
        if wx_wind_field is not None:
            z_eval = max(0.0, float(state[2]))
            plant.wind_world = wx_wind_field.velocity_at(float(state[0]), float(state[1]), z_eval, t)
        elif wx_gusts is not None and wx_wind_times is not None:
            t_end = float(wx_wind_times[-1])
            if t > t_end + 1e-12:
                if wx_end_policy == "error":
                    raise ValueError(f"Weather sample sequence ended at t={t_end}s before simulation time t={t}s")
                elif wx_end_policy == "zero":
                    plant.wind_world = np.zeros(3, dtype=float)
                else:
                    plant.wind_world = wx_gusts[-1]
            else:
                plant.wind_world = np.array(
                    [float(np.interp(t, wx_wind_times, wx_gusts[:, ax])) for ax in range(3)],
                    dtype=float,
                )
        h = next_t - t
        target_z = _mission_altitude_target(t, phases, initial_z)
        z_meas = sensor.observe(times, heights)
        vz = float(state[5])
        if phase and phase.manual_throttle_norm is not None:
            total_thrust_cmd = phase.manual_throttle_norm * 2.0 * plant.body.mass_kg * STANDARD_GRAVITY
        else:
            total_thrust_cmd = max(0.0, plant.body.mass_kg * STANDARD_GRAVITY + kp_z * (target_z - z_meas) - kd_z * vz)

        # Equal fraction scaled over nominal hover trim so lateral/vertical geometry stays consistent.
        scale = total_thrust_cmd / max(1e-9, float(np.sum(hover_trim)))
        thrust_cmd = np.clip(hover_trim * scale, 0.0, max_per_rotor_n * 2.0)

        if float(np.max(thrust_cmd)) > max_per_rotor_n:
            verdicts["propulsion"] = "FAIL"
            abort_kind = "physical_limit"
            abort_reason = f"Propulsion thrust demand {float(np.max(thrust_cmd)):.2f} N exceeds density-scaled max {max_per_rotor_n:.2f} N"
            break

        # Simple causal pack sag proportional to total electrical current estimate.
        est_current_a = float(np.sum(thrust_cmd)) * 1.4
        v_bus = max(0.0, 25.2 - 0.05 * est_current_a - 0.015 * t)
        if v_bus < limits["min_bus_voltage_v"]:
            verdicts["battery"] = "FAIL"
            abort_kind = "physical_limit"
            abort_reason = f"Battery loaded bus voltage {v_bus:.2f} V dropped below cutoff {limits['min_bus_voltage_v']:.2f} V"
            break

        raw_next = advance(t, next_t, state, thrust_cmd)
        if not bool(np.all(np.isfinite(raw_next))):
            abort_kind = "numerical_failure"
            abort_reason = "nonfinite_rk4_state"
            break
        q_raw = raw_next[6:10]
        max_quat_drift = max(max_quat_drift, abs(float(np.linalg.norm(q_raw)) - 1.0))
        state = normalize_state(raw_next)
        state[6:10] = normalize(state[6:10])
        t = next_t
        last_step_dt = h
        times.append(t)
        heights.append(float(state[2]))
        sensor.record_command_sample(z_meas)
        states.append(state.copy())
        thrust_history.append(thrust_cmd.copy())
        voltage_history.append(v_bus)

    wall_elapsed_s = time.perf_counter() - started_perf
    states_arr = np.vstack(states)
    thrust_arr = np.vstack(thrust_history)

    completed_steps = len(times) - 1
    effective_dt = t / completed_steps if completed_steps else 0.0
    # Replay the last accepted interval with the same frozen inputs. The position
    # error is in metres, so velocity components do not belong in this norm.
    num_err_est = None
    if completed_steps and abort_kind is None:
        s_half = advance(times[-2], t, states_arr[-2], thrust_arr[-1], refine=True)
        num_err_est = float(np.linalg.norm(s_half[:3] - state[:3]) / 15.0)

    status = "failed" if abort_reason else ("inconclusive" if unverified else "completed")
    # Preserve the exported nanosecond grid where it represents the actual
    # clock. Keep full precision for intervals that rounding would merge.
    timestamps = times
    if requested_dt_s == round(requested_dt_s, 9):
        rounded = [round(v, 9) for v in times[:-1]] + [t]
        if all(b > a for a, b in zip(rounded, rounded[1:])):
            timestamps = rounded
    telemetry = {
        "t": timestamps,
        "x": states_arr[:, 0].tolist(),
        "y": states_arr[:, 1].tolist(),
        "z": states_arr[:, 2].tolist(),
        "sensor_sample_time_s": sensor.sample_times,
        "z_sensed_m": sensor.values,
        "vx": states_arr[:, 3].tolist(),
        "vy": states_arr[:, 4].tolist(),
        "vz": states_arr[:, 5].tolist(),
        "q_wxyz": states_arr[:, 6:10].tolist(),
        "omega_body_rad_s": states_arr[:, 10:13].tolist(),
        "motor_thrusts_n": thrust_arr.tolist(),
        "v_bus_v": voltage_history,
        "channel_provenance": {k: "calculated" for k in (
            "t", "x", "y", "z", "vx", "vy", "vz", "q_wxyz", "motor_thrusts_n", "v_bus_v",
            "sensor_sample_time_s", "z_sensed_m",
        )},
    }
    execution_fidelity = {
        "backend_id": "authoritative_rk4_double_precision",
        "integrator": "rk4_float64",
        "requested_dt_s": requested_dt_s,
        "effective_dt_s": effective_dt,
        "effective_dt_basis": "elapsed_time_per_accepted_step" if completed_steps else "no_accepted_steps",
        "last_step_dt_s": last_step_dt,
        "step_count": completed_steps,
        "step_budget": step_budget,
        "solver_rate_hz": round(completed_steps / t, 3) if completed_steps else 0.0,
        "quaternion_max_norm_drift": max_quat_drift,
        "numerical_error_estimate": num_err_est,
        "wall_elapsed_s": round(wall_elapsed_s, 6),
        "wall_budget_s": wall_budget_s,
        "budget_within_limit": wall_elapsed_s <= wall_budget_s and (len(times) - 1) <= step_budget,
    }
    upstream_statuses = dict(params.get("upstream_evidence") or {}) if isinstance(params.get("upstream_evidence"), dict) else {}
    if wx_summary is not None:
        upstream_statuses.setdefault("environment", "DEVELOPMENT_OR_EXPLORATORY_CORRELATION")
    if unverified:
        upstream_statuses.setdefault("bom_parameters", "UNVERIFIED_ESTIMATE")
    budget_ok = (abort_kind != "budget_exceeded") and (wall_elapsed_s <= wall_budget_s) and ((len(times) - 1) <= step_budget)
    local_diagnostic_ok = bool(
        num_err_est is not None and math.isfinite(num_err_est) and num_err_est < 1e-2 and completed_steps >= 2
    )

    # Whole-trajectory temporal qualification is never granted by user params or endpoint-only comparison.
    whole_traj_verified = False
    endpoint_pos_est_m: float | None = None
    endpoint_pos_diagnostic_ok: bool | None = None
    refinement_diagnostics: dict[str, Any] | None = None

    if verify_temporal_refinement and abort_kind is None and budget_ok:
        refined = run_authoritative_desktop_simulation(
            project,
            dt_s=requested_dt_s * 0.5,
            wall_budget_s=max(0.5, wall_budget_s - wall_elapsed_s),
            step_budget=step_budget * 2 + 2,
            verify_temporal_refinement=False,
        )
        ref_fid = refined["execution_fidelity"]
        ref_res = refined["result"]
        ref_tel = ref_res["telemetry"]
        ref_dt = float(ref_fid["effective_dt_s"])
        dt_ratio = (effective_dt / ref_dt) if ref_dt > 0.0 else None
        abort_agree = bool(ref_res["aborted"] == (abort_reason is not None))
        refinement_diagnostics = {
            "classification": "endpoint_position_and_quantity_refinement_diagnostic",
            "promotes_complete_trajectory_qualification": False,
            "coarse_effective_dt_s": effective_dt,
            "fine_effective_dt_s": ref_dt,
            "effective_dt_ratio": dt_ratio,
            "coarse_aborted": abort_reason is not None,
            "fine_aborted": bool(ref_res["aborted"]),
            "abort_reason_coarse": abort_reason,
            "abort_reason_fine": ref_res.get("abort_reason"),
            "abort_event_agreement": abort_agree,
        }
        if not ref_res["aborted"]:
            r_fine = np.array(ref_res["final_position_m"], dtype=float)
            r_coarse = states_arr[-1, 0:3]
            endpoint_pos_diff_m = float(np.linalg.norm(r_fine - r_coarse))
            # The 2^4 - 1 denominator assumes a uniform 2:1 refinement. A
            # clipped final interval still permits comparing the endpoint states.
            if math.isclose(effective_dt, requested_dt_s, rel_tol=1e-14) and math.isclose(
                dt_ratio, 2.0, rel_tol=1e-14
            ):
                endpoint_pos_est_m = float(endpoint_pos_diff_m / 15.0)
                endpoint_pos_diagnostic_ok = bool(math.isfinite(endpoint_pos_est_m) and endpoint_pos_est_m < 1e-2)

            v_fine = np.array([ref_tel["vx"][-1], ref_tel["vy"][-1], ref_tel["vz"][-1]], dtype=float)
            v_coarse = states_arr[-1, 3:6]
            q_fine = normalize(np.array(ref_tel["q_wxyz"][-1], dtype=float))
            q_coarse = normalize(states_arr[-1, 6:10])
            dot_q = min(1.0, max(0.0, abs(float(np.dot(q_fine, q_coarse)))))
            w_fine = np.array(ref_tel["omega_body_rad_s"][-1], dtype=float)
            w_coarse = states_arr[-1, 10:13]
            max_alt_fine = float(ref_res["max_altitude_m"])
            max_alt_coarse = float(np.max(states_arr[:, 2]))
            v_bus_fine = float(ref_tel["v_bus_v"][-1])
            v_bus_coarse = float(voltage_history[-1])

            refinement_diagnostics.update(
                {
                    "endpoint_position_diff_m": endpoint_pos_diff_m,
                    "endpoint_position_richardson_est_m": endpoint_pos_est_m,
                    "endpoint_position_diagnostic_ok": endpoint_pos_diagnostic_ok,
                    "endpoint_velocity_diff_m_s": float(np.linalg.norm(v_fine - v_coarse)),
                    "endpoint_orientation_geodesic_rad": float(2.0 * math.acos(dot_q)),
                    "endpoint_angular_velocity_diff_rad_s": float(np.linalg.norm(w_fine - w_coarse)),
                    "max_altitude_diff_m": abs(max_alt_fine - max_alt_coarse),
                    "final_bus_voltage_diff_v": abs(v_bus_fine - v_bus_coarse),
                }
            )

    temporal_basis = (
        "endpoint_position_and_quantity_refinement_diagnostic"
        if refinement_diagnostics is not None
        else "single_step_rk4_richardson_local_proxy"
    )
    multi_axis = propagate_upstream_qualification(
        upstream_statuses=upstream_statuses,
        unverified_items=unverified,
        iterative_converged=False,
        iterative_applicable=False,  # Explicit RK4 time integration is non-iterative
        discretization_verified=False,
        diagnostics_available=not unverified and num_err_est is not None and math.isfinite(num_err_est) and math.isfinite(max_quat_drift),
        independent_validation_accepted=False,
        limit_exceeded=(abort_kind == "physical_limit"),
        budget_exceeded=(not budget_ok),
        cancelled=(abort_kind == "cancelled"),
        numerical_failure=(abort_kind == "numerical_failure"),
        outside_domain=(wx_summary is not None and any("out" in str(k).lower() for k in wx_summary.keys())),
    )
    multi_axis["temporal_verification_basis"] = temporal_basis
    multi_axis["local_diagnostic_passed"] = local_diagnostic_ok
    multi_axis["local_rk4_step_doubling_error_m"] = num_err_est
    multi_axis["whole_trajectory_temporal_verified"] = False
    multi_axis["whole_trajectory_error_m"] = None
    multi_axis["endpoint_position_richardson_est_m"] = endpoint_pos_est_m
    multi_axis["endpoint_position_diagnostic_ok"] = endpoint_pos_diagnostic_ok
    multi_axis["refinement_diagnostics"] = refinement_diagnostics
    multi_axis["abort_kind"] = abort_kind
    output = {
        "document_version": "1.0",
        "experiment_kind": "authoritative_desktop_simulation_1",
        "project": project.model_dump(mode="json"),
        "project_sha256": sha256(project.canonical_bytes()).hexdigest(),
        "model_environment": provenance,
        "physical_validation_status": "unvalidated",
        "multi_axis_evidence": multi_axis,
        "adverse_weather_summary": wx_summary,
        "component_verdicts": verdicts,
        "unverified_parameters": unverified,
        "execution_fidelity": execution_fidelity,
        "result": {
            "status": status,
            "aborted": abort_reason is not None,
            "abort_reason": abort_reason,
            "final_position_m": states_arr[-1, 0:3].tolist(),
            "max_altitude_m": float(np.max(states_arr[:, 2])),
            "min_bus_voltage_v": float(min(voltage_history)),
            "telemetry": telemetry,
        },
    }
    output["dual_digital_twin"] = compute_dual_digital_twin_metrics(output)
    return output
