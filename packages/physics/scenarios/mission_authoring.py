"""Deterministic mission, control-clock, disturbance, and seed authoring (P0A-022)."""

from __future__ import annotations

from bisect import bisect_right
from collections.abc import Iterator
from hashlib import sha256
import json
import math
from typing import Any, Literal

import numpy as np
from pydantic import AliasChoices, BaseModel, ConfigDict, Field, FiniteFloat

from aeroforge_schemas.project import EngineeringProject


class MissionPhase(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    phase: Literal["takeoff", "climb", "hover", "descent", "landing", "manual_command"]
    duration_s: FiniteFloat = Field(gt=0.0, le=3600.0)
    target_altitude_m: FiniteFloat = Field(ge=0.0, le=500.0)
    manual_throttle_norm: FiniteFloat | None = Field(default=None, ge=0.0, le=1.0)
    manual_pitch_rad: FiniteFloat = Field(default=0.0, ge=-0.78539816339, le=0.78539816339)


class MissionDisturbance(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    start_s: FiniteFloat = Field(ge=0.0)
    duration_s: FiniteFloat = Field(gt=0.0, le=600.0)
    force_world_n: tuple[FiniteFloat, FiniteFloat, FiniteFloat] = (0.0, 0.0, 0.0)


class MissionPlan(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    units: Literal["SI"] = "SI"
    time_base: Literal["simulation_clock_s"] = "simulation_clock_s"
    controller_dt_s: FiniteFloat = Field(default=0.01, gt=0.0005, le=0.1)
    sensor_sample_hz: FiniteFloat = Field(default=100.0, gt=1.0, le=2000.0)
    sensor_latency_s: FiniteFloat = Field(default=0.0, ge=0.0, le=0.5)
    sensor_noise_sigma_m: FiniteFloat = Field(
        default=0.0, ge=0.0, le=2.0,
        validation_alias=AliasChoices("sensor_noise_sigma_m", "sensor_noise_z_std_m"),
    )
    seed: int = Field(default=0, ge=0, le=2**32 - 1)
    phases: list[MissionPhase] = Field(min_length=1, max_length=64)
    disturbances: list[MissionDisturbance] = Field(default_factory=list, max_length=32)


def mission_intervals(
    plan: MissionPlan | None, duration: float, dt: float, budget: int
) -> Iterator[tuple[float, MissionPhase | None]]:
    """Keep the global control grid and split intervals at exact command changes."""
    phases = plan.phases if plan else [None]
    if any(phase and phase.manual_pitch_rad for phase in phases):
        raise ValueError("manual_pitch_rad requires an unsupported attitude controller")
    tick = 1
    elapsed = 0.0
    count = 0
    for phase in phases:
        end = elapsed + phase.duration_s if phase else duration
        if end <= elapsed:
            raise ValueError("Mission phase duration is below clock resolution")
        while elapsed < end:
            grid = tick * dt
            aligned = abs(grid - end) <= 2 * math.ulp(end)
            next_t = end if aligned else min(grid, end)
            if next_t <= elapsed:
                raise ValueError("Mission interval is below clock resolution")
            count += 1
            if count > budget:
                raise ValueError(f"step_budget_exceeded: mission exceeds {budget} steps")
            yield next_t, phase
            if aligned or grid < end:
                tick += 1
            elapsed = next_t


class AltitudeSensor:
    """Hold the latest delivered sample. Bootstrap with the initial condition."""

    def __init__(self, plan: MissionPlan | None, initial_z: float) -> None:
        self.plan = plan
        self.index = -1
        self.sample_times = [0.0]
        self.values = [self.observe([0.0], [initial_z])]

    def observe(self, times: list[float], heights: list[float]) -> float:
        if self.plan is None:
            self.stamp = times[-1]
            return heights[-1]
        plan = self.plan
        available = max(0.0, times[-1] - plan.sensor_latency_s)
        ticks = available * plan.sensor_sample_hz
        index = math.floor(ticks + 4 * math.ulp(times[-1]) * plan.sensor_sample_hz)
        if index == self.index:
            return self.value
        self.index = index
        self.stamp = min(times[-1], index / plan.sensor_sample_hz)
        left = bisect_right(times, self.stamp) - 1
        self.value = heights[left]
        if left + 1 < len(times):
            fraction = (self.stamp - times[left]) / (times[left + 1] - times[left])
            self.value += fraction * (heights[left + 1] - heights[left])
        if plan.sensor_noise_sigma_m:
            # Skipped samples and solver refinements must not shift the noise stream.
            rng = np.random.default_rng([plan.seed, index])
            self.value += float(rng.normal(0.0, plan.sensor_noise_sigma_m))
        return self.value

    def record_command_sample(self, sensed: float) -> None:
        self.sample_times.append(self.stamp)
        self.values.append(sensed)


def force_intervals(
    disturbances: list[MissionDisturbance], start: float, end: float
) -> Iterator[tuple[float, float, np.ndarray]]:
    """Split only the plant integration at force edges, keeping command inputs held."""
    edges = {start, end}
    active = []
    for pulse in disturbances:
        stop = pulse.start_s + pulse.duration_s
        if pulse.start_s < end and stop > start:
            edges.update((max(start, pulse.start_s), min(end, stop)))
            active.append((pulse.start_s, stop, pulse.force_world_n))
    ordered = sorted(edges)
    for left, right in zip(ordered, ordered[1:]):
        force = np.zeros(3)
        for onset, stop, vector in active:
            if onset <= left < stop:
                force += vector
        yield left, right, force


def author_mission(project: EngineeringProject, mission_spec: dict[str, Any]) -> EngineeringProject:
    """Attach a validated mission plan, clocks, and seed to an EngineeringProject."""
    plan = MissionPlan.model_validate(mission_spec)
    params = dict(project.experiment.parameters)
    params["mission"] = plan.model_dump(mode="json")
    updated_exp = project.experiment.model_copy(
        update={"parameters": params, "seed": plan.seed}
    )
    return project.model_copy(update={"experiment": updated_exp})


def run_authored_mission(
    project: EngineeringProject,
    *,
    mass_kg: float = 1.5,
    render_fps_hint: float = 60.0,
) -> dict[str, Any]:
    """Execute an authored mission on a fixed simulation clock independent of render cadence."""
    if "mission" not in project.experiment.parameters:
        raise ValueError("project.experiment.parameters['mission'] is missing")
    if not math.isfinite(mass_kg) or mass_kg <= 0.0:
        raise ValueError("mass_kg must be finite and > 0")
    if not math.isfinite(render_fps_hint) or render_fps_hint <= 0.0:
        raise ValueError("render_fps_hint must be finite and > 0")

    plan = MissionPlan.model_validate(project.experiment.parameters["mission"])
    dt = float(plan.controller_dt_s)
    if any(d.force_world_n[:2] != (0.0, 0.0) for d in plan.disturbances):
        raise ValueError("The vertical mission model cannot apply lateral forces. Use simulate.")

    # Build piecewise target altitude + phase trace on exact simulation clock
    t_list: list[float] = [0.0]
    z_list: list[float] = [0.0]
    vz_list: list[float] = [0.0]
    sensor = AltitudeSensor(plan, 0.0)
    phase_list: list[str] = [plan.phases[0].phase]
    cmd_thrust_list: list[float] = [mass_kg * 9.80665]

    z = 0.0
    vz = 0.0
    t = 0.0
    kp, kd = 6.0, 4.0

    previous = None
    for next_t, ph in mission_intervals(plan, sum(p.duration_s for p in plan.phases), dt, 200_000):
        assert ph is not None
        if ph is not previous:
            phase_start, z_start = t, z
            previous = ph
        frac = (next_t - phase_start) / ph.duration_s
        z_ref = z_start + (ph.target_altitude_m - z_start) * frac
        z_sensed = sensor.observe(t_list, z_list)
        if ph.manual_throttle_norm is not None:
            thrust_n = ph.manual_throttle_norm * 2.0 * mass_kg * 9.80665
        else:
            accel_cmd = kp * (z_ref - z_sensed) - kd * vz
            thrust_n = max(0.0, mass_kg * (9.80665 + accel_cmd))

        for start, stop, force in force_intervals(plan.disturbances, t, next_t):
            h = stop - start
            az = (thrust_n + float(force[2])) / mass_kg - 9.80665
            vz += az * h
            z = max(0.0, z + vz * h)
            if z == 0.0 and vz < 0.0:
                vz = 0.0

        t = next_t
        t_list.append(t)
        z_list.append(z)
        vz_list.append(vz)
        sensor.record_command_sample(z_sensed)
        phase_list.append(ph.phase)
        cmd_thrust_list.append(thrust_n)

    telemetry = {
        "time_base": plan.time_base,
        "seed": plan.seed,
        "controller_dt_s": dt,
        "t": t_list,
        "z_m": z_list,
        "vz_m_s": vz_list,
        "z_sensed_m": sensor.values,
        "sensor_sample_time_s": sensor.sample_times,
        "thrust_n": cmd_thrust_list,
        "phase": phase_list,
    }
    digest = sha256(
        json.dumps(telemetry, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")
    ).hexdigest()
    return {
        "status": "completed",
        "mission_sha256": digest,
        "seed": plan.seed,
        "controller_dt_s": dt,
        "telemetry": telemetry,
        "render_cadence_independent": True,
        "physical_validation_status": "unvalidated",
    }
