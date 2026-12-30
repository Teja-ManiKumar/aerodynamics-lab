"""Full 6-DoF JSBSim-style stability & control derivative fixed-wing aircraft FDM."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Any

import numpy as np

from geometry.fixed_wing_cad import ParametricWingSpec, compute_wing_geometry_properties
from physics.aerodynamics.airfoil_polars import generate_airfoil_polar
from physics.constants import STANDARD_GRAVITY
from physics.dynamics.quaternion import conjugate, normalize, rotate
from physics.dynamics.rigid_body import RigidBody, make_state, unpack_state
from physics.environment.isa_atmosphere import AtmosphereState, isa_atmosphere_1976
from physics.integration.rk4 import rk4_step


@dataclass(frozen=True)
class FixedWingAeroDerivatives:
    """6-DoF nondimensional stability & control derivatives (body/wind axes)."""

    wing_area_m2: float
    wingspan_m: float
    mean_chord_m: float
    cl0: float = 0.28
    cl_alpha: float = 4.9
    cl_q: float = 3.8
    cl_de: float = 0.42
    cd0: float = 0.025
    k_induced: float = 0.048
    cy_beta: float = -0.35
    cy_dr: float = 0.14
    cm0: float = 0.02
    cm_alpha: float = -0.65  # statically pitch-stable (< 0)
    cm_q: float = -12.0
    cm_de: float = -1.10
    cl_beta: float = -0.08  # dihedral roll stability (< 0)
    cl_p: float = -0.45
    cl_r: float = 0.12
    cl_da: float = 0.22
    cn_beta: float = 0.10   # directional weathercock stability (> 0)
    cn_p: float = -0.05
    cn_r: float = -0.14
    cn_dr: float = -0.09
    alpha_stall_deg: float = 15.0


def compute_fixed_wing_wrench_body(
    aero: FixedWingAeroDerivatives,
    *,
    vel_body_m_s: np.ndarray,
    omega_body_rad_s: np.ndarray,
    rho_kg_m3: float,
    controls: dict[str, float],
) -> tuple[np.ndarray, np.ndarray, dict[str, float]]:
    """Evaluate 6-DoF aerodynamic forces & moments from Z-up body (v, omega) using standard FRD stability axes."""
    # Map AeroForge Z-up (+x fwd, +y left, +z up) -> standard aerospace FRD (+x fwd, +y right, +z down)
    u = float(vel_body_m_s[0])
    v_frd = -float(vel_body_m_s[1])
    w_frd = -float(vel_body_m_s[2])
    p = float(omega_body_rad_s[0])
    q_frd = -float(omega_body_rad_s[1])
    r_frd = -float(omega_body_rad_s[2])

    airspeed = math.sqrt(u * u + v_frd * v_frd + w_frd * w_frd)
    if not math.isfinite(airspeed) or not math.isfinite(rho_kg_m3) or rho_kg_m3 <= 0.0:
        raise ValueError("Airspeed and positive air density must be finite")
    if airspeed < 2.0:
        raise ValueError("Airspeed < 2.0 m/s below fixed-wing aerodynamic model support")
    if u <= 0.0:
        raise ValueError(f"Reversed or zero axial flow u={u:.3f} m/s outside fixed-wing derivative support")
    alpha = math.atan2(w_frd, u)
    beta = math.asin(max(-1.0, min(1.0, v_frd / airspeed)))
    if abs(math.degrees(alpha)) > aero.alpha_stall_deg:
        raise ValueError(f"Post-stall AoA |alpha|={abs(math.degrees(alpha)):.2f} deg > {aero.alpha_stall_deg} deg")

    de = float(controls.get("elevator_rad", 0.0))
    da = float(controls.get("aileron_rad", 0.0))
    dr = float(controls.get("rudder_rad", 0.0))
    thrust_n = max(0.0, float(controls.get("thrust_n", 0.0)))

    qbar = 0.5 * rho_kg_m3 * airspeed * airspeed
    b = aero.wingspan_m
    c = aero.mean_chord_m
    s = aero.wing_area_m2
    inv_2v = 1.0 / (2.0 * airspeed)

    cl = aero.cl0 + aero.cl_alpha * alpha + aero.cl_q * (q_frd * c * inv_2v) + aero.cl_de * de
    cd = aero.cd0 + aero.k_induced * cl * cl
    cy = aero.cy_beta * beta + aero.cy_dr * dr

    c_roll = aero.cl_beta * beta + aero.cl_p * (p * b * inv_2v) + aero.cl_r * (r_frd * b * inv_2v) + aero.cl_da * da
    c_pitch = aero.cm0 + aero.cm_alpha * alpha + aero.cm_q * (q_frd * c * inv_2v) + aero.cm_de * de
    c_yaw = aero.cn_beta * beta + aero.cn_p * (p * b * inv_2v) + aero.cn_r * (r_frd * b * inv_2v) + aero.cn_dr * dr

    # Wind -> FRD body forces (+L is up = -z_frd), then map back to AeroForge Z-up body (+x fwd, +y left, +z up)
    ca, sa = math.cos(alpha), math.sin(alpha)
    lift = qbar * s * cl
    drag = qbar * s * cd
    side_frd = qbar * s * cy

    fx = thrust_n - drag * ca + lift * sa
    fz_frd = -drag * sa - lift * ca
    mx_frd = qbar * s * b * c_roll
    my_frd = qbar * s * c * c_pitch
    mz_frd = qbar * s * b * c_yaw

    forces = np.array([fx, -side_frd, -fz_frd], dtype=float)
    moments = np.array([mx_frd, -my_frd, -mz_frd], dtype=float)
    return forces, moments, {"airspeed_m_s": airspeed, "alpha_deg": math.degrees(alpha), "beta_deg": math.degrees(beta), "cl": cl, "cd": cd}


def simulate_6dof_fixed_wing(
    *,
    mass_kg: float = 2.4,
    inertia_diag_kg_m2: tuple[float, float, float] | None = None,
    inertia_tensor_kg_m2: np.ndarray | list[list[float]] | None = None,
    aero: FixedWingAeroDerivatives | None = None,
    initial_airspeed_m_s: float = 18.0,
    initial_altitude_m: float = 40.0,
    aileron_rad: float = 0.0,
    elevator_rad: float = -0.02,
    rudder_rad: float = 0.0,
    thrust_n: float = 3.2,
    duration_s: float = 1.5,
    dt_s: float = 0.01,
    wind_world_m_s: tuple[float, float, float] = (0.0, 0.0, 0.0),
    turbulence_pct: float = 0.0,
    site_altitude_asl_m: float = 0.0,
    temperature_offset_k: float = 0.0,
) -> dict[str, Any]:
    """Integrate full 13-state 6-DoF rigid-body fixed-wing dynamics using RK4 and ISA atmosphere."""
    if inertia_diag_kg_m2 is not None:
        if len(inertia_diag_kg_m2) != 3 or not all(math.isfinite(x) and x > 0 for x in inertia_diag_kg_m2):
            raise ValueError("Expected three positive finite moments of inertia")
    if inertia_tensor_kg_m2 is None:
        moments = (0.08, 0.11, 0.17) if inertia_diag_kg_m2 is None else inertia_diag_kg_m2
        inertia = np.diag(moments)
    else:
        inertia = np.asarray(inertia_tensor_kg_m2, dtype=float)
        if inertia.shape != (3, 3) or not np.all(np.isfinite(inertia)):
            raise ValueError("Expected a finite 3x3 body-frame inertia tensor")
        if not np.allclose(inertia, inertia.T, rtol=0.0, atol=1e-12):
            raise ValueError("Inertia tensor must be symmetric")
        if inertia_diag_kg_m2 is not None and not np.array_equal(np.diag(inertia), inertia_diag_kg_m2):
            raise ValueError("Inertia diagonal and full tensor disagree")
        moments = np.linalg.eigvalsh(inertia)
        if moments[0] + moments[1] < moments[2] - 1e-9 * max(moments[2], 1.0):
            raise ValueError("Inertia tensor violates the principal moment triangle inequality")
    if not all(math.isfinite(x) for x in (
        initial_airspeed_m_s, initial_altitude_m, aileron_rad, rudder_rad, elevator_rad, thrust_n
    )):
        raise ValueError("Nonfinite fixed-wing initial state or control")
    requested_wind = np.asarray(wind_world_m_s, dtype=float)
    if requested_wind.shape != (3,) or not np.all(np.isfinite(requested_wind)):
        raise ValueError("Fixed-wing world-frame wind must be a finite three-vector")
    if not math.isfinite(turbulence_pct) or not 0.0 <= turbulence_pct <= 100.0:
        raise ValueError("Fixed-wing turbulence percentage must be between 0 and 100")
    # Match the desktop's steady wind screening multiplier. No stochastic
    # turbulence time history is available in this derivative model.
    wind = requested_wind * (1.0 + 0.5 * min(turbulence_pct / 100.0, 0.6))
    if not np.all(np.isfinite(wind)):
        raise ValueError("Fixed-wing effective wind must be finite")
    # The flight state is local Z-up above the site datum. ISA uses geopotential MSL.
    isa_atmosphere_1976(site_altitude_asl_m, temperature_offset_k=temperature_offset_k)
    initial_atmosphere = isa_atmosphere_1976(site_altitude_asl_m + initial_altitude_m,
                                             temperature_offset_k=temperature_offset_k)
    aero = aero or FixedWingAeroDerivatives(wing_area_m2=0.40, wingspan_m=1.8, mean_chord_m=0.22)
    body = RigidBody(mass_kg=mass_kg, inertia_about_cog=inertia)
    state = make_state(
        r_world=np.array([0.0, 0.0, initial_altitude_m], dtype=float),
        v_world=np.array([initial_airspeed_m_s, 0.0, 0.0], dtype=float) + wind,
        q_bw=np.array([1.0, 0.0, 0.0, 0.0], dtype=float),
        omega_body=np.zeros(3, dtype=float),
    )
    controls = {"elevator_rad": elevator_rad, "aileron_rad": aileron_rad, "rudder_rad": rudder_rad, "thrust_n": thrust_n}
    # Share the fixed-wing desktop RK4 step budget. Check it before
    # allocating history, including finite inputs whose ratio overflows.
    if not (math.isfinite(dt_s) and dt_s > 0 and math.isfinite(duration_s) and duration_s > 0):
        raise ValueError("Invalid fixed-wing clock")
    if duration_s / dt_s > 50_000:
        raise ValueError("Fixed-wing clock exceeds 50000 steps")
    steps = max(1, math.ceil(duration_s / dt_s))
    states = [state.copy()]
    times = [0.0]

    for idx in range(steps):
        atm = isa_atmosphere_1976(site_altitude_asl_m + float(state[2]),
                                  temperature_offset_k=temperature_offset_k)

        def _rhs(_t: float, x: np.ndarray) -> np.ndarray:
            _, v_w, q, om = unpack_state(x)
            v_b = rotate(conjugate(q), v_w - wind)
            f_b, t_b, _ = compute_fixed_wing_wrench_body(aero, vel_body_m_s=v_b, omega_body_rad_s=om, rho_kg_m3=atm.density_kg_m3, controls=controls)
            return body.derivs(x, f_b, t_b, gravity=True)

        end = duration_s if idx + 1 == steps else min(duration_s, (idx + 1) * dt_s)
        if end <= times[-1]:
            break
        state = rk4_step(_rhs, times[-1], state, end - times[-1])
        state[6:10] = normalize(state[6:10])
        times.append(end)
        states.append(state.copy())

    arr = np.vstack(states)
    return {
        "schema_version": "1.0",
        "model": "6dof_jsbsim_stability_derivatives",
        "aircraft_family": "fixed_wing",
        "effective_config": {
            "mass_kg": mass_kg,
            "inertia_diag_kg_m2": np.diag(inertia).tolist(),
            **({"inertia_tensor_kg_m2": inertia.tolist()} if inertia_tensor_kg_m2 is not None else {}),
            "aero": asdict(aero),
            "controls": controls,
            "initial_airspeed_m_s": initial_airspeed_m_s,
            "initial_altitude_m": initial_altitude_m,
            "site_altitude_asl_m": site_altitude_asl_m,
            "atmosphere_altitude_reference": initial_atmosphere.altitude_reference,
            "temperature_offset_k": temperature_offset_k,
            "initial_air_density_kg_m3": initial_atmosphere.density_kg_m3,
            "initial_air_temperature_k": initial_atmosphere.temperature_k,
            "initial_air_pressure_pa": initial_atmosphere.pressure_pa,
            "initial_air_dynamic_viscosity_pa_s": initial_atmosphere.dynamic_viscosity_pa_s,
            "requested_wind_world_m_s": requested_wind.tolist(),
            "wind_world_m_s": wind.tolist(),
            "turbulence_pct": turbulence_pct,
            "wind_model": "STEADY_TURBULENCE_SCALED_SCREENING",
            "duration_s": duration_s,
            "dt_s": dt_s,
            "atmosphere": "isa_atmosphere_1976",
            "gravity_m_s2": STANDARD_GRAVITY,
        },
        "status": "completed",
        "final_position_m": arr[-1, 0:3].tolist(),
        "final_quaternion_wxyz": arr[-1, 6:10].tolist(),
        "final_velocity_m_s": arr[-1, 3:6].tolist(),
        "times_s": times,
        "telemetry": {
            "t": times,
            "x": arr[:, 0].tolist(),
            "y": arr[:, 1].tolist(),
            "z": arr[:, 2].tolist(),
            "q_wxyz": arr[:, 6:10].tolist(),
            "omega_body_rad_s": arr[:, 10:13].tolist(),
            "vx": arr[:, 3].tolist(),
            "vy": arr[:, 4].tolist(),
            "vz": arr[:, 5].tolist(),
            "channel_provenance": "calculated",
        },
        "physical_validation_status": "UNVALIDATED",
    }


def build_derivatives_from_wing(
    wing: ParametricWingSpec,
    *,
    airspeed_ref_m_s: float = 18.0,
    reference_atmosphere: AtmosphereState | None = None,
) -> FixedWingAeroDerivatives:
    """Couple CAD ParametricWingSpec + viscous airfoil polar directly into 6-DoF stability derivatives."""
    props = compute_wing_geometry_properties(wing)
    ar = props["aspect_ratio"]
    mac = props["mean_aerodynamic_chord_m"]
    density = reference_atmosphere.density_kg_m3 if reference_atmosphere is not None else 1.225
    viscosity = reference_atmosphere.dynamic_viscosity_pa_s if reference_atmosphere is not None else 1.789e-5
    polar = generate_airfoil_polar(wing.airfoil_code, reynolds=max(3.0e4, density * airspeed_ref_m_s * mac / viscosity))
    # Finite-wing Helmholtz/Prandtl lift-slope reduction 2*pi * AR / (AR + 2)
    cl_alpha_3d = 2.0 * math.pi * ar / (ar + 2.0)
    cl0_row = min(polar["rows"], key=lambda r: abs(r["alpha_deg"]))
    return FixedWingAeroDerivatives(
        wing_area_m2=props["planform_area_m2"],
        wingspan_m=props["wingspan_m"],
        mean_chord_m=mac,
        cl0=float(cl0_row["cl"]),
        cl_alpha=cl_alpha_3d,
        cd0=float(polar["cd_min"]) + 0.012,
        k_induced=1.0 / (math.pi * ar * wing.oswald_e),
        cl_beta=-0.04 - 0.015 * abs(wing.dihedral_deg),
    )
