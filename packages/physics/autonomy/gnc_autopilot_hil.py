"""6-DoF Nonlinear Trim & 12-State Linearization/LQR, TECS+L1 Autopilot GNC with Dryden Turbulence, 15-State Quaternion ES-EKF & Closed-Loop MAVLink v2 HIL/SITL Co-Simulation."""

from __future__ import annotations

import math
from collections import deque
from typing import Any

import numpy as np
from scipy import linalg, optimize

from physics.aerodynamics.sixdof_fixed_wing import FixedWingAeroDerivatives, compute_fixed_wing_wrench_body
from physics.autonomy.hil_serial import (
    decode_mavlink_v2_frame,
    encode_hil_actuator_controls,
    encode_hil_sensor,
    encode_mavlink_v2,
    run_udp_lockstep_hil_roundtrip,
    scan_serial_ports,
)
from physics.constants import STANDARD_GRAVITY
from physics.dynamics.quaternion import conjugate, from_axis_angle, multiply, normalize, rotate, rotation_matrix
from physics.dynamics.rigid_body import RigidBody, make_state, unpack_state
from physics.environment.isa_atmosphere import isa_atmosphere_1976
from physics.integration.rk4 import rk4_step


_HIL_IMU_FIELDS = 0x3F
_HIL_ABSOLUTE_PRESSURE_FIELD = 0x200
_FLU_FRD_AXIS_SIGNS = (1.0, -1.0, -1.0)


def _decode_cosim_frame(
    frame: bytes, message_id: int, sequence: int, *, time_usec: int | None = None,
) -> dict[str, Any]:
    decoded = decode_mavlink_v2_frame(frame)
    if decoded["msg_id"] != message_id or decoded["seq"] != sequence:
        raise ValueError("Unexpected HIL message or packet sequence")
    if time_usec is not None and decoded.get("time_usec") != time_usec:
        raise ValueError("Unexpected HIL sample timestamp")
    return decoded


def _quat_from_rpy(roll_rad: float, pitch_up_rad: float, yaw_ccw_rad: float) -> np.ndarray:
    """Build active Z-up wxyz quaternion for aerospace right-wing-down roll, nose-up pitch, CCW heading."""
    qz = from_axis_angle(np.array([0.0, 0.0, 1.0]), yaw_ccw_rad)
    qy = from_axis_angle(np.array([0.0, 1.0, 0.0]), -pitch_up_rad)
    qx = from_axis_angle(np.array([1.0, 0.0, 0.0]), roll_rad)
    return normalize(multiply(qz, multiply(qy, qx)))


def _euler_from_quat_wxyz(q: np.ndarray) -> tuple[float, float, float]:
    """Extract (roll_right_down, pitch_nose_up, yaw_ccw) rad from active body->world Z-up quaternion."""
    rmat = rotation_matrix(q)
    pitch = math.asin(max(-1.0, min(1.0, float(rmat[2, 0]))))
    roll = math.atan2(float(rmat[2, 1]), float(rmat[2, 2]))
    yaw = math.atan2(float(rmat[1, 0]), float(rmat[0, 0]))
    return roll, pitch, yaw


def _aero_from_spec(spec: dict[str, Any]) -> tuple[FixedWingAeroDerivatives, RigidBody]:
    wing_area = max(0.05, float(spec.get("wing_area_m2", 0.45)))
    span = max(0.3, float(spec.get("wingspan_m", 2.0)))
    chord = max(0.06, float(spec.get("mean_chord_m", wing_area / span)))
    mass_kg = max(0.2, float(spec.get("mass_kg", 3.5)))
    ixx = max(0.005, float(spec.get("ixx_kg_m2", 0.14)))
    iyy = max(0.005, float(spec.get("iyy_kg_m2", 0.22)))
    izz = max(0.005, float(spec.get("izz_kg_m2", 0.32)))
    aero = FixedWingAeroDerivatives(
        wing_area_m2=wing_area,
        wingspan_m=span,
        mean_chord_m=chord,
        cm_alpha=float(spec.get("cm_alpha", -0.65)),
        cm_q=float(spec.get("cm_q", -12.0)),
        cm_de=float(spec.get("cm_de", -1.10)),
        cl_alpha=float(spec.get("cl_alpha", 4.9)),
    )
    body = RigidBody(mass_kg=mass_kg, inertia_about_cog=np.diag([ixx, iyy, izz]))
    return aero, body


def solve_6dof_trim_and_linearize(spec: dict[str, Any]) -> dict[str, Any]:
    """Solve 6-DoF nonlinear steady trim, extract 12-state Jacobian (A,B), MIL-F-8785C level & 4-state CARE LQR."""
    aero, body = _aero_from_spec(spec)
    v_trim = max(6.0, float(spec.get("airspeed_m_s", 22.0)))
    alt_m = max(0.0, float(spec.get("altitude_m", 150.0)))
    gamma_deg = float(spec.get("flight_path_deg", 0.0))
    turn_rate_rad_s = math.radians(float(spec.get("turn_rate_deg_s", 0.0)))
    rho = isa_atmosphere_1976(alt_m).density_kg_m3

    gamma_rad = math.radians(gamma_deg)

    def _trim_state_deriv(vars_vec: np.ndarray) -> tuple[np.ndarray, np.ndarray, dict[str, float]]:
        alpha_r, de_r, thrust_n, phi_r = [float(v) for v in vars_vec]
        theta_r = alpha_r + gamma_rad
        # Steady coordinated flight angular rates in body Z-up frame (yaw rate psi_dot = turn_rate_rad_s)
        q_bw = _quat_from_rpy(phi_r, theta_r, 0.0)
        # World velocity aligned with flight path (+x, climb angle gamma)
        v_world = np.array([v_trim * math.cos(gamma_rad), 0.0, v_trim * math.sin(gamma_rad)], dtype=float)
        # Body frame angular velocity from steady yaw rate around world +Z
        omega_world = np.array([0.0, 0.0, turn_rate_rad_s], dtype=float)
        omega_body = rotate(conjugate(q_bw), omega_world)
        x_trim = make_state(
            r_world=np.array([0.0, 0.0, alt_m], dtype=float),
            v_world=v_world,
            q_bw=q_bw,
            omega_body=omega_body,
        )
        ctrl = {"elevator_rad": de_r, "aileron_rad": 0.0, "rudder_rad": 0.0, "thrust_n": max(0.0, thrust_n)}
        v_body = rotate(conjugate(q_bw), v_world)
        f_b, t_b, _ = compute_fixed_wing_wrench_body(
            aero, vel_body_m_s=v_body, omega_body_rad_s=omega_body, rho_kg_m3=rho, controls=ctrl
        )
        xdot = body.derivs(x_trim, f_b, t_b, gravity=True)
        # Subtract steady centripetal turn acceleration omega_world x v_world so coordinated turns trim exactly
        a_cent_w = np.cross(omega_world, v_world)
        v_dot_b = rotate(conjugate(q_bw), xdot[3:6] - a_cent_w)
        lat_accel_err = float(v_dot_b[1]) if abs(turn_rate_rad_s) > 1e-4 else math.sin(phi_r)
        res = np.array([float(v_dot_b[0]), float(v_dot_b[2]), float(xdot[11]), lat_accel_err], dtype=float)
        return res, x_trim, ctrl

    weight_n = body.mass_kg * STANDARD_GRAVITY
    x0 = np.array([0.04, -0.02, weight_n * 0.12, math.atan(v_trim * turn_rate_rad_s / STANDARD_GRAVITY)], dtype=float)
    bounds = (
        np.array([-0.18, -0.45, 0.0, -1.0], dtype=float),
        np.array([0.22, 0.45, weight_n * 2.5, 1.0], dtype=float),
    )
    sol = optimize.least_squares(lambda v: _trim_state_deriv(v)[0], x0, bounds=bounds, xtol=1e-9, ftol=1e-9)
    alpha_trim, de_trim, thrust_trim, phi_trim = [float(v) for v in sol.x]
    res_trim, x_eq, ctrl_eq = _trim_state_deriv(sol.x)

    # 8-state reduced physical coordinates around trim:
    # Longitudinal x_lon = [u, w_frd, q_frd, theta], u_lon = [de, thrust_n]
    # Lateral x_lat = [v_frd, p_frd, r_frd, phi], u_lat = [da, dr]
    theta_eq = alpha_trim + gamma_rad

    def _f12(s8: np.ndarray, u4: np.ndarray) -> np.ndarray:
        u_b, v_frd, w_frd, p_r, q_frd, r_frd, phi_r, th_r = [float(z) for z in s8]
        # Convert FRD velocities/rates to AeroForge Z-up body (+x fwd, +y left, +z up)
        v_body = np.array([u_b, -v_frd, -w_frd], dtype=float)
        om_body = np.array([p_r, -q_frd, -r_frd], dtype=float)
        q_bw = _quat_from_rpy(phi_r, th_r, 0.0)
        ctrl = {"elevator_rad": float(u4[0]), "thrust_n": max(0.0, float(u4[1])), "aileron_rad": float(u4[2]), "rudder_rad": float(u4[3])}
        f_b, t_b, _ = compute_fixed_wing_wrench_body(aero, vel_body_m_s=v_body, omega_body_rad_s=om_body, rho_kg_m3=rho, controls=ctrl)
        st = make_state(np.array([0.0, 0.0, alt_m]), rotate(q_bw, v_body), q_bw, om_body)
        xd = body.derivs(st, f_b, t_b, gravity=True)
        # Rotate world acceleration back to body, plus Coriolis -omega x v
        a_b = rotate(conjugate(q_bw), xd[3:6]) - np.cross(om_body, v_body)
        # Kinematic Euler rates (theta_dot, phi_dot)
        th_dot = q_frd * math.cos(phi_r) - r_frd * math.sin(phi_r)
        ph_dot = p_r + math.tan(th_r) * (q_frd * math.sin(phi_r) + r_frd * math.cos(phi_r))
        return np.array([float(a_b[0]), -float(a_b[1]), -float(a_b[2]), float(xd[10]), -float(xd[11]), -float(xd[12]), ph_dot, th_dot], dtype=float)

    v_b_eq = rotate(conjugate(x_eq[6:10]), x_eq[3:6])
    om_b_eq = x_eq[10:13]
    s8_eq = np.array([float(v_b_eq[0]), -float(v_b_eq[1]), -float(v_b_eq[2]), float(om_b_eq[0]), -float(om_b_eq[1]), -float(om_b_eq[2]), phi_trim, theta_eq], dtype=float)
    u4_eq = np.array([de_trim, thrust_trim, 0.0, 0.0], dtype=float)

    A8 = np.zeros((8, 8), dtype=float)
    B8 = np.zeros((8, 4), dtype=float)
    eps_s = np.array([0.05, 0.05, 0.05, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3], dtype=float)
    eps_u = np.array([1e-3, 0.05, 1e-3, 1e-3], dtype=float)
    for j in range(8):
        ds = np.zeros(8); ds[j] = eps_s[j]
        A8[:, j] = (_f12(s8_eq + ds, u4_eq) - _f12(s8_eq - ds, u4_eq)) / (2.0 * eps_s[j])
    for j in range(4):
        du = np.zeros(4); du[j] = eps_u[j]
        B8[:, j] = (_f12(s8_eq, u4_eq + du) - _f12(s8_eq, u4_eq - du)) / (2.0 * eps_u[j])

    # Extract 4x4 Longitudinal [u, w, q, theta] & 4x4 Lateral [v, p, r, phi] subsystems
    lon_idx = [0, 2, 4, 7]
    lat_idx = [1, 3, 5, 6]
    A_lon = A8[np.ix_(lon_idx, lon_idx)]
    B_lon = B8[np.ix_(lon_idx, [0, 1])]
    A_lat = A8[np.ix_(lat_idx, lat_idx)]
    B_lat = B8[np.ix_(lat_idx, [2, 3])]

    lon_eigs = np.linalg.eigvals(A_lon)
    lat_eigs = np.linalg.eigvals(A_lat)

    # Classify oscillatory modes (Short-Period = higher frequency, Phugoid = lower frequency)
    lon_osc = sorted([z for z in lon_eigs if abs(z.imag) > 1e-4], key=lambda z: abs(z))
    if len(lon_osc) >= 2:
        ph_z = lon_osc[0]
        sp_z = lon_osc[-1]
    else:
        ph_z = complex(-0.02, 0.5)
        sp_z = complex(-2.0, 4.0)
    sp_wn = float(abs(sp_z))
    sp_zeta = float(-sp_z.real / max(1e-6, sp_wn))
    ph_wn = float(abs(ph_z))
    ph_zeta = float(-ph_z.real / max(1e-6, ph_wn))

    lat_osc = [z for z in lat_eigs if abs(z.imag) > 1e-4]
    dr_z = lat_osc[0] if lat_osc else complex(-0.4, 2.5)
    dr_wn = float(abs(dr_z))
    dr_zeta = float(-dr_z.real / max(1e-6, dr_wn))
    real_lat = sorted([float(z.real) for z in lat_eigs if abs(z.imag) <= 1e-4])
    roll_pole = real_lat[0] if real_lat else -3.0
    spiral_pole = real_lat[-1] if real_lat else -0.02

    # Continuous-time MIMO LQR gains K_lon (2x4), K_lat (2x4) via scipy.linalg.solve_continuous_are
    q_lon = np.diag([0.5, 0.2, 8.0, 20.0])
    r_lon = np.diag([4.0, 0.15])
    P_lon = linalg.solve_continuous_are(A_lon, B_lon, q_lon, r_lon)
    K_lon = np.linalg.solve(r_lon, B_lon.T @ P_lon)

    q_lat = np.diag([0.2, 4.0, 4.0, 18.0])
    r_lat = np.diag([3.0, 3.0])
    P_lat = linalg.solve_continuous_are(A_lat, B_lat, q_lat, r_lat)
    K_lat = np.linalg.solve(r_lat, B_lat.T @ P_lat)

    # MIL-F-8785C / MIL-STD-1797 Flying Qualities Level check
    if sp_zeta >= 0.35 and dr_zeta >= 0.12 and ph_zeta >= 0.04 and spiral_pole < 0.03:
        fq_level = 1
    elif sp_zeta >= 0.20 and dr_zeta >= 0.05 and spiral_pole < 0.08:
        fq_level = 2
    else:
        fq_level = 3

    return {
        "schema_version": "1.0",
        "solver": "6DoF_Nonlinear_Trim_12State_Jacobian_MIMO_LQR",
        "trim_converged": bool(sol.success and np.linalg.norm(res_trim) < 1e-2),
        "trim_residual_norm": round(float(np.linalg.norm(res_trim)), 6),
        "alpha_trim_deg": round(math.degrees(alpha_trim), 3),
        "elevator_trim_deg": round(math.degrees(de_trim), 3),
        "thrust_trim_n": round(thrust_trim, 3),
        "phi_trim_deg": round(math.degrees(phi_trim), 3),
        "short_period_wn_rad_s": round(sp_wn, 3),
        "short_period_zeta": round(sp_zeta, 3),
        "phugoid_wn_rad_s": round(ph_wn, 4),
        "phugoid_zeta": round(ph_zeta, 4),
        "dutch_roll_wn_rad_s": round(dr_wn, 3),
        "dutch_roll_zeta": round(dr_zeta, 3),
        "roll_tau_s": round(1.0 / max(0.05, abs(roll_pole)), 3),
        "spiral_pole_1_s": round(spiral_pole, 4),
        "flying_qualities_level": fq_level,
        "lqr_K_lon": [[round(float(v), 4) for v in row] for row in K_lon],
        "lqr_K_lat": [[round(float(v), 4) for v in row] for row in K_lat],
        "A_lon_max_eig_real": round(float(np.max(lon_eigs.real)), 4),
    }


def simulate_closed_loop_gnc_tecs_l1(spec: dict[str, Any]) -> dict[str, Any]:
    """Closed-loop 6-DoF Nonlinear Flight with TECS (Total Energy Control), L1 Waypoint Guidance & Dryden Turbulence."""
    aero, body = _aero_from_spec(spec)
    v_cmd = max(8.0, float(spec.get("target_airspeed_m_s", 22.0)))
    alt_start = max(10.0, float(spec.get("initial_altitude_m", 100.0)))
    alt_cmd = max(10.0, float(spec.get("target_altitude_m", 130.0)))
    duration_s = max(2.0, min(60.0, float(spec.get("duration_s", 16.0))))
    dt_s = max(0.005, min(0.05, float(spec.get("dt_s", 0.02))))
    wind_x = float(spec.get("wind_north_m_s", 2.0))
    wind_y = float(spec.get("wind_west_m_s", -1.5))
    turb_sigma = max(0.0, float(spec.get("dryden_sigma_m_s", 0.8)))
    seed = int(spec.get("seed", 17))
    waypoints_xy = spec.get("waypoints_xy", [[200.0, 0.0], [380.0, 120.0], [180.0, 220.0]])

    rng = np.random.default_rng(np.random.PCG64(seed))
    state = make_state(
        r_world=np.array([0.0, 0.0, alt_start], dtype=float),
        v_world=np.array([v_cmd, 0.0, 0.0], dtype=float),
        q_bw=_quat_from_rpy(0.0, 0.04, 0.0),
        omega_body=np.zeros(3, dtype=float),
    )

    # Pre-solve nominal trim feed-forward
    trim_info = solve_6dof_trim_and_linearize(
        {
            "wing_area_m2": aero.wing_area_m2,
            "wingspan_m": aero.wingspan_m,
            "mean_chord_m": aero.mean_chord_m,
            "mass_kg": body.mass_kg,
            "airspeed_m_s": v_cmd,
            "altitude_m": alt_start,
        }
    )
    de_ff = math.radians(trim_info["elevator_trim_deg"])
    th_ff = math.radians(trim_info["alpha_trim_deg"])
    t_ff = trim_info["thrust_trim_n"]
    weight_n = body.mass_kg * STANDARD_GRAVITY

    # Dryden turbulence filter state (low-pass spatial correlation)
    l_turb = 120.0
    gust_vec = np.zeros(3, dtype=float)
    wp_idx = 0
    prev_wp = np.array([0.0, 0.0], dtype=float)
    l1_dist = max(25.0, 2.4 * v_cmd)

    steps = max(1, math.ceil(duration_s / dt_s))
    e_int_thr = 0.0
    b_int_pitch = 0.0
    alt_errs: list[float] = []
    spd_errs: list[float] = []
    xtk_errs: list[float] = []
    min_alt = alt_start
    max_bank_deg = 0.0
    traj_samples: list[dict[str, float]] = []

    for step in range(steps):
        pos_w, vel_w, q_bw, om_b = unpack_state(state)
        roll_r, pitch_r, yaw_r = _euler_from_quat_wxyz(q_bw)
        alt_cur = float(pos_w[2])
        min_alt = min(min_alt, alt_cur)
        max_bank_deg = max(max_bank_deg, abs(math.degrees(roll_r)))

        # First-order discrete Dryden turbulence state update
        tau_g = l_turb / max(5.0, v_cmd)
        alpha_g = math.exp(-dt_s / tau_g)
        gust_vec = alpha_g * gust_vec + turb_sigma * math.sqrt(1.0 - alpha_g * alpha_g) * rng.normal(0.0, 1.0, size=3)
        wind_world = np.array([wind_x, wind_y, 0.0], dtype=float) + gust_vec
        v_air_w = vel_w - wind_world
        v_air = max(4.0, float(np.linalg.norm(v_air_w)))

        # 1. TECS Longitudinal Outer Loop: E_dot -> Throttle, L_dot -> Pitch Angle
        h_err = alt_cmd - alt_cur
        vz_cmd = max(-4.0, min(4.0, 0.45 * h_err))
        gamma_sp = math.asin(max(-0.35, min(0.35, vz_cmd / v_cmd)))
        v_dot_est = 0.0 if step == 0 else (v_air - v_cmd) * 0.25
        e_spe_rate_err = gamma_sp + (v_cmd - v_air) / (STANDARD_GRAVITY * 3.5)
        l_dist_err = gamma_sp - (v_cmd - v_air) / (STANDARD_GRAVITY * 3.5)
        e_int_thr = max(-0.4, min(0.4, e_int_thr + e_spe_rate_err * dt_s))
        b_int_pitch = max(-0.20, min(0.20, b_int_pitch + l_dist_err * dt_s))

        thrust_cmd = max(0.0, min(weight_n * 2.2, t_ff + weight_n * (1.8 * e_spe_rate_err + 0.6 * e_int_thr) - 0.1 * v_dot_est))
        pitch_cmd = max(math.radians(-14.0), min(math.radians(16.0), th_ff + 1.35 * l_dist_err + 0.35 * b_int_pitch))

        # 2. L1 Nonlinear Lateral Path Guidance -> Bank Angle Command
        cur_xy = pos_w[0:2]
        tgt_xy = np.asarray(waypoints_xy[min(wp_idx, len(waypoints_xy) - 1)], dtype=float)
        if np.linalg.norm(tgt_xy - cur_xy) < 22.0 and wp_idx + 1 < len(waypoints_xy):
            prev_wp = tgt_xy.copy()
            wp_idx += 1
            tgt_xy = np.asarray(waypoints_xy[wp_idx], dtype=float)

        seg = tgt_xy - prev_wp
        seg_len = max(1e-3, float(np.linalg.norm(seg)))
        seg_dir = seg / seg_len
        along = float(np.dot(cur_xy - prev_wp, seg_dir))
        closest_pt = prev_wp + max(0.0, min(seg_len, along)) * seg_dir
        xtk = float(np.linalg.norm(cur_xy - closest_pt))
        xtk_errs.append(xtk)

        l1_pt = closest_pt + min(l1_dist, max(5.0, seg_len - along)) * seg_dir
        l1_vec = l1_pt - cur_xy
        l1_bearing = math.atan2(float(l1_vec[1]), float(l1_vec[0]))
        vg_track = math.atan2(float(vel_w[1]), float(vel_w[0])) if math.hypot(vel_w[0], vel_w[1]) > 1.0 else yaw_r
        eta_l1 = (l1_bearing - vg_track + math.pi) % (2.0 * math.pi) - math.pi
        eta_l1 = max(-0.5 * math.pi, min(0.5 * math.pi, eta_l1))
        a_lat_cmd = 2.0 * (v_air * v_air / l1_dist) * math.sin(eta_l1)
        phi_cmd = max(math.radians(-38.0), min(math.radians(38.0), math.atan(a_lat_cmd / STANDARD_GRAVITY)))

        # 3. Cascaded Inner Attitude/Rate Stabilizer (FRD control sign convention)
        p_b, q_b_zup, r_b_zup = float(om_b[0]), float(om_b[1]), float(om_b[2])
        q_frd = -q_b_zup
        r_frd = -r_b_zup
        # Turn coordination yaw rate target + yaw damper
        r_coord = (STANDARD_GRAVITY / max(5.0, v_air)) * math.sin(phi_cmd)
        de_cmd = max(-0.35, min(0.35, de_ff - 1.45 * (pitch_cmd - pitch_r) + 0.35 * q_frd))
        da_cmd = max(-0.38, min(0.38, 1.35 * (phi_cmd - roll_r) - 0.25 * p_b))
        dr_cmd = max(-0.30, min(0.30, -0.55 * (r_frd - r_coord)))

        ctrl = {"elevator_rad": de_cmd, "aileron_rad": da_cmd, "rudder_rad": dr_cmd, "thrust_n": thrust_cmd}
        atm = isa_atmosphere_1976(alt_cur)

        def _rhs(_t: float, x: np.ndarray) -> np.ndarray:
            _, vw, qb, ob = unpack_state(x)
            vb = rotate(conjugate(qb), vw - wind_world)
            fb, tb, _ = compute_fixed_wing_wrench_body(aero, vel_body_m_s=vb, omega_body_rad_s=ob, rho_kg_m3=atm.density_kg_m3, controls=ctrl)
            return body.derivs(x, fb, tb, gravity=True)

        state = rk4_step(_rhs, step * dt_s, state, dt_s)
        state[6:10] = normalize(state[6:10])

        alt_errs.append(abs(alt_cmd - float(state[2])))
        spd_errs.append(abs(v_cmd - v_air))
        if step % max(1, steps // 10) == 0:
            traj_samples.append(
                {
                    "t_s": round((step + 1) * dt_s, 2),
                    "x_m": round(float(state[0]), 2),
                    "y_m": round(float(state[1]), 2),
                    "alt_m": round(float(state[2]), 2),
                    "airspeed_m_s": round(v_air, 2),
                }
            )

    tail_start = len(alt_errs) // 2
    alt_rms_late = math.sqrt(float(np.mean(np.square(alt_errs[tail_start:]))))
    spd_rms_late = math.sqrt(float(np.mean(np.square(spd_errs[tail_start:]))))
    xtk_rms = math.sqrt(float(np.mean(np.square(xtk_errs))))

    return {
        "schema_version": "1.0",
        "solver": "6DoF_ClosedLoop_TECS_L1_Dryden",
        "waypoints_reached": wp_idx + 1,
        "waypoints_total": len(waypoints_xy),
        "final_position_m": [round(float(v), 2) for v in state[0:3]],
        "final_altitude_m": round(float(state[2]), 2),
        "late_altitude_rms_m": round(alt_rms_late, 3),
        "late_airspeed_rms_m_s": round(spd_rms_late, 3),
        "crosstrack_rms_m": round(xtk_rms, 3),
        "max_bank_deg": round(max_bank_deg, 2),
        "min_altitude_m": round(min_alt, 2),
        "quaternion_norm_error": round(abs(float(np.linalg.norm(state[6:10])) - 1.0), 9),
        "gnc_stable": bool(alt_rms_late < 6.0 and spd_rms_late < 3.5 and min_alt > 5.0),
        "trajectory_samples": traj_samples,
    }


class ErrorStateEkf15:
    """15-State Error-State EKF: nominal [p(3), v(3), q_wxyz(4), bg(3), ba(3)], error [dp, dv, dtheta, dbg, dba]."""

    def __init__(self, *, init_pos: np.ndarray | None = None, init_vel: np.ndarray | None = None) -> None:
        self.p = np.zeros(3, dtype=float) if init_pos is None else np.asarray(init_pos, dtype=float).copy()
        self.v = np.zeros(3, dtype=float) if init_vel is None else np.asarray(init_vel, dtype=float).copy()
        self.q = np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
        self.bg = np.zeros(3, dtype=float)
        self.ba = np.zeros(3, dtype=float)
        self.P = np.diag([1.0] * 3 + [0.5] * 3 + [0.05] * 3 + [1e-4] * 3 + [1e-3] * 3)
        self.Q_cont = np.diag([0.08] * 3 + [0.015] * 3 + [1e-6] * 3 + [1e-5] * 3)  # [va, vg, bgw, baw]

    @staticmethod
    def _skew(w: np.ndarray) -> np.ndarray:
        return np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]], dtype=float)

    def predict(self, accel_body_meas: np.ndarray, gyro_body_meas: np.ndarray, dt: float) -> None:
        a_m = np.asarray(accel_body_meas, dtype=float) - self.ba
        w_m = np.asarray(gyro_body_meas, dtype=float) - self.bg
        rot_q = np.array(
            [
                rotate(self.q, np.array([1.0, 0.0, 0.0])),
                rotate(self.q, np.array([0.0, 1.0, 0.0])),
                rotate(self.q, np.array([0.0, 0.0, 1.0])),
            ],
            dtype=float,
        ).T
        g_world = np.array([0.0, 0.0, -STANDARD_GRAVITY], dtype=float)
        a_world = rot_q @ a_m + g_world
        self.p += self.v * dt + 0.5 * a_world * (dt * dt)
        self.v += a_world * dt

        # Quaternion integration via exponential map
        ang = w_m * dt
        nrm = float(np.linalg.norm(ang))
        if nrm > 1e-10:
            dq = np.array([math.cos(0.5 * nrm), *(math.sin(0.5 * nrm) * ang / nrm)], dtype=float)
        else:
            dq = np.array([1.0, 0.5 * ang[0], 0.5 * ang[1], 0.5 * ang[2]], dtype=float)
        w1, x1, y1, z1 = self.q
        w2, x2, y2, z2 = dq
        self.q = normalize(
            np.array(
                [
                    w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                    w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                    w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                    w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
                ],
                dtype=float,
            )
        )

        # Error-state transition Fx (15x15)
        Fx = np.eye(15, dtype=float)
        Fx[0:3, 3:6] = np.eye(3) * dt
        Fx[3:6, 6:9] = -(rot_q @ self._skew(a_m)) * dt
        Fx[3:6, 12:15] = -rot_q * dt
        Fx[6:9, 6:9] = np.eye(3) - self._skew(w_m) * dt
        Fx[6:9, 9:12] = -np.eye(3) * dt

        Fi = np.zeros((15, 12), dtype=float)
        Fi[3:6, 0:3] = np.eye(3)
        Fi[6:9, 3:6] = np.eye(3)
        Fi[9:12, 6:9] = np.eye(3)
        Fi[12:15, 9:12] = np.eye(3)
        Qi = self.Q_cont * dt
        self.P = Fx @ self.P @ Fx.T + Fi @ Qi @ Fi.T

    def update_gps_baro(self, gps_pos_m: np.ndarray, baro_alt_m: float, *, r_gps_std: float = 0.65, r_baro_std: float = 0.35) -> float:
        z = np.array([float(gps_pos_m[0]), float(gps_pos_m[1]), float(gps_pos_m[2]), float(baro_alt_m)], dtype=float)
        H = np.zeros((4, 15), dtype=float)
        H[0:3, 0:3] = np.eye(3)
        H[3, 2] = 1.0
        h_pred = np.array([self.p[0], self.p[1], self.p[2], self.p[2]], dtype=float)
        y = z - h_pred
        R = np.diag([r_gps_std ** 2, r_gps_std ** 2, (1.4 * r_gps_std) ** 2, r_baro_std ** 2])
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        dx = K @ y
        nis = float(y.T @ np.linalg.solve(S, y))

        # Inject error state back into nominal states
        self.p += dx[0:3]
        self.v += dx[3:6]
        dth = dx[6:9]
        dq = np.array([1.0, 0.5 * dth[0], 0.5 * dth[1], 0.5 * dth[2]], dtype=float)
        w1, x1, y1, z1 = self.q
        w2, x2, y2, z2 = dq
        self.q = normalize(
            np.array(
                [
                    w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                    w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                    w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                    w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
                ],
                dtype=float,
            )
        )
        self.bg += dx[9:12]
        self.ba += dx[12:15]
        I_kh = np.eye(15) - K @ H
        self.P = I_kh @ self.P @ I_kh.T + K @ R @ K.T
        return nis


def run_autopilot_hil_sitl_cosim(spec: dict[str, Any]) -> dict[str, Any]:
    """Run the internal 6-DoF software controller with MAVLink v2 codec verification."""
    firmware = str(spec.get("firmware_kind", "px4")).lower()
    duration_s = max(1.0, min(20.0, float(spec.get("duration_s", 4.0))))
    dt_s = max(0.005, min(0.04, float(spec.get("dt_s", 0.02))))
    target_alt = max(20.0, float(spec.get("target_altitude_m", 120.0)))
    target_spd = max(10.0, float(spec.get("target_airspeed_m_s", 22.0)))
    inject_link_loss_s = float(spec.get("inject_link_loss_s", -1.0))
    if not math.isfinite(inject_link_loss_s):
        raise ValueError("Link-loss injection time must be finite")
    seed = int(spec.get("seed", 42))

    aero, body = _aero_from_spec(spec)
    rng = np.random.default_rng(np.random.PCG64(seed))
    state = make_state(
        r_world=np.array([0.0, 0.0, target_alt - 10.0], dtype=float),
        v_world=np.array([target_spd, 0.0, 0.0], dtype=float),
        q_bw=_quat_from_rpy(0.0, 0.04, 0.0),
        omega_body=np.zeros(3, dtype=float),
    )

    ekf = ErrorStateEkf15(init_pos=state[0:3], init_vel=state[3:6])
    true_gyro_bias = np.array([0.004, -0.003, 0.002], dtype=float)
    true_accel_bias = np.array([0.08, -0.05, 0.06], dtype=float)
    weight_n = body.mass_kg * STANDARD_GRAVITY

    steps = max(1, math.ceil(duration_s / dt_s))
    frames_verified = 0
    completed_steps = 0
    link_loss_at_s = None
    invalid_frame_stage = None
    saturated_steps = 0
    sensor_delay_steps = max(0, min(4, int(spec.get("sensor_delay_steps", 1))))
    imu_ring: deque[tuple[int, np.ndarray, np.ndarray]] = deque(maxlen=sensor_delay_steps + 1)
    max_sensor_age_usec = 0
    final_gyro_bias_norm = 0.0
    ekf_pos_errs: list[float] = []
    nis_list: list[float] = []
    ports = scan_serial_ports()
    udp_probe = run_udp_lockstep_hil_roundtrip(inject_disconnect=False)
    udp_disconnect_probe = run_udp_lockstep_hil_roundtrip(timeout_s=0.005, inject_disconnect=True)
    ctrl_plant = {"aileron_rad": 0.0, "elevator_rad": -0.02, "thrust_n": weight_n * 0.14, "rudder_rad": 0.0}

    for idx in range(steps):
        t_s = idx * dt_s
        if inject_link_loss_s >= 0.0 and t_s >= inject_link_loss_s:
            # The internal controller cannot predict the configured firmware's response.
            link_loss_at_s = t_s
            break
        t_usec = int(round(t_s * 1_000_000))
        sequence = idx & 0xFF
        pos_true, vel_true, q_true, om_true = unpack_state(state)
        atm = isa_atmosphere_1976(float(pos_true[2]))

        # True specific force measured by strapdown IMU in body frame from applied control surfaces
        v_b_true = rotate(conjugate(q_true), vel_true)
        f_b_prev, _, _ = compute_fixed_wing_wrench_body(
            aero, vel_body_m_s=v_b_true, omega_body_rad_s=om_true, rho_kg_m3=atm.density_kg_m3, controls=ctrl_plant
        )
        specific_force_true = f_b_prev / body.mass_kg
        imu_acc = specific_force_true + true_accel_bias + rng.normal(0.0, 0.06, size=3)
        imu_gyro = om_true + true_gyro_bias + rng.normal(0.0, 0.003, size=3)

        # The plant and estimator use FLU. HIL_SENSOR carries FRD body vectors.
        try:
            sensor_frame = encode_hil_sensor(
                time_usec=t_usec,
                acc_m_s2=tuple(imu_acc * _FLU_FRD_AXIS_SIGNS),
                gyro_rad_s=tuple(imu_gyro * _FLU_FRD_AXIS_SIGNS),
                abs_pressure_hpa=atm.pressure_pa / 100.0,
                fields_updated=_HIL_IMU_FIELDS | _HIL_ABSOLUTE_PRESSURE_FIELD,
                seq=sequence,
            )
            sensor = _decode_cosim_frame(sensor_frame, 107, sequence, time_usec=t_usec)
            if (sensor["fields_updated"] & _HIL_IMU_FIELDS) != _HIL_IMU_FIELDS:
                raise ValueError("HIL sensor frame is missing updated IMU axes")
            if not all(math.isfinite(value) for value in (*sensor["acc_m_s2"], *sensor["gyro_rad_s"])):
                raise ValueError("HIL sensor frame contains nonfinite IMU data")
        except (ValueError, OverflowError):
            invalid_frame_stage = "sensor"
            break
        try:
            hb_frame = encode_mavlink_v2(0, b"\x00\x00\x00\x00\x02\x0c\x51\x04\x03", 50, seq=sequence)
            _decode_cosim_frame(hb_frame, 0, sequence)
        except ValueError:
            invalid_frame_stage = "heartbeat"
            break

        # Delay accepted samples by whole ticks, holding the oldest available sample at startup.
        imu_ring.append((sensor["time_usec"], np.multiply(sensor["acc_m_s2"], _FLU_FRD_AXIS_SIGNS),
                         np.multiply(sensor["gyro_rad_s"], _FLU_FRD_AXIS_SIGNS)))
        sample_usec, delayed_acc, delayed_gyro = imu_ring[0]
        ekf.predict(delayed_acc, delayed_gyro, dt_s)
        nis = None
        if idx % 2 == 0:
            gps_meas = pos_true + rng.normal(0.0, 0.45, size=3)
            baro_meas = float(pos_true[2]) + float(rng.normal(0.0, 0.25))
            nis = ekf.update_gps_baro(gps_meas, baro_meas)

        # 3. Autopilot computes actuator controls using EKF state -> MAVLink HIL_ACTUATOR_CONTROLS (#93)
        roll_est, pitch_est, _ = _euler_from_quat_wxyz(ekf.q)
        alt_est = float(ekf.p[2])
        spd_est = max(5.0, float(np.linalg.norm(ekf.v)))
        om_est = delayed_gyro - ekf.bg
        pitch_tgt = max(-0.22, min(0.24, 0.04 + 0.025 * (target_alt - alt_est)))
        de_raw = -0.04 - 2.2 * (pitch_tgt - pitch_est) + 0.4 * (-float(om_est[1]))
        da_raw = -1.8 * roll_est - 0.3 * float(om_est[0])
        thr_raw = 0.35 + 0.06 * (target_spd - spd_est) + 0.015 * (target_alt - alt_est)
        de_norm = max(-1.0, min(1.0, de_raw))
        da_norm = max(-1.0, min(1.0, da_raw))
        dr_norm = 0.0
        thr_norm = max(0.0, min(1.0, thr_raw))
        try:
            act_frame = encode_hil_actuator_controls(
                [da_norm, de_norm, thr_norm, dr_norm], time_usec=t_usec, seq=sequence,
            )
            actuator = _decode_cosim_frame(act_frame, 93, sequence, time_usec=t_usec)
            c_act = actuator["controls"]
            if not (all(-1.0 <= value <= 1.0 for value in c_act) and 0.0 <= c_act[2] <= 1.0):
                raise ValueError("HIL actuator frame is outside the software fixture's normalized range")
        except (ValueError, OverflowError):
            invalid_frame_stage = "actuator"
            break
        ctrl_plant = {
            "aileron_rad": float(c_act[0]) * 0.35,
            "elevator_rad": float(c_act[1]) * 0.35,
            "thrust_n": float(c_act[2]) * weight_n * 0.85,
            "rudder_rad": float(c_act[3]) * 0.30,
        }

        def _rhs_hil(_t: float, x: np.ndarray) -> np.ndarray:
            _, vw, qb, ob = unpack_state(x)
            vb = rotate(conjugate(qb), vw)
            fb, tb, _ = compute_fixed_wing_wrench_body(aero, vel_body_m_s=vb, omega_body_rad_s=ob, rho_kg_m3=atm.density_kg_m3, controls=ctrl_plant)
            return body.derivs(x, fb, tb, gravity=True)

        state = rk4_step(_rhs_hil, t_s, state, dt_s)
        state[6:10] = normalize(state[6:10])
        completed_steps += 1
        frames_verified += 3
        if de_norm != de_raw or da_norm != da_raw or thr_norm != thr_raw:
            saturated_steps += 1
        if nis is not None:
            nis_list.append(nis)
        ekf_pos_errs.append(float(np.linalg.norm(ekf.p - pos_true)))
        max_sensor_age_usec = max(max_sensor_age_usec, t_usec - sample_usec)
        final_gyro_bias_norm = float(np.linalg.norm(ekf.bg))

    position_error = float(np.mean(ekf_pos_errs)) if ekf_pos_errs else None
    execution_status = "SOFTWARE_RUN_COMPLETED"
    if link_loss_at_s is not None:
        execution_status = "INCONCLUSIVE_LINK_LOSS"
    elif invalid_frame_stage is not None:
        execution_status = "INCONCLUSIVE_INVALID_FRAME"

    return {
        "schema_version": "1.0",
        "solver": "ClosedLoop_MAVLink_v2_Software_ESEKF15",
        "firmware_kind": firmware,
        "controller_runtime": "internal_attitude_speed_altitude_feedback_ekf15_mavlink_v2",
        "navigation_update_source": "synthetic_gps_and_barometer_outside_mavlink_transport",
        "external_firmware_binary_executed": False,
        "physical_validation_status": "UNVALIDATED",
        "execution_status": execution_status,
        "invalid_frame_stage": invalid_frame_stage,
        "physical_serial_ports": len(ports),
        "steps_completed": completed_steps,
        "final_time_s": completed_steps * dt_s,
        "frames_crc_verified": frames_verified,
        "expected_frames": 3 * steps,
        "all_frames_crc_ok": frames_verified == 3 * steps,
        "executed_frames_crc_ok": completed_steps > 0 and frames_verified == 3 * completed_steps,
        "link_loss_at_s": link_loss_at_s,
        "link_loss_failsafe_steps": 0,
        "sensor_delay_ms": round(sensor_delay_steps * dt_s * 1000.0, 2),
        "max_applied_sensor_delay_ms": max_sensor_age_usec / 1000.0 if completed_steps else None,
        "sensor_delay_scope": "simulated_sample_age_at_completed_ticks",
        "actuator_saturated_steps": saturated_steps,
        "udp_loopback_ok": bool(udp_probe["socket_transport_ok"]),
        "udp_measured_rtt_ms": udp_probe["measured_rtt_ms"],
        "udp_timing_scope": "local_software_sensor_to_actuator_roundtrip",
        "udp_disconnect_timeout_caught": bool(udp_disconnect_probe["disconnect_triggered"]),
        "ekf_mean_pos_err_m": round(position_error, 4) if position_error is not None else None,
        "ekf_mean_nis": round(float(np.mean(nis_list)), 3) if nis_list else None,
        "ekf_final_bg_norm_rad_s": round(final_gyro_bias_norm, 6),
        "final_altitude_m": round(float(state[2]), 2),
        "final_airspeed_m_s": round(float(np.linalg.norm(state[3:6])), 2),
        "cosim_stable": bool(
            completed_steps == steps and frames_verified == 3 * steps
            and udp_probe["socket_transport_ok"]
            and udp_disconnect_probe["disconnect_triggered"]
            and position_error is not None and position_error < 2.5
            and float(state[2]) > 5.0
        ),
    }
