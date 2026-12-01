"""Universal 'Design & Invent Anything' Aircraft Composer, Arbitrary 6-DoF Control Allocator & Closed-Loop Flight Verifier."""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from physics.constants import STANDARD_GRAVITY
from physics.dynamics.quaternion import conjugate, normalize, rotate
from physics.dynamics.rigid_body import RigidBody, make_state, unpack_state
from physics.integration.rk4 import rk4_step

STARTER_INVENTIONS: dict[str, dict[str, Any]] = {
    "x65_flapless_crane": {
        "name": "X-65 Fluidic Sweeping-Jet Demonstrator",
        "airspeed_m_s": 85.0,
        "fuselage_mass_kg": 18.0,
        "payload_mass_kg": 6.0,
        "payload_pos_m": [0.75, 0.0, 0.0],
        "surfaces": [
            {"id": "main_wing", "pos_m": [-0.25, 0.0, 0.0], "area_m2": 3.8, "span_m": 4.2, "mass_kg": 16.0, "cl_alpha": 4.3},
        ],
        "effectors": [
            {"id": "afc_pitch_port", "kind": "afc_fluidic_slot", "pos_m": [-0.95, 0.9, 0.0], "force_dir": [0.0, 0.0, 1.0], "max_force_n": 320.0},
            {"id": "afc_pitch_stbd", "kind": "afc_fluidic_slot", "pos_m": [-0.95, -0.9, 0.0], "force_dir": [0.0, 0.0, 1.0], "max_force_n": 320.0},
            {"id": "afc_roll_port", "kind": "afc_fluidic_slot", "pos_m": [-0.45, 1.75, 0.0], "force_dir": [0.0, 0.0, 1.0], "max_force_n": 240.0},
            {"id": "afc_roll_stbd", "kind": "afc_fluidic_slot", "pos_m": [-0.45, -1.75, 0.0], "force_dir": [0.0, 0.0, 1.0], "max_force_n": 240.0},
            {"id": "afc_yaw_split", "kind": "afc_fluidic_slot", "pos_m": [-0.95, 1.50, 0.0], "force_dir": [-1.0, 0.0, 0.0], "max_force_n": 110.0},
            {"id": "core_jet", "kind": "jet_engine", "pos_m": [-0.35, 0.0, 0.0], "force_dir": [1.0, 0.0, 0.0], "max_force_n": 950.0, "min_force_n": 0.0, "mass_kg": 12.0},
        ],
    },
    "hybrid_quad_afc_vtol": {
        "name": "Hybrid Quad-Tilt + Fluidic Trailing Wing",
        "airspeed_m_s": 0.0,
        "surfaces": [
            {"id": "wing", "pos_m": [0.0, 0.0, 0.0], "area_m2": 0.65, "span_m": 2.1, "mass_kg": 2.4, "cl_alpha": 4.9},
            {"id": "tail", "pos_m": [-0.95, 0.0, 0.08], "area_m2": 0.16, "span_m": 0.72, "mass_kg": 0.45, "cl_alpha": 4.2},
        ],
        "effectors": [
            {"id": "rotor_fl", "kind": "rotor", "pos_m": [0.45, 0.45, 0.05], "force_dir": [0.0, 0.0, 1.0], "yaw_torque_per_n": -0.025, "max_force_n": 32.0, "min_force_n": 0.0, "mass_kg": 0.25},
            {"id": "rotor_fr", "kind": "rotor", "pos_m": [0.45, -0.45, 0.05], "force_dir": [0.0, 0.0, 1.0], "yaw_torque_per_n": 0.025, "max_force_n": 32.0, "min_force_n": 0.0, "mass_kg": 0.25},
            {"id": "rotor_rl", "kind": "rotor", "pos_m": [-0.45, 0.45, 0.05], "force_dir": [0.0, 0.0, 1.0], "yaw_torque_per_n": 0.025, "max_force_n": 32.0, "min_force_n": 0.0, "mass_kg": 0.25},
            {"id": "rotor_rr", "kind": "rotor", "pos_m": [-0.45, -0.45, 0.05], "force_dir": [0.0, 0.0, 1.0], "yaw_torque_per_n": -0.025, "max_force_n": 32.0, "min_force_n": 0.0, "mass_kg": 0.25},
            {"id": "pusher", "kind": "rotor", "pos_m": [-0.65, 0.0, 0.0], "force_dir": [1.0, 0.0, 0.0], "max_force_n": 24.0, "min_force_n": 0.0, "mass_kg": 0.22},
            {"id": "afc_elev", "kind": "afc_fluidic_slot", "pos_m": [-0.95, 0.0, 0.08], "force_dir": [0.0, 0.0, 1.0], "max_force_n": 18.0},
        ],
    },
}


def synthesize_and_test_invention(spec: dict[str, Any]) -> dict[str, Any]:
    """Build custom multi-surface + multi-effector vehicle, compute 6-DoF B_alloc, trim & run closed-loop RK4 test."""
    preset = str(spec.get("preset", "")).strip()
    cfg = dict(STARTER_INVENTIONS.get(preset, {}))
    cfg.update({k: v for k, v in spec.items() if v is not None})

    name = str(cfg.get("name", "Custom_Invention"))
    surfaces = list(cfg.get("surfaces") or STARTER_INVENTIONS["hybrid_quad_afc_vtol"]["surfaces"])
    effectors = list(cfg.get("effectors") or STARTER_INVENTIONS["hybrid_quad_afc_vtol"]["effectors"])
    payload_kg = max(0.0, float(cfg.get("payload_mass_kg", 1.2)))
    fuselage_mass_kg = max(0.1, float(cfg.get("fuselage_mass_kg", 1.8)))
    v_cruise = max(0.0, float(cfg.get("airspeed_m_s", 0.0)))
    rho = max(0.08, float(cfg.get("air_density_kg_m3", 1.225)))
    duration_s = max(0.5, min(10.0, float(cfg.get("duration_s", 2.0))))
    dt_s = max(0.005, min(0.05, float(cfg.get("dt_s", 0.02))))

    # 1. Exact SE(3) Mass, CG & 3x3 Inertia Tensor Aggregation (Parallel Axis Theorem)
    bodies: list[tuple[float, np.ndarray, float]] = [(fuselage_mass_kg, np.array([0.0, 0.0, 0.0]), 0.18)]
    bodies.append((payload_kg, np.array(cfg.get("payload_pos_m", [0.08, 0.0, -0.02]), dtype=float), 0.06))
    for s in surfaces:
        m_s = max(0.02, float(s.get("mass_kg", 0.5)))
        bodies.append((m_s, np.array(s.get("pos_m", [0.0, 0.0, 0.0]), dtype=float), max(0.05, 0.2 * float(s.get("span_m", 1.0)))))
    for e in effectors:
        m_e = max(0.01, float(e.get("mass_kg", 0.15)))
        bodies.append((m_e, np.array(e.get("pos_m", [0.0, 0.0, 0.0]), dtype=float), 0.04))

    total_mass_kg = sum(m for m, _, _ in bodies)
    cg_m = sum((m * pos for m, pos, _ in bodies), np.zeros(3, dtype=float)) / total_mass_kg
    inertia = np.zeros((3, 3), dtype=float)
    for m, pos, r_gyr in bodies:
        d = pos - cg_m
        i_local = (2.0 / 5.0) * m * (r_gyr ** 2)
        inertia += np.eye(3) * (i_local + m * float(np.dot(d, d))) - m * np.outer(d, d)

    # 2. Longitudinal Neutral Point & Static Margin across all lifting surfaces
    tot_s_cl = 0.0
    x_np_num = 0.0
    total_wing_area = 0.0
    for s in surfaces:
        area = max(0.01, float(s.get("area_m2", 0.3)))
        cla = max(0.5, float(s.get("cl_alpha", 4.5)))
        px = float(s.get("pos_m", [0.0, 0.0, 0.0])[0])
        tot_s_cl += area * cla
        x_np_num += area * cla * px
        total_wing_area += area
    x_np_m = x_np_num / max(1e-6, tot_s_cl)
    ref_chord = max(0.1, float(surfaces[0].get("mean_chord_m", math.sqrt(total_wing_area / max(1, len(surfaces))) * 0.45)))
    static_margin_pct = ((float(cg_m[0]) - x_np_m) / ref_chord) * 100.0  # +X fwd: CG forward of NP => SM > 0

    # 3. Generalized 6-DoF Control Allocation Matrix B_alloc (6 x N) around CG
    n_eff = len(effectors)
    B_alloc = np.zeros((6, n_eff), dtype=float)
    u_min = np.zeros(n_eff, dtype=float)
    u_max = np.zeros(n_eff, dtype=float)
    for j, eff in enumerate(effectors):
        pos = np.array(eff.get("pos_m", [0.0, 0.0, 0.0]), dtype=float)
        fdir = np.array(eff.get("force_dir", [0.0, 0.0, 1.0]), dtype=float)
        nrm = float(np.linalg.norm(fdir))
        fhat = fdir / max(1e-9, nrm)
        r_arm = pos - cg_m
        tau = np.cross(r_arm, fhat)
        tau[2] += float(eff.get("yaw_torque_per_n", 0.0))
        B_alloc[0:3, j] = fhat
        B_alloc[3:6, j] = tau
        umax_j = max(0.1, float(eff.get("max_force_n", 50.0)))
        umin_j = float(eff.get("min_force_n", -umax_j))
        u_max[j] = umax_j
        u_min[j] = umin_j

    # Analyze rank & controllability across [Fz, Mx(roll), My(pitch), Mz(yaw)] and full 6-DoF
    att_rows = B_alloc[[2, 3, 4, 5], :]
    rank_6dof = int(np.linalg.matrix_rank(B_alloc, tol=1e-4))
    rank_4dof = int(np.linalg.matrix_rank(att_rows, tol=1e-4))

    # Damped Moore-Penrose weighted pseudoinverse + bounded saturation clipping for target hover/flight wrench
    weight_n = total_mass_kg * STANDARD_GRAVITY
    q_dyn = 0.5 * rho * v_cruise * v_cruise
    tot_area = max(0.05, total_wing_area)
    # In forward cruise, wing carries up to 100% of weight at nominal C_L0; excess/hover lift comes from vertical thrusters
    aero_cl0 = min(0.85, weight_n / max(1.0, q_dyn * tot_area)) if v_cruise > 6.0 else 0.0
    aero_lift_trim = q_dyn * tot_area * aero_cl0
    drag_n = q_dyn * tot_area * (0.025 + 0.045 * aero_cl0 * aero_cl0)
    w_target = np.array([drag_n, 0.0, max(0.0, weight_n - aero_lift_trim), 0.0, 0.0, 0.0], dtype=float)

    reg = 1e-4 * np.eye(6)
    b_pinv = B_alloc.T @ np.linalg.inv(B_alloc @ B_alloc.T + reg)
    u_trim = np.clip(b_pinv @ w_target, u_min, u_max)
    wrench_trim = B_alloc @ u_trim
    trim_err_n = float(np.linalg.norm(wrench_trim - w_target))
    trim_feasible = bool(rank_4dof >= 3 and trim_err_n < max(1.0, 0.08 * weight_n))

    # 4. Closed-loop 6-DoF RK4 verification flight on the synthesized vehicle (with real alpha + static margin aero)!
    body = RigidBody(mass_kg=total_mass_kg, inertia_about_cog=inertia)
    state = make_state(
        r_world=np.array([0.0, 0.0, 20.0], dtype=float),
        v_world=np.array([v_cruise, 0.0, 0.0], dtype=float),
        q_bw=np.array([1.0, 0.0, 0.0, 0.0], dtype=float),
        omega_body=np.zeros(3, dtype=float),
    )
    mean_cla = tot_s_cl / tot_area
    dx_np = x_np_m - float(cg_m[0])
    i_diag = np.maximum(0.04, np.diag(inertia))
    k_att = np.array([10.0, 10.0, 6.0]) * i_diag
    k_rate = np.array([5.5, 5.5, 3.5]) * i_diag
    sub_steps = max(1, math.ceil(dt_s / 0.005))
    h_sub = dt_s / sub_steps
    steps = max(1, math.ceil(duration_s / dt_s))
    max_alt_err = 0.0
    for idx in range(steps):
        def _rhs(_t: float, x_cur: np.ndarray) -> np.ndarray:
            pw_i, vw_i, qb_i, ob_i = unpack_state(x_cur)
            vb_i = rotate(conjugate(qb_i), vw_i)
            v_i = float(np.linalg.norm(vb_i))
            h_err = 20.0 - float(pw_i[2])
            vz_err = -float(vw_i[2])

            # Forward wing-borne craft regulate altitude via pitch attitude; hover craft regulate vertical thrust directly
            theta_sp = max(-0.15, min(0.15, 0.025 * h_err + 0.015 * vz_err)) if v_cruise > 6.0 else 0.0
            fz_cmd = 0.0 if v_cruise > 6.0 else total_mass_kg * (3.2 * h_err + 2.4 * vz_err)

            q_sign = 1.0 if qb_i[0] >= 0.0 else -1.0
            r_b = 2.0 * np.array([qb_i[1], qb_i[2], qb_i[3]], dtype=float) * q_sign
            # Aerospace Z-up: +theta_sp nose-up corresponds to target r_b[1] = -theta_sp
            r_err = r_b - np.array([0.0, -theta_sp, 0.0], dtype=float)
            tau_pd = -k_att * r_err - k_rate * ob_i
            w_ctrl = w_target + np.array([
                2.5 * (v_cruise - float(vw_i[0])),
                0.0,
                fz_cmd,
                tau_pd[0],
                tau_pd[1],
                tau_pd[2],
            ])
            u_cmd = np.clip(b_pinv @ w_ctrl, u_min, u_max)
            w_act = B_alloc @ u_cmd

            if v_i > 2.0:
                alpha_i = math.atan2(-float(vb_i[2]), max(1.0, float(vb_i[0])))
                alpha_lim = max(-0.28, min(0.28, alpha_i))
                qi = 0.5 * rho * v_i * v_i
                cl_i = max(-1.2, min(1.6, aero_cl0 + mean_cla * alpha_lim))
                lift_i = qi * tot_area * cl_i
                cd_i = 0.025 + 0.045 * cl_i * cl_i
                drag_i = qi * tot_area * cd_i
                f_aero_i = np.array([-drag_i, 0.0, lift_i], dtype=float)
                inv_2v = 1.0 / (2.0 * max(4.0, v_i))
                ref_span = max(0.3, float(surfaces[0].get("span_m", 1.5)))
                m_pitch_i = -dx_np * (lift_i - aero_lift_trim) - 6.0 * qi * tot_area * (ref_chord ** 2) * inv_2v * float(ob_i[1])
                t_aero_i = np.array(
                    [
                        -0.45 * qi * tot_area * (ref_span ** 2) * inv_2v * float(ob_i[0]),
                        m_pitch_i,
                        -0.18 * qi * tot_area * (ref_span ** 2) * inv_2v * float(ob_i[2]),
                    ],
                    dtype=float,
                )
            else:
                f_aero_i = np.zeros(3, dtype=float)
                t_aero_i = np.zeros(3, dtype=float)
            return body.derivs(x_cur, w_act[0:3] + f_aero_i, w_act[3:6] + t_aero_i, gravity=True)

        for ss in range(sub_steps):
            state = rk4_step(_rhs, idx * dt_s + ss * h_sub, state, h_sub)
            state[6:10] = normalize(state[6:10])
        max_alt_err = max(max_alt_err, abs(20.0 - float(state[2])))

    return {
        "schema_version": "1.0",
        "solver": "Universal_Invention_6DoF_Allocator",
        "invention_name": name,
        "surface_count": len(surfaces),
        "effector_count": n_eff,
        "total_mass_kg": round(total_mass_kg, 3),
        "cg_m": [round(float(v), 4) for v in cg_m],
        "inertia_diag_kg_m2": [round(float(inertia[i, i]), 4) for i in range(3)],
        "neutral_point_x_m": round(x_np_m, 4),
        "static_margin_pct": round(static_margin_pct, 2),
        "control_rank_6dof": rank_6dof,
        "control_rank_attitude_vert": rank_4dof,
        "trim_residual_norm": round(trim_err_n, 4),
        "trim_feasible": trim_feasible,
        "effector_trim_commands": [round(float(v), 3) for v in u_trim],
        "flight_max_alt_error_m": round(max_alt_err, 3),
        "final_altitude_m": round(float(state[2]), 2),
        "invention_flyable": bool(trim_feasible and max_alt_err < 3.0),
    }
