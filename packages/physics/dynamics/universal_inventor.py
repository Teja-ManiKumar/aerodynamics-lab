"""Universal 'Design & Invent Anything' Aircraft Composer, 6-DoF Bounded Control Allocator & Reduced-Order Verifier."""

from __future__ import annotations

import copy
import math
from typing import Any

import numpy as np
from scipy.optimize import lsq_linear, minimize

from physics.constants import STANDARD_GRAVITY
from physics.dynamics.quaternion import conjugate, normalize, rotate, rotation_matrix
from physics.dynamics.rigid_body import RigidBody, make_state, unpack_state
from physics.integration.rk4 import rk4_step

SUPPORTED_PHYSICAL_EFFECTOR_KINDS = frozenset({"rotor", "jet_engine", "afc_fluidic_slot", "control_surface"})
MATHEMATICAL_ACTUATOR_KIND = "prescribed_actuator"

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


def _failure_result(
    *,
    name: str,
    status: str,
    input_valid: bool,
    geometry_valid: bool,
    physical_model_available: bool,
    surface_count: int = 0,
    effector_count: int = 0,
    unsupported_mechanisms: list[str] | None = None,
    notes: list[str] | None = None,
    extra: dict[str, Any] | None = None,
) -> dict[str, Any]:
    out: dict[str, Any] = {
        "schema_version": "1.0",
        "solver": "Universal_Invention_6DoF_Bounded_Allocator",
        "invention_name": name,
        "status": status,
        "input_valid": input_valid,
        "geometry_valid": geometry_valid,
        "physical_model_available": physical_model_available,
        "propulsion_feasibility_available": False,
        "mathematical_feasibility": False,
        "numerical_execution": "NOT_EXECUTED",
        "numerical_convergence": False,
        "modeled_operating_limit_events": list(notes or []),
        "scientific_qualification": "UNQUALIFIED" if physical_model_available else "UNSUPPORTED",
        "independent_physical_validation": "UNVALIDATED",
        "unsupported_mechanisms": list(unsupported_mechanisms or []),
        "surface_count": surface_count,
        "effector_count": effector_count,
        "trim_feasible": False,
        "invention_flyable": False,
        "deprecated_note": "'invention_flyable' is a deprecated alias for reduced-order mathematical trim + RK4 tracking only.",
    }
    if extra:
        out.update(extra)
    return out


def _parse_vec3(val: Any, field_name: str) -> np.ndarray:
    arr = np.asarray(val, dtype=float)
    if arr.shape != (3,) or not np.all(np.isfinite(arr)):
        raise ValueError(f"{field_name} must be a finite 3-vector")
    return arr


def _parse_quat(val: Any, field_name: str) -> np.ndarray:
    q = np.asarray(val, dtype=float)
    if q.shape != (4,) or not np.all(np.isfinite(q)):
        raise ValueError(f"{field_name} must be a finite wxyz quaternion")
    nrm = float(np.linalg.norm(q))
    if nrm <= 1e-12:
        raise ValueError(f"{field_name} cannot be zero quaternion")
    return q / nrm


def _component_local_inertia(comp: dict[str, Any], mass_kg: float, default_gyr_r: float) -> tuple[np.ndarray, np.ndarray, str]:
    """Return (R_body_from_local, local_I_tensor, provenance) without disguising estimates as exact CAD."""
    q_raw = comp.get("orientation_wxyz")
    R_mat = rotation_matrix(_parse_quat(q_raw, "orientation_wxyz")) if q_raw is not None else np.eye(3, dtype=float)
    raw_i = comp.get("inertia_tensor_kg_m2")
    if raw_i is not None:
        I_loc = np.asarray(raw_i, dtype=float)
        if I_loc.shape != (3, 3) or not np.all(np.isfinite(I_loc)) or not np.allclose(I_loc, I_loc.T, atol=1e-9):
            raise ValueError("Component inertia_tensor_kg_m2 must be a finite symmetric 3x3 matrix")
        if np.any(np.linalg.eigvalsh(I_loc) <= 0.0):
            raise ValueError("Component inertia_tensor_kg_m2 must be positive definite")
        prov = str(comp.get("mass_provenance") or "EXPLICIT_TENSOR")
        return R_mat, I_loc, prov
    i_sph = (2.0 / 5.0) * mass_kg * (default_gyr_r ** 2)
    return R_mat, np.eye(3, dtype=float) * i_sph, "ESTIMATED_SPHERICAL_APPROX"


def _solve_bounded_allocation(
    B_alloc: np.ndarray,
    w_target: np.ndarray,
    u_min: np.ndarray,
    u_max: np.ndarray,
    moment_ref_len_m: float,
    propulsion_budget: tuple[np.ndarray, float] | None = None,
) -> tuple[np.ndarray, bool, float, float]:
    """Minimize weighted wrench residual subject to individual and optional shared limits."""
    scale = np.array([1.0, 1.0, 1.0, 1.0 / moment_ref_len_m, 1.0 / moment_ref_len_m, 1.0 / moment_ref_len_m], dtype=float)
    A_s = B_alloc * scale[:, None]
    b_s = w_target * scale
    res = lsq_linear(A_s, b_s, bounds=(u_min, u_max), method="trf", lsmr_tol="auto")
    u_sol = np.asarray(res.x, dtype=float)
    success = bool(res.success)
    if propulsion_budget is not None:
        mask, limit = propulsion_budget
        lower_total = float(mask @ u_min)
        if float(mask @ u_sol) > limit:
            # Start inside both the individual bounds and the aggregate constraint.
            fraction = (limit - lower_total) / (float(mask @ u_sol) - lower_total)
            start = u_min + max(0.0, min(1.0, fraction)) * (u_sol - u_min)

            # Scale the quadratic objective without changing its minimizer.
            scale_factor = max(1.0, float(np.linalg.norm(b_s)))
            A_scaled, b_scaled = A_s / scale_factor, b_s / scale_factor
            def objective(u: np.ndarray) -> float:
                residual = A_scaled @ u - b_scaled
                return float(0.5 * (residual @ residual))

            constrained = minimize(
                objective, start,
                jac=lambda u: A_scaled.T @ (A_scaled @ u - b_scaled),
                method="SLSQP", bounds=list(zip(u_min, u_max, strict=True)),
                constraints={"type": "ineq", "fun": lambda u: limit - float(mask @ u),
                             "jac": lambda u: -mask},
                options={"ftol": 1e-12, "maxiter": 100},
            )
            u_sol = np.asarray(constrained.x, dtype=float)
            success = bool(constrained.success)
        success = success and bool(
            np.all(np.isfinite(u_sol)) and np.all(u_sol >= u_min - 1e-9)
            and np.all(u_sol <= u_max + 1e-9)
            and float(mask @ u_sol) <= limit + 1e-9 * max(1.0, limit))
    wrench = B_alloc @ u_sol
    f_res_n = float(np.linalg.norm(wrench[0:3] - w_target[0:3]))
    m_res_nm = float(np.linalg.norm(wrench[3:6] - w_target[3:6]))
    return u_sol, success, f_res_n, m_res_nm


def synthesize_and_test_invention(spec: dict[str, Any]) -> dict[str, Any]:
    """Compose explicit or preset concept, compute 6-DoF SE(3) inertia, bounded trim, and RK4 verification."""
    if not isinstance(spec, dict):
        return _failure_result(
            name="InvalidSpec",
            status="INVALID_INPUT_NOT_DICT",
            input_valid=False,
            geometry_valid=False,
            physical_model_available=False,
        )

    preset_raw = spec.get("preset")
    preset = str(preset_raw).strip() if preset_raw is not None else ""
    if preset:
        if preset not in STARTER_INVENTIONS:
            return _failure_result(
                name=str(spec.get("name", f"UnknownPreset:{preset}")),
                status=f"INVALID_UNKNOWN_PRESET:{preset}",
                input_valid=False,
                geometry_valid=False,
                physical_model_available=False,
                notes=[f"Unknown preset identifier {preset!r}; silent substitution disabled."],
            )
        cfg = copy.deepcopy(STARTER_INVENTIONS[preset])
        cfg.update({k: v for k, v in spec.items() if v is not None})
        source_mode = f"PRESET:{preset}"
    else:
        if "surfaces" not in spec or "effectors" not in spec or spec["surfaces"] is None or spec["effectors"] is None:
            return _failure_result(
                name=str(spec.get("name", "Incomplete_Custom_Invention")),
                status="MISSING_REQUIRED_COMPONENTS",
                input_valid=False,
                geometry_valid=False,
                physical_model_available=False,
                notes=["Supply an explicit valid 'preset' or both 'surfaces' and 'effectors' lists (use [] for explicitly empty)."],
            )
        cfg = {k: v for k, v in spec.items() if v is not None}
        source_mode = "EXPLICIT_CUSTOM"

    name = str(cfg.get("name", "Custom_Invention")).strip() or "Custom_Invention"
    experiment_mode = str(cfg.get("experiment_mode") or ("synthetic_concept_screening" if preset else "custom_explicit")).strip()
    synthetic_disclosed = bool(cfg.get("synthetic_assumptions_disclosed", bool(preset) or experiment_mode == "synthetic_concept_screening"))
    claims_installed_cap = bool(cfg.get("claims_installed_component_capability", not synthetic_disclosed))
    geom_rev = str(cfg.get("geometry_revision", "rev1"))
    doc_rev = cfg.get("document_revision")
    doc_identity = cfg.get("document_identity") if isinstance(cfg.get("document_identity"), dict) else None
    input_sha = str(cfg.get("engineering_input_sha256", ""))
    trace_extra = {
        "experiment_mode": experiment_mode,
        "synthetic_assumptions_disclosed": synthetic_disclosed,
        "claims_installed_component_capability": claims_installed_cap,
        "geometry_revision": geom_rev,
        "document_revision": doc_rev,
        "document_identity": doc_identity,
        "engineering_input_sha256": input_sha,
    }
    raw_surfaces = cfg["surfaces"]
    raw_effectors = cfg["effectors"]
    if not isinstance(raw_surfaces, list) or not isinstance(raw_effectors, list):
        return _failure_result(
            name=name,
            status="INVALID_COMPONENT_LIST_TYPE",
            input_valid=False,
            geometry_valid=False,
            physical_model_available=False,
        )

    try:
        payload_kg = float(cfg.get("payload_mass_kg", 0.0 if not preset else 1.2))
        fuselage_mass_kg = float(cfg.get("fuselage_mass_kg", 1.8))
        v_cruise = float(cfg.get("airspeed_m_s", 0.0))
        rho = float(cfg.get("air_density_kg_m3", 1.225))
        duration_s = float(cfg.get("duration_s", 2.0))
        dt_s = float(cfg.get("dt_s", 0.02))
        if (
            not math.isfinite(payload_kg) or payload_kg < 0.0
            or not math.isfinite(fuselage_mass_kg) or fuselage_mass_kg <= 0.0
            or not math.isfinite(v_cruise) or v_cruise < 0.0
            or not math.isfinite(rho) or rho <= 0.0
            or not math.isfinite(duration_s) or duration_s <= 0.0 or duration_s > 60.0
            or not math.isfinite(dt_s) or dt_s <= 0.0 or dt_s > 0.25
        ):
            raise ValueError("Nonfinite or nonpositive top-level vehicle/flight parameter")

        payload_pos = _parse_vec3(cfg.get("payload_pos_m", [0.0, 0.0, 0.0]), "payload_pos_m")
    except (TypeError, ValueError) as exc:
        return _failure_result(
            name=name,
            status=f"INVALID_INPUT:{exc}",
            input_valid=False,
            geometry_valid=False,
            physical_model_available=False,
        )

    # Validate surface & effector schemas + mechanism applicability strictly before assembly
    unsupported_mechs: list[str] = []
    missing_propulsion: list[str] = []
    prescribed_actuators: list[str] = []
    prescribed_motion_nodes: list[str] = []
    assumption_disclosures: list[str] = []
    surfaces: list[dict[str, Any]] = []
    effectors: list[dict[str, Any]] = []
    component_identities: list[dict[str, Any]] = []

    try:
        # Track fuselage + payload
        fus_comp = cfg.get("fuselage") if isinstance(cfg.get("fuselage"), dict) else {}
        fus_R, fus_I, fus_prov = _component_local_inertia(fus_comp, fuselage_mass_kg, 0.18)
        bodies: list[tuple[float, np.ndarray, np.ndarray, np.ndarray]] = [
            (fuselage_mass_kg, _parse_vec3(fus_comp.get("pos_m", [0.0, 0.0, 0.0]), "fuselage.pos_m"), fus_R, fus_I)
        ]
        prov_set = {fus_prov}
        component_identities.append({"id": "fuselage", "mass_kg": fuselage_mass_kg, "provenance": fus_prov, "geometry_revision": geom_rev})

        if payload_kg > 0.0:
            pay_R, pay_I, pay_prov = _component_local_inertia({}, payload_kg, 0.06)
            bodies.append((payload_kg, payload_pos, pay_R, pay_I))
            prov_set.add(pay_prov)
            component_identities.append({"id": "payload", "mass_kg": payload_kg, "provenance": pay_prov, "geometry_revision": geom_rev})

        for idx, s in enumerate(raw_surfaces):
            if not isinstance(s, dict):
                raise ValueError(f"surface[{idx}] must be an object")
            sid = str(s.get("id", f"surface_{idx}")).strip()
            if not sid:
                raise ValueError(f"surface[{idx}] missing non-empty id")
            m_s = float(s.get("mass_kg", 0.5))
            area = float(s.get("area_m2", 0.3))
            span = float(s.get("span_m", 1.0))
            cla = float(s.get("cl_alpha", 4.5))
            if not (math.isfinite(m_s) and m_s > 0.0 and math.isfinite(area) and area > 0.0 and math.isfinite(span) and span > 0.0 and math.isfinite(cla) and cla > 0.0):
                raise ValueError(f"surface {sid!r} has invalid nonpositive/nonfinite mass or dimensions")
            if "mean_chord_m" in s:
                mc = float(s["mean_chord_m"])
                if not math.isfinite(mc) or mc <= 0.0:
                    raise ValueError(f"surface {sid!r} mean_chord_m must be positive")
            pos_s = _parse_vec3(s.get("pos_m", [0.0, 0.0, 0.0]), f"surface[{sid}].pos_m")
            R_s, I_s, prov_s = _component_local_inertia(s, m_s, max(0.05, 0.2 * span))
            surf_prov = str(s.get("provenance") or prov_s)
            if "ESTIMATE" in surf_prov.upper() or "SYNTHETIC" in surf_prov.upper():
                assumption_disclosures.append(f"surface:{sid}:{surf_prov}")
            bodies.append((m_s, pos_s, R_s, I_s))
            prov_set.add(prov_s)
            component_identities.append({
                "id": sid,
                "kind": "lifting_surface",
                "mass_kg": m_s,
                "provenance": surf_prov,
                "inertia_provenance": prov_s,
                "geometry_revision": str(s.get("geometry_revision", cfg.get("geometry_revision", "rev1"))),
            })
            surfaces.append(s)

        for idx, e in enumerate(raw_effectors):
            if not isinstance(e, dict):
                raise ValueError(f"effector[{idx}] must be an object")
            eid = str(e.get("id", f"effector_{idx}")).strip()
            if not eid:
                raise ValueError(f"effector[{idx}] missing non-empty id")
            ekind = str(e.get("kind", "")).strip()
            m_e = float(e.get("mass_kg", 0.15))
            if not math.isfinite(m_e) or m_e <= 0.0:
                raise ValueError(f"effector {eid!r} mass_kg must be positive and finite")
            pos_e = _parse_vec3(e.get("pos_m", [0.0, 0.0, 0.0]), f"effector[{eid}].pos_m")
            fdir = _parse_vec3(e.get("force_dir", [0.0, 0.0, 1.0]), f"effector[{eid}].force_dir")
            if float(np.linalg.norm(fdir)) <= 1e-12:
                raise ValueError(f"effector {eid!r} force_dir cannot be zero")
            data_avail = bool(e.get("propulsion_data_available", True))
            raw_max = e.get("max_force_n")
            if e.get("prescribed_kinematic_motion"):
                prescribed_motion_nodes.append(eid)
            if ekind == MATHEMATICAL_ACTUATOR_KIND:
                prescribed_actuators.append(eid)
            elif ekind not in SUPPORTED_PHYSICAL_EFFECTOR_KINDS:
                unsupported_mechs.append(f"{eid}:{ekind or 'UNSPECIFIED'}")
            elif (not data_avail) or (raw_max is None):
                missing_propulsion.append(f"{eid}:{ekind}")
                umax_j = 0.0
                umin_j = 0.0
            if data_avail and raw_max is not None:
                umax_j = float(raw_max)
                umin_j = float(e.get("min_force_n", -umax_j))
                if not (math.isfinite(umax_j) and math.isfinite(umin_j) and umax_j >= umin_j and umax_j > 0.0):
                    raise ValueError(f"effector {eid!r} invalid force limits min={umin_j}, max={umax_j}")
            elif ekind == MATHEMATICAL_ACTUATOR_KIND and raw_max is None:
                umax_j = 50.0
                umin_j = float(e.get("min_force_n", -umax_j))
            R_e, I_e, prov_e = _component_local_inertia(e, m_e, 0.04)
            yaw_prov = str(e.get("yaw_torque_provenance") or ("EXPLICIT_SPECIFIED" if "yaw_torque_per_n" in e else "DEFAULT_ZERO"))
            place_prov = str(e.get("placement_provenance") or "EXPLICIT_SPECIFIED")
            if "ESTIMATE" in place_prov.upper() or "ASSUMED" in yaw_prov.upper() or "SYNTHETIC" in place_prov.upper():
                assumption_disclosures.append(f"effector:{eid}:{place_prov}:{yaw_prov}")
            bodies.append((m_e, pos_e, R_e, I_e))
            prov_set.add(prov_e)
            component_identities.append({
                "id": eid,
                "kind": ekind or "UNSPECIFIED",
                "mass_kg": m_e,
                "pos_m": [float(v) for v in pos_e],
                "force_dir": [float(v) for v in fdir],
                "max_force_n": None if (not data_avail or raw_max is None) else float(umax_j),
                "propulsion_data_available": data_avail and (raw_max is not None or ekind == MATHEMATICAL_ACTUATOR_KIND),
                "data_source": str(e.get("data_source") or prov_e),
                "model_id": str(e.get("model_id") or eid),
                "placement_provenance": place_prov,
                "yaw_torque_provenance": yaw_prov,
                "provenance": prov_e,
                "geometry_revision": str(e.get("geometry_revision", geom_rev)),
            })
            effectors.append(e)
    except (TypeError, ValueError) as exc:
        return _failure_result(
            name=name,
            status=f"INVALID_COMPONENT_GEOMETRY:{exc}",
            input_valid=False,
            geometry_valid=False,
            physical_model_available=False,
            surface_count=len(raw_surfaces),
            effector_count=len(raw_effectors),
        )

    if unsupported_mechs:
        return _failure_result(
            name=name,
            status="UNSUPPORTED_MECHANISM_MODEL",
            input_valid=True,
            geometry_valid=True,
            physical_model_available=False,
            surface_count=len(surfaces),
            effector_count=len(effectors),
            unsupported_mechanisms=unsupported_mechs,
            notes=[f"Unsupported mechanism(s) lack validated physical force/power models: {', '.join(unsupported_mechs)}"],
            extra={**trace_extra, "component_identities": component_identities},
        )

    if missing_propulsion:
        return _failure_result(
            name=name,
            status="MISSING_PROPULSION_OPERATING_DATA",
            input_valid=True,
            geometry_valid=True,
            physical_model_available=False,
            surface_count=len(surfaces),
            effector_count=len(effectors),
            notes=[f"Missing component propulsion operating data (no weight-scaled thrust fabrication): {', '.join(missing_propulsion)}"],
            extra={
                **trace_extra,
                "scientific_qualification": "UNAVAILABLE_MISSING_PROPULSION_DATA",
                "missing_propulsion_components": missing_propulsion,
                "component_identities": component_identities,
            },
        )

    # 1. Exact SE(3) Mass, CG & Parallel-Axis Tensor Aggregation
    total_mass_kg = float(sum(m for m, _, _, _ in bodies))
    cg_m = sum((m * pos for m, pos, _, _ in bodies), np.zeros(3, dtype=float)) / total_mass_kg
    inertia = np.zeros((3, 3), dtype=float)
    for m, pos, R_loc, I_loc in bodies:
        d = pos - cg_m
        inertia += (R_loc @ I_loc @ R_loc.T) + m * (float(np.dot(d, d)) * np.eye(3, dtype=float) - np.outer(d, d))

    mass_provenance = (
        next(iter(prov_set)) if len(prov_set) == 1
        else ("MIXED_EXPLICIT_AND_ESTIMATED_SPHERICAL" if "ESTIMATED_SPHERICAL_APPROX" in prov_set else "EXPLICIT_TENSOR")
    )

    if not surfaces and not effectors:
        return {
            **_failure_result(
                name=name,
                status="EMPTY_AIRCRAFT_NO_SURFACES_OR_EFFECTORS",
                input_valid=True,
                geometry_valid=False,
                physical_model_available=True,
                surface_count=0,
                effector_count=0,
                notes=["Explicitly empty surface and effector lists preserved without preset substitution."],
                extra=trace_extra,
            ),
            "source_mode": source_mode,
            "total_mass_kg": round(total_mass_kg, 4),
            "cg_m": [round(float(v), 4) for v in cg_m],
            "inertia_tensor_kg_m2": [[round(float(x), 6) for x in row] for row in inertia],
            "inertia_diag_kg_m2": [round(float(inertia[i, i]), 4) for i in range(3)],
            "mass_properties_provenance": mass_provenance,
            "component_identities": component_identities,
        }

    # 2. Longitudinal Neutral Point & Static Margin across lifting surfaces (None when no wings)
    tot_s_cl = 0.0
    x_np_num = 0.0
    total_wing_area = 0.0
    for s in surfaces:
        area = float(s.get("area_m2", 0.3))
        cla = float(s.get("cl_alpha", 4.5))
        px = float(s.get("pos_m", [0.0, 0.0, 0.0])[0])
        tot_s_cl += area * cla
        x_np_num += area * cla * px
        total_wing_area += area

    if surfaces:
        x_np_m: float | None = x_np_num / tot_s_cl
        ref_chord: float | None = float(
            surfaces[0].get("mean_chord_m", math.sqrt(total_wing_area / len(surfaces)) * 0.45)
        )
        static_margin_pct: float | None = ((float(cg_m[0]) - x_np_m) / ref_chord) * 100.0
    else:
        x_np_m = None
        ref_chord = None
        static_margin_pct = None

    if not effectors:
        return {
            **_failure_result(
                name=name,
                status="NO_CONTROL_EFFECTORS",
                input_valid=True,
                geometry_valid=True,
                physical_model_available=True,
                surface_count=len(surfaces),
                effector_count=0,
                notes=["Explicitly empty effectors list cannot achieve powered trim or active control."],
                extra=trace_extra,
            ),
            "source_mode": source_mode,
            "total_mass_kg": round(total_mass_kg, 4),
            "cg_m": [round(float(v), 4) for v in cg_m],
            "inertia_tensor_kg_m2": [[round(float(x), 6) for x in row] for row in inertia],
            "inertia_diag_kg_m2": [round(float(inertia[i, i]), 4) for i in range(3)],
            "mass_properties_provenance": mass_provenance,
            "neutral_point_x_m": None if x_np_m is None else round(x_np_m, 4),
            "static_margin_pct": None if static_margin_pct is None else round(static_margin_pct, 2),
            "component_identities": component_identities,
        }

    # 3. Generalized 6-DoF Control Allocation Matrix B_alloc (6 x N) around CG
    n_eff = len(effectors)
    B_alloc = np.zeros((6, n_eff), dtype=float)
    u_min = np.zeros(n_eff, dtype=float)
    u_max = np.zeros(n_eff, dtype=float)
    max_arm_m = 0.25
    for j, eff in enumerate(effectors):
        pos = np.array(eff.get("pos_m", [0.0, 0.0, 0.0]), dtype=float)
        fdir = np.array(eff.get("force_dir", [0.0, 0.0, 1.0]), dtype=float)
        fhat = fdir / float(np.linalg.norm(fdir))
        r_arm = pos - cg_m
        max_arm_m = max(max_arm_m, float(np.linalg.norm(r_arm)))
        tau = np.cross(r_arm, fhat)
        tau[2] += float(eff.get("yaw_torque_per_n", 0.0))
        B_alloc[0:3, j] = fhat
        B_alloc[3:6, j] = tau
        umax_j = float(eff.get("max_force_n", 50.0))
        umin_j = float(eff.get("min_force_n", -umax_j))
        u_max[j] = umax_j
        u_min[j] = umin_j

    propulsion_budget = None
    raw_budget = cfg.get("declared_total_propulsion_thrust_limit_n")
    if raw_budget is not None:
        # The declaration applies to the sum of nonnegative rotor/jet commands.
        # Reversible thrust and mixed prescribed actuators need a distinct contract.
        mask = np.array([float(str(e.get("kind", "")).strip() in {"rotor", "jet_engine"}) for e in effectors])
        try:
            limit = float(raw_budget)
        except (TypeError, ValueError):
            limit = math.nan
        if (isinstance(raw_budget, bool) or not math.isfinite(limit) or limit <= 0.0 or
                not mask.any() or prescribed_actuators or np.any(u_min[mask != 0] < 0.0) or
                float(mask @ u_min) > limit):
            return _failure_result(
                name=name, status="UNSUPPORTED_DECLARED_TOTAL_PROPULSION_LIMIT",
                input_valid=False, geometry_valid=True, physical_model_available=False,
                surface_count=len(surfaces), effector_count=n_eff,
                notes=["A finite positive aggregate limit requires supported nonnegative propulsion commands."],
                extra={**trace_extra, "component_identities": component_identities},
            )
        propulsion_budget = (mask, limit)
        trace_extra["declared_total_propulsion_thrust_limit_n"] = limit
        trace_extra["total_propulsion_limit_provenance"] = "USER_DECLARED_PROJECT_BENCH_CAPACITY"

    moment_ref_len_m = max(ref_chord if ref_chord is not None else 0.5, max_arm_m, 0.25)
    att_rows = B_alloc[[2, 3, 4, 5], :]
    rank_6dof = int(np.linalg.matrix_rank(B_alloc, tol=1e-4))
    rank_4dof = int(np.linalg.matrix_rank(att_rows, tol=1e-4))

    weight_n = total_mass_kg * STANDARD_GRAVITY
    q_dyn = 0.5 * rho * v_cruise * v_cruise
    if surfaces and v_cruise > 6.0 and q_dyn * total_wing_area > 1e-6:
        aero_cl0 = min(0.85, weight_n / (q_dyn * total_wing_area))
        aero_lift_trim = q_dyn * total_wing_area * aero_cl0
        drag_n = q_dyn * total_wing_area * (0.025 + 0.045 * aero_cl0 * aero_cl0)
    else:
        aero_cl0 = 0.0
        aero_lift_trim = 0.0
        drag_n = 0.0
    w_target = np.array([drag_n, 0.0, max(0.0, weight_n - aero_lift_trim), 0.0, 0.0, 0.0], dtype=float)

    u_trim, lsq_ok, f_res_n, m_res_nm = _solve_bounded_allocation(
        B_alloc, w_target, u_min, u_max, moment_ref_len_m, propulsion_budget
    )
    if propulsion_budget is not None and not lsq_ok:
        return _failure_result(
            name=name, status="PROPULSION_BUDGET_ALLOCATION_FAILED",
            input_valid=True, geometry_valid=True, physical_model_available=True,
            surface_count=len(surfaces), effector_count=n_eff,
            extra={**trace_extra, "component_identities": component_identities},
        )
    dimless_trim_err = math.hypot(
        f_res_n / max(1.0, weight_n),
        m_res_nm / max(1.0, weight_n * moment_ref_len_m),
    )
    trim_feasible = bool(lsq_ok and rank_4dof >= 3 and f_res_n <= max(1.0, 0.05 * weight_n) and m_res_nm <= max(0.5, 0.05 * weight_n * moment_ref_len_m))

    # 4. Closed-loop 6-DoF RK4 verification flight on the synthesized vehicle (bounded allocation per step)
    body = RigidBody(mass_kg=total_mass_kg, inertia_about_cog=inertia)
    state = make_state(
        r_world=np.array([0.0, 0.0, 20.0], dtype=float),
        v_world=np.array([v_cruise, 0.0, 0.0], dtype=float),
        q_bw=np.array([1.0, 0.0, 0.0, 0.0], dtype=float),
        omega_body=np.zeros(3, dtype=float),
    )
    mean_cla = (tot_s_cl / total_wing_area) if surfaces and total_wing_area > 0.0 else 0.0
    dx_np = (x_np_m - float(cg_m[0])) if x_np_m is not None else 0.0
    i_diag = np.maximum(0.04, np.diag(inertia))
    k_att = np.array([10.0, 10.0, 6.0]) * i_diag
    k_rate = np.array([5.5, 5.5, 3.5]) * i_diag
    sub_steps = max(1, math.ceil(dt_s / 0.005))
    h_sub = dt_s / sub_steps
    steps = max(1, math.ceil(duration_s / dt_s))
    max_alt_err = 0.0
    max_allocated_propulsion_n = (float(propulsion_budget[0] @ u_trim)
                                  if propulsion_budget is not None else 0.0)
    limit_events: list[str] = []
    if prescribed_actuators:
        limit_events.append(f"prescribed_mathematical_actuators:{','.join(prescribed_actuators)}")
    if prescribed_motion_nodes:
        limit_events.append(f"prescribed_kinematic_motion_only:{','.join(prescribed_motion_nodes)}")

    for idx in range(steps):
        pw_0, vw_0, qb_0, ob_0 = unpack_state(state)
        h_err0 = 20.0 - float(pw_0[2])
        vz_err0 = -float(vw_0[2])
        theta_sp0 = max(-0.15, min(0.15, 0.025 * h_err0 + 0.015 * vz_err0)) if (surfaces and v_cruise > 6.0) else 0.0
        fz_cmd0 = 0.0 if (surfaces and v_cruise > 6.0) else total_mass_kg * (3.2 * h_err0 + 2.4 * vz_err0)
        q_sign0 = 1.0 if qb_0[0] >= 0.0 else -1.0
        r_b0 = 2.0 * np.array([qb_0[1], qb_0[2], qb_0[3]], dtype=float) * q_sign0
        r_err0 = r_b0 - np.array([0.0, -theta_sp0, 0.0], dtype=float)
        tau_pd0 = -k_att * r_err0 - k_rate * ob_0
        w_ctrl = w_target + np.array(
            [2.5 * (v_cruise - float(vw_0[0])), 0.0, fz_cmd0, tau_pd0[0], tau_pd0[1], tau_pd0[2]],
            dtype=float,
        )
        u_cmd, allocation_ok, _, _ = _solve_bounded_allocation(
            B_alloc, w_ctrl, u_min, u_max, moment_ref_len_m, propulsion_budget)
        if propulsion_budget is not None:
            if not allocation_ok:
                return _failure_result(
                    name=name, status="PROPULSION_BUDGET_ALLOCATION_FAILED",
                    input_valid=True, geometry_valid=True, physical_model_available=True,
                    surface_count=len(surfaces), effector_count=n_eff,
                    extra={**trace_extra, "component_identities": component_identities},
                )
            max_allocated_propulsion_n = max(max_allocated_propulsion_n, float(propulsion_budget[0] @ u_cmd))
        w_act = B_alloc @ u_cmd

        def _rhs(_t: float, x_cur: np.ndarray, w_step: np.ndarray = w_act) -> np.ndarray:
            _, vw_i, qb_i, ob_i = unpack_state(x_cur)
            vb_i = rotate(conjugate(qb_i), vw_i)
            v_i = float(np.linalg.norm(vb_i))
            if surfaces and total_wing_area > 0.0 and v_i > 2.0:
                alpha_i = math.atan2(-float(vb_i[2]), max(1.0, float(vb_i[0])))
                alpha_lim = max(-0.28, min(0.28, alpha_i))
                qi = 0.5 * rho * v_i * v_i
                cl_i = max(-1.2, min(1.6, aero_cl0 + mean_cla * alpha_lim))
                lift_i = qi * total_wing_area * cl_i
                cd_i = 0.025 + 0.045 * cl_i * cl_i
                drag_i = qi * total_wing_area * cd_i
                f_aero_i = np.array([-drag_i, 0.0, lift_i], dtype=float)
                inv_2v = 1.0 / (2.0 * max(4.0, v_i))
                ref_span = float(surfaces[0].get("span_m", 1.5))
                rc = ref_chord if ref_chord is not None else 0.25
                m_pitch_i = -dx_np * (lift_i - aero_lift_trim) - 6.0 * qi * total_wing_area * (rc ** 2) * inv_2v * float(ob_i[1])
                t_aero_i = np.array(
                    [
                        -0.45 * qi * total_wing_area * (ref_span ** 2) * inv_2v * float(ob_i[0]),
                        m_pitch_i,
                        -0.18 * qi * total_wing_area * (ref_span ** 2) * inv_2v * float(ob_i[2]),
                    ],
                    dtype=float,
                )
            else:
                f_aero_i = np.zeros(3, dtype=float)
                t_aero_i = np.zeros(3, dtype=float)
            return body.derivs(x_cur, w_step[0:3] + f_aero_i, w_step[3:6] + t_aero_i, gravity=True)

        for ss in range(sub_steps):
            state = rk4_step(_rhs, idx * dt_s + ss * h_sub, state, h_sub)
            state[6:10] = normalize(state[6:10])
        if not np.all(np.isfinite(state)):
            limit_events.append("NONFINITE_STATE_DURING_RK4")
            return _failure_result(
                name=name,
                status="NUMERICAL_INSTABILITY_NONFINITE_STATE",
                input_valid=True,
                geometry_valid=True,
                physical_model_available=True,
                surface_count=len(surfaces),
                effector_count=n_eff,
                notes=limit_events,
            )
        max_alt_err = max(max_alt_err, abs(20.0 - float(state[2])))

    tracking_within_tolerance = bool(max_alt_err < 3.0)
    verdict_breakdown = {
        "input_valid": True,
        "geometry_valid": True,
        "physical_model_available": True,
        "mathematical_feasibility": trim_feasible,
        "numerical_execution": "COMPLETED",
        "numerical_convergence": lsq_ok,
        "modeled_operating_limit_events": limit_events,
        "scientific_qualification": "REDUCED_ORDER_UNQUALIFIED",
        "independent_physical_validation": "UNVALIDATED",
    }
    return {
        "schema_version": "1.0",
        "solver": "Universal_Invention_6DoF_Bounded_Allocator",
        "allocation_solver": ("scipy.optimize.bounded_lsq_with_aggregate_limit"
                              if propulsion_budget is not None else "scipy.optimize.lsq_linear_bounded"),
        "source_mode": source_mode,
        **trace_extra,
        "invention_name": name,
        "status": "COMPLETED_REDUCED_ORDER_EXPLORATION",
        "input_valid": True,
        "geometry_valid": True,
        "physical_model_available": True,
        "propulsion_feasibility_available": len(prescribed_actuators) == 0,
        "mathematical_feasibility": trim_feasible,
        "numerical_execution": "COMPLETED",
        "numerical_convergence": lsq_ok,
        "modeled_operating_limit_events": limit_events,
        "scientific_qualification": "REDUCED_ORDER_UNQUALIFIED",
        "independent_physical_validation": "UNVALIDATED",
        "verdict_breakdown": verdict_breakdown,
        "prescribed_mathematical_actuators": prescribed_actuators,
        "prescribed_kinematic_nodes": prescribed_motion_nodes,
        "efficiency_or_power_inferred": len(prescribed_actuators) == 0,
        "dynamic_controllability_established": False,
        "physical_propulsion_validated": False,
        "control_authority_note": "Matrix rank and static trim feasibility do not establish dynamic controllability or physical thrust availability.",
        "mass_properties_provenance": mass_provenance,
        "reduced_order_assumptions_present": bool(assumption_disclosures),
        "assumption_disclosures": assumption_disclosures,
        "component_identities": component_identities,
        "surface_count": len(surfaces),
        "effector_count": n_eff,
        "total_mass_kg": round(total_mass_kg, 4),
        "cg_m": [round(float(v), 4) for v in cg_m],
        "inertia_tensor_kg_m2": [[round(float(x), 6) for x in row] for row in inertia],
        "inertia_diag_kg_m2": [round(float(inertia[i, i]), 4) for i in range(3)],
        "neutral_point_x_m": None if x_np_m is None else round(x_np_m, 4),
        "static_margin_pct": None if static_margin_pct is None else round(static_margin_pct, 2),
        "control_rank_6dof": rank_6dof,
        "control_rank_attitude_vert": rank_4dof,
        "trim_force_residual_n": round(f_res_n, 4),
        "trim_moment_residual_nm": round(m_res_nm, 4),
        "trim_residual_dimensionless": round(dimless_trim_err, 6),
        "trim_residual_norm": round(dimless_trim_err, 6),
        "trim_feasible": trim_feasible,
        "effector_trim_commands": [round(float(v), 3) for v in u_trim],
        **({"max_allocated_propulsion_n": max_allocated_propulsion_n}
           if propulsion_budget is not None else {}),
        "flight_max_alt_error_m": round(max_alt_err, 3),
        "final_altitude_m": round(float(state[2]), 2),
        "invention_flyable": bool(trim_feasible and tracking_within_tolerance),
        "deprecated_note": "'invention_flyable' is a deprecated compatibility alias for reduced-order mathematical trim + RK4 altitude tracking only; not physical airworthiness.",
    }
