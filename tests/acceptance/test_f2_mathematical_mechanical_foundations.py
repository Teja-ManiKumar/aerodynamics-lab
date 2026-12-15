"""Foundation Phase F2 Python verification tests: constraints, scaling invariance, kinematics, and rigid-body conservation."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from geometry.mechanical_mates import solve_mechanical_mates
from geometry.primitives import box_inertia
from physics.dynamics.mass_properties import Part, assemble_mass_properties
from physics.dynamics.quaternion import rotate
from physics.dynamics.rigid_body import RigidBody, make_state, normalize_state, unpack_state

REPO_ROOT = Path(__file__).resolve().parents[2]


def test_f2_unconstrained_vs_grounded_and_mixed_dof() -> None:
    res_free = solve_mechanical_mates({
        "bodies": [{"id": "free_body", "grounded": False, "mass_kg": 1.5}],
        "mates": [],
    })
    assert res_free["independent_dof"] == 6
    assert res_free["disconnected_free_dof"] == 6
    assert res_free["mechanism_dof"] == 0

    res_gnd = solve_mechanical_mates({
        "bodies": [{"id": "ground_body", "grounded": True, "mass_kg": 1.5}],
        "mates": [],
    })
    assert res_gnd["independent_dof"] == 0
    assert res_gnd["disconnected_free_dof"] == 0

    res_mix = solve_mechanical_mates({
        "bodies": [
            {"id": "base", "grounded": True},
            {"id": "arm", "grounded": False},
            {"id": "loose", "grounded": False},
        ],
        "mates": [
            {
                "id": "rev1",
                "kind": "revolute",
                "parent_body": "base",
                "child_body": "arm",
                "anchor_parent_m": [0.1, 0.0, 0.0],
                "anchor_child_m": [-0.1, 0.0, 0.0],
                "axis_local": [0.0, 0.0, 1.0],
            }
        ],
    })
    assert res_mix["mechanism_dof"] == 1
    assert res_mix["disconnected_free_dof"] == 6
    assert res_mix["independent_dof"] == 7
    assert res_mix["mate_states"][0]["reaction_loads_available"] is False
    assert res_mix["mate_states"][0]["reaction_model_status"] == "UNAVAILABLE_KINEMATIC_ONLY"
    assert res_mix["mate_states"][0]["reaction_force_n"] is None


def test_f2_mechanical_mates_scale_invariance_and_redundant_loops() -> None:
    # Check 1e-3 .. 1e3 scaling invariance of constraint rank & overconstrained 4-bar detection
    for scale in (1e-3, 1.0, 1e3):
        res_chain = solve_mechanical_mates({
            "bodies": [
                {"id": "b0", "grounded": True, "half_extents_m": [0.1 * scale, 0.1 * scale, 0.05 * scale]},
                {"id": "b1", "grounded": False, "half_extents_m": [0.2 * scale, 0.05 * scale, 0.02 * scale]},
                {"id": "b2", "grounded": False, "half_extents_m": [0.2 * scale, 0.05 * scale, 0.02 * scale]},
            ],
            "mates": [
                {
                    "id": "j1",
                    "kind": "revolute",
                    "parent_body": "b0",
                    "child_body": "b1",
                    "anchor_parent_m": [0.5 * scale, 0.0, 0.0],
                    "anchor_child_m": [-0.25 * scale, 0.0, 0.0],
                    "axis_local": [0.0, 0.0, 1.0],
                    "drive_value": 15.0,
                },
                {
                    "id": "j2",
                    "kind": "revolute",
                    "parent_body": "b1",
                    "child_body": "b2",
                    "anchor_parent_m": [0.25 * scale, 0.0, 0.0],
                    "anchor_child_m": [-0.25 * scale, 0.0, 0.0],
                    "axis_local": [0.0, 0.0, 1.0],
                    "drive_value": -15.0,
                },
            ],
        })
        assert res_chain["independent_dof"] == 2
        assert res_chain["redundant_constraints"] == 0
        assert res_chain["valid"] is True

        # Redundant second rigid closure over identical ground->b1 hinge path
        res_over = solve_mechanical_mates({
            "bodies": [
                {"id": "b0", "grounded": True, "half_extents_m": [0.1 * scale, 0.1 * scale, 0.05 * scale]},
                {"id": "b1", "grounded": False, "half_extents_m": [0.2 * scale, 0.05 * scale, 0.02 * scale]},
            ],
            "mates": [
                {
                    "id": "m1",
                    "kind": "rigid",
                    "parent_body": "b0",
                    "child_body": "b1",
                    "anchor_parent_m": [0.2 * scale, 0.0, 0.0],
                    "anchor_child_m": [0.0, 0.0, 0.0],
                },
                {
                    "id": "m2",
                    "kind": "rigid",
                    "parent_body": "b0",
                    "child_body": "b1",
                    "anchor_parent_m": [0.2 * scale, 0.0, 0.0],
                    "anchor_child_m": [0.0, 0.0, 0.0],
                },
            ],
        })
        assert res_over["independent_dof"] == 0
        assert res_over["redundant_constraints"] == 6
        assert res_over["has_inconsistent_loop"] is False

    # Contradictory closure loop fails closed
    res_bad_loop = solve_mechanical_mates({
        "bodies": [
            {"id": "g", "grounded": True},
            {"id": "c", "grounded": False},
        ],
        "mates": [
            {
                "id": "c1",
                "kind": "rigid",
                "parent_body": "g",
                "child_body": "c",
                "anchor_parent_m": [0.1, 0.0, 0.0],
                "anchor_child_m": [0.0, 0.0, 0.0],
            },
            {
                "id": "c2",
                "kind": "rigid",
                "parent_body": "g",
                "child_body": "c",
                "anchor_parent_m": [0.3, 0.0, 0.0],
                "anchor_child_m": [0.0, 0.0, 0.0],
            },
        ],
    })
    assert res_bad_loop["has_inconsistent_loop"] is True
    assert res_bad_loop["max_loop_error_mm"] > 100.0
    assert res_bad_loop["valid"] is False


def test_f2_python_rigid_body_torque_free_full_tensor_conservation() -> None:
    p1 = Part(
        name="box1",
        mass_kg=1.2,
        inertia_about_own_cog=box_inertia(1.2, 0.4, 0.2, 0.1),
        position_m=np.array([0.25, -0.10, 0.05]),
        orientation_wxyz=(math.cos(0.25), math.sin(0.25) / math.sqrt(2.0), math.sin(0.25) / math.sqrt(2.0), 0.0),
    )
    p2 = Part(
        name="box2",
        mass_kg=0.8,
        inertia_about_own_cog=box_inertia(0.8, 0.3, 0.15, 0.08),
        position_m=np.array([-0.375, 0.15, -0.075]),
    )
    assembled = assemble_mass_properties([p1, p2])
    inertia_mat = np.array(assembled.inertia_about_cog, dtype=float)
    assert np.max(np.abs(inertia_mat - np.diag(np.diag(inertia_mat)))) > 1e-3

    rb = RigidBody(mass_kg=assembled.mass_kg, inertia_about_cog=inertia_mat)
    s = make_state(
        r_world=np.array([0.0, 0.0, 0.0]),
        v_world=np.array([0.5, -0.2, 0.1]),
        q_bw=np.array([1.0, 0.0, 0.0, 0.0]),
        omega_body=np.array([0.4, 3.2, 0.7]),
    )
    z3 = np.zeros(3)
    _, v0, q0, w0 = unpack_state(s)
    h0 = rotate(q0, inertia_mat @ w0)
    ke0 = 0.5 * rb.mass_kg * float(v0 @ v0) + 0.5 * float(w0 @ (inertia_mat @ w0))

    dt = 0.001
    for _ in range(1000):
        k1 = rb.derivs(s, z3, z3, gravity=False)
        k2 = rb.derivs(s + 0.5 * dt * k1, z3, z3, gravity=False)
        k3 = rb.derivs(s + 0.5 * dt * k2, z3, z3, gravity=False)
        k4 = rb.derivs(s + dt * k3, z3, z3, gravity=False)
        s = normalize_state(s + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4))

    _, vf, qf, wf = unpack_state(s)
    hf = rotate(qf, inertia_mat @ wf)
    kef = 0.5 * rb.mass_kg * float(vf @ vf) + 0.5 * float(wf @ (inertia_mat @ wf))
    assert np.linalg.norm(hf - h0) < 1e-8
    assert abs(kef - ke0) < 1e-8
    assert abs(np.linalg.norm(qf) - 1.0) < 1e-12


def test_f2_canonical_task_registry_preserved() -> None:
    tasks_doc = json.loads((REPO_ROOT / "docs" / "planning" / "tasks.json").read_text(encoding="utf-8"))
    tasks = tasks_doc.get("tasks", [])
    done_cnt = sum(1 for t in tasks if t.get("status") == "done")
    assert len(tasks) == 150
    assert done_cnt == 81
