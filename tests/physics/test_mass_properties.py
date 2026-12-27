"""Verification of mass-property assembly against known parallel-axis cases."""

import numpy as np
import pytest

from geometry.primitives import box_inertia
from physics.dynamics.mass_properties import Part, assemble_mass_properties


def test_two_point_masses_cog_and_inertia():
    """Two 1 kg masses at x = ±0.5 m: CoG at origin, Iyy = Izz = 0.5 kg·m²,
    Ixx = 0 (idealized dumbbell — rotation about the rod axis is free)."""
    parts = [
        Part(name="m1", mass_kg=1.0, position_m=[0.5, 0, 0]),
        Part(name="m2", mass_kg=1.0, position_m=[-0.5, 0, 0]),
    ]
    props = assemble_mass_properties(parts)
    assert props.mass_kg == 2.0
    assert np.allclose(props.cog_m, 0.0)
    assert np.allclose(props.inertia_about_cog, np.diag([0.0, 0.5, 0.5]), atol=1e-12)


def test_box_inertia_known_value():
    inertia = box_inertia(1.2, 0.4, 0.4, 0.05)
    expected_xx = 1.2 / 12.0 * (0.4**2 + 0.05**2)  # 0.01625
    expected_zz = 1.2 / 12.0 * (0.4**2 + 0.4**2)  # 0.032
    assert np.allclose(inertia, np.diag([expected_xx, expected_xx, expected_zz]))


def test_single_part_inertia_at_own_cog():
    """When the assembly CoG coincides with the part CoG, no transfer term applies."""
    own = box_inertia(2.0, 0.3, 0.3, 0.3)
    props = assemble_mass_properties(
        [Part(name="b", mass_kg=2.0, position_m=[0.1, 0.2, 0.3], inertia_about_own_cog=own)]
    )
    assert np.allclose(props.inertia_about_cog, own, atol=1e-14)
    assert np.allclose(props.cog_m, [0.1, 0.2, 0.3])


def test_parallel_axis_transfer_in_multi_part_assembly():
    """A point mass + displaced box: hand-computed parallel-axis terms must match."""
    mass_box, side = 2.0, 0.3
    m_point = 3.0
    d_box = np.array([0.3, -0.2, 0.1])
    own = box_inertia(mass_box, side, side, side)
    parts = [
        Part(name="point", mass_kg=m_point, position_m=[0, 0, 0]),
        Part(name="box", mass_kg=mass_box, position_m=d_box, inertia_about_own_cog=own),
    ]
    props = assemble_mass_properties(parts)

    total = mass_box + m_point
    cog = mass_box * d_box / total
    assert np.allclose(props.cog_m, cog, atol=1e-14)

    d_box_cg = d_box - cog
    expected = (
        own
        + mass_box * (np.dot(d_box_cg, d_box_cg) * np.eye(3) - np.outer(d_box_cg, d_box_cg))
        + m_point * (np.dot(cog, cog) * np.eye(3) - np.outer(cog, cog))
    )
    assert np.allclose(props.inertia_about_cog, expected, atol=1e-12)


def test_example_quad_inertia_zz_matches_hand_calculation():
    """Example 2 kg quad: Izz = frame 0.032 + 4 motors 0.1 kg at 0.25√2 arm
    (0.05) + battery on-axis (0) = 0.082 kg·m²."""
    from aeroforge_schemas.design import DroneDesign
    from physics.dynamics.design_adapter import build_multirotor
    from pathlib import Path

    path = (
        Path(__file__).resolve().parents[2]
        / "data"
        / "designs"
        / "quad_example_2kg.json"
    )
    design = DroneDesign.model_validate_json(path.read_text(encoding="utf-8"))
    _, props = build_multirotor(design)
    assert props.mass_kg == pytest.approx(2.0, abs=1e-12)
    assert np.allclose(props.cog_m, 0.0, atol=1e-12)
    assert props.inertia_about_cog[2, 2] == pytest.approx(0.082, rel=1e-9)


def test_triangle_inequality_violation_raises():
    """A part with impossible principal moments (0.5, 0.5, 5) must fail closed."""
    parts = [
        Part(
            name="impossible",
            mass_kg=1.0,
            position_m=[0, 0, 0],
            inertia_about_own_cog=np.diag([0.5, 0.5, 5.0]),
        )
    ]
    with pytest.raises(ValueError, match="triangle"):
        assemble_mass_properties(parts)


def test_negative_inertia_eigenvalue_raises():
    parts = [
        Part(
            name="negative",
            mass_kg=1.0,
            position_m=[0, 0, 0],
            inertia_about_own_cog=np.diag([0.1, 0.1, -0.1]),
        )
    ]
    with pytest.raises(ValueError, match="non-physical"):
        assemble_mass_properties(parts)


@pytest.mark.parametrize("scale", [1e-16, 1.0, 1e12])
@pytest.mark.parametrize("moments, reason", [
    ([-1, 1, 1], "negative eigenvalue"),
    ([1, 1, 3], "triangle"),
])
def test_valid_body_cannot_mask_impossible_component_inertia(scale, moments, reason):
    invalid = Part("arm", 1, [0, 0, 0], np.diag(moments) * scale)
    body = Part("body", 1, [0, 0, 0], np.eye(3) * (10 * scale))
    with pytest.raises(ValueError, match=reason):
        assemble_mass_properties([body, invalid])
    result = assemble_mass_properties([body, Part("unused", 1, [0, 0, 0], invalid.inertia_about_own_cog, suppressed=True)])
    np.testing.assert_allclose(result.principal_moments, np.full(3, 10 * scale), atol=0)


def test_tiny_inertia_uses_its_own_scale_for_symmetry_and_triangle_checks():
    with pytest.raises(ValueError, match="symmetric"):
        Part("skew", 1, [0, 0, 0], np.array([[1, .1, 0], [0, 1, 0], [0, 0, 1]]) * 1e-14)
    disk = Part("disk", 1, [0, 0, 0], np.diag([1, 1, 2]) * 1e-14)
    np.testing.assert_allclose(assemble_mass_properties([disk]).principal_moments, [1e-14, 1e-14, 2e-14], atol=0)


def test_finite_components_cannot_publish_overflowed_assembly_properties():
    heavy = Part("heavy", 1e308, [0, 0, 0], np.eye(3))
    with pytest.raises(ValueError, match="finite"):
        assemble_mass_properties([heavy, heavy])


def test_zero_total_mass_raises():
    with pytest.raises(ValueError):
        assemble_mass_properties(
            [Part(name="a", mass_kg=0.0, position_m=[0, 0, 0])]
        )


def test_asymmetric_inertia_tensor_raises():
    with pytest.raises(ValueError, match="symmetric"):
        Part(
            name="skew",
            mass_kg=1.0,
            position_m=[0, 0, 0],
            inertia_about_own_cog=np.array([[0.1, 0.01, 0], [0, 0.1, 0], [0, 0, 0.1]]),
        )


def test_f1_analytical_solid_rotated_instances_suppressed_visibility_and_unknown():
    """F1 Section E: 0.2x0.1x0.05 m @ 1000 kg/m3 analytical box, 90-deg rotation, suppression & visibility invariance."""
    dx, dy, dz, rho = 0.200, 0.100, 0.050, 1000.0
    m = dx * dy * dz * rho
    assert m == pytest.approx(1.0, rel=1e-12)
    i_own = box_inertia(m, dx, dy, dz)
    assert np.allclose(np.diag(i_own), [1.0 / 960.0, 17.0 / 4800.0, 1.0 / 240.0], atol=1e-12)

    q_z90 = (np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5))
    p1 = Part(name="b1", mass_kg=m, position_m=[0.30, 0.0, 0.0], inertia_about_own_cog=i_own)
    p2 = Part(name="b2", mass_kg=m, position_m=[-0.30, 0.40, 0.0], inertia_about_own_cog=i_own, orientation_wxyz=q_z90)
    p_hidden = Part(name="vis_off", mass_kg=0.5, position_m=[0.0, 0.0, 0.2], inertia_about_own_cog=np.eye(3) * 0.01, visible=False)
    p_sup = Part(name="sup", mass_kg=99.0, position_m=[2.0, 0.0, 0.0], suppressed=True)

    props_vis = assemble_mass_properties([p1, p2, p_hidden, p_sup])
    p_hidden_on = Part(name="vis_off", mass_kg=0.5, position_m=[0.0, 0.0, 0.2], inertia_about_own_cog=np.eye(3) * 0.01, visible=True)
    props_vis_on = assemble_mass_properties([p1, p2, p_hidden_on])
    assert props_vis.mass_kg == pytest.approx(props_vis_on.mass_kg, abs=1e-12)
    assert np.allclose(props_vis.cog_m, props_vis_on.cog_m, atol=1e-12)
    assert np.allclose(props_vis.inertia_about_cog, props_vis_on.inertia_about_cog, atol=1e-12)

    props_2 = assemble_mass_properties([p1, p2])
    assert props_2.mass_kg == pytest.approx(2.0, rel=1e-12)
    assert np.allclose(props_2.cog_m, [0.0, 0.20, 0.0], atol=1e-12)
    # p2 rotated 90 deg around Z swaps Ixx and Iyy
    i_rot_exp = np.diag([i_own[1, 1], i_own[0, 0], i_own[2, 2]])
    d1 = np.array([0.30, -0.20, 0.0])
    d2 = np.array([-0.30, 0.20, 0.0])
    i_exp = (
        i_own + m * (np.dot(d1, d1) * np.eye(3) - np.outer(d1, d1))
        + i_rot_exp + m * (np.dot(d2, d2) * np.eye(3) - np.outer(d2, d2))
    )
    assert np.allclose(props_2.inertia_about_cog, i_exp, atol=1e-12)

    with pytest.raises(ValueError, match="unknown"):
        Part(name="unk", mass_kg=0.0, position_m=[0, 0, 0], mass_known=False)
