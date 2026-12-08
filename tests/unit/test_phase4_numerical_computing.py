"""Phase 4 mathematical and numerical computing verification fixtures (Section 12).

Verifies existing Python numerical routines:
- Fixed-step RK4 O(dt^4) order on dy/dt = -k y and adaptive solve_ivp agreement
- Piecewise linear interpolation (PlaneKnots) and fail-closed support checks
- Central finite-difference O(h^2) truncation order and floating-point cancellation boundary
- 2-point Gauss-Legendre quadrature exactness on integral_0^1 x^2 dx = 1/3
- Generalized symmetric eigenpair residual ||K v - lambda M v||_2 verification
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from physics.aerodynamics.axial_prop import AxialEnvelopeError, PlaneKnots
from physics.integration.rk4 import integrate_fixed
from physics.integration.scipy_solver import integrate_ivp


def test_rk4_and_ivp_exponential_decay_fourth_order() -> None:
    k = 1.75
    y0 = np.array([2.5], dtype=float)
    t0, t1 = 0.0, 1.6
    y_exact = float(y0[0] * math.exp(-k * (t1 - t0)))

    def rhs(_t: float, y: np.ndarray) -> np.ndarray:
        return -k * y

    dts = [0.2, 0.1, 0.05]
    errors = []
    for dt in dts:
        times, states = integrate_fixed(rhs, y0, t0, t1, dt)
        assert abs(float(times[-1]) - t1) < 1e-12
        errors.append(abs(float(states[-1, 0]) - y_exact))

    order_1 = math.log(errors[0] / errors[1], 2.0)
    order_2 = math.log(errors[1] / errors[2], 2.0)
    assert 3.85 < order_1 < 4.25
    assert 3.90 < order_2 < 4.20

    t_ivp, y_ivp = integrate_ivp(rhs, y0, t0, t1, rtol=1e-11, atol=1e-13)
    assert abs(float(t_ivp[-1]) - t1) < 1e-12
    assert abs(float(y_ivp[-1, 0]) - y_exact) < 1e-10

    with pytest.raises(ValueError, match="dt must be > 0"):
        integrate_fixed(rhs, y0, t0, t1, 0.0)


def test_plane_knots_linear_interpolation_and_support_contract() -> None:
    knots = PlaneKnots(knots=((0.0, 0.12, 0.050), (0.5, 0.07, 0.040), (1.0, -0.02, 0.020)))
    ct, cp = knots.interpolate(0.25)
    assert abs(ct - 0.095) < 1e-12
    assert abs(cp - 0.045) < 1e-12

    with pytest.raises(AxialEnvelopeError):
        knots.interpolate(-0.01)
    with pytest.raises(AxialEnvelopeError):
        knots.interpolate(1.01)
    with pytest.raises(ValueError, match="strictly increasing"):
        PlaneKnots(knots=((0.5, 0.1, 0.04), (0.5, 0.2, 0.05)))


def test_central_difference_order_and_cancellation_and_gauss_quadrature() -> None:
    x = 1.1
    f = math.sin
    df_exact = math.cos(x)

    errs = []
    for h in [0.1, 0.05, 0.025]:
        df_fd = (f(x + h) - f(x - h)) / (2.0 * h)
        errs.append(abs(df_fd - df_exact))
    order = math.log(errs[0] / errs[1], 2.0)
    assert 1.95 < order < 2.05

    # Sub-ulp cancellation degradation at h = 1e-15 shows floating-point step limit
    h_tiny = 1e-15
    err_tiny = abs(((f(x + h_tiny) - f(x - h_tiny)) / (2.0 * h_tiny)) - df_exact)
    assert err_tiny > errs[2]

    # 2-point Gauss-Legendre on [0, 1] for x^2 (exact for polynomials up to degree 3)
    xi = 1.0 / math.sqrt(3.0)
    gp = [0.5 * (1.0 - xi), 0.5 * (1.0 + xi)]
    gw = [0.5, 0.5]
    integral = sum(w * (p**2) for p, w in zip(gp, gw))
    assert abs(integral - (1.0 / 3.0)) < 1e-15


def test_generalized_symmetric_eigenpair_residual() -> None:
    k_mat = np.array([[6.0, -2.0, 0.5], [-2.0, 5.0, -1.0], [0.5, -1.0, 4.0]], dtype=float)
    m_mat = np.diag([2.0, 1.5, 1.0])
    m_inv_sqrt = np.diag(1.0 / np.sqrt(np.diag(m_mat)))
    a_std = m_inv_sqrt @ k_mat @ m_inv_sqrt
    evals, u_vecs = np.linalg.eigh(a_std)
    v_vecs = m_inv_sqrt @ u_vecs

    for idx, lam in enumerate(evals):
        v = v_vecs[:, idx]
        r_eig = k_mat @ v - lam * (m_mat @ v)
        norm_rel = float(np.linalg.norm(r_eig)) / (float(np.linalg.norm(k_mat)) + abs(float(lam)) * float(np.linalg.norm(m_mat)))
        assert norm_rel < 1e-14
