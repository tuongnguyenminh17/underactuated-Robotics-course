"""Kiểm tra thư viện cartpole. Chạy:  python -m pytest tests"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
import cartpole as cp  # noqa: E402


def _err_to_upright(s):
    e = np.asarray(s, float) - cp.UPRIGHT
    e[1] = cp.wrap_angle(e[1])
    return np.linalg.norm(e)


def test_f_matches_manipulator_form():
    rng = np.random.default_rng(0)
    for _ in range(100):
        s, u = rng.uniform(-3, 3, 4), rng.uniform(-20, 20)
        M, C, tau_g, B = cp.manipulator_matrices(s)
        qdd = np.linalg.solve(M, tau_g + B[:, 0] * u - C @ s[2:])
        assert np.allclose(qdd, cp.f(s, u)[2:], atol=1e-12)


def test_f_vectorized():
    S = np.random.default_rng(1).uniform(-2, 2, (10, 4))
    U = np.linspace(-5, 5, 10)
    F = cp.f(S, U)
    for i in range(10):
        assert np.allclose(F[i], cp.f(S[i], U[i]))


def test_equilibria():
    assert np.allclose(cp.f(cp.UPRIGHT, 0.0), 0, atol=1e-12)
    assert np.allclose(cp.f(cp.DOWN, 0.0), 0)


def test_energy_conservation_rk4_vs_euler():
    s0 = [0, 1.0, 0, 0]
    _, S, _ = cp.simulate(s0, None, T=10, dt=0.01, method="rk4")
    _, S_e, _ = cp.simulate(s0, None, T=10, dt=0.01, method="euler")
    E0 = cp.energy(S[0])
    assert abs(cp.energy(S[-1]) - E0) < 1e-5
    assert abs(cp.energy(S_e[-1]) - E0) > 1.0


def test_linearization():
    A, B = cp.linearize_upright()
    An, Bn = cp.numerical_jacobians(cp.UPRIGHT)
    assert np.allclose(A, An, atol=1e-6) and np.allclose(B, Bn, atol=1e-6)
    eig = np.sort(np.linalg.eigvals(A).real)
    assert np.allclose(eig, [-4.6456, 0, 0, 4.6456], atol=1e-3)
    assert cp.is_controllable(A, B)


def test_lqr_default_gain_and_balance():
    c = cp.LQRController()
    assert np.allclose(c.K.ravel(), [-10.0, 288.3, -19.2, 62.8], atol=0.1)
    _, S, U = cp.simulate([0, np.pi - 0.3, 0, 0], c, T=10)
    assert _err_to_upright(S[-1]) < 0.01
    assert 80 < np.abs(U).max() < 95


def test_lqr_gain_lower_bound():
    # Điều kiện cần cho ổn định: K_theta > (mc+mp) g + |K_x| l  (xem ex03)
    p = cp.DEFAULT
    for R in [0.1, 1, 100, 1e4]:
        K = cp.LQRController(R=R).K.ravel()
        assert K[1] > (p.mc + p.mp) * p.g + abs(K[0]) * p.l


@pytest.mark.parametrize("u_max", [None, 50, 30, 20, 10])
def test_swingup_and_balance_succeeds(u_max):
    _, S, _ = cp.simulate([0, 0.1, 0, 0], cp.SwingUpAndBalance(), T=25, u_max=u_max)
    assert _err_to_upright(S[-1]) < 0.05


def test_swingup_fails_with_tiny_force():
    _, S, _ = cp.simulate([0, 0.1, 0, 0], cp.SwingUpAndBalance(), T=25, u_max=5)
    assert _err_to_upright(S[-1]) > 0.5


def test_energy_shaping_decreases_energy_error():
    ctrl = cp.EnergySwingUp(k_p=0.0, k_d=0.0)
    _, S, _ = cp.simulate([0, 0.1, 0, 0], ctrl, T=10)
    err = np.abs(cp.pole_energy(S) - ctrl.E_d)
    assert err[-1] < 0.05 * err[0]


def test_swingup_needs_perturbation():
    _, S, U = cp.simulate([0, 0, 0, 0], cp.EnergySwingUp(), T=3)
    assert np.allclose(S, 0) and np.allclose(U, 0)


def test_basin_fraction():
    th = np.linspace(np.pi - 1.5, np.pi + 1.5, 41)
    thd = np.linspace(-5, 5, 41)
    TH, THD = np.meshgrid(th, thd)
    S0 = np.zeros((TH.size, 4))
    S0[:, 1], S0[:, 3] = TH.ravel(), THD.ravel()
    _, conv = cp.simulate_lqr_batch(S0, cp.LQRController().K, T=6)
    assert 0.2 < conv.mean() < 0.32


def test_checks_accept_reference():
    A, B = cp.linearize_upright()
    K, _ = cp.lqr(A, B, np.eye(4), 1.0)
    assert cp.checks.check_dynamics(cp.f)
    assert cp.checks.check_AB(A, B)
    assert cp.checks.check_lqr_gain(K, np.eye(4), 1.0)
    assert cp.checks.check_closed_loop_stable(A, B, K)
    assert not cp.checks.check_dynamics(lambda s, u: np.zeros(4))
