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


# ---------------------------------------------------------------------------
# Bài 06: tối ưu quỹ đạo, TVLQR, MPC
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("method", ["trapezoid", "hermite_simpson"])
def test_defect_jacobians_match_finite_differences(method):
    rng = np.random.default_rng(0)
    S, U, h, eps = rng.normal(size=(6, 4)), 5 * rng.normal(size=6), 0.1, 1e-6
    dSk, dSk1, dUk, dUk1 = cp.defect_jacobians(S, U, h, method=method)
    for k in (1, 3):
        for i in range(4):
            Sp, Sm = S.copy(), S.copy()
            Sp[k, i] += eps
            Sm[k, i] -= eps
            num = (cp.collocation_defects(Sp, U, h, method=method)
                   - cp.collocation_defects(Sm, U, h, method=method)) / (2 * eps)
            assert np.allclose(num[k], dSk[k][:, i], atol=1e-7)
            assert np.allclose(num[k - 1], dSk1[k - 1][:, i], atol=1e-7)
        Up, Um = U.copy(), U.copy()
        Up[k] += eps
        Um[k] -= eps
        num = (cp.collocation_defects(S, Up, h, method=method)
               - cp.collocation_defects(S, Um, h, method=method)) / (2 * eps)
        assert np.allclose(num[k], dUk[k], atol=1e-7)
        assert np.allclose(num[k - 1], dUk1[k - 1], atol=1e-7)


def test_collocation_order_of_accuracy():
    t, S, U = cp.simulate([0.0, 2.0, 0.0, 0.0], None, T=2.0, dt=1e-4)
    errs = {"trapezoid": [], "hermite_simpson": []}
    Ns = [10, 20, 40, 80]
    for N in Ns:
        idx = np.linspace(0, len(t) - 1, N + 1).astype(int)
        for m in errs:
            errs[m].append(np.abs(cp.collocation_defects(S[idx], U[idx], 2.0 / N, method=m)).max())
    slope = {m: np.polyfit(np.log(2.0 / np.array(Ns)), np.log(e), 1)[0] for m, e in errs.items()}
    assert 2.5 < slope["trapezoid"] < 3.5            # sai số mỗi đoạn ~ h^3
    assert 4.0 < slope["hermite_simpson"] < 5.5      # sai số mỗi đoạn ~ h^5
    assert errs["hermite_simpson"][2] < 1e-4         # N = 40: rất nhỏ


def test_direct_collocation_unconstrained():
    tr = cp.direct_collocation([0, 0, 0, 0], cp.UPRIGHT, T=3.0, N=30)
    assert tr.success and tr.max_defect < 1e-8
    assert np.allclose(tr.S[0], 0) and np.allclose(tr.S[-1], cp.UPRIGHT)
    assert np.abs(tr.U).max() > 60                   # không giới hạn: cần lực lớn


@pytest.fixture(scope="module")
def traj30():
    S_g, U_g, goal = cp.swing_guess(5.0, 40, n_swings=2)
    return cp.direct_collocation([0, 0, 0, 0], goal, T=5.0, N=40, u_max=30, guess=(S_g, U_g))


def test_direct_collocation_force_limit(traj30):
    assert traj30.success and traj30.max_defect < 1e-8
    assert np.abs(traj30.U).max() <= 30 + 1e-9
    assert abs(traj30.cost - 1731) < 10


@pytest.mark.parametrize("p", [cp.DEFAULT, cp.CartPoleParams(mp=1.2)])
def test_tvlqr_stabilizes_swingup(traj30, p):
    goal = traj30.S[-1]
    t, S, U = cp.simulate([0, 0, 0, 0], cp.TVLQRTracker(traj30), T=7.0, u_max=30, p=p)
    e = S[-1] - goal
    e[1] = cp.wrap_angle(e[1])
    assert np.linalg.norm(e) < 0.05
    assert np.abs(S[:, 0]).max() < 0.5


def test_open_loop_fails(traj30):
    t, S, U = cp.simulate([0, 0, 0, 0], traj30.open_loop(), T=6.0)
    assert _err_to_upright(S[-1]) > 0.5


def test_mpc_unconstrained_close_to_lqr():
    e0 = np.array([0.1, 0.1, 0.0, 0.2])
    u_lqr = -(cp.LQRController().K @ e0)[0]
    u_mpc = cp.LinearMPC(horizon=100, dt_mpc=0.01, u_max=None).solve(e0)[0]
    assert abs(u_mpc - u_lqr) < 0.05 * abs(u_lqr)


def test_mpc_respects_rail():
    s0 = np.array([0.0, np.pi - 0.2, 0.0, 0.0])
    _, S_lqr, _ = cp.simulate(s0, cp.LQRController(), T=6.0, u_max=30)
    _, S_mpc, _ = cp.simulate(s0, cp.LinearMPC(horizon=40, u_max=30, x_max=0.5), T=6.0, u_max=30)
    assert np.abs(S_lqr[:, 0]).max() > 0.65
    assert np.abs(S_mpc[:, 0]).max() < 0.51
    assert _err_to_upright(S_mpc[-1]) < 0.05
