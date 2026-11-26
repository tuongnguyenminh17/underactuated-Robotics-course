"""Mô phỏng: tích phân ODE sdot = f(s, u) bằng Euler hoặc Runge-Kutta 4."""
import numpy as np

from .dynamics import f, wrap_angle
from .params import DEFAULT


def euler_step(s, u, dt, p=DEFAULT):
    """Một bước Euler hiện: s_{k+1} = s_k + dt * f(s_k, u)."""
    return s + dt * f(s, u, p)


def rk4_step(s, u, dt, p=DEFAULT):
    """Một bước Runge-Kutta bậc 4 (giữ u không đổi trong bước)."""
    k1 = f(s, u, p)
    k2 = f(s + 0.5 * dt * k1, u, p)
    k3 = f(s + 0.5 * dt * k2, u, p)
    k4 = f(s + dt * k3, u, p)
    return s + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)


def simulate(s0, controller=None, T=5.0, dt=0.01, p=DEFAULT, u_max=None,
             method="rk4", noise_std=0.0, seed=0):
    """Mô phỏng hệ kín.

    Tham số
    -------
    s0         : trạng thái đầu [x, theta, xdot, thetadot]
    controller : hàm u = controller(t, s), hoặc None (u = 0)
    T, dt      : thời gian mô phỏng và bước thời gian [s]
    u_max      : giới hạn lực |u| <= u_max (None = không giới hạn)
    method     : "rk4" hoặc "euler"
    noise_std  : độ lệch chuẩn nhiễu đo (cộng vào trạng thái mà bộ điều khiển
                 'nhìn thấy'; hệ thật không bị nhiễu). Số hoặc mảng (4,).
    seed       : hạt giống cho nhiễu

    Trả về
    ------
    t : (N+1,)     các mốc thời gian
    S : (N+1, 4)   trạng thái
    U : (N+1,)     lực điều khiển (phần tử cuối lặp lại phần tử kề cuối)
    """
    step = {"rk4": rk4_step, "euler": euler_step}[method]
    rng = np.random.default_rng(seed)
    n = int(round(T / dt))
    t = np.arange(n + 1) * dt
    S = np.zeros((n + 1, 4))
    U = np.zeros(n + 1)
    S[0] = s0
    for k in range(n):
        u = 0.0
        if controller is not None:
            s_meas = S[k] + noise_std * rng.standard_normal(4)
            u = float(controller(t[k], s_meas))
        if u_max is not None:
            u = float(np.clip(u, -u_max, u_max))
        U[k] = u
        S[k + 1] = step(S[k], u, dt, p)
    U[-1] = U[-2] if n > 0 else 0.0
    return t, S, U


def simulate_lqr_batch(S0, K, T=6.0, dt=0.01, p=DEFAULT, u_max=None,
                       s_goal=None, tol=0.05):
    """Mô phỏng ĐỒNG THỜI nhiều điều kiện đầu dưới luật LQR u = -K (s - s_goal).

    Dùng để quét vùng hút (bài 04): N điều kiện đầu chạy song song bằng
    phép toán mảng của NumPy, nhanh hơn rất nhiều so với vòng for.

    Trả về
    ------
    S_final   : (N, 4) trạng thái cuối
    converged : (N,) bool, True nếu trạng thái cuối cách s_goal < tol
                (góc được 'wrap' trước khi so sánh)
    """
    if s_goal is None:
        s_goal = np.array([0.0, np.pi, 0.0, 0.0])
    S = np.array(S0, dtype=float).copy()
    K = np.asarray(K, dtype=float).reshape(-1)
    n = int(round(T / dt))
    for _ in range(n):
        e = S - s_goal
        e[:, 1] = wrap_angle(e[:, 1])
        u = -e @ K
        if u_max is not None:
            u = np.clip(u, -u_max, u_max)
        S = rk4_step(S, u, dt, p)
        S[~np.isfinite(S)] = 1e6          # chặn tràn số khi bị phân kỳ
        S = np.clip(S, -1e6, 1e6)
    e = S - s_goal
    e[:, 1] = wrap_angle(e[:, 1])
    converged = np.linalg.norm(e, axis=1) < tol
    return S, converged
