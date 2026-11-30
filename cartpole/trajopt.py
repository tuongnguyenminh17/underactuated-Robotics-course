"""Tối ưu quỹ đạo (direct collocation), TVLQR và MPC tuyến tính (Tedrake Ch.10, Ch.8).

Ba công cụ chính:
  - direct_collocation(...) : tìm quỹ đạo s(t), u(t) đi từ s_start tới s_goal,
                              tôn trọng |u| <= u_max và |x| <= x_max.
  - TVLQRTracker            : bộ điều khiển bám quỹ đạo (LQR biến thiên theo thời gian),
                              hết quỹ đạo thì giao cho LQR thường ở vị trí dựng.
  - LinearMPC               : MPC tuyến tính quanh vị trí dựng, có ràng buộc |u| <= u_max
                              và |x| <= x_max (ray có chiều dài hữu hạn); mỗi bước giải
                              lại một bài toán tối ưu nhỏ (receding horizon).

Chỉ dùng NumPy và SciPy.
"""
from dataclasses import dataclass

import numpy as np
from scipy.integrate import solve_ivp
from scipy.interpolate import CubicHermiteSpline
from scipy.linalg import expm
from scipy.optimize import lsq_linear, minimize

from .controllers import LQRController, _error
from .dynamics import f
from .linearize import UPRIGHT, linearize_upright
from .params import DEFAULT


# ---------------------------------------------------------------------------
# 1. Jacobian số, vector hóa theo các điểm nút
# ---------------------------------------------------------------------------
def jacobians_batch(S, U, p=DEFAULT, eps=1e-6):
    """A_k = df/ds, B_k = df/du tại N điểm cùng lúc.

    S : (N, 4), U : (N,)   ->   A : (N, 4, 4), B : (N, 4)
    """
    S = np.asarray(S, float)
    U = np.asarray(U, float)
    N = S.shape[0]
    A = np.zeros((N, 4, 4))
    for i in range(4):
        d = np.zeros(4)
        d[i] = eps
        A[:, :, i] = (f(S + d, U, p) - f(S - d, U, p)) / (2 * eps)
    B = (f(S, U + eps, p) - f(S, U - eps, p)) / (2 * eps)
    return A, B


# ---------------------------------------------------------------------------
# 2. Direct collocation (hình thang)
# ---------------------------------------------------------------------------
@dataclass
class Trajectory:
    """Kết quả tối ưu quỹ đạo."""
    t: np.ndarray        # (N+1,)  mốc thời gian của các điểm nút
    S: np.ndarray        # (N+1, 4) trạng thái tại điểm nút
    U: np.ndarray        # (N+1,)  lực tại điểm nút
    success: bool        # bộ giải có báo hội tụ không
    message: str         # thông báo của bộ giải
    cost: float          # chi phí  ∫ u^2 dt  (xấp xỉ hình thang)
    max_defect: float    # vi phạm động lực học lớn nhất trên các điểm nút
    n_iter: int          # số vòng lặp của bộ giải

    def u(self, t):
        """Lực danh định u0(t): nội suy tuyến tính giữa các điểm nút."""
        return np.interp(t, self.t, self.U)

    def s(self, t):
        """Trạng thái danh định s0(t): nội suy Hermite bậc 3 (dùng s và sdot = f tại nút)."""
        return self._spline()(np.clip(t, self.t[0], self.t[-1]))

    def _spline(self):
        if not hasattr(self, "_spl"):
            self._spl = CubicHermiteSpline(self.t, self.S, f(self.S, self.U), axis=0)
        return self._spl

    def open_loop(self):
        """Bộ điều khiển vòng hở: u = u0(t), không nhìn trạng thái."""
        return lambda t, s: float(self.u(t))


def collocation_defects(S, U, h, p=DEFAULT, method="hermite_simpson"):
    """Sai lệch động lực học (defect) giữa hai điểm nút liên tiếp.  Trả về (N, 4).

    Quỹ đạo thỏa động lực học (xấp xỉ) khi mọi defect bằng 0.

    method = "trapezoid" (hình thang, sai số O(h^2)):
        d_k = s_{k+1} - s_k - h/2 * (f_k + f_{k+1})
    method = "hermite_simpson" (Hermite-Simpson, sai số O(h^4)):
        s_m = (s_k + s_{k+1})/2 + h/8 * (f_k - f_{k+1})     (trạng thái ở giữa đoạn)
        u_m = (u_k + u_{k+1})/2
        d_k = s_{k+1} - s_k - h/6 * (f_k + 4 f(s_m, u_m) + f_{k+1})
    với f_k = f(s_k, u_k).
    """
    F = f(S, U, p)
    if method == "trapezoid":
        return S[1:] - S[:-1] - 0.5 * h * (F[1:] + F[:-1])
    Sm = 0.5 * (S[:-1] + S[1:]) + h / 8 * (F[:-1] - F[1:])
    Um = 0.5 * (U[:-1] + U[1:])
    Fm = f(Sm, Um, p)
    return S[1:] - S[:-1] - h / 6 * (F[:-1] + 4 * Fm + F[1:])


def defect_jacobians(S, U, h, p=DEFAULT, method="hermite_simpson"):
    """Đạo hàm của defect d_k theo s_k, s_{k+1}, u_k, u_{k+1} (giải tích, quy tắc dây chuyền).

    Trả về (dSk, dSk1, dUk, dUk1) có dạng (N, 4, 4), (N, 4, 4), (N, 4), (N, 4).
    Cung cấp Jacobian chính xác giúp SLSQP nhanh hơn rất nhiều so với sai phân số.
    """
    I4 = np.eye(4)
    A, B = jacobians_batch(S, U, p)
    Ak, Ak1, Bk, Bk1 = A[:-1], A[1:], B[:-1], B[1:]
    if method == "trapezoid":
        return -I4 - 0.5 * h * Ak, I4 - 0.5 * h * Ak1, -0.5 * h * Bk, -0.5 * h * Bk1
    F = f(S, U, p)
    Sm = 0.5 * (S[:-1] + S[1:]) + h / 8 * (F[:-1] - F[1:])
    Am, Bm = jacobians_batch(Sm, 0.5 * (U[:-1] + U[1:]), p)
    # s_m phụ thuộc s_k, s_{k+1}, u_k, u_{k+1};  f_m = f(s_m, u_m)
    dSk = -I4 - h / 6 * (Ak + 4 * Am @ (0.5 * I4 + h / 8 * Ak))
    dSk1 = I4 - h / 6 * (Ak1 + 4 * Am @ (0.5 * I4 - h / 8 * Ak1))
    dUk = -h / 6 * (Bk + 4 * (np.einsum("nij,nj->ni", Am, h / 8 * Bk) + 0.5 * Bm))
    dUk1 = -h / 6 * (Bk1 + 4 * (np.einsum("nij,nj->ni", Am, -h / 8 * Bk1) + 0.5 * Bm))
    return dSk, dSk1, dUk, dUk1


def direct_collocation(s_start, s_goal=UPRIGHT, T=4.0, N=40, u_max=None, x_max=None,
                       p=DEFAULT, guess=None, method="hermite_simpson", maxiter=500, tol=1e-8):
    """Tối ưu quỹ đạo bằng direct collocation + SLSQP.

    Biến quyết định: z = [s_0, ..., s_N, u_0, ..., u_N]   (5(N+1) số)
    Bài toán:
        min   h * sum u_k^2                      (năng lượng điều khiển)
        s.t.  d_k = 0,  k = 0..N-1               (động lực học)
              s_0 = s_start,  s_N = s_goal        (điều kiện biên)
              |u_k| <= u_max,  |x_k| <= x_max      (ràng buộc)

    guess  : Trajectory hoặc (S, U) làm điểm khởi đầu; mặc định nội suy tuyến tính.
    method : "hermite_simpson" (mặc định, chính xác) hoặc "trapezoid" (đơn giản).
    """
    s_start = np.asarray(s_start, float)
    s_goal = np.asarray(s_goal, float)
    h = T / N
    n = N + 1
    nS = 4 * n

    # --- điểm khởi đầu ---
    if guess is None:
        lam = np.linspace(0, 1, n)[:, None]
        S0 = (1 - lam) * s_start + lam * s_goal
        U0 = np.zeros(n)
    else:
        if isinstance(guess, Trajectory):
            tg = np.linspace(0, T, n)
            S0 = guess.s(tg * guess.t[-1] / T)
            U0 = guess.u(tg * guess.t[-1] / T)
        else:
            S0, U0 = (np.asarray(a, float) for a in guess)
    z0 = np.concatenate([S0.ravel(), U0])

    def split(z):
        return z[:nS].reshape(n, 4), z[nS:]

    # --- chi phí và gradient ---
    def cost(z):
        return h * np.sum(z[nS:] ** 2)

    def cost_grad(z):
        g = np.zeros_like(z)
        g[nS:] = 2 * h * z[nS:]
        return g

    # --- ràng buộc đẳng thức: defect + điều kiện biên ---
    def eq(z):
        S, U = split(z)
        return np.concatenate([collocation_defects(S, U, h, p, method).ravel(),
                               S[0] - s_start, S[-1] - s_goal])

    I4 = np.eye(4)

    def eq_jac(z):
        S, U = split(z)
        dSk, dSk1, dUk, dUk1 = defect_jacobians(S, U, h, p, method)
        J = np.zeros((4 * N + 8, z.size))
        for k in range(N):
            r = slice(4 * k, 4 * k + 4)
            J[r, 4 * k:4 * k + 4] = dSk[k]
            J[r, 4 * (k + 1):4 * (k + 1) + 4] = dSk1[k]
            J[r, nS + k] = dUk[k]
            J[r, nS + k + 1] = dUk1[k]
        J[4 * N:4 * N + 4, 0:4] = I4
        J[4 * N + 4:, nS - 4:nS] = I4
        return J

    # --- cận cho từng biến ---
    lo = np.full(z0.size, -np.inf)
    hi = np.full(z0.size, np.inf)
    if x_max is not None:
        lo[0:nS:4], hi[0:nS:4] = -x_max, x_max
    if u_max is not None:
        lo[nS:], hi[nS:] = -u_max, u_max
    bounds = [(None if a == -np.inf else a, None if b == np.inf else b) for a, b in zip(lo, hi)]
    z0 = np.clip(z0, lo, hi)

    res = minimize(cost, z0, jac=cost_grad, method="SLSQP", bounds=bounds,
                   constraints=[{"type": "eq", "fun": eq, "jac": eq_jac}],
                   options={"maxiter": maxiter, "ftol": tol})
    S, U = split(res.x)
    t = np.linspace(0, T, n)
    d = np.abs(eq(res.x)).max()
    return Trajectory(t=t, S=S.copy(), U=U.copy(), success=bool(res.success),
                      message=str(res.message), cost=float(cost(res.x)),
                      max_defect=float(d), n_iter=int(res.nit))


# ---------------------------------------------------------------------------
# 3. TVLQR: bám quỹ đạo
# ---------------------------------------------------------------------------
class TVLQRTracker:
    """Bám quỹ đạo danh định bằng LQR biến thiên theo thời gian (Tedrake Ch.8, Ch.10).

    Với e = s - s0(t):  u = u0(t) - K(t) e,   K(t) = R^-1 B(t)^T S(t),
    S(t) giải phương trình Riccati vi phân NGƯỢC thời gian:
        -dS/dt = Q + S A(t) + A(t)^T S - S B(t) R^-1 B(t)^T S,
    điều kiện cuối S(T) = S_lqr (nghiệm Riccati đại số tại vị trí dựng).
    Sau thời điểm T: dùng LQR thường để giữ thăng bằng.
    """

    def __init__(self, traj, Q=None, R=0.1, p=DEFAULT, n_grid=401):
        self.traj, self.p = traj, p
        self.Q = np.diag([10.0, 100.0, 1.0, 10.0]) if Q is None else np.asarray(Q, float)
        self.R = float(R)
        self.balance = LQRController(p=p)
        self.T = traj.t[-1]
        Sf = self.balance.S

        def riccati(t, y):
            s0 = traj.s(t)
            A, B = jacobians_batch(s0[None], np.array([traj.u(t)]), p)
            A, B = A[0], B[0][:, None]
            S = y.reshape(4, 4)
            dS = -(self.Q + S @ A + A.T @ S - S @ B @ B.T @ S / self.R)
            return dS.ravel()

        self.t_grid = np.linspace(self.T, 0, n_grid)
        sol = solve_ivp(riccati, (self.T, 0), Sf.ravel(), t_eval=self.t_grid,
                        rtol=1e-6, atol=1e-6)
        self.t_grid = sol.t[::-1]
        self.S_grid = sol.y.T[::-1].reshape(-1, 4, 4)
        s0 = traj.s(self.t_grid)
        A, B = jacobians_batch(s0, traj.u(self.t_grid), p)
        self.K_grid = np.einsum("nj,njk->nk", B, self.S_grid) / self.R   # (n, 4)

    def K(self, t):
        """Độ lợi K(t), nội suy tuyến tính trên lưới thời gian."""
        return np.array([np.interp(t, self.t_grid, self.K_grid[:, i]) for i in range(4)])

    def __call__(self, t, s):
        if t >= self.T:
            return self.balance(t, s)
        e = np.asarray(s, float) - self.traj.s(t)
        return float(self.traj.u(t) - self.K(t) @ e)


# ---------------------------------------------------------------------------
# 4. MPC tuyến tính có ràng buộc
# ---------------------------------------------------------------------------
def discretize(A, B, dt):
    """Rời rạc hóa giữ bậc không (ZOH): e_{k+1} = Ad e_k + Bd u_k."""
    n, m = A.shape[0], B.shape[1]
    M = np.zeros((n + m, n + m))
    M[:n, :n], M[:n, n:] = A, B
    E = expm(M * dt)
    return E[:n, :n], E[:n, n:]


class LinearMPC:
    """MPC tuyến tính quanh vị trí dựng, ràng buộc |u| <= u_max và (tùy chọn) |x| <= x_max.

    Mỗi dt_mpc giây, giải bài toán (dạng "condensed", biến là chuỗi lực U = u_0..u_{H-1}):
        min  sum_{k=1}^{H-1} e_k^T Q e_k dt + e_H^T P e_H + sum_k R u_k^2 dt
        s.t. e_{k+1} = Ad e_k + Bd u_k,   |u_k| <= u_max,   |x_k| <= x_max
    Vì e_k = Phi_k e_0 + Gamma_k U là tuyến tính theo U, chi phí là ||M U - b||^2:
      - chỉ có cận của u  -> scipy.optimize.lsq_linear (bình phương tối thiểu có cận)
      - có thêm cận của x -> bài toán QP nhỏ, giải bằng ADMM (xem _admm)
    Chỉ áp dụng u_0, giữ nó trong dt_mpc giây, rồi giải lại (receding horizon).
    """

    def __init__(self, horizon=30, dt_mpc=0.05, u_max=30.0, x_max=None, Q=None, R=1.0,
                 p=DEFAULT):
        self.H, self.dt, self.u_max, self.x_max, self.p = horizon, dt_mpc, u_max, x_max, p
        Q = np.diag([100.0, 10.0, 1.0, 1.0]) if Q is None else np.asarray(Q, float)
        P = LQRController(Q=Q, R=R, p=p).S       # chi phí cuối = nghiệm Riccati của LQR
        A, B = linearize_upright(p)
        Ad, Bd = discretize(A, B, dt_mpc)
        H = horizon
        # e_{k+1} = Phi[k] e0 + Gam[k] U     (k = 0..H-1)
        Phi = np.zeros((H, 4, 4))
        Gam = np.zeros((H, 4, H))
        Ak = np.eye(4)
        for k in range(H):
            Ak = Ad @ Ak
            Phi[k] = Ak
            if k > 0:
                Gam[k] = Ad @ Gam[k - 1]
            Gam[k, :, k] = Bd[:, 0]
        # Chi phí = ||W_k e_k||^2 + R dt ||U||^2  với W_k^T W_k = Q dt (k < H), = P (k = H)
        W = [np.linalg.cholesky(Q * dt_mpc).T] * (H - 1) + [np.linalg.cholesky(P).T]
        self._M = np.vstack([np.concatenate([W[k] @ Gam[k] for k in range(H)]),
                             np.sqrt(R * dt_mpc) * np.eye(H)])
        self._Px = np.concatenate([W[k] @ Phi[k] for k in range(H)])
        self.Phi, self.Gam = Phi, Gam
        self.reset()

    def reset(self):
        """Xóa trạng thái bên trong (gọi trước mỗi lần mô phỏng mới)."""
        self._t_next = -np.inf
        self._u = 0.0
        self._U_prev = np.zeros(self.H)
        self.last_plan = None

    def solve(self, e0):
        """Giải một lần: trả về chuỗi lực tối ưu U (H,) cho sai lệch ban đầu e0."""
        b = np.concatenate([-self._Px @ e0, np.zeros(self.H)])
        um = np.inf if self.u_max is None else self.u_max
        if self.x_max is None:
            return lsq_linear(self._M, b, bounds=(-um, um), method="bvls").x
        # Có cận của x: QP nhỏ  min U^T P U + 2 q^T U  với  lo <= C U <= hi,
        # trong đó C = [I; Gx] gom cả cận của u lẫn cận của x_k = cx + Gx U.
        return self._admm(self._M.T @ self._M, -self._M.T @ b, e0)

    def _admm(self, P, q, e0, iters=300, rho=1.0, sigma=1e-6):
        """Giải QP bằng ADMM (thuật toán của bộ giải OSQP), chỉ dùng NumPy.

        min 1/2 U^T (2P) U + (2q)^T U   s.t.  lo <= C U <= hi
        Nếu ràng buộc không thể thỏa (ví dụ ray quá ngắn), ADMM vẫn trả về một lời giải
        "gần thỏa nhất" sau số vòng lặp cố định, thay vì báo lỗi.
        """
        H = self.H
        um = np.inf if self.u_max is None else self.u_max
        Gx, cx = self.Gam[:, 0, :], self.Phi[:, 0, :] @ e0
        sc = (um if np.isfinite(um) else 1.0) / self.x_max      # cân bằng thang đo hai loại cận
        C = np.vstack([np.eye(H), sc * Gx])
        lo = np.r_[np.full(H, -um), sc * (-self.x_max - cx)]
        hi = np.r_[np.full(H, um), sc * (self.x_max - cx)]
        Pq, qq = 2 * P, 2 * q
        Kmat = Pq + sigma * np.eye(H) + rho * C.T @ C
        L = np.linalg.cholesky(Kmat)
        U = np.r_[self._U_prev[1:], self._U_prev[-1]]       # khởi động ấm từ kế hoạch trước
        z = np.clip(C @ U, lo, hi)
        y = np.zeros_like(z)
        for _ in range(iters):
            rhs = sigma * U - qq + C.T @ (rho * z - y)
            U = np.linalg.solve(L.T, np.linalg.solve(L, rhs))
            Cu = C @ U
            z_new = np.clip(Cu + y / rho, lo, hi)
            y = y + rho * (Cu - z_new)
            z = z_new
        return np.clip(U, -um, um)

    def predict(self, e0, U):
        """Dự báo sai lệch e_1..e_H của mô hình tuyến tính với chuỗi lực U.  Trả về (H, 4)."""
        return np.einsum("kij,j->ki", self.Phi, e0) + np.einsum("kij,j->ki", self.Gam, U)

    def __call__(self, t, s):
        if t >= self._t_next - 1e-9:          # đến lúc tính lại kế hoạch
            e0 = _error(s)
            U = self.solve(e0)
            self.last_plan = (t, e0, U)
            self._U_prev = U
            self._u = float(U[0])
            self._t_next = t + self.dt
        return self._u


def swing_guess(T, N, n_swings=2, s_start=None):
    """Điểm khởi đầu kiểu 'đánh đu' cho direct_collocation.

    theta(t) = -(pi t / T) * cos(2 pi n_swings t / T): dao động với biên độ tăng dần,
    kết thúc tại theta = -pi (cũng là vị trí dựng). Xe đứng yên, u = 0.
    Trả về (S, U, s_goal).
    """
    t = np.linspace(0, T, N + 1)
    w = 2 * np.pi * n_swings / T
    th = -(np.pi * t / T) * np.cos(w * t)
    thd = -(np.pi / T) * np.cos(w * t) + (np.pi * t / T) * w * np.sin(w * t)
    S = np.zeros((N + 1, 4))
    S[:, 1], S[:, 3] = th, thd
    if s_start is not None:
        S[0] = s_start
    return S, np.zeros(N + 1), np.array([0.0, th[-1], 0.0, 0.0])
