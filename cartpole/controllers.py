"""Các bộ điều khiển: LQR, swing-up bằng năng lượng, và bộ lai swing-up + LQR.

Mọi bộ điều khiển đều là đối tượng gọi được: u = ctrl(t, s).
"""
import numpy as np
from scipy.linalg import solve_continuous_are

from .dynamics import pole_energy, wrap_angle
from .linearize import UPRIGHT, linearize_upright
from .params import DEFAULT


def lqr(A, B, Q, R):
    """LQR liên tục: trả về (K, S) với u = -K e và S giải phương trình Riccati
         A^T S + S A - S B R^-1 B^T S + Q = 0,   K = R^-1 B^T S.
    """
    Q = np.atleast_2d(np.asarray(Q, dtype=float))
    R = np.atleast_2d(np.asarray(R, dtype=float))
    S = solve_continuous_are(A, B, Q, R)
    K = np.linalg.solve(R, B.T @ S)
    return K, S


def _error(s, s_goal=UPRIGHT):
    """Sai lệch so với điểm đích, góc được đưa về [-pi, pi)."""
    e = np.asarray(s, dtype=float) - s_goal
    e[1] = wrap_angle(e[1])
    return e


class LQRController:
    """u = -K (s - s*), với s* là vị trí dựng thẳng."""

    def __init__(self, Q=None, R=1.0, p=DEFAULT):
        self.p = p
        self.Q = np.diag([100.0, 10.0, 1.0, 1.0]) if Q is None else np.asarray(Q, float)
        self.R = np.atleast_2d(R).astype(float)
        self.A, self.B = linearize_upright(p)
        self.K, self.S = lqr(self.A, self.B, self.Q, self.R)

    def cost_to_go(self, s):
        """V(s) = e^T S e (ước lượng chi phí còn lại của mô hình tuyến tính)."""
        e = _error(s)
        return float(e @ self.S @ e)

    def __call__(self, t, s):
        return float(-(self.K @ _error(s))[0])


class EnergySwingUp:
    """Swing-up bằng điều khiển năng lượng + PFL collocated (Tedrake Ch.3).

    Bước 1 - chọn gia tốc xe mong muốn:
        xdd_des = k_E * thd * cos(th) * (E - E_d) / (mp l) - k_p x - k_d xd
      Khi chỉ có số hạng đầu: dE/dt = -k_E (thd cos th)^2 (E - E_d) <= 0 về phía E_d.
    Bước 2 - PFL (partial feedback linearization) collocated: tìm u để xe có
      đúng gia tốc xdd_des:
        u = (mc + mp sin^2 th) xdd_des - mp sin th (l thd^2 + g cos th)
    """

    def __init__(self, k_E=1.0, k_p=2.0, k_d=3.0, p=DEFAULT):
        self.k_E, self.k_p, self.k_d, self.p = k_E, k_p, k_d, p
        self.E_d = p.mp * p.g * p.l

    def desired_accel(self, s):
        x, th, xd, thd = s
        p = self.p
        E = pole_energy(s, p)
        return (self.k_E * thd * np.cos(th) * (E - self.E_d) / (p.mp * p.l)
                - self.k_p * x - self.k_d * xd)

    def pfl(self, s, xdd_des):
        _, th, _, thd = s
        p = self.p
        sin, cos = np.sin(th), np.cos(th)
        return (p.mc + p.mp * sin**2) * xdd_des - p.mp * sin * (p.l * thd**2 + p.g * cos)

    def __call__(self, t, s):
        return float(self.pfl(s, self.desired_accel(s)))


class SwingUpAndBalance:
    """Bộ lai: swing-up khi ở xa, chuyển sang LQR khi vào gần vị trí dựng.

    Điều kiện chuyển:  e^T S e < S[1,1] * threshold^2   (threshold = 0.25 rad)
    tức là 'chi phí còn lại' nhỏ hơn chi phí của một độ lệch góc 0.25 rad.
    Thuộc tính `mode` cho biết chế độ ở lần gọi gần nhất ("swingup"/"lqr").
    """

    def __init__(self, swingup=None, lqr_ctrl=None, threshold=0.25, p=DEFAULT):
        self.swingup = swingup or EnergySwingUp(p=p)
        self.lqr = lqr_ctrl or LQRController(p=p)
        self.threshold = threshold
        self.mode = "swingup"

    def in_basin(self, s):
        """True nếu s đủ gần vị trí dựng để giao cho LQR."""
        return self.lqr.cost_to_go(s) < self.lqr.S[1, 1] * self.threshold**2

    def __call__(self, t, s):
        if self.in_basin(s):
            self.mode = "lqr"
            return self.lqr(t, s)
        self.mode = "swingup"
        return self.swingup(t, s)
