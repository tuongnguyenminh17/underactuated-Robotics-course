"""Tuyến tính hóa quanh điểm cân bằng và kiểm tra tính điều khiển được."""
import numpy as np

from .dynamics import f
from .params import DEFAULT

UPRIGHT = np.array([0.0, np.pi, 0.0, 0.0])   # dựng thẳng (cân bằng không ổn định)
DOWN = np.array([0.0, 0.0, 0.0, 0.0])        # treo xuống (cân bằng ổn định)


def numerical_jacobians(s0, u0=0.0, p=DEFAULT, eps=1e-6):
    """A = df/ds, B = df/du tại (s0, u0), tính bằng sai phân trung tâm."""
    s0 = np.asarray(s0, dtype=float)
    A = np.zeros((4, 4))
    for i in range(4):
        d = np.zeros(4)
        d[i] = eps
        A[:, i] = (f(s0 + d, u0, p) - f(s0 - d, u0, p)) / (2 * eps)
    B = ((f(s0, u0 + eps, p) - f(s0, u0 - eps, p)) / (2 * eps)).reshape(4, 1)
    return A, B


def linearize_upright(p=DEFAULT):
    """A, B GIẢI TÍCH tại vị trí dựng (theta = pi), dẫn trong bài 02.

    Đặt theta = pi + d, dùng sin(pi+d) ~ -d, cos(pi+d) ~ -1, bỏ số hạng bậc 2:
      xdd = (mp g / mc) d + u / mc
      ddd = ((mc+mp) g / (mc l)) d + u / (mc l)
    """
    mc, mp, l, g = p.mc, p.mp, p.l, p.g
    A = np.array([[0, 0, 1, 0],
                  [0, 0, 0, 1],
                  [0, mp * g / mc, 0, 0],
                  [0, (mc + mp) * g / (mc * l), 0, 0]], dtype=float)
    B = np.array([[0], [0], [1 / mc], [1 / (mc * l)]], dtype=float)
    return A, B


def linearize(s0, u0=0.0, p=DEFAULT):
    """Tuyến tính hóa tại điểm bất kỳ (dùng Jacobian số)."""
    return numerical_jacobians(s0, u0, p)


def controllability_matrix(A, B):
    """Ma trận điều khiển được  [B, AB, A^2 B, ..., A^(n-1) B]."""
    n = A.shape[0]
    cols = [B]
    for _ in range(n - 1):
        cols.append(A @ cols[-1])
    return np.hstack(cols)


def is_controllable(A, B, tol=1e-9):
    """True nếu rank của ma trận điều khiển được bằng số trạng thái."""
    return np.linalg.matrix_rank(controllability_matrix(A, B), tol=tol) == A.shape[0]
