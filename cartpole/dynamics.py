"""Động lực học cart-pole (theo Tedrake, Underactuated Robotics, Ch.3).

Quy ước:
  s = [x, theta, xdot, thetadot]
  theta = 0  : con lắc treo thẳng xuống
  theta = pi : con lắc dựng thẳng đứng
  u          : lực ngang tác dụng lên xe (đầu vào DUY NHẤT)

Phương trình chuyển động (dẫn bằng Lagrange, xem bài 01):
  (mc+mp) xdd + mp l cos(th) thdd - mp l thd^2 sin(th) = u
  mp l cos(th) xdd + mp l^2 thdd + mp g l sin(th)      = 0
"""
import numpy as np

from .params import DEFAULT


def accelerations(s, u, p=DEFAULT):
    """Trả về (xdd, thdd) tại trạng thái s với lực u.

    Hàm chạy được cả với s có dạng (4,) lẫn (N, 4) (vector hóa theo hàng),
    khi đó u có dạng (N,) hoặc là số.
    """
    s = np.asarray(s, dtype=float)
    th, thd = s[..., 1], s[..., 3]
    sin, cos = np.sin(th), np.cos(th)
    den = p.mc + p.mp * sin**2                         # luôn > 0
    xdd = (u + p.mp * sin * (p.l * thd**2 + p.g * cos)) / den
    thdd = (-u * cos - p.mp * p.l * thd**2 * cos * sin
            - (p.mc + p.mp) * p.g * sin) / (p.l * den)
    return xdd, thdd


def f(s, u, p=DEFAULT):
    """Vế phải của ODE: sdot = f(s, u)."""
    s = np.asarray(s, dtype=float)
    xdd, thdd = accelerations(s, u, p)
    return np.stack([s[..., 2], s[..., 3], xdd, thdd], axis=-1)


def manipulator_matrices(s, p=DEFAULT):
    """Dạng manipulator  M(q) qdd + C(q, qd) qd = tau_g(q) + B u.

    Trả về (M, C, tau_g, B) với q = [x, theta].
    """
    th, thd = s[1], s[3]
    M = np.array([[p.mc + p.mp, p.mp * p.l * np.cos(th)],
                  [p.mp * p.l * np.cos(th), p.mp * p.l**2]])
    C = np.array([[0.0, -p.mp * p.l * thd * np.sin(th)],
                  [0.0, 0.0]])
    tau_g = np.array([0.0, -p.mp * p.g * p.l * np.sin(th)])
    B = np.array([[1.0], [0.0]])
    return M, C, tau_g, B


def energy(s, p=DEFAULT):
    """Tổng năng lượng (động năng + thế năng) của cả hệ xe + con lắc.

    Mốc thế năng: trục quay. Khi u = 0, đại lượng này phải bảo toàn.
    """
    s = np.asarray(s, dtype=float)
    th, xd, thd = s[..., 1], s[..., 2], s[..., 3]
    T = (0.5 * (p.mc + p.mp) * xd**2 + p.mp * p.l * xd * thd * np.cos(th)
         + 0.5 * p.mp * p.l**2 * thd**2)
    V = -p.mp * p.g * p.l * np.cos(th)
    return T + V


def pole_energy(s, p=DEFAULT):
    """Năng lượng 'riêng' của con lắc (coi như trục quay đứng yên).

    E = 1/2 mp l^2 thd^2 - mp g l cos(th).
    Ở vị trí dựng thẳng, đứng yên: E = E_d = mp g l. Dùng cho swing-up (bài 05).
    """
    s = np.asarray(s, dtype=float)
    th, thd = s[..., 1], s[..., 3]
    return 0.5 * p.mp * p.l**2 * thd**2 - p.mp * p.g * p.l * np.cos(th)


def wrap_angle(a):
    """Đưa góc về khoảng [-pi, pi)."""
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi
