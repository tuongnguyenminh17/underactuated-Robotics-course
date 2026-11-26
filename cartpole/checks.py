"""Hàm tự chấm cho bài tập trong exercises/.

Mỗi hàm in ra ✅ hoặc ❌ kèm gợi ý, và trả về True/False.
"""
import numpy as np

from .dynamics import f as f_ref
from .linearize import linearize_upright
from .controllers import lqr
from .params import DEFAULT


def _report(ok, msg_ok, msg_fail):
    print(("✅ " + msg_ok) if ok else ("❌ " + msg_fail))
    return bool(ok)


def check_dynamics(f_student, p=DEFAULT, n=200, seed=0):
    """So sánh f_student(s, u) với lời giải tại n điểm ngẫu nhiên."""
    rng = np.random.default_rng(seed)
    worst, worst_s = 0.0, None
    for _ in range(n):
        s = rng.uniform([-2, -np.pi, -3, -8], [2, np.pi, 3, 8])
        u = rng.uniform(-50, 50)
        try:
            got = np.asarray(f_student(s, u), dtype=float).reshape(4)
        except Exception as exc:                      # noqa: BLE001
            print(f"❌ Hàm của bạn báo lỗi: {exc!r}")
            return False
        err = np.max(np.abs(got - f_ref(s, u, p)))
        if err > worst:
            worst, worst_s = err, (s, u)
    if worst < 1e-8:
        return _report(True, f"f(s, u) đúng! (sai số lớn nhất {worst:.1e})", "")
    s, u = worst_s
    return _report(False, "",
                   f"f(s, u) sai, sai số lớn nhất {worst:.3g} tại s = {np.round(s, 3)}, "
                   f"u = {u:.2f}. Gợi ý: kiểm tra dấu của các số hạng chứa sin/cos "
                   "và mẫu số mc + mp sin^2(theta).")


def check_AB(A, B, p=DEFAULT):
    """So sánh A, B (tại vị trí dựng) với lời giải."""
    A_ref, B_ref = linearize_upright(p)
    A, B = np.asarray(A, float), np.asarray(B, float).reshape(4, 1)
    okA = A.shape == (4, 4) and np.allclose(A, A_ref, atol=1e-5)
    okB = np.allclose(B, B_ref, atol=1e-5)
    r1 = _report(okA, "Ma trận A đúng.",
                 "Ma trận A chưa đúng. Gợi ý: tại theta = pi + d, sin ≈ -d và cos ≈ -1.")
    r2 = _report(okB, "Ma trận B đúng.",
                 "Ma trận B chưa đúng. Gợi ý: cos(pi) = -1 làm đổi dấu số hạng u.")
    return r1 and r2


def check_lqr_gain(K, Q, R, p=DEFAULT):
    """Kiểm tra K có đúng là độ lợi LQR của (A, B, Q, R) hay không."""
    A, B = linearize_upright(p)
    K_ref, _ = lqr(A, B, Q, R)
    K = np.asarray(K, float).reshape(1, 4)
    ok = np.allclose(K, K_ref, rtol=1e-4, atol=1e-6)
    return _report(ok, f"K đúng: {np.round(K_ref.ravel(), 2)}",
                   f"K chưa đúng. Bạn có {np.round(K.ravel(), 2)}, "
                   f"lời giải {np.round(K_ref.ravel(), 2)}. Gợi ý: K = R^-1 B^T S.")


def check_closed_loop_stable(A, B, K):
    """Kiểm tra A - B K có mọi trị riêng nằm bên trái trục ảo."""
    eig = np.linalg.eigvals(np.asarray(A) - np.asarray(B) @ np.asarray(K).reshape(1, -1))
    ok = np.all(eig.real < 0)
    return _report(ok, f"Hệ kín ổn định. Phần thực lớn nhất: {eig.real.max():.3f}",
                   f"Hệ kín KHÔNG ổn định: trị riêng {np.round(eig, 3)}. "
                   "Gợi ý: dấu của K (u = -K e).")
