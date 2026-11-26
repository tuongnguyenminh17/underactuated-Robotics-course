"""Vẽ hình và animation cho cart-pole.

Animation dùng matplotlib.animation + to_jshtml(), nên hiển thị được
trên cả Google Colab lẫn VS Code (Jupyter extension).
"""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib import animation
from matplotlib.patches import Circle, Rectangle

from .params import DEFAULT

CART_COLOR = "#1D9E75"   # xe: CÓ cơ cấu chấp hành
POLE_COLOR = "#D85A30"   # con lắc: KHÔNG có cơ cấu chấp hành
CART_W, CART_H = 0.4, 0.2


def _pole_tip(x, th, p):
    # theta = 0 là treo xuống: đầu thanh ở (x + l sin th, -l cos th)
    return x + p.l * np.sin(th), -p.l * np.cos(th)


def draw_cartpole(ax, s, p=DEFAULT, alpha=1.0, xlim=(-2.0, 2.0), u=None):
    """Vẽ một khung hình cart-pole tại trạng thái s lên trục ax.

    Nếu cho u, vẽ thêm mũi tên lực (độ dài tỉ lệ với u).
    Trả về dict các đối tượng vẽ (để animation cập nhật).
    """
    x, th = s[0], s[1]
    ax.set_aspect("equal")
    ax.set_xlim(*xlim)
    ax.set_ylim(-0.8, 0.8)
    ax.axhline(0, color="0.6", lw=1, zorder=0)                       # đường ray
    cart = Rectangle((x - CART_W / 2, -CART_H / 2), CART_W, CART_H,
                     fc=CART_COLOR, ec="k", lw=1, alpha=alpha, zorder=2)
    ax.add_patch(cart)
    tx, ty = _pole_tip(x, th, p)
    pole, = ax.plot([x, tx], [0, ty], color=POLE_COLOR, lw=3, alpha=alpha, zorder=3)
    bob = Circle((tx, ty), 0.05, fc=POLE_COLOR, ec="k", alpha=alpha, zorder=4)
    ax.add_patch(bob)
    arrow = None
    if u is not None and u != 0:
        # mũi tên "đẩy" vào hông xe: u > 0 đẩy từ bên trái, u < 0 đẩy từ bên phải
        side = -1 if u > 0 else 1
        x_edge = x + side * CART_W / 2
        arrow = ax.annotate("", xy=(x_edge, 0), xytext=(x_edge + side * 0.012 * abs(u), 0),
                            arrowprops=dict(arrowstyle="-|>", color="k", lw=2), zorder=5)
    return {"cart": cart, "pole": pole, "bob": bob, "arrow": arrow}


def plot_states(t, S, U=None, title=None):
    """Đồ thị 4 biến trạng thái (và lực u nếu có) theo thời gian."""
    names = ["x [m]", "θ [rad]", "ẋ [m/s]", "θ̇ [rad/s]"]
    n = 5 if U is not None else 4
    fig, axes = plt.subplots(n, 1, figsize=(8, 1.6 * n), sharex=True)
    for i in range(4):
        axes[i].plot(t, S[:, i], color=CART_COLOR if i in (0, 2) else POLE_COLOR)
        axes[i].set_ylabel(names[i])
        axes[i].grid(alpha=0.3)
    for ref in (np.pi, -np.pi):                      # θ = ±π đều là vị trí dựng
        axes[1].axhline(ref, color="0.5", ls="--", lw=1)
    if U is not None:
        axes[4].plot(t, U, color="k")
        axes[4].set_ylabel("u [N]")
        axes[4].grid(alpha=0.3)
    axes[-1].set_xlabel("t [s]")
    if title:
        axes[0].set_title(title)
    fig.tight_layout()
    return fig


def animate(t, S, p=DEFAULT, U=None, fps=25, xlim=None, title=None):
    """Tạo animation, trả về đối tượng HTML (hiển thị ngay trong notebook).

    Để file notebook nhẹ, chỉ lấy mẫu khoảng `fps` khung hình mỗi giây.
    """
    from IPython.display import HTML

    dt = t[1] - t[0]
    stride = max(1, int(round(1.0 / (fps * dt))))
    idx = np.arange(0, len(t), stride)
    if xlim is None:
        lo, hi = S[:, 0].min() - 0.8, S[:, 0].max() + 0.8
        xlim = (min(lo, -1.5), max(hi, 1.5))

    fig, ax = plt.subplots(figsize=(7, 3))
    art = draw_cartpole(ax, S[0], p, xlim=xlim)
    txt = ax.text(0.02, 0.9, "", transform=ax.transAxes)
    if title:
        ax.set_title(title)
    ax.set_yticks([])

    def update(k):
        x, th = S[idx[k], 0], S[idx[k], 1]
        art["cart"].set_x(x - CART_W / 2)
        tx, ty = _pole_tip(x, th, p)
        art["pole"].set_data([x, tx], [0, ty])
        art["bob"].center = (tx, ty)
        label = f"t = {t[idx[k]]:.2f} s"
        if U is not None:
            label += f"   u = {U[idx[k]]:+.1f} N"
        txt.set_text(label)
        return art["cart"], art["pole"], art["bob"], txt

    anim = animation.FuncAnimation(fig, update, frames=len(idx),
                                   interval=1000 * dt * stride, blit=True)
    html = anim.to_jshtml()
    plt.close(fig)
    return HTML(html)


def snapshots(t, S, p=DEFAULT, n=8, ax=None, xlim=None):
    """Vẽ chồng n khung hình (mờ dần về quá khứ) lên cùng một trục."""
    if ax is None:
        _, ax = plt.subplots(figsize=(10, 3.2))
    idx = np.linspace(0, len(t) - 1, n).astype(int)
    if xlim is None:
        lo, hi = S[:, 0].min() - 0.7, S[:, 0].max() + 0.7
        xlim = (min(lo, -1.0), max(hi, 1.0))
    for j, k in enumerate(idx):
        draw_cartpole(ax, S[k], p, alpha=0.15 + 0.85 * (j + 1) / n, xlim=xlim)
    ax.set_yticks([])
    ax.set_title(f"{n} khung hình từ t = {t[0]:.1f} s đến {t[-1]:.1f} s (đậm = muộn hơn)")
    return ax
