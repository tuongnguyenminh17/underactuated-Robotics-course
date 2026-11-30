"""Thư viện nhỏ cho khóa học cart-pole (dựa trên Underactuated Robotics, R. Tedrake).

Dùng:  import cartpole as cp
"""
from .params import CartPoleParams, DEFAULT
from .dynamics import accelerations, f, manipulator_matrices, energy, pole_energy, wrap_angle
from .simulate import euler_step, rk4_step, simulate, simulate_lqr_batch
from .linearize import (UPRIGHT, DOWN, numerical_jacobians, linearize_upright, linearize,
                        controllability_matrix, is_controllable)
from .controllers import lqr, LQRController, EnergySwingUp, SwingUpAndBalance
from .trajopt import (Trajectory, jacobians_batch, collocation_defects, defect_jacobians,
                      direct_collocation, swing_guess, TVLQRTracker, discretize, LinearMPC)
from .viz import CART_COLOR, POLE_COLOR, draw_cartpole, plot_states, animate, snapshots
from . import checks

__all__ = [
    "CartPoleParams", "DEFAULT",
    "accelerations", "f", "manipulator_matrices", "energy", "pole_energy", "wrap_angle",
    "euler_step", "rk4_step", "simulate", "simulate_lqr_batch",
    "UPRIGHT", "DOWN", "numerical_jacobians", "linearize_upright", "linearize",
    "controllability_matrix", "is_controllable",
    "lqr", "LQRController", "EnergySwingUp", "SwingUpAndBalance",
    "Trajectory", "jacobians_batch", "collocation_defects", "defect_jacobians",
    "direct_collocation", "swing_guess", "TVLQRTracker", "discretize", "LinearMPC",
    "CART_COLOR", "POLE_COLOR", "draw_cartpole", "plot_states", "animate", "snapshots",
    "checks",
]
