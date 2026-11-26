"""Tham số vật lý của cart-pole.

Giá trị lấy theo file cartpole.urdf trong repo của Russ Tedrake
(https://github.com/RussTedrake/underactuated, giấy phép BSD 3-Clause):
  - xe (cart) nặng mc = 10 kg
  - con lắc là một khối lượng điểm mp = 1 kg ở đầu một thanh KHÔNG khối lượng
  - chiều dài thanh l = 0.5 m
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class CartPoleParams:
    mc: float = 10.0   # khối lượng xe [kg]
    mp: float = 1.0    # khối lượng điểm ở đầu thanh [kg]
    l: float = 0.5     # chiều dài thanh [m]
    g: float = 9.81    # gia tốc trọng trường [m/s^2]


# Bộ tham số mặc định dùng trong toàn khóa học
DEFAULT = CartPoleParams()
