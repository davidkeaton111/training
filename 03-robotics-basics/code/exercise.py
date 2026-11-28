"""基础作业完成前两个函数，进阶作业完成第三个函数。距离 m，角度 rad。"""
import math
from robotics_demo import rotate2d


def optical_to_link(point_optical):
    """理想共原点安装：光学 X右Y下Z前 → link X前Y左Z上。"""
    xo, yo, zo = point_optical
    return (zo, -xo, -yo)


def aim_angles(point_reference):
    """输入固定瞄准参考系中的三维点，返回 (yaw, elevation)，均为 rad。

    参考系 X前Y左Z上，理想转轴共点。elevation 向上为正。
    如果输入有非有限值，或水平距离 <= 1e-12 m，应抛出 ValueError。
    """
    x, y, z = point_reference
    if not all(math.isfinite(v) for v in (x, y, z)):
        raise ValueError("目标坐标必须为有限值")
    horizontal = math.hypot(x, y)
    if horizontal <= 1e-12:
        raise ValueError("水平距离过小，yaw 无法确定")
    yaw = math.atan2(y, x)
    elevation = math.atan2(z, horizontal)
    return (yaw, elevation)


def small_yaw_to_base(point_small, big_yaw, small_yaw, small_offset, big_offset):
    """将小 yaw 中的三维点换到底盘中，返回 (x, y, z)。

    两根 yaw 轴均竖直，角度均为相对父坐标系的角度，向左为正。
    small_offset：小 yaw 原点在大 yaw 平台 L 中的位置，用 L 的轴表达。
    big_offset：大 yaw 原点在底盘 B 中的位置，用 B 的轴表达。
    p_L = Rz(small_yaw) p_S + small_offset
    p_B = Rz(big_yaw) p_L + big_offset
    """
    xs, ys, zs = point_small

    xl, yl = rotate2d(xs, ys, small_yaw)
    xl += small_offset[0]
    yl += small_offset[1]
    zl = zs + small_offset[2]

    xb, yb = rotate2d(xl, yl, big_yaw)
    xb += big_offset[0]
    yb += big_offset[1]
    zb = zl + big_offset[2]

    return (xb, yb, zb)
