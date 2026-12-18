"""为通用机构有限元程序生成逐姿态模型；该四杆示例采用均匀梁质量。"""

import argparse
import math
from pathlib import Path


def cross_z(v):
    """计算平面向量旋转 90° 后的向量，用于角运动叉积。"""
    return (-v[1], v[0])


def add(a, b):
    """求两个二维向量之和。"""
    return (a[0] + b[0], a[1] + b[1])


def scale(k, a):
    """按标量缩放二维向量。"""
    return (k * a[0], k * a[1])


def solve_pair(r2, r3, rhs):
    """求解四杆速度或加速度闭合方程中的两个角运动量。"""
    # 通过两个杆向量的旋转分量建立速度或加速度闭合方程。
    a, b = -r2[1], r3[1]
    c, d = r2[0], -r3[0]
    determinant = a * d - b * c
    if abs(determinant) < 1e-12:
        raise ValueError("四杆姿态奇异或接近死点")
    return ((rhs[0] * d - b * rhs[1]) / determinant,
            (a * rhs[1] - rhs[0] * c) / determinant)


def pose(theta, cfg):
    """由曲柄角求铰点坐标以及各杆节点的线加速度和角加速度。"""
    a, b, c, d = cfg.a, cfg.b, cfg.c, cfg.ground
    o2, o4 = (0.0, 0.0), (d, 0.0)
    point_a = (a * math.cos(theta), a * math.sin(theta))
    delta = (o4[0] - point_a[0], o4[1] - point_a[1])
    distance = math.hypot(*delta)
    if distance == 0 or distance > b + c or distance < abs(b - c):
        raise ValueError("当前曲柄角下四杆无法装配闭合")
    along = (b * b - c * c + distance * distance) / (2 * distance)
    height = math.sqrt(max(0.0, b * b - along * along))
    unit = scale(1 / distance, delta)
    point_b = add(point_a, add(scale(along, unit),
                                scale(cfg.branch * height, cross_z(unit))))
    r1 = point_a
    r2 = (point_b[0] - point_a[0], point_b[1] - point_a[1])
    r3 = (point_b[0] - o4[0], point_b[1] - o4[1])
    velocity_a = scale(cfg.omega, cross_z(r1))
    acceleration_a = add(scale(cfg.alpha, cross_z(r1)),
                         scale(-cfg.omega ** 2, r1))
    omega2, omega3 = solve_pair(r2, r3, scale(-1, velocity_a))
    rhs_alpha = add(scale(-1, acceleration_a),
                    add(scale(omega2 ** 2, r2), scale(-omega3 ** 2, r3)))
    alpha2, alpha3 = solve_pair(r2, r3, rhs_alpha)
    acceleration_b = add(acceleration_a,
                         add(scale(alpha2, cross_z(r2)), scale(-omega2 ** 2, r2)))
    check_b = add(scale(alpha3, cross_z(r3)), scale(-omega3 ** 2, r3))
    if math.hypot(acceleration_b[0] - check_b[0],
                  acceleration_b[1] - check_b[1]) > 1e-8:
        raise ArithmeticError("四杆加速度闭合校验未通过")
    return (o2, point_a, point_b, o4), (
        (0.0, 0.0, cfg.alpha),
        (*acceleration_a, cfg.alpha),
        (*acceleration_a, alpha2),
        (*acceleration_b, alpha2),
        (*acceleration_b, alpha3),
        (0.0, 0.0, alpha3),
    )


def model_text(theta, cfg):
    """将单个四杆姿态写成通用机构有限元模型文本。"""
    (o2, a, b, o4), accelerations = pose(theta, cfg)
    points = (o2, a, a, b, b, o4)
    parts = (1, 1, 2, 2, 3, 3)
    density = (cfg.mass1 / (cfg.area * cfg.a),
               cfg.mass2 / (cfg.area * cfg.b),
               cfg.mass3 / (cfg.area * cfg.c))
    lines = [f"# 曲柄角（弧度）= {theta:.16g}",
             "# 均匀梁质量；求解位移是当前刚体姿态附近的小弹性增量"]
    for i, (point, part) in enumerate(zip(points, parts), 1):
        lines.append(f"node {i} {part} {point[0]:.16g} {point[1]:.16g}")
    for element_id, part, n1, n2, rho in (
            (11, 1, 1, 2, density[0]),
            (12, 2, 3, 4, density[1]),
            (13, 3, 5, 6, density[2])):
        lines.append(f"frame2d {element_id} {part} {n1} {n2} "
                     f"{cfg.young:.16g} {cfg.area:.16g} {cfg.inertia:.16g} {rho:.16g}")
    lines += ["pin 103 1 2 2 3", "pin 104 2 4 3 5",
              "support 101 1 1", "support 102 3 6",
              "fix 105 1 1 rz 0", f"gravity 0 {-cfg.gravity:.16g}"]
    if cfg.cut_fy != 0:
        lines.append(f"load 2 4 uy {cfg.cut_fy:.16g}")
    for i, (part, acceleration) in enumerate(zip(parts, accelerations), 1):
        for dof, value in zip(("ux", "uy", "rz"), acceleration):
            lines.append(f"acc {part} {i} {dof} {value:.16g}")
    return "\n".join(lines) + "\n"


def main():
    """解析示例参数并批量生成姿态模型与清单。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--count", type=int, default=13)
    parser.add_argument("--start", type=float, default=0.0)
    parser.add_argument("--stop", type=float, default=2 * math.pi)
    parser.add_argument("--a", type=float, default=0.05)
    parser.add_argument("--b", type=float, default=0.12)
    parser.add_argument("--c", type=float, default=0.08)
    parser.add_argument("--ground", type=float, default=0.14)
    parser.add_argument("--branch", type=int, choices=(-1, 1), default=-1)
    parser.add_argument("--omega", type=float, default=10.0)
    parser.add_argument("--alpha", type=float, default=0.0)
    parser.add_argument("--young", type=float, default=2e11)
    parser.add_argument("--area", type=float, default=1e-4)
    parser.add_argument("--inertia", type=float, default=1e-8)
    parser.add_argument("--mass1", type=float, default=0.02)
    parser.add_argument("--mass2", type=float, default=0.03)
    parser.add_argument("--mass3", type=float, default=0.02)
    parser.add_argument("--gravity", type=float, default=9.80665)
    parser.add_argument("--cut-fy", type=float, default=0.0)
    cfg = parser.parse_args()
    if cfg.count < 2 or min(cfg.a, cfg.b, cfg.c, cfg.ground, cfg.young,
                            cfg.area, cfg.inertia, cfg.mass1, cfg.mass2,
                            cfg.mass3) <= 0:
        parser.error("采样数至少为二，物理参数必须为正数")
    cfg.out.mkdir(parents=True, exist_ok=True)
    manifest = []
    for i in range(cfg.count):
        theta = cfg.start + (cfg.stop - cfg.start) * i / (cfg.count - 1)
        name = f"pose_{i:04d}.model"
        (cfg.out / name).write_text(model_text(theta, cfg), encoding="utf-8")
        manifest.append(f"{theta:.16g} {name}")
    (cfg.out / "manifest.txt").write_text("\n".join(manifest) + "\n", encoding="utf-8")
    print(cfg.out / "manifest.txt")


if __name__ == "__main__":
    main()
