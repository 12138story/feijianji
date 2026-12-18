"""独立验证均匀梁逐姿态的刚体合力与合力矩平衡。"""

import csv
import math
import sys
from pathlib import Path


def parse_model(path):
    """从模型文件中提取质量、加速度和载荷等平衡核对数据。"""
    nodes, elements, accelerations, loads = {}, {}, {}, []
    gravity = (0.0, 0.0)
    for raw in path.read_text(encoding="utf-8").splitlines():
        words = raw.split("#", 1)[0].split()
        if not words:
            continue
        if words[0] == "node":
            nodes[int(words[1])] = (int(words[2]), float(words[3]), float(words[4]))
        elif words[0] == "frame2d":
            elements[int(words[2])] = (int(words[3]), int(words[4]),
                                       float(words[6]), float(words[8]))
        elif words[0] == "acc":
            accelerations[int(words[2]), words[3]] = float(words[4])
        elif words[0] == "load":
            loads.append((int(words[1]), int(words[2]), words[3], float(words[4])))
        elif words[0] == "gravity":
            gravity = (float(words[1]), float(words[2]))
    return nodes, elements, accelerations, loads, gravity


def check(manifest, reactions_csv):
    """逐姿态核对每根杆的合力及合力矩守恒。"""
    with reactions_csv.open(encoding="utf-8-sig", newline="") as handle:
        rows = list(csv.DictReader(handle))
    by_angle = {}
    for row in rows:
        by_angle.setdefault(row["angle"], []).append(row)
    worst_force = worst_moment = 0.0
    poses = 0
    for raw in manifest.read_text(encoding="utf-8").splitlines():
        if not raw or raw.startswith("#"):
            continue
        angle, name = raw.split(maxsplit=1)
        nodes, elements, accelerations, loads, gravity = parse_model(manifest.parent / name)
        pose_rows = by_angle.get(angle)
        if pose_rows is None:
            raise ValueError(f"曲柄角 {angle} 缺少反力结果行")
        poses += 1
        for part, (n1, n2, area, density) in elements.items():
            _, x1, y1 = nodes[n1]
            _, x2, y2 = nodes[n2]
            cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
            length = math.hypot(x2 - x1, y2 - y1)
            mass = density * area * length
            inertia = mass * length * length / 12
            ax = (accelerations[n1, "ux"] + accelerations[n2, "ux"]) / 2
            ay = (accelerations[n1, "uy"] + accelerations[n2, "uy"]) / 2
            alpha = accelerations[n1, "rz"]
            fx, fy = mass * gravity[0], mass * gravity[1]
            moment = 0.0
            for row in pose_rows:
                if int(row["part"]) != part:
                    continue
                _, x, y = nodes[int(row["node"])]
                value = float(row["reaction"])
                if row["dof"] == "ux":
                    fx += value
                    moment -= (y - cy) * value
                elif row["dof"] == "uy":
                    fy += value
                    moment += (x - cx) * value
                else:
                    moment += value
            for load_part, node, dof, value in loads:
                if load_part != part:
                    continue
                _, x, y = nodes[node]
                if dof == "ux":
                    fx += value
                    moment -= (y - cy) * value
                elif dof == "uy":
                    fy += value
                    moment += (x - cx) * value
                else:
                    moment += value
            worst_force = max(worst_force, abs(fx - mass * ax), abs(fy - mass * ay))
            worst_moment = max(worst_moment, abs(moment - inertia * alpha))
    if poses == 0 or worst_force > 1e-7 or worst_moment > 1e-7:
        raise ValueError(f"平衡验证失败：姿态数={poses}，最大力误差={worst_force}，最大力矩误差={worst_moment}")
    print(f"验证通过：{poses} 个姿态；最大力误差 {worst_force:.3e} N; "
          f"最大力矩误差 {worst_moment:.3e} N m")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit("用法：validate_sweep.py 模型清单.txt 反力结果.csv")
    check(Path(sys.argv[1]), Path(sys.argv[2]))
