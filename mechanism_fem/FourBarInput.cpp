#include "FourBarInput.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mech {
namespace {
struct Vec { double x, y; };
Vec operator+(Vec a, Vec b) { return {a.x + b.x, a.y + b.y}; }
Vec operator-(Vec a, Vec b) { return {a.x - b.x, a.y - b.y}; }
Vec operator*(double k, Vec a) { return {k * a.x, k * a.y}; }
Vec turn(Vec a) { return {-a.y, a.x}; }
double norm(Vec a) { return std::hypot(a.x, a.y); }

// 解速度或加速度闭合方程：[J*r2, -J*r3] * [x2,x3] = rhs。
std::array<double, 2> solvePair(Vec r2, Vec r3, Vec rhs) {
    const double a = -r2.y, b = r3.y, c = r2.x, d = -r3.x;
    const double det = a * d - b * c;
    if (std::abs(det) < 1e-10 * norm(r2) * norm(r3)) throw std::runtime_error("四杆接近死点或当前姿态的运动学方程奇异");
    return {(rhs.x * d - b * rhs.y) / det, (a * rhs.y - rhs.x * c) / det};
}

// 对已知杆上质心按刚体运动公式计算全局位置和加速度。
std::pair<Vec, Vec> centerMotion(Vec first, Vec second, Vec firstAcc,
                                 double omega, double alpha, std::array<double,2> local) {
    const Vec unit = (1.0 / norm(second - first)) * (second - first);
    const Vec arm = local[0] * unit + local[1] * turn(unit);
    return {first + arm, firstAcc + alpha * turn(arm) - (omega * omega) * arm};
}
}  // 内部命名空间结束

// 根据输入曲柄角求四个铰点、六个构件侧节点的运动和当前姿态模型。
FourBarPose makeFourBarPose(const FourBarParameters& p, int sample) {
    if (sample < 0 || sample > p.intervals) throw std::out_of_range("采样编号超出设置范围");
    FourBarPose out;
    if (p.intervals<1 || !p.drive) throw std::invalid_argument("采样或驱动无效");
    out.time = p.startTime + p.duration * sample / p.intervals;
    const DriveMotion drive = p.drive(out.time);
    for (double x : {drive.angle,drive.velocity,drive.acceleration})
        if (!std::isfinite(x)) throw std::invalid_argument("驱动含非有限数值");
    const double omega1 = drive.velocity, alpha1 = drive.acceleration;
    const Vec o{p.ox, p.oy}, p0{p.px, p.py}, q0{p.qx, p.qy}, r{p.rx, p.ry};
    const double a = norm(p0 - o), b = norm(q0 - p0), c = norm(q0 - r);
    if (a <= 0 || b <= 0 || c <= 0) throw std::invalid_argument("四杆中存在长度为零的杆件");
    const double initialAngle = std::atan2(p0.y - o.y, p0.x - o.x);
    out.theta = initialAngle + drive.angle; // 输出绝对曲柄角
    const Vec pointP = o + Vec{a * std::cos(out.theta), a * std::sin(out.theta)};
    const Vec delta = r - pointP;
    const double distance = norm(delta);
    if (distance <= 0 || distance > b + c || distance < std::abs(b - c))
        throw std::invalid_argument("当前曲柄角下四杆无法装配闭合");
    const double along = (b * b - c * c + distance * distance) / (2 * distance);
    const double height = std::sqrt(std::max(0.0, b * b - along * along));
    const Vec unit = (1.0 / distance) * delta;
    // 初始两圆交点相对 P->R 的侧别；不依赖机架水平或曲柄初始朝向。
    const double side = (r.x-p0.x)*(q0.y-p0.y)-(r.y-p0.y)*(q0.x-p0.x);
    if (std::abs(side)<1e-10 * norm(r-p0) * b)
        throw std::invalid_argument("初始装配位于或接近死点，不能确定连续分支");
    const double branch = side >= 0 ? 1.0 : -1.0;
    const Vec pointQ = pointP + along * unit + branch * height * turn(unit);
    if (sample == 0 && norm(pointQ - q0) > 1e-10)
        throw std::invalid_argument("初始装配分支与输入的铰点 Q 位置不一致");
    const Vec r1 = pointP - o, r2 = pointQ - pointP, r3 = pointQ - r;
    const Vec velocityP = omega1 * turn(r1);
    const Vec accelerationP = alpha1 * turn(r1) - (omega1 * omega1) * r1;
    const auto omega = solvePair(r2, r3, -1.0 * velocityP);
    const Vec alphaRhs = -1.0 * accelerationP + (omega[0] * omega[0]) * r2 -
                         (omega[1] * omega[1]) * r3;
    const auto alpha = solvePair(r2, r3, alphaRhs);
    const Vec velocityQ = velocityP + omega[0] * turn(r2);
    const Vec accelerationQ = accelerationP + alpha[0] * turn(r2) -
                              (omega[0] * omega[0]) * r2;
    const Vec fixed{0, 0};
    const std::array<Vec, 6> points{o, pointP, pointP, pointQ, pointQ, r};
    const std::array<Vec, 6> velocities{fixed, velocityP, velocityP, velocityQ, velocityQ, fixed};
    const std::array<Vec, 6> accelerations{fixed, accelerationP, accelerationP, accelerationQ,
                                            accelerationQ, fixed};
    const std::array<int, 6> parts{1, 1, 2, 2, 3, 3};
    const std::array<double, 6> rates{omega1, omega1, omega[0], omega[0], omega[1], omega[1]};
    const std::array<double, 6> angularAcc{alpha1, alpha1, alpha[0], alpha[0], alpha[1], alpha[1]};
    const std::array<const char*, 6> labels{u8"O_曲柄侧", u8"P_曲柄侧", u8"P_连杆侧",
                                            u8"Q_连杆侧", u8"Q_摇杆侧", u8"R_摇杆侧"};
    for (int i = 0; i < 6; ++i) {
        const int node = i + 1;
        out.nodes[i] = {node, parts[i], labels[i], points[i].x, points[i].y,
                        velocities[i].x, velocities[i].y, accelerations[i].x, accelerations[i].y,
                        rates[i], angularAcc[i]};
        out.model.nodes.emplace(node, Node{node, parts[i], points[i].x, points[i].y});
    }
    for (const auto [id, part, n1, n2] : {std::array<int,4>{11,1,1,2},
                                          std::array<int,4>{12,2,3,4},
                                          std::array<int,4>{13,3,5,6}})
        out.model.elements.emplace(id, Element{id, part, "frame2d", {n1, n2},
                                                p.young[part-1], p.area[part-1], p.beamInertia[part-1], 0.0});
    const auto centers = std::array<std::pair<Vec, Vec>, 3>{
        centerMotion(o, pointP, fixed, omega1, alpha1, p.cgLocal[0]),
        centerMotion(pointP, pointQ, accelerationP, omega[0], alpha[0], p.cgLocal[1]),
        centerMotion(r, pointQ, fixed, omega[1], alpha[1], p.cgLocal[2])};
    const int nodeA[3] = {1, 3, 6}, nodeB[3] = {2, 4, 5};
    for (int i = 0; i < 3; ++i)
        out.model.rigidBodyLoads.push_back({i+1, nodeA[i], nodeB[i], p.mass[i],
            centers[i].first.x, centers[i].first.y, p.inertia[i],
            centers[i].second.x, centers[i].second.y,
            i == 0 ? alpha1 : alpha[i-1]});
    // 外载先变换到全局，再按合力和对参考端点的合矩等效到梁两端。
    const Vec starts[] = {o,pointP,r}, ends[] = {pointP,pointQ,pointQ};
    for (const auto& load : p.loads) {
        const int i=load.body;
        if (i<0 || i>2 || !load.law) throw std::invalid_argument("外载输入无效");
        const Vec axis=ends[i]-starts[i];
        const double length=norm(axis);
        const Vec unit=(1.0/length)*axis;
        const Vec arm=load.point[0]*unit+load.point[1]*turn(unit);
        const auto value=load.law(out.time);
        for (double x : {value.x,value.y,value.torque})
            if (!std::isfinite(x)) throw std::invalid_argument("外载含非有限数值");
        const Vec force=load.bodyFrame ? value.x*unit+value.y*turn(unit) : Vec{value.x,value.y};
        const double fraction=load.point[0]/length;
        const Vec offset=arm-fraction*axis;
        const double moment=value.torque+offset.x*force.y-offset.y*force.x;
        for (const auto [node,weight] : {std::pair<int,double>{nodeA[i],1-fraction},
                                          std::pair<int,double>{nodeB[i],fraction}}) {
            out.model.loads.push_back({i+1,node,Dof::Ux,weight*force.x});
            out.model.loads.push_back({i+1,node,Dof::Uy,weight*force.y});
            out.model.loads.push_back({i+1,node,Dof::Rz,weight*moment});
        }
    }
    out.model.connections.emplace(101, Connection{101, ConnectionType::Support, {{1,1}}, {}, 0});
    out.model.connections.emplace(102, Connection{102, ConnectionType::Support, {{3,6}}, {}, 0});
    out.model.connections.emplace(103, Connection{103, ConnectionType::Pin2D, {{1,2},{2,3}}, {}, 0});
    out.model.connections.emplace(104, Connection{104, ConnectionType::Pin2D, {{2,4},{3,5}}, {}, 0});
    out.model.connections.emplace(105, Connection{105, ConnectionType::Prescribed, {{1,1}}, {Dof::Rz}, 0});
    out.model.gravityX = p.gx;
    out.model.gravityY = p.gy;
    out.model.validate();
    return out;
}
}  // 命名空间结束


