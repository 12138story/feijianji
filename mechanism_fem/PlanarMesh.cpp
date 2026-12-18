#include "PlanarMesh.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <vector>

namespace mech {
namespace {

constexpr double mm = 1e-3;
struct Point { double x, y; };

Point rotate(const BodyPose& pose, const adams::XYZ& q) {
    const double c = std::cos(pose.theta), s = std::sin(pose.theta);
    return {c*q.X - s*q.Y, s*q.X + c*q.Y};
}

Point position(const BodyPose& pose, const adams::XYZ& q) {
    const Point r = rotate(pose, q);
    return {mm*(pose.x + r.x), mm*(pose.y + r.y)};
}

double inertiaZ(const adams::Part& part, const adams::Marker& cm) {
    const auto& ip = part.IP;
    const double sum = ip.IXX + ip.IYY + ip.IZZ;
    if (!std::isfinite(sum) || ip.IXX < 0 || ip.IYY < 0 || ip.IZZ < 0 ||
        2*std::max({ip.IXX, ip.IYY, ip.IZZ}) > sum + 1e-8*std::max(1.0, sum))
        throw std::invalid_argument("Invalid CM principal inertia");

    // Last row of Rz(theta + ALPHA) Rx(BETA) Rz(GAMMA).
    const double rad = std::acos(-1.0)/180.0;
    const double b = cm.REULER.BETA*rad, g = cm.REULER.GAMMA*rad;
    const double x = std::sin(b)*std::sin(g);
    const double y = std::sin(b)*std::cos(g);
    const double z = std::cos(b);
    return (x*x*ip.IXX + y*y*ip.IYY + z*z*ip.IZZ)*1e-6;
}

int addNode(Model& model, int part, Point p) {
    const int id = static_cast<int>(model.nodes.size()) + 1;
    model.nodes.emplace(id, Node{id, part, p.x, p.y});
    return id;
}

void span(Model& model, const adams::Part& part, int first, int last) {
    const Node& a = model.nodes.at(first);
    const Node& b = model.nodes.at(last);
    int prev = first;
    for (int i = 0; i < part.segments; ++i) {
        const double t = double(i+1)/part.segments;
        const int next = i+1 == part.segments ? last :
            addNode(model, part.ID, {a.x+t*(b.x-a.x), a.y+t*(b.y-a.y)});
        const int id = static_cast<int>(model.elements.size()) + 1;
        model.elements.emplace(id, Element{id, part.ID, "frame2d", {prev,next},
            part.youngPa, part.areaM2, part.beamInertiaM4, 0.0, {}});
        prev = next;
    }
}

void meshPart(MeshFrame& out, const adams::Model& input, const BodyPose& pose,
              const adams::Part& part, const std::vector<int>& markers) {
    if (markers.size() < 2)
        throw std::invalid_argument("Moving part requires two distinct joint positions");
    if (part.segments < 1) throw std::invalid_argument("Invalid beam subdivision");
    for (double v : {part.youngPa, part.areaM2, part.beamInertiaM4})
        if (!std::isfinite(v) || v <= 0) throw std::invalid_argument("Invalid beam property");

    // Minimum spanning tree in PART coordinates keeps topology fixed across frames.
    // Each span gets segments elements. Use the farthest pair for the single CM load.
    const auto distance = [&](int a, int b) {
        const auto& p = input.MARKERS.at(a).QP;
        const auto& q = input.MARKERS.at(b).QP;
        return std::hypot(p.X-q.X, p.Y-q.Y);
    };
    double longest = 0;
    int endA = 0, endB = 0;
    for (int a : markers) for (int b : markers) {
        if (a >= b) continue;
        const double d = distance(a,b);
        if (!std::isfinite(d) || d <= 1e-9)
            throw std::invalid_argument("Invalid or coincident joints on one part");
        if (d > longest) {
            longest = d;
            endA = out.markerNode.at(a);
            endB = out.markerNode.at(b);
        }
    }
    std::set<int> tree{markers.front()};
    while (tree.size() < markers.size()) {
        double best = std::numeric_limits<double>::infinity();
        int from = 0, to = 0;
        for (int a : tree) for (int b : markers) {
            if (tree.count(b)) continue;
            const double d = distance(a,b);
            if (d < best) { best = d; from = a; to = b; }
        }
        span(out.model, part, out.markerNode.at(from), out.markerNode.at(to));
        tree.insert(to);
    }

    const auto& cm = input.MARKERS.at(part.CM);
    if (cm.PART != part.ID) throw std::invalid_argument("CM belongs to another part");
    const Point center = position(pose, cm.QP), r = rotate(pose, cm.QP);
    const double w2 = pose.omega*pose.omega;
    out.model.rigidBodyLoads.push_back({part.ID, endA, endB, part.MASS,
        center.x, center.y, inertiaZ(part,cm),
        mm*(pose.ax - pose.alpha*r.y - w2*r.x),
        mm*(pose.ay + pose.alpha*r.x - w2*r.y), pose.alpha});
}

} // namespace

MeshFrame buildMesh(const adams::Model& input, const MotionFrame& frame) {
    MeshFrame out;
    auto& model = out.model;
    if (!(std::abs(input.ACCGRAV.KGRAV) <= 1e-9))
        throw std::invalid_argument("Out-of-plane gravity");
    model.gravityX = mm*input.ACCGRAV.IGRAV;
    model.gravityY = mm*input.ACCGRAV.JGRAV;

    std::map<int,std::vector<int>> byPart;
    int spare = 1;
    for (const auto& [id,j] : input.JOINTS) {
        if (id <= 0 || j.ID != id || j.TYPE != "REVOLUTE")
            throw std::invalid_argument("Invalid planar joint");
        std::vector<int> ids{j.I,j.J};
        ids.insert(ids.end(), j.extra.begin(), j.extra.end());
        std::vector<Port> ports;
        std::set<int> parts;
        bool grounded = false;
        Point ref{};
        for (int mid : ids) {
            const auto& marker = input.MARKERS.at(mid);
            const int pid = marker.PART;
            const auto& part = input.PARTS.at(pid);
            if (!parts.insert(pid).second)
                throw std::invalid_argument("Repeated part at joint");
            const Point p = position(frame.bodies.at(pid), marker.QP);
            if (parts.size() == 1) ref = p;
            const double scale = 1 + std::hypot(ref.x,ref.y) + std::hypot(p.x,p.y);
            if (!(std::hypot(p.x-ref.x,p.y-ref.y) <= 1e-10*scale))
                throw std::invalid_argument("Joint markers do not coincide");
            if (part.GROUND) { grounded = true; continue; }
            const int node = addNode(model,pid,p);
            if (!out.markerNode.emplace(mid,node).second)
                throw std::invalid_argument("Joint marker used more than once");
            byPart[pid].push_back(mid);
            ports.push_back({pid,node});
        }
        if (ports.empty()) throw std::invalid_argument("Joint has no moving port");
        if (!grounded) {
            model.connections.emplace(id, Connection{id,ConnectionType::Pin2D,ports,{},0});
        } else {
            int support = id;
            for (const Port& port : ports) {
                if (model.connections.count(support)) {
                    while (input.JOINTS.count(spare) || model.connections.count(spare)) ++spare;
                    support = spare;
                }
                model.connections.emplace(support, Connection{support,ConnectionType::Support,
                    {port},{Dof::Ux,Dof::Uy},0});
            }
        }
    }
    for (const auto& [id,part] : input.PARTS) {
        if (part.ID != id) throw std::invalid_argument("Inconsistent PART ID");
        if (!part.GROUND) meshPart(out,input,frame.bodies.at(id),part,byPart[id]);
    }
    std::set<int> driven;
    for (const auto& [id,motion] : input.MOTIONS) {
        if (id <= 0 || motion.ID != id || motion.TYPE != "ROTATIONAL")
            throw std::invalid_argument("Invalid rotational motion");
        const auto& j = input.JOINTS.at(motion.JOINT);
        const bool movingI = out.markerNode.count(j.I) != 0;
        const bool movingJ = out.markerNode.count(j.J) != 0;
        if (movingI == movingJ)
            throw std::invalid_argument("Drive requires exactly one ground side in I/J");
        const int node = out.markerNode.at(movingI ? j.I : j.J);
        if (!driven.insert(node).second) throw std::invalid_argument("Duplicate drive");
        model.connections.emplace(-id, Connection{-id,ConnectionType::Prescribed,
            {{model.nodes.at(node).part,node}},{Dof::Rz},0});
    }
    model.validate();
    return out;
}

} // namespace mech
