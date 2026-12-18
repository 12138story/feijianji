#include "PlanarLoads.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace mech {
namespace {

void requireLoad(bool ok, const char* reason) {
    if (!ok) throw std::invalid_argument(reason);
}

adams::LoadPoint sample(const std::vector<adams::LoadPoint>& h, double time) {
    requireLoad(!h.empty(), "empty history");
    for (size_t i = 0; i < h.size(); ++i) {
        const auto& p = h[i];
        requireLoad(std::isfinite(p.time) && std::isfinite(p.fx) &&
                    std::isfinite(p.fy) && std::isfinite(p.torque), "nonfinite history");
        if (i) requireLoad(p.time > h[i-1].time && std::isfinite(p.time-h[i-1].time),
                           "history needs strictly increasing times with finite intervals");
    }
    if (time <= h.front().time) return h.front();
    if (time >= h.back().time) return h.back();
    const auto it = std::lower_bound(h.begin(), h.end(), time,
        [](const adams::LoadPoint& p, double t) { return p.time < t; });
    const auto& a = *(it-1);
    const auto& b = *it;
    const double u = (time-a.time)/(b.time-a.time);
    return {time, (1-u)*a.fx+u*b.fx, (1-u)*a.fy+u*b.fy, (1-u)*a.torque+u*b.torque};
}

struct Attachment {
    int a, b;
    double length, c, s, u, rx, ry;
};

Attachment nearest(const Model& mesh, int part, double x, double y) {
    Attachment best{};
    double distance = 0;
    bool ambiguous = false;
    for (const auto& entry : mesh.elements) {
        const auto& e = entry.second;
        if (e.part != part) continue;
        requireLoad(e.type == "frame2d" && e.nodes.size() == 2, "expected two-node frame2d");
        for (int id : e.nodes)
            requireLoad(mesh.nodes.count(id) && mesh.nodes.at(id).part == part &&
                        mesh.nodes.at(id).id == id, "invalid beam node");
        const auto& a = mesh.nodes.at(e.nodes[0]);
        const auto& b = mesh.nodes.at(e.nodes[1]);
        const double dx = b.x-a.x, dy = b.y-a.y, L = std::hypot(dx,dy);
        requireLoad(std::isfinite(L) && L > 0, "invalid beam length");
        const double c = dx/L, s = dy/L;
        const double along = (x-a.x)*c+(y-a.y)*s;
        requireLoad(std::isfinite(along), "invalid projection");
        const double tol = 64*std::numeric_limits<double>::epsilon() *
            std::max({1.0,L,std::abs(x),std::abs(y),std::abs(a.x),std::abs(a.y)});
        const double u = along <= tol ? 0 : along >= L-tol ? 1 : along/L;
        const double rx = x-(u == 1 ? b.x : a.x+u*dx);
        const double ry = y-(u == 1 ? b.y : a.y+u*dy);
        const double d = std::hypot(rx,ry);
        requireLoad(std::isfinite(d), "invalid eccentricity");
        if (!best.length || d < distance-tol) {
            best = {a.id,b.id,L,c,s,u,rx,ry};
            distance = d;
            ambiguous = false;
        } else if (std::abs(d-distance) <= tol) {
            // Adjacent elements give identical work at their shared node.
            const bool shared = (u == 0 || u == 1) && (best.u == 0 || best.u == 1)
                && (u == 0 ? a.id : b.id) == (best.u == 0 ? best.a : best.b);
            if (!shared) ambiguous = true;
        }
    }
    requireLoad(best.length > 0, "no beam on loaded part");
    requireLoad(!ambiguous, "ambiguous nearest beam attachment");
    return best;
}

void distribute(const Attachment& q, int part, double fx, double fy, double torque,
                std::vector<NodalLoad>& out) {
    const double axial = q.c*fx+q.s*fy, shear = -q.s*fx+q.c*fy;
    const double moment = torque + q.rx*fy - q.ry*fx;
    const double u = q.u, v = 1-u, L = q.length;
    // Virtual work: axial*delta U + shear*delta V + moment*delta V'.
    // U is linear; V uses cubic Hermite interpolation with nodal slopes Rz.
    const double slope = 6*u*v/L;
    auto node = [&](int id, double n, double t, double m) {
        out.push_back({part,id,Dof::Ux,q.c*n-q.s*t});
        out.push_back({part,id,Dof::Uy,q.s*n+q.c*t});
        out.push_back({part,id,Dof::Rz,m});
    };
    node(q.a, v*axial, v*v*(1+2*u)*shear-slope*moment,
         L*u*v*v*shear+v*(1-3*u)*moment);
    node(q.b, u*axial, u*u*(1+2*v)*shear+slope*moment,
         -L*u*u*v*shear+u*(3*u-2)*moment);
}

} // namespace

void applyLoads(const adams::Model& input, const MotionFrame& frame, MeshFrame& mesh,std::vector<AppliedSample>* actual) {
    if (input.loads.empty()) return;
    requireLoad(std::isfinite(frame.time), "Invalid load time");
    std::vector<NodalLoad> pending;
    for (const auto& load : input.loads) {
        try {
            const auto named = input.partNames.find(load.part);
            requireLoad(!load.part.empty() && named != input.partNames.end(), "unknown part");
            const int id = named->second;
            requireLoad(input.PARTS.count(id) && input.PARTS.at(id).ID == id &&
                        !input.PARTS.at(id).GROUND, "expected moving part");
            requireLoad(frame.bodies.count(id) != 0, "missing pose");
            const auto& p = frame.bodies.at(id);
            const auto& r = load.point;
            const double c = std::cos(p.theta), s = std::sin(p.theta);
            const double x = 1e-3*(p.x+c*r.X-s*r.Y), y = 1e-3*(p.y+s*r.X+c*r.Y);
            requireLoad(r.Z == 0 && std::isfinite(x) && std::isfinite(y), "invalid planar point or pose");
            const auto f = sample(load.history,frame.time);
            const double fx = load.bodyFrame ? c*f.fx-s*f.fy : f.fx;
            const double fy = load.bodyFrame ? s*f.fx+c*f.fy : f.fy;
            if(actual) actual->push_back({x,y,fx,fy,.001*f.torque});
            distribute(nearest(mesh.model,id,x,y),id,fx,fy,1e-3*f.torque,pending);
        } catch (const std::invalid_argument& error) {
            throw std::invalid_argument("Load '" + load.name + "' on '" + load.part + "': " + error.what());
        }
    }
    for (const auto& f : pending) requireLoad(std::isfinite(f.value), "Nonfinite equivalent load");
    auto& loads = mesh.model.loads;
    loads.insert(loads.end(),pending.begin(),pending.end());
}

void checkLoads() {
    adams::Model input;
    const int id = input.addPart("blade",false,1,{}, {}, {}).ID;
    MotionFrame frame{};
    frame.time = 1;
    frame.bodies[id] = BodyPose{500,100,std::acos(-1.0)/2,0,0,0,0,0,0};
    MeshFrame mesh;
    auto& model = mesh.model;
    model.nodes.emplace(7,Node{7,id,0.5,0.1});
    model.nodes.emplace(9,Node{9,id,0.5,2.1});
    model.elements.emplace(3,Element{3,id,"frame2d",{7,9},0,0,0,0,{}});
    auto expect = [&](int node, Dof dof, double expected) {
        double actual = 0;
        for (const auto& f : model.loads)
            if (f.part == id && f.node == node && f.dof == dof) actual += f.value;
        // Unit-scale fixture, allowing roundoff in rotation and projection.
        if (!(std::abs(actual-expected) <= 1e-12))
            throw std::runtime_error("Planar load check failed at node " + std::to_string(node));
    };

    // Midspan: local (4,8) N, net couple 3-0.25*4 = 2 N m.
    // On a 2 m span the couple shifts 1.5 N and adds -0.5 N m at both ends.
    input.loads.push_back({"cut","blade",{1000,250,0},true,{{0,0,0,0},{2,8,16,6000}}});
    applyLoads(input,frame,mesh);
    expect(7,Dof::Ux,-2.5);
    expect(9,Dof::Ux,-5.5);
    expect(7,Dof::Uy,2);
    expect(9,Dof::Uy,2);
    expect(7,Dof::Rz,1.5);
    expect(9,Dof::Rz,-2.5);

    // Global force beyond the tip, plus a constant independent couple.
    input.loads = {{"tip","blade",{2500,0,0},false,{{0,2,0,0},{2,6,0,0}}},
                   {"couple","blade",{2000,0,0},false,{{0,0,0,1000}}}};
    for (double time : {-1.0,3.0}) {
        model.loads.clear();
        frame.time = time;
        applyLoads(input,frame,mesh);
        const double force = time < 0 ? 2 : 6;
        expect(9,Dof::Ux,force);
        expect(9,Dof::Uy,0);
        expect(9,Dof::Rz,1-0.5*force);
        expect(7,Dof::Rz,0);
    }
    const auto count = model.loads.size();
    input.loads.back().history.push_back({0,1,0,0});
    try {
        applyLoads(input,frame,mesh);
    } catch (const std::invalid_argument&) {
        if (model.loads.size() == count) return;
        throw std::runtime_error("Invalid history left partial loads");
    }
    throw std::runtime_error("Duplicate load times accepted");
}

} // namespace mech
