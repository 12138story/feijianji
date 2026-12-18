#include "PlanarMotion.h"
#include "AdamsMotionExpression.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>
#include <stdexcept>
#include <utility>

namespace mech {
namespace {
using Vec = std::vector<double>;
using Matrix = std::vector<Vec>;
using Index = std::size_t;
constexpr double rad = 0.01745329251994329577;
constexpr double closure = 1e-12; // dimensionless, translations scaled by marker reach

void require(bool ok, const std::string& message) {
    if (!ok) throw std::invalid_argument(message);
}

double normInf(const Vec& v) {
    double result = 0;
    for (double x : v) {
        if (!std::isfinite(x)) throw std::runtime_error("Nonfinite planar motion");
        result = std::max(result, std::abs(x));
    }
    return result;
}

// Complete pivoting on the scaled Jacobian. Keep dependent rows for
// residual checks, without forming normal equations or regularizing pivots.
struct Factor {
    Matrix lu;
    std::vector<Index> rows, cols;
    Index rank = 0;
    int orientation = 1;

    Factor(Matrix a, Index n) : lu(std::move(a)), rows(lu.size()), cols(n) {
        std::iota(rows.begin(), rows.end(), Index{0});
        std::iota(cols.begin(), cols.end(), Index{0});
        for (Index k = 0; k < n && k < lu.size(); ++k) {
            Index r = k, c = k;
            for (Index i = k; i < lu.size(); ++i)
                for (Index j = k; j < n; ++j)
                    if (std::abs(lu[i][j]) > std::abs(lu[r][c])) { r = i; c = j; }
            if (std::abs(lu[r][c]) <= 1e-10) break;
            if (r != k) {
                std::swap(rows[r], rows[k]);
                std::swap(lu[r], lu[k]);
                orientation *= -1;
            }
            if (c != k) {
                std::swap(cols[c], cols[k]);
                for (auto& row : lu) std::swap(row[c], row[k]);
                orientation *= -1;
            }
            if (lu[k][k] < 0) orientation *= -1;
            for (Index i = k + 1; i < lu.size(); ++i) {
                lu[i][k] /= lu[k][k];
                for (Index j = k + 1; j < n; ++j)
                    lu[i][j] -= lu[i][k] * lu[k][j];
            }
            ++rank;
        }
    }

    Vec solve(const Vec& rhs) const {
        if (rank != cols.size()) throw std::runtime_error("Singular driven Jacobian");
        Vec y(rank), x(rank);
        for (Index i = 0; i < rank; ++i) {
            y[i] = rhs[rows[i]];
            for (Index j = 0; j < i; ++j) y[i] -= lu[i][j] * y[j];
        }
        for (Index i = rank; i-- > 0;) {
            for (Index j = i + 1; j < rank; ++j) y[i] -= lu[i][j] * x[cols[j]];
            x[cols[i]] = y[i] / lu[i][i];
        }
        normInf(x);
        return x;
    }
};

struct Port { Index base; double x, y; };
struct Pin { Port i, j; };
struct Actuator { Index i, j; double sign; std::string expression; };
struct State { double time; Vec q, v, a; };
struct Equations {
    Matrix jac;
    Vec correction, velocity, acceleration;
};

struct System {
    Index n = 0;
    double length = 1;
    std::map<int, Index> base;
    std::vector<Pin> pins;
    std::vector<Actuator> drives;
    Vec initial;
    int branch = 0;

    System(const adams::Model& m, double start) {
        require(m.UNITS.LENGTH == "MILLIMETER" && m.UNITS.TIME == "SECOND", "Expected mm and s");
        int ground = 0;
        for (const auto& [id, p] : m.PARTS) {
            require(id > 0 && id == p.ID, "Invalid PART ID");
            normInf({p.QG.X,p.QG.Y,p.QG.Z,p.REULER.ALPHA,p.REULER.GAMMA});
            require(p.REULER.BETA == 0, "PART REULER BETA must be zero");
            if (p.GROUND) {
                require(!ground, "Multiple ground PARTs");
                ground = id;
            } else {
                base[id] = n;
                n += 3;
            }
        }
        require(ground && n, "Expected one ground and moving PARTs");
        base[ground] = n; // fixed trailing triplet in state, never in Jacobian
        for (const auto& [id, k] : m.MARKERS) {
            require(id > 0 && id == k.ID && base.count(k.PART), "Invalid MARKER ID or PART");
            normInf({k.QP.X,k.QP.Y,k.QP.Z});
        }
        std::map<int, std::vector<int>> graph;
        for (const auto& [id, j] : m.JOINTS) {
            require(id > 0 && id == j.ID && j.TYPE == "REVOLUTE", "Invalid or unsupported JOINT");
            std::set<int> members;
            auto marker = [&](int key) -> const adams::Marker& {
                require(m.MARKERS.count(key) != 0, "Missing JOINT marker");
                const auto& k = m.MARKERS.at(key);
                require(members.insert(k.PART).second, "Repeated PART in JOINT");
                normInf({k.REULER.ALPHA,k.REULER.BETA,k.REULER.GAMMA});
                require(std::abs(std::sin(k.REULER.BETA * rad)) <= 1e-8, "Nonplanar JOINT axis");
                return k;
            };
            const auto& i = marker(j.I);
            auto port = [&](const adams::Marker& k) {
                length = std::max({length,std::abs(k.QP.X),std::abs(k.QP.Y)});
                return Port{base.at(k.PART), k.QP.X, k.QP.Y};
            };
            auto connect = [&](int key) {
                const auto& k = marker(key);
                require(std::cos(i.REULER.BETA*rad)*std::cos(k.REULER.BETA*rad) > 0,
                        "Opposed JOINT axes");
                const double dz = (m.PARTS.at(i.PART).QG.Z + i.QP.Z)
                                - (m.PARTS.at(k.PART).QG.Z + k.QP.Z);
                require(std::abs(dz) <= 1e-6, "JOINT markers differ in Z");
                pins.push_back({port(i), port(k)});
                graph[i.PART].push_back(k.PART);
                graph[k.PART].push_back(i.PART);
            };
            connect(j.J);
            for (int key : j.extra) connect(key);
        }
        std::set<int> visited{ground};
        std::vector<int> queue{ground};
        for (Index i = 0; i < queue.size(); ++i)
            for (int next : graph[queue[i]])
                if (visited.insert(next).second) queue.push_back(next);
        require(visited.size() == base.size(), "PART disconnected from ground");

        std::set<int> driven;
        for (const auto& [id, d] : m.MOTIONS) {
            require(id > 0 && id == d.ID && d.TYPE == "ROTATIONAL" && m.JOINTS.count(d.JOINT),
                    "Invalid MOTION or missing JOINT");
            require(driven.insert(d.JOINT).second, "Duplicate JOINT drive");
            const auto& j = m.JOINTS.at(d.JOINT);
            const auto& i = m.MARKERS.at(j.I);
            const auto& k = m.MARKERS.at(j.J);
            require(std::abs(evaluateAdamsMotion(d.FUNCTION,start).angle * rad) <= 1e-10,
                    "MOTION increment must be zero at START_TIME");
            drives.push_back({base.at(i.PART), base.at(k.PART),
                              std::cos(i.REULER.BETA*rad) > 0 ? rad : -rad, d.FUNCTION});
        }
        initial.resize(n+3);
        for (const auto& [id, p] : m.PARTS) {
            const Index b = base.at(id);
            initial[b] = p.QG.X / length;
            initial[b+1] = p.QG.Y / length;
            initial[b+2] = (p.REULER.ALPHA + p.REULER.GAMMA)*rad;
        }
        normInf(initial);
        auto eq = assemble(initial,start);
        eq.jac.resize(2*pins.size());
        eq.correction.resize(eq.jac.size());
        require(normInf(eq.correction)*length <= 1e-6, "Initial JOINT markers do not coincide");
        const Index mobility = n - Factor(std::move(eq.jac),n).rank;
        require(mobility == drives.size(), "Jacobian mobility " + std::to_string(mobility)
                + " differs from drive count " + std::to_string(drives.size()));
    }

    Equations assemble(const Vec& q, double time, const Vec* velocity = nullptr) const {
        const Index count = 2*pins.size()+drives.size();
        Equations eq{Matrix(count,Vec(n)),Vec(count),Vec(count),Vec(count)};
        Index r = 0;
        for (const auto& pin : pins) {
            auto side = [&](Port p, double s) {
                const Index b = p.base;
                const double c = std::cos(q[b+2]), t = std::sin(q[b+2]);
                const double x = c*(p.x/length)-t*(p.y/length);
                const double y = t*(p.x/length)+c*(p.y/length);
                eq.correction[r] -= s*(q[b]+x);
                eq.correction[r+1] -= s*(q[b+1]+y);
                if (b == n) return;
                eq.jac[r][b] = eq.jac[r+1][b+1] = s;
                eq.jac[r][b+2] = -s*y;
                eq.jac[r+1][b+2] = s*x;
                if (velocity) {
                    // R''p = alpha Z cross Rp - omega^2 Rp.
                    const double w = (*velocity)[b+2];
                    eq.acceleration[r] += s*w*w*x;
                    eq.acceleration[r+1] += s*w*w*y;
                }
            };
            side(pin.i,1);
            side(pin.j,-1);
            r += 2;
        }
        for (const auto& d : drives) {
            const auto law = evaluateAdamsMotion(d.expression,time);
            const Index i = d.i+2, j = d.j+2;
            if (i < n) eq.jac[r][i] = 1;
            if (j < n) eq.jac[r][j] = -1;
            eq.correction[r] = d.sign*law.angle - (q[i]-initial[i]) + (q[j]-initial[j]);
            eq.velocity[r] = d.sign*law.velocity;
            eq.acceleration[r] = d.sign*law.acceleration;
            ++r;
        }
        return eq;
    }

    static Vec rates(const Factor& factor, const Matrix& jac, const Vec& rhs) {
        Vec x = factor.solve(rhs);
        const double tol = 1e-10 * (1 + normInf(rhs) + normInf(x));
        for (Index i = 0; i < jac.size(); ++i) {
            const double err = std::inner_product(jac[i].begin(),jac[i].end(),x.begin(),-rhs[i]);
            if (!(std::abs(err) <= tol)) throw std::runtime_error("Inconsistent motion derivatives");
        }
        x.resize(x.size()+3); // zero ground rates
        return x;
    }

    bool correct(State& out, const State* prev) {
        for (int iteration = 0; iteration < 24; ++iteration) {
            auto eq = assemble(out.q,out.time);
            const double error = normInf(eq.correction);
            Factor factor(eq.jac,n);
            if (factor.rank != n) return false;
            if (error <= closure) {
                // A square Jacobian cannot change determinant sign along a regular branch.
                if (eq.jac.size() == n) {
                    if (branch && branch != factor.orientation) return false;
                    branch = factor.orientation;
                }
                if (prev) {
                    for (Index i = 2; i < n; i += 3)
                        if (std::abs(out.q[i]-prev->q[i]) > 0.1) return false;
                }
                out.v = rates(factor,eq.jac,eq.velocity);
                out.a = rates(factor,eq.jac,assemble(out.q,out.time,&out.v).acceleration);
                return true;
            }
            const Vec delta = factor.solve(eq.correction);
            bool accepted = false;
            for (double damping = 1; damping >= 1.0/1024; damping *= 0.5) {
                Vec trial = out.q;
                for (Index i = 0; i < n; ++i) trial[i] += damping*delta[i];
                if (normInf(assemble(trial,out.time).correction) < error) {
                    out.q.swap(trial);
                    accepted = true;
                    break;
                }
            }
            if (!accepted) return false;
        }
        return false;
    }

    State advance(const State& from, double target, int depth = 0) {
        const double dt = target-from.time;
        State next{target,from.q,{},{}};
        bool small = true;
        for (Index i = 0; i < n; ++i) {
            const double linear = dt*from.v[i], quadratic = 0.5*dt*from.a[i]*dt;
            if (i%3 == 2 && std::abs(linear)+std::abs(quadratic) > 0.08) small = false;
            next.q[i] += linear+quadratic;
        }
        if (small && correct(next,&from)) {
            for (Index i = 2; i < n; i += 3)
                if (std::abs(dt*next.v[i]) > 0.1 || std::abs(dt*(next.v[i]-from.v[i])) > 0.05)
                    small = false;
            if (small) return next;
        }
        const double mid = from.time + 0.5*dt;
        if (depth >= 28 || !(mid > from.time && mid < target))
            throw std::runtime_error("Singular or infeasible planar continuation near t="
                                     + std::to_string(target));
        const State half = advance(from,mid,depth+1);
        return advance(half,target,depth+1);
    }

    MotionFrame frame(const State& s) const {
        MotionFrame result{s.time,{}};
        for (const auto& [id,b] : base) {
            BodyPose pose{s.q[b]*length,s.q[b+1]*length,s.q[b+2],
                          s.v[b]*length,s.v[b+1]*length,s.v[b+2],
                          s.a[b]*length,s.a[b+1]*length,s.a[b+2]};
            normInf({pose.x,pose.y,pose.theta,pose.vx,pose.vy,pose.omega,pose.ax,pose.ay,pose.alpha});
            result.bodies.emplace(id,pose);
        }
        return result;
    }
};
} // namespace

std::vector<MotionFrame> solveMotion(const adams::Model& model, const adams::SimulationSettings& settings) {
    const double start = settings.START_TIME, end = settings.END_TIME;
    const double duration = end-start;
    require(std::isfinite(duration) && duration > 0 && settings.NUMBER_OF_STEPS > 0,
            "Invalid simulation time range or step count");
    const Index steps = static_cast<Index>(settings.NUMBER_OF_STEPS);
    System system(model,start);
    State current{start,system.initial,{},{}};
    if (!system.correct(current,nullptr))
        throw std::runtime_error("Singular initial assembly or dependent drives");
    std::vector<MotionFrame> frames;
    frames.reserve(steps+1);
    frames.push_back(system.frame(current));
    for (Index i = 1; i <= steps; ++i) {
        const double time = i == steps ? end : start+duration*(double(i)/double(steps));
        require(time > current.time, "Output times indistinguishable at double precision");
        current = system.advance(current,time);
        frames.push_back(system.frame(current));
    }
    return frames;
}
} // namespace mech
