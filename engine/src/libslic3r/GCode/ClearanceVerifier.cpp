#include "ClearanceVerifier.hpp"
#include "libslic3r/Nonplanar/Research.hpp"
#include "libslic3r.h"
#include <math.h>
#include <memory>
#include "ConformalTravel.hpp"
#include "GCodeProcessor.hpp"
#include "ToolKinematics.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ChunkedVector.hpp"
#include "libslic3r/Exception.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/I18N.hpp"
#include "libslic3r/Nonplanar/AutoMode.hpp"
#include "libslic3r/Nonplanar/HeadBoxLabel.hpp"
#include "libslic3r/Nonplanar/HeadEnvelope.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Nonplanar/CurvedTopsSurface.hpp"
#include "libslic3r/Nonplanar/Wave.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/PrintBase.hpp"
#include "libslic3r/format.hpp"
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_invoke.h>
#include <tbb/parallel_sort.h>
#include <tbb/task_arena.h>
#include <boost/log/trivial.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <typeinfo>
#include <cstdlib>
#include <exception>
#include <mutex>
#include <fstream>
#include <ios>
#include <sstream>
#include <unordered_map>
#include <cstddef>
#include <functional>
#include <initializer_list>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <string>
#include <tuple>
#include <vector>
#include <utility>

namespace Slic3r {
namespace {
constexpr double Inf = std::numeric_limits<double>::infinity();
constexpr double ContactTolerance = 1e-5;
constexpr double SameLayerTolerance = 0.02, TipRingHeight = 0.25;
constexpr double LandContactMax = 0.10, LandContactShare = 0.5, StrictLandContact = 0.02;
constexpr double ExactNozzleSlack = 0.01;
constexpr double DuctGrazeDepth = 1.0;
constexpr double ClearStep = 1e-4;

bool tip_ring(const Nonplanar::HeadBox &raw, const Nonplanar::HeadEnvelope &head, bool nozzle, bool infinite)
{
    const Vec2d radius = raw.min.head<2>().cwiseAbs().cwiseMax(raw.max.head<2>().cwiseAbs());
    return nozzle && !infinite && raw.min.z() <= TipRingHeight && radius.norm() <= head.tip_allowance.radius;
}

bool is_nozzle(const Nonplanar::HeadBox &box, const Nonplanar::HeadEnvelope &head)
{
    const Vec2d radius = box.min.head<2>().cwiseAbs().cwiseMax(box.max.head<2>().cwiseAbs());
    return box.nozzle || (!box.infinite_x && !box.infinite_y && box.min.z() == 0. &&
                          box.min.head<2>().maxCoeff() <= 0. && box.max.head<2>().minCoeff() >= 0. &&
                          radius.norm() <= head.tip_allowance.radius);
}

Vec3d move_tip(const GCodeProcessorResult &result, size_t i, bool rotary)
{
    return !rotary && result.has_joints() ? result.joints[i].xyz : Vec3d(result.moves[i].position.cast<double>());
}

Nonplanar::HeadBox prepared_box(Nonplanar::HeadBox box, const Nonplanar::HeadEnvelope &head)
{
    box.nozzle = is_nozzle(box, head);
    if (!box.nozzle) {
        box.min.head<2>().array() -= head.lateral_margin;
        box.max.head<2>().array() += head.lateral_margin;
        box.min.z() -= head.margin;
        box.max.z() += head.margin;
    } else if (!box.infinite_x && !box.infinite_y) {
        const Vec2d radius = box.min.head<2>().cwiseAbs().cwiseMax(box.max.head<2>().cwiseAbs());
        if (radius.norm() <= head.tip_allowance.radius)
            box.min.z() = std::max(box.min.z(), head.tip_allowance.height);
    }
    return box;
}

double land_radius(const Nonplanar::HeadEnvelope &nozzle)
{
    double r = 0.;
    for (const Nonplanar::HeadBox &box : nozzle.boxes)
        if (box.min.z() <= 1e-9 && !box.infinite_x && !box.infinite_y)
            r = std::max(r, box.min.head<2>().cwiseAbs().cwiseMax(box.max.head<2>().cwiseAbs()).norm());
    return r;
}

Nonplanar::HeadEnvelope fine_nozzle(const Nonplanar::HeadEnvelope &nozzle)
{
    constexpr double FineSlice = 0.05;
    constexpr int    FineStrips = 16;
    std::map<std::pair<double, double>, std::vector<const Nonplanar::HeadBox *>> bands;
    for (const Nonplanar::HeadBox &box : nozzle.boxes)
        if (!box.infinite_x && !box.infinite_y)
            bands[{ box.min.z(), box.max.z() }].push_back(&box);
    std::vector<std::pair<double, double>> profile;
    for (const auto &[z, boxes] : bands) {
        double r = 0.;
        for (const Nonplanar::HeadBox *b : boxes)
            r = std::max({ r, -b->min.x(), b->max.x(), -b->min.y(), b->max.y() });
        if (profile.empty())
            profile.emplace_back(z.first, r);
        profile.emplace_back(z.second, r);
    }
    auto radius_at = [&profile](double z) {
        for (size_t i = 1; i < profile.size(); ++i)
            if (z <= profile[i].first + 1e-9) {
                const auto &[z0, r0] = profile[i - 1];
                const auto &[z1, r1] = profile[i];
                return z1 > z0 ? r0 + (r1 - r0) * std::clamp((z - z0) / (z1 - z0), 0., 1.) : r1;
            }
        return profile.back().second;
    };
    Nonplanar::HeadEnvelope out = nozzle;
    out.boxes.clear();
    for (const Nonplanar::HeadBox &box : nozzle.boxes)
        if (box.infinite_x || box.infinite_y)
            out.boxes.push_back(box);
    for (const auto &[z, boxes] : bands) {
        const double r_lo = radius_at(z.first), r_hi = radius_at(z.second);
        if (z.first <= 1e-9 || !(r_hi > r_lo + 1e-6)) {
            for (const Nonplanar::HeadBox *b : boxes)
                out.boxes.push_back(*b);
            continue;
        }
        const int slices = std::max(1, int(std::ceil((z.second - z.first) / FineSlice - 1e-9)));
        for (int k = 0; k < slices; ++k) {
            const double s0 = z.first + (z.second - z.first) * k / slices, s1 = z.first + (z.second - z.first) * (k + 1) / slices;
            const double r  = radius_at(s1);
            for (int strip = 0; strip < FineStrips; ++strip) {
                const double y0 = -r + 2. * r * strip / FineStrips, y1 = -r + 2. * r * (strip + 1) / FineStrips;
                const double inner = y0 <= 0. && y1 >= 0. ? 0. : std::min(std::abs(y0), std::abs(y1));
                const double half  = std::sqrt(std::max(0., r * r - inner * inner));
                Nonplanar::HeadBox fine;
                fine.name   = boxes.front()->name + "_fine";
                fine.min    = Vec3d(-half, y0, s0);
                fine.max    = Vec3d(half, y1, s1);
                fine.nozzle = true;
                out.boxes.push_back(fine);
            }
        }
    }
    return out;
}

struct TableObstacle
{
    std::string name;
    bool cradle = false;
    Vec3d min, max;
    std::vector<std::pair<Vec3d, Vec3d>> boxes;
    struct Block { Vec3d min, max; size_t first, last; };
    std::vector<Block> blocks;
};

std::vector<TableObstacle> table_obstacles(const Nonplanar::HeadEnvelope &head, const ToolKinematics &kinematics)
{
    if (head.extensions.empty() || kinematics.layout() != RotaryLayout::TableBC) return {};
    const auto json = nlohmann::json::parse(head.extensions);
    const auto found = json.find("table_obstacles");
    if (found == json.end()) return {};
    std::vector<TableObstacle> out;
    for (const auto &item : *found) {
        TableObstacle solid;
        solid.name = item.at("name").get<std::string>();
        const std::string frame = item.at("frame").get<std::string>();
        if (frame != "table" && frame != "cradle") throw RuntimeError("Unknown table obstacle frame.");
        solid.cradle = frame == "cradle";
        solid.min = Vec3d::Constant(Inf);
        solid.max = Vec3d::Constant(-Inf);
        for (const auto &box : item.at("boxes")) {
            Vec3d lo, hi;
            for (int axis = 0; axis < 3; ++axis) {
                lo[axis] = box.at("min").at(axis).get<double>();
                hi[axis] = box.at("max").at(axis).get<double>();
            }
            if (!lo.allFinite() || !hi.allFinite() || (lo.array() > hi.array()).any())
                throw RuntimeError("Invalid table obstacle bounds.");
            solid.min = solid.min.cwiseMin(lo);
            solid.max = solid.max.cwiseMax(hi);
            solid.boxes.emplace_back(lo, hi);
        }
        if (solid.boxes.empty()) throw RuntimeError("A table obstacle must contain at least one box.");
        std::sort(solid.boxes.begin(), solid.boxes.end(), [](const auto &a, const auto &b) { return a.first.y() < b.first.y(); });
        for (size_t first = 0; first < solid.boxes.size(); first += 16) {
            TableObstacle::Block block { Vec3d::Constant(Inf), Vec3d::Constant(-Inf), first, std::min(first + 16, solid.boxes.size()) };
            for (size_t i = first; i < block.last; ++i) {
                block.min = block.min.cwiseMin(solid.boxes[i].first);
                block.max = block.max.cwiseMax(solid.boxes[i].second);
            }
            solid.blocks.emplace_back(std::move(block));
        }
        out.emplace_back(std::move(solid));
    }
    return out;
}

double obstacle_gap(const Vec3d &centre, const Vec3d &half, const Matrix3d &rotation,
                    const Vec3d &lo, const Vec3d &hi)
{
    const Vec3d delta = centre - 0.5 * (lo + hi), radius = 0.5 * (hi - lo);
    double gap = -Inf;
    auto project = [&](const Vec3d &axis) {
        const double length = axis.norm();
        if (length < 1e-10) return;
        const Vec3d unit = axis / length;
        gap = std::max(gap, std::abs(unit.dot(delta)) - unit.cwiseAbs().dot(radius) -
                            (rotation.transpose() * unit).cwiseAbs().dot(half));
    };
    for (int i = 0; i < 3; ++i) {
        project(Vec3d::Unit(i));
        project(rotation.col(i));
        for (int j = 0; j < 3; ++j) project(Vec3d::Unit(i).cross(rotation.col(j)));
    }
    return gap;
}

double table_clearance(const std::vector<TableObstacle> &obstacles, const std::vector<Nonplanar::HeadBox> &head,
                       const ToolKinematics &kinematics, const JointPose &joints, const ToolPose &pose,
                       const Matrix3d &frame, const Vec3d &grow, double theta, std::string &component)
{
    if (obstacles.empty()) return Inf;
    const auto &geometry = static_cast<const RotaryKinematics &>(kinematics).geometry();
    const double c = (joints.rot[1] - geometry.home[1]) * (geometry.reversed[1] ? -1. : 1.) * M_PI / 180.;
    const Matrix3d yaw = Eigen::AngleAxisd(c, Vec3d::UnitZ()).toRotationMatrix();
    const Matrix3d table_rotation = frame.transpose(), cradle_rotation = yaw * table_rotation;
    double best = Inf;
    for (const auto &box : head) {
        const Vec3d table_centre = pose.tip + table_rotation * (0.5 * (box.min + box.max));
        const Vec3d cradle_centre = yaw * table_centre;
        const Vec3d half = 0.5 * (box.max - box.min) + grow +
            Vec3d::Constant(theta * box.min.cwiseAbs().cwiseMax(box.max.cwiseAbs()).norm() * 0.5);
        const Vec3d table_radius = table_rotation.cwiseAbs() * half, cradle_radius = cradle_rotation.cwiseAbs() * half;
        for (const auto &solid : obstacles) {
            const Vec3d &centre = solid.cradle ? cradle_centre : table_centre;
            const Vec3d &radius = solid.cradle ? cradle_radius : table_radius;
            if ((centre.array() + radius.array() < solid.min.array()).any() ||
                (centre.array() - radius.array() > solid.max.array()).any()) continue;
            const Matrix3d &rotation = solid.cradle ? cradle_rotation : table_rotation;
            for (const auto &block : solid.blocks) {
                if ((centre.array() + radius.array() < block.min.array()).any() ||
                    (centre.array() - radius.array() > block.max.array()).any()) continue;
                for (size_t i = block.first; i < block.last; ++i) {
                    const auto &bounds = solid.boxes[i];
                    if ((centre.array() + radius.array() < bounds.first.array()).any() ||
                        (centre.array() - radius.array() > bounds.second.array()).any()) continue;
                    const double gap = obstacle_gap(centre, half, rotation, bounds.first, bounds.second);
                    if (gap < best) { best = gap; component = "machine/" + solid.name + "/" + box.name; }
                }
            }
        }
    }
    return best;
}

using Corners = std::array<Vec3d, 8>;
Corners bead_corners(const ToolPose &a, const ToolPose &b, double width, double height)
{
    Corners corners;
    for (int end = 0; end < 2; ++end) {
        const ToolPose &p = end == 0 ? a : b;
        Vec3d side = p.axis.cross(b.tip - a.tip);
        if (side.squaredNorm() < 1e-20) side = p.axis.unitOrthogonal();
        side.normalize();
        for (int sign = 0; sign < 2; ++sign)
            for (int depth = 0; depth < 2; ++depth)
                corners[4 * end + 2 * sign + depth] = p.tip + (sign == 0 ? -0.5 : 0.5) * width * side - depth * height * p.axis;
    }
    return corners;
}
using BeadAxes = std::array<Vec3d, 15>;
BeadAxes bead_axes(const Corners &bead)
{
    constexpr std::array<size_t, 15> slot { 2, 1, 3, 4, 0, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14 };
    BeadAxes axes;
    size_t   n   = 0;
    auto     add = [&](const Vec3d &raw_axis) {
        const double length = raw_axis.norm();
        axes[slot[n++]] = length < 1e-12 ? Vec3d::Zero().eval() : (raw_axis / length).eval();
    };
    const std::array<Vec3d, 3> edges { bead[4] - bead[0], bead[2] - bead[0], bead[1] - bead[0] };
    for (int k = 0; k < 3; ++k) {
        add(Vec3d::Unit(k));
        add(edges[k].cross(edges[(k + 1) % 3]));
        for (int j = 0; j < 3; ++j)
            add(edges[k].cross(Vec3d::Unit(j)));
    }
    return axes;
}
struct BeadSweep
{
    struct Slab { double lo, hi, radius, speed, up; };
    std::array<Slab, 15> slabs;
    size_t               count = 0;

    static bool clip(const Slab &s, double lift, double &enter, double &leave)
    {
        const double lo = s.lo - lift * s.up, hi = s.hi - lift * s.up;
        if (std::abs(s.speed) < 1e-12) return lo < s.radius && hi > -s.radius;
        double t0 = (lo - s.radius) / s.speed, t1 = (hi + s.radius) / s.speed;
        if (t0 > t1) std::swap(t0, t1);
        enter = std::max(enter, t0); leave = std::min(leave, t1);
        return enter < leave;
    }
    bool start(const Corners &bead, const BeadAxes &axes, const Vec3d &a, const Vec3d &b, const Nonplanar::HeadBox &box, double lift)
    {
        const Vec3d centre = 0.5 * (box.min + box.max), half = 0.5 * (box.max - box.min), sweep = b - a;
        std::array<Eigen::Array<double, 8, 1>, 3> rel;
        for (size_t i = 0; i < bead.size(); ++i)
            for (int k = 0; k < 3; ++k)
                rel[size_t(k)][Eigen::Index(i)] = bead[i][k] - a[k] - centre[k];
        double enter = 0., leave = 1.;
        count = 0;
        for (const Vec3d &axis : axes) {
            if (axis.isZero(0.)) continue;
            const Eigen::Array<double, 8, 1> p = axis.x() * rel[0] + (axis.y() * rel[1] + axis.z() * rel[2]);
            const double lo = p.minCoeff(), hi = p.maxCoeff();
            slabs[count] = { lo + ContactTolerance, hi - ContactTolerance, axis.cwiseAbs().dot(half), axis.dot(sweep), axis.z() };
            if (!clip(slabs[count++], lift, enter, leave)) return false;
        }
        return true;
    }
    bool contact(double lift) const
    {
        double from = 0., to = 1.;
        for (size_t i = 0; i < count; ++i)
            if (!clip(slabs[i], lift, from, to)) return false;
        return true;
    }
    double clear(double lo, double hi) const
    {
        if (contact(hi)) return hi;
        while (hi - lo > ClearStep) {
            const double mid = 0.5 * (lo + hi);
            (contact(mid) ? lo : hi) = mid;
        }
        return hi;
    }
};
struct UprightBead { uint32_t move, last, run; uint16_t piece, pieces; };
class BeadGrid
{
public:
    BeadGrid(const GCodeProcessorResult &result, bool rotary) : m_result(result), m_rotary(rotary)
    {
        static std::atomic<uint64_t> serial { 0 };
        m_serial = ++serial;
    }
    size_t size() const { return m_upright.size(); }
    void reserve(size_t beads) { m_upright.reserve(beads); }
    void deposit_upright(size_t move, size_t last, size_t run, int piece = 0, int pieces = 1)
    {
        m_upright.push_back({ uint32_t(move), uint32_t(last), uint32_t(run), uint16_t(piece), uint16_t(pieces) });
    }
    void index()
    {
        m_bounds.resize(size());
        tbb::parallel_for(tbb::blocked_range<size_t>(0, size(), 1024), [&](const tbb::blocked_range<size_t> &range) {
            for (size_t id = range.begin(); id < range.end(); ++id) {
                Vec3d lo = Vec3d::Constant(Inf), hi = Vec3d::Constant(-Inf);
                for (const Vec3d &v : corners(id)) {
                    lo = lo.cwiseMin(v); hi = hi.cwiseMax(v);
                }
                m_bounds[id] = { lo, hi };
            }
        });
        lay_cells();
        m_order.resize(size());
        std::iota(m_order.begin(), m_order.end(), 0u);
        if (!m_order.empty()) {
            m_nodes.resize(2 * ((size() + LeafBeads - 1) / LeafBeads) - 1);
            build(0, 0, uint32_t(size()));
        }
    }
    struct PreparedBox { Nonplanar::HeadBox box; bool ring; };
    struct FloorNode { Vec3d min, max; uint32_t first, last, right, lowest; };
    static constexpr double ReachStep = 0.05;
    struct Reach { double from; Vec2d min, max; };
    struct PreparedHead
    {
        std::vector<Reach>       reach;
        double                   lowest = Inf;
        std::vector<PreparedBox> boxes;
        std::vector<FloorNode>   nodes;
        std::vector<uint32_t>    order, loose;
        Vec3d                    min { Vec3d::Constant(Inf) }, max { Vec3d::Constant(-Inf) };
        bool                     infinite = false, all_nozzle = true;
    };
    static PreparedHead prepare(const Nonplanar::HeadEnvelope &head)
    {
        PreparedHead out;
        for (const auto &raw : head.boxes) {
            auto box = prepared_box(raw, head);
            if (box.min.z() > box.max.z()) continue;
            const bool ring = tip_ring(raw, head, box.nozzle, box.infinite_x || box.infinite_y);
            const bool infinite = box.infinite_x || box.infinite_y;
            (ring || infinite ? out.loose : out.order).push_back(uint32_t(out.boxes.size()));
            out.infinite |= infinite;
            out.all_nozzle &= box.nozzle;
            if (!infinite) out.min = out.min.cwiseMin(box.min), out.max = out.max.cwiseMax(box.max);
            out.boxes.push_back({ std::move(box), ring });
        }
        auto build = [&out](auto &self, uint32_t first, uint32_t last) -> void {
            const size_t node = out.nodes.size();
            FloorNode    bounds { Vec3d::Constant(Inf), Vec3d::Constant(-Inf), first, last, 0, uint32_t(-1) };
            Vec3d        c_lo = Vec3d::Constant(Inf), c_hi = Vec3d::Constant(-Inf);
            for (uint32_t n = first; n < last; ++n) {
                const Nonplanar::HeadBox &box = out.boxes[out.order[n]].box;
                bounds.min = bounds.min.cwiseMin(box.min); bounds.max = bounds.max.cwiseMax(box.max);
                bounds.lowest = std::min(bounds.lowest, out.order[n]);
                c_lo = c_lo.cwiseMin(box.min + box.max); c_hi = c_hi.cwiseMax(box.min + box.max);
            }
            out.nodes.push_back(bounds);
            if (last - first <= 4) return;
            int axis;
            (c_hi - c_lo).maxCoeff(&axis);
            const uint32_t mid = first + (last - first) / 2;
            std::nth_element(out.order.begin() + first, out.order.begin() + mid, out.order.begin() + last, [&out, axis](uint32_t x, uint32_t y) {
                const auto &bx = out.boxes[x].box, &by = out.boxes[y].box;
                const double cx = bx.min[axis] + bx.max[axis], cy = by.min[axis] + by.max[axis];
                return cx < cy || (cx == cy && x < y);
            });
            self(self, first, mid);
            out.nodes[node].right = uint32_t(out.nodes.size());
            self(self, mid, last);
        };
        for (const uint32_t i : out.order) {
            const Nonplanar::HeadBox &box = out.boxes[i].box;
            out.reach.push_back({ box.min.z(), box.min.head<2>(), box.max.head<2>() });
        }
        std::sort(out.reach.begin(), out.reach.end(), [](const Reach &x, const Reach &y) { return x.from < y.from; });
        for (size_t i = 1; i < out.reach.size(); ++i) {
            out.reach[i].min = out.reach[i].min.cwiseMin(out.reach[i - 1].min);
            out.reach[i].max = out.reach[i].max.cwiseMax(out.reach[i - 1].max);
        }
        if (!out.reach.empty()) {
            out.lowest = out.reach.front().from;
            const size_t       steps = std::min<size_t>(4096, size_t((out.reach.back().from - out.lowest) / ReachStep) + 2);
            std::vector<Reach> table;
            for (size_t k = 0, i = 0; k < steps; ++k) {
                while (i + 1 < out.reach.size() && (k + 1 == steps || out.reach[i + 1].from <= out.lowest + double(k + 1) * ReachStep + 1e-9)) ++i;
                table.push_back(out.reach[i]);
            }
            out.reach = std::move(table);
        }
        if (!out.order.empty()) build(build, 0, uint32_t(out.order.size()));
        return out;
    }
    struct Query
    {
        Vec3d               a, b;
        const PreparedHead *head = nullptr;
        size_t              run = 0, limit = 0, run_start = 0;
        unsigned int        layer = 0;
        bool                extruding = false;
    };
    struct Contact
    {
        Query  query;
        double gap = Inf;
        size_t box = size_t(-1);
    };
    double clearance(const Query &q, double bound, std::string &component, bool &tolerated, Contact *contact = nullptr) const
    {
        size_t       box   = q.head->boxes.size();
        const double first = nearest(q, bound, box, tolerated);
        if (box < q.head->boxes.size()) component = q.head->boxes[box].box.name;
        if (contact != nullptr) *contact = { q, first, box };
        return first < -ContactTolerance ? -clear_lift(q, -first) : first;
    }
    uint32_t struck(const Contact &contact) const
    {
        const Query &q = contact.query;
        if (q.head == nullptr || contact.box >= q.head->boxes.size()) return uint32_t(-1);
        const PreparedBox &prepared = q.head->boxes[contact.box];
        const Nonplanar::HeadBox &box = prepared.box;
        const Vec3d ab_lo = q.a.cwiseMin(q.b), ab_hi = q.a.cwiseMax(q.b);
        std::vector<uint32_t> tied;
        const auto add = [&](uint32_t id) {
            bool tolerated = false;
            if (const double gap = measure(q, prepared, id, tolerated); !tolerated && gap == contact.gap) tied.push_back(id);
        };
        const bool infinite = box.infinite_x || box.infinite_y;
        const auto near = [&](const Node &node) { return gap_to(ab_lo + box.min, ab_hi + box.max, node) <= contact.gap; };
        if (infinite)
            for (size_t i = 0; i < q.limit; ++i) add(uint32_t(i));
        else
            visit_beads(q.limit, near, [&](uint32_t id) { if (near(bounds_of(id))) add(id); });
        if (tied.empty()) return uint32_t(-1);
        if (infinite) return m_upright[*std::min_element(tied.begin(), tied.end())].move;
        if (tied.size() == 1) return m_upright[tied.front()].move;
        const bool whole = !prepared.ring;
        const Vec3d lo = whole ? Vec3d(ab_lo + q.head->nodes.front().min) : Vec3d(ab_lo + box.min);
        Vec3d       hi = whole ? Vec3d(ab_hi + q.head->nodes.front().max) : Vec3d(ab_hi + box.max);
        if (whole) hi.z() = std::min(hi.z(), m_top);
        std::vector<uint32_t> cells;
        gather_cells(cell_of(lo), cell_of(hi), cells);
        if (whole) sort_cells(cells);
        std::tuple<size_t, uint32_t, uint32_t> best { size_t(-1), uint32_t(-1), uint32_t(-1) };
        for (const uint32_t id : tied)
            visit_places(id, cell_of(lo), cell_of(hi), [&](uint32_t cell, uint32_t at) {
                best = std::min(best, std::make_tuple(size_t(std::find(cells.begin(), cells.end(), cell) - cells.begin()), at, id));
            });
        return std::get<2>(best) == uint32_t(-1) ? uint32_t(-1) : m_upright[std::get<2>(best)].move;
    }
private:
    static constexpr size_t LeafBeads = 4, PatchBeads = 32;
    static constexpr double Near = 0.5;
    struct Cell { uint32_t begin, end; double top; };
    struct Node { Vec3d min, max, cell_min, cell_max; uint32_t first, last, oldest; };
    struct Shape { uint64_t serial = 0; uint32_t id = 0; Corners corners; BeadAxes axes; };

    void lay_cells()
    {
        constexpr size_t SlabPlaces = size_t(4) << 20;
        int first = std::numeric_limits<int>::max(), last = std::numeric_limits<int>::min();
        for (const auto &[lo, hi] : m_bounds) {
            m_top = std::max(m_top, hi.z());
            first = std::min(first, cell_of(lo)[0]); last = std::max(last, cell_of(hi)[0]);
        }
        if (m_bounds.empty()) return;
        std::vector<int64_t> places(size_t(last - first) + 2, 0);
        for (const auto &[lo, hi] : m_bounds) {
            const std::array<int, 3> a = cell_of(lo), b = cell_of(hi);
            const int64_t            n = int64_t(b[1] - a[1] + 1) * (b[2] - a[2] + 1);
            places[size_t(a[0] - first)] += n;
            places[size_t(b[0] - first) + 1] -= n;
        }
        size_t total = 0;
        for (size_t x = 1; x < places.size(); ++x) places[x] += places[x - 1];
        for (const int64_t n : places) total += size_t(n);
        m_ids.reserve(total);
        std::vector<uint32_t> starts(size() + 1, 0);
        std::vector<std::pair<uint64_t, uint32_t>> laid;
        for (int from = first, to = first; from <= last; from = to) {
            size_t count = 0;
            do count += size_t(places[size_t(to++ - first)]);
            while (to <= last && count + size_t(places[size_t(to - first)]) <= SlabPlaces);
            const auto slab = [&](size_t id) {
                std::array<int, 3> a = cell_of(m_bounds[id].first), b = cell_of(m_bounds[id].second);
                a[0] = std::max(a[0], from); b[0] = std::min(b[0], to - 1);
                return std::make_pair(a, b);
            };
            tbb::parallel_for(tbb::blocked_range<size_t>(0, size(), 1024), [&](const tbb::blocked_range<size_t> &range) {
                for (size_t id = range.begin(); id < range.end(); ++id) {
                    const auto [a, b] = slab(id);
                    starts[id + 1] = uint32_t(std::max(0, b[0] - a[0] + 1) * (b[1] - a[1] + 1) * (b[2] - a[2] + 1));
                }
            });
            for (size_t id = 0; id < size(); ++id) starts[id + 1] += starts[id];
            laid.resize(count);
            tbb::parallel_for(tbb::blocked_range<size_t>(0, size(), 1024), [&](const tbb::blocked_range<size_t> &range) {
                for (size_t id = range.begin(); id < range.end(); ++id) {
                    const auto [a, b] = slab(id);
                    size_t at = starts[id];
                    visit(a, b, [&](uint64_t key) { laid[at++] = { key, uint32_t(id) }; });
                }
            });
            tbb::parallel_sort(laid.begin(), laid.end());
            const size_t cells = m_cells.size();
            for (size_t i = 0; i < laid.size(); ++i) {
                if (i == 0 || laid[i].first != laid[i - 1].first) {
                    m_cell_of.emplace(laid[i].first, uint32_t(m_cells.size()));
                    m_cells.push_back({ uint32_t(m_ids.size()), uint32_t(m_ids.size()), -Inf });
                }
                m_ids.push_back(laid[i].second);
                m_cells.back().end = uint32_t(m_ids.size());
            }
            tbb::parallel_for(tbb::blocked_range<size_t>(cells, m_cells.size(), 4), [&](const tbb::blocked_range<size_t> &range) {
                for (size_t c = range.begin(); c < range.end(); ++c) {
                    Cell &cell = m_cells[c];
                    std::sort(m_ids.begin() + cell.begin, m_ids.begin() + cell.end,
                              [this](uint32_t x, uint32_t y) { return m_bounds[x].second.z() > m_bounds[y].second.z(); });
                    cell.top = m_bounds[m_ids[cell.begin]].second.z();
                }
            });
        }
    }
    template<class Fn> void visit_places(uint32_t id, const std::array<int, 3> &lo, const std::array<int, 3> &hi, Fn fn) const
    {
        std::array<int, 3> a = cell_of(m_bounds[id].first), b = cell_of(m_bounds[id].second);
        for (int axis = 0; axis < 3; ++axis) a[axis] = std::max(a[axis], lo[axis]), b[axis] = std::min(b[axis], hi[axis]);
        const double top = m_bounds[id].second.z();
        visit(a, b, [&](uint64_t key) {
            const uint32_t cell = m_cell_of.at(key);
            const auto     end  = m_ids.begin() + m_cells[cell].end;
            const auto     tied = std::partition_point(m_ids.begin() + m_cells[cell].begin, end, [&](uint32_t x) { return m_bounds[x].second.z() > top; });
            fn(cell, uint32_t(std::find(tied, end, id) - m_ids.begin()));
        });
    }

    const Shape &shape_of(uint32_t id) const
    {
        thread_local std::array<Shape, 64> recent;
        Shape &shape = recent[id % recent.size()];
        if (shape.serial != m_serial || shape.id != id) {
            shape.serial  = m_serial;
            shape.id      = id;
            shape.corners = corners(id);
            shape.axes    = bead_axes(shape.corners);
        }
        return shape;
    }

    Node bounds_of(uint32_t id) const
    {
        const auto &[lo, hi] = m_bounds[id];
        Node n { lo, hi, lo, hi, 0, 0, id };
        for (int axis = 0; axis < 3; ++axis) {
            n.cell_min[axis] = 4. * std::floor(lo[axis] / 4.);
            n.cell_max[axis] = 4. * (std::floor(hi[axis] / 4.) + 1.);
        }
        return n;
    }
    void build(size_t at, uint32_t first, uint32_t last)
    {
        Node &node = m_nodes[at];
        if (last - first <= LeafBeads) {
            node = bounds_of(m_order[first]);
            for (uint32_t i = first + 1; i < last; ++i) grow(node, bounds_of(m_order[i]));
            node.first = first; node.last = last;
            return;
        }
        Vec3d lo = Vec3d::Constant(Inf), hi = Vec3d::Constant(-Inf);
        for (uint32_t i = first; i < last; ++i) {
            const Vec3d c = m_bounds[m_order[i]].first + m_bounds[m_order[i]].second;
            lo = lo.cwiseMin(c); hi = hi.cwiseMax(c);
        }
        int axis;
        (hi - lo).maxCoeff(&axis);
        const uint32_t leaves = uint32_t((last - first + LeafBeads - 1) / LeafBeads), left = leaves / 2;
        const uint32_t mid = first + left * uint32_t(LeafBeads);
        std::nth_element(m_order.begin() + first, m_order.begin() + mid, m_order.begin() + last, [this, axis](uint32_t x, uint32_t y) {
            const double cx = m_bounds[x].first[axis] + m_bounds[x].second[axis], cy = m_bounds[y].first[axis] + m_bounds[y].second[axis];
            return cx < cy || (cx == cy && x < y);
        });
        const size_t right = at + 2 * size_t(left);
        if (last - first > 4096)
            tbb::parallel_invoke([&] { build(at + 1, first, mid); }, [&] { build(right, mid, last); });
        else {
            build(at + 1, first, mid);
            build(right, mid, last);
        }
        node = m_nodes[at + 1];
        grow(node, m_nodes[right]);
        node.first = first; node.last = last;
    }
    static void grow(Node &node, const Node &other)
    {
        node.min = node.min.cwiseMin(other.min); node.max = node.max.cwiseMax(other.max);
        node.cell_min = node.cell_min.cwiseMin(other.cell_min); node.cell_max = node.cell_max.cwiseMax(other.cell_max);
        node.oldest = std::min(node.oldest, other.oldest);
    }
    static size_t right_of(size_t at, const Node &node)
    {
        return at + 2 * size_t(((node.last - node.first + LeafBeads - 1) / LeafBeads) / 2);
    }
    static double gap_to(const Vec3d &lo, const Vec3d &hi, const Node &node)
    {
        double gap = -Inf;
        for (int axis = 0; axis < 3; ++axis) {
            if (lo[axis] >= node.cell_max[axis] || hi[axis] < node.cell_min[axis]) return Inf;
            gap = std::max(gap, std::max(lo[axis] - node.max[axis], node.min[axis] - hi[axis]));
        }
        return gap;
    }
    template<class Test, class Fn> void visit_beads(size_t limit, Test near, Fn fn, uint32_t top = 0) const
    {
        std::array<uint32_t, 64> stack;
        size_t depth = 0;
        if (!m_nodes.empty()) stack[depth++] = top;
        while (depth > 0) {
            const uint32_t at   = stack[--depth];
            const Node    &node = m_nodes[at];
            if (node.oldest >= limit || !near(node)) continue;
            if (node.last - node.first > LeafBeads) {
                stack[depth++] = uint32_t(right_of(at, node));
                stack[depth++] = at + 1;
                continue;
            }
            for (uint32_t i = node.first; i < node.last; ++i)
                if (m_order[i] < limit) fn(m_order[i]);
        }
    }
    double measure(const Query &q, const PreparedBox &prepared, uint32_t id, bool &tolerated, double best = Inf, bool ties = true) const
    {
        const Nonplanar::HeadBox &box = prepared.box;
        if (box.nozzle && q.extruding && m_upright[id].run == q.run) return Inf;
        const auto &[bl, bh] = m_bounds[id];
        const Vec3d lo = q.a.cwiseMin(q.b) + box.min, hi = q.a.cwiseMax(q.b) + box.max;
        double gap = -Inf;
        for (int axis = 0; axis < 3; ++axis) {
            if ((axis == 0 && box.infinite_x) || (axis == 1 && box.infinite_y)) continue;
            gap = std::max(gap, std::max(lo[axis] - bh[axis], bl[axis] - hi[axis]));
        }
        const bool ring = prepared.ring && gap < -ContactTolerance && m_result.moves[m_upright[id].move].layer_id == q.layer;
        if ((gap > best || (gap == best && !ties)) && !(ring && gap >= -SameLayerTolerance)) return Inf;
        if (gap < -ContactTolerance && !box.infinite_x && !box.infinite_y) {
            const Shape &shape = shape_of(id);
            BeadSweep    sweep;
            const double lift = ring ? 0. : std::max(0., -best - 2. * ClearStep);
            if (!sweep.start(shape.corners, shape.axes, q.a, q.b, box, lift)) {
                if (lift > 0.) return Inf;
                gap = 0.;
            } else if (lift > 0. && !sweep.contact(0.))
                gap = 0.;
            else if (!sweep.contact(-gap))
                gap = std::max(gap, -sweep.clear(0., std::max(0., bh.z() - lo.z())));
        }
        if (ring && gap < -ContactTolerance && gap >= -SameLayerTolerance) {
            tolerated = true;
            return Inf;
        }
        return gap;
    }
    size_t laid_before(const Query &q) const
    {
        return q.head->all_nozzle && q.extruding ? q.run_start : q.limit;
    }
    static bool beyond(const PreparedHead &head, const Vec3d &ab_lo, const Vec3d &ab_hi, const Vec3d &bl, const Vec3d &bh, double best, bool ties,
                       double lift = 0.)
    {
        const double height = bh.z() - ab_lo.z() - lift + best + 1e-9 - head.lowest;
        if (!(height > 0.)) return true;
        const double step  = height / ReachStep;
        const Reach &reach = step < double(head.reach.size()) ? head.reach[size_t(step)] : head.reach.back();
        const double gap = std::max({ ab_lo.x() + reach.min.x() - bh.x(), bl.x() - (ab_hi.x() + reach.max.x()),
                                      ab_lo.y() + reach.min.y() - bh.y(), bl.y() - (ab_hi.y() + reach.max.y()) });
        return gap > best || (gap == best && !ties);
    }
    struct Patch { uint64_t serial = 0; const PreparedHead *head = nullptr; Vec3d lo, hi; std::vector<uint32_t> nodes; };
    const std::vector<uint32_t> &patch_around(const PreparedHead &head, const Vec3d &ab_lo, const Vec3d &ab_hi) const
    {
        thread_local std::array<Patch, 4> recent;
        thread_local size_t               turn = 0;
        Patch *patch = nullptr;
        for (Patch &p : recent)
            if (p.serial == m_serial && p.head == &head) patch = &p;
        if (patch != nullptr && (ab_lo.array() >= patch->lo.array()).all() && (ab_hi.array() <= patch->hi.array()).all()) return patch->nodes;
        if (patch == nullptr) patch = &recent[turn++ % recent.size()];
        const Vec3d margin(1.5, 1.5, 0.25);
        patch->serial = m_serial; patch->head = &head;
        patch->lo = ab_lo - margin; patch->hi = ab_hi + margin;
        patch->nodes.clear();
        std::array<uint32_t, 64> stack;
        size_t depth = 0;
        if (!m_nodes.empty()) stack[depth++] = 0;
        while (depth > 0) {
            const uint32_t at   = stack[--depth];
            const Node    &node = m_nodes[at];
            if (beyond(head, patch->lo, patch->hi, node.min, node.max, Near, true)) continue;
            if (node.last - node.first > PatchBeads) {
                stack[depth++] = uint32_t(right_of(at, node));
                stack[depth++] = at + 1;
            } else
                patch->nodes.push_back(at);
        }
        const Vec2d middle = 0.5 * (ab_lo + ab_hi).head<2>();
        const auto  away   = [&](uint32_t at) { return (0.5 * (m_nodes[at].min + m_nodes[at].max).head<2>() - middle).squaredNorm(); };
        std::sort(patch->nodes.begin(), patch->nodes.end(), [&](uint32_t x, uint32_t y) { return away(x) < away(y); });
        return patch->nodes;
    }
    double nearest(const Query &q, double bound, size_t &best_box, bool &tolerated) const
    {
        if (bound > Near && !q.head->infinite) {
            const size_t none = best_box;
            if (const double gap = search(q, Near, best_box, tolerated); best_box != none) return gap;
        }
        return search(q, bound, best_box, tolerated);
    }
    double search(const Query &q, double bound, size_t &best_box, bool &tolerated) const
    {
        const PreparedHead &head = *q.head;
        const Vec3d ab_lo = q.a.cwiseMin(q.b), ab_hi = q.a.cwiseMax(q.b);
        const size_t limit = laid_before(q);
        double best  = bound;
        bool   found = false;
        const auto worse = [&](double gap, size_t box) { return gap > best || (gap == best && (!found || box >= best_box)); };
        const auto offer = [&](uint32_t box, uint32_t id) {
            const double gap = measure(q, head.boxes[box], id, tolerated, best, found && box < best_box);
            if (!worse(gap, box)) { best = gap; best_box = box; found = true; }
        };
        for (const uint32_t box : head.loose) {
            const Nonplanar::HeadBox &shell = head.boxes[box].box;
            if (shell.infinite_x || shell.infinite_y) {
                for (size_t i = 0; i < limit; ++i) offer(box, uint32_t(i));
                continue;
            }
            const Vec3d lo = ab_lo + shell.min, hi = ab_hi + shell.max;
            const auto near = [&](const Node &node) { const double gap = gap_to(lo, hi, node); return gap < Inf && (gap <= best || gap < -ContactTolerance); };
            visit_beads(limit, near, [&](uint32_t id) { if (near(bounds_of(id))) offer(box, id); });
        }
        if (head.nodes.empty() || m_nodes.empty()) return best;
        const Vec2d middle = 0.5 * (ab_lo + ab_hi).head<2>();
        const auto  away = [&](const Node &node) {
            return (node.min.head<2>() - middle).cwiseMax(middle - node.max.head<2>()).cwiseMax(Vec2d::Zero()).squaredNorm();
        };
        const Vec3d all_lo = ab_lo + head.nodes.front().min, all_hi = ab_hi + head.nodes.front().max;
        static const std::vector<uint32_t> whole { 0 };
        std::array<uint32_t, 64> stack, parts;
        for (const uint32_t top : bound <= Near ? patch_around(head, ab_lo, ab_hi) : whole) {
            size_t depth = 0;
            stack[depth++] = top;
            while (depth > 0) {
                const uint32_t at   = stack[--depth];
                const Node    &node = m_nodes[at];
                if (node.oldest >= limit) continue;
                if (const double gap = gap_to(all_lo, all_hi, node); gap == Inf || worse(gap, 0)) continue;
                if (beyond(head, ab_lo, ab_hi, node.min, node.max, best, found)) continue;
                if (node.last - node.first > LeafBeads) {
                    const uint32_t left = at + 1, right = uint32_t(right_of(at, node));
                    const double   dl = away(m_nodes[left]), dr = away(m_nodes[right]);
                    const bool     left_first = dl < dr || (dl == dr && m_nodes[left].max.z() >= m_nodes[right].max.z());
                    stack[depth++] = left_first ? right : left;
                    stack[depth++] = left_first ? left : right;
                    continue;
                }
                for (uint32_t i = node.first; i < node.last; ++i) {
                    const uint32_t id = m_order[i];
                    if (id >= limit || beyond(head, ab_lo, ab_hi, m_bounds[id].first, m_bounds[id].second, best, found)) continue;
                    const Node bead = bounds_of(id);
                    size_t     open = 0;
                    parts[open++] = 0;
                    while (open > 0) {
                        const uint32_t   index = parts[--open];
                        const FloorNode &part  = head.nodes[index];
                        if (const double gap = gap_to(ab_lo + part.min, ab_hi + part.max, bead); gap == Inf || worse(gap, part.lowest)) continue;
                        if (part.last - part.first > 4) {
                            parts[open++] = part.right;
                            parts[open++] = index + 1;
                            continue;
                        }
                        for (uint32_t n = part.first; n < part.last; ++n) {
                            const uint32_t            index_of = head.order[n];
                            const Nonplanar::HeadBox &box      = head.boxes[index_of].box;
                            if (const double gap = gap_to(ab_lo + box.min, ab_hi + box.max, bead); gap < Inf && !worse(gap, index_of)) offer(index_of, id);
                        }
                    }
                }
            }
        }
        return best;
    }
    double clear_lift(const Query &q, double lift) const
    {
        const PreparedHead &head = *q.head;
        const Vec3d ab_lo = q.a.cwiseMin(q.b), ab_hi = q.a.cwiseMax(q.b);
        bool raised = true;
        auto raise = [&](uint32_t id) {
            const Vec3d &bl = m_bounds[id].first, &bh = m_bounds[id].second;
            const bool own_run = q.extruding && m_upright[id].run == q.run, same_layer = m_result.moves[m_upright[id].move].layer_id == q.layer;
            auto pass = [&](const PreparedBox &prepared) {
                const Nonplanar::HeadBox &box = prepared.box;
                if (box.nozzle && own_run) return false;
                const Vec3d lo = ab_lo + box.min, hi = ab_hi + box.max;
                double gap = -Inf;
                for (int axis = 0; axis < 3; ++axis) {
                    if ((axis == 0 && box.infinite_x) || (axis == 1 && box.infinite_y)) continue;
                    const double up = axis == 2 ? lift : 0.;
                    gap = std::max(gap, std::max(lo[axis] + up - bh[axis], bl[axis] - hi[axis] - up));
                }
                if (!(gap < -ContactTolerance)) return false;
                double clear = bh.z() - lo.z();
                if (!box.infinite_x && !box.infinite_y) {
                    const Shape &shape = shape_of(id);
                    BeadSweep    sweep;
                    if (!sweep.start(shape.corners, shape.axes, q.a, q.b, box, lift)) return false;
                    clear = sweep.clear(lift, std::max(lift, clear));
                }
                if (prepared.ring && same_layer && std::max(gap, lift - clear) >= -SameLayerTolerance) return false;
                lift = std::max(clear, lift + ClearStep);
                return raised = true;
            };
            for (bool moved = true; moved;) {
                moved = false;
                for (uint32_t i : head.loose) moved |= pass(head.boxes[i]);
                std::array<uint32_t, 64> stack;
                size_t depth = 0;
                if (!head.nodes.empty()) stack[depth++] = 0;
                while (depth > 0) {
                    const uint32_t   index = stack[--depth];
                    const FloorNode &node  = head.nodes[index];
                    const Vec3d lo = ab_lo + node.min, hi = ab_hi + node.max;
                    if (lo.x() >= bh.x() || lo.y() >= bh.y() || bl.x() >= hi.x() || bl.y() >= hi.y() || lo.z() + lift >= bh.z() ||
                        bl.z() >= hi.z() + lift) continue;
                    if (node.last - node.first > 4) {
                        const bool low_first = head.nodes[index + 1].min.z() <= head.nodes[node.right].min.z();
                        stack[depth++] = low_first ? node.right : index + 1;
                        stack[depth++] = low_first ? index + 1 : node.right;
                        continue;
                    }
                    for (uint32_t n = node.first; n < node.last; ++n) moved |= pass(head.boxes[head.order[n]]);
                }
            }
        };
        struct Around { uint64_t serial = 0; std::array<int, 3> lo, hi; std::vector<uint32_t> cells; };
        thread_local Around around;
        thread_local std::vector<uint32_t> rank, struck;
        thread_local std::vector<std::pair<uint32_t, uint32_t>> order;
        while (raised) {
            raised = false;
            if (head.infinite)
                for (size_t i = 0; i < q.limit; ++i) raise(uint32_t(i));
            const double floor = ab_lo.z() + head.min.z();
            if (!(floor + lift < m_top)) break;
            struck.clear();
            reachable(q, lift, struck);
            if (struck.empty()) continue;
            if (struck.size() == 1) {
                raise(struck.front());
                continue;
            }
            const std::array<int, 3> from = cell_of(ab_lo + head.min + lift * Vec3d::UnitZ()),
                to = cell_of(Vec3d(ab_hi.x() + head.max.x(), ab_hi.y() + head.max.y(), std::min(ab_hi.z() + head.max.z() + lift, m_top)));
            std::vector<uint32_t> &cells = around.cells;
            if (around.serial != m_serial || around.lo != from || around.hi != to) {
                around.serial = m_serial; around.lo = from; around.hi = to;
                cells.clear();
                gather_cells(from, to, cells);
                sort_cells(cells);
            }
            rank.resize(m_cells.size(), uint32_t(-1));
            for (size_t i = 0; i < cells.size(); ++i) rank[cells[i]] = uint32_t(i);
            order.clear();
            for (const uint32_t id : struck)
                visit_places(id, from, to, [&](uint32_t cell, uint32_t at) { order.emplace_back(rank[cell], at); });
            for (const uint32_t cell : cells) rank[cell] = uint32_t(-1);
            std::sort(order.begin(), order.end());
            for (const auto &[r, at] : order)
                if (floor + lift < m_bounds[m_ids[at]].second.z()) raise(m_ids[at]);
        }
        return lift;
    }
    void reachable(const Query &q, double lift, std::vector<uint32_t> &out) const
    {
        const PreparedHead &head = *q.head;
        const Vec3d ab_lo = q.a.cwiseMin(q.b), ab_hi = q.a.cwiseMax(q.b);
        const auto meets = [&](const Vec3d &bl, const Vec3d &bh) {
            for (const uint32_t i : head.loose)
                if (const Nonplanar::HeadBox &box = head.boxes[i].box; !box.infinite_x && !box.infinite_y &&
                    ab_lo.x() + box.min.x() < bh.x() && ab_lo.y() + box.min.y() < bh.y() && bl.x() < ab_hi.x() + box.max.x() &&
                    bl.y() < ab_hi.y() + box.max.y() && ab_lo.z() + box.min.z() + lift < bh.z()) return true;
            return !beyond(head, ab_lo, ab_hi, bl, bh, 0., false, lift);
        };
        const size_t limit = laid_before(q);
        const auto   from  = [&](uint32_t top) {
            visit_beads(limit, [&](const Node &node) { return meets(node.min, node.max); },
                        [&](uint32_t id) { if (meets(m_bounds[id].first, m_bounds[id].second)) out.push_back(id); }, top);
        };
        if (head.loose.empty())
            for (const uint32_t top : patch_around(head, ab_lo, ab_hi)) from(top);
        else
            from(0);
    }
    void gather_cells(const std::array<int, 3> &lo, const std::array<int, 3> &hi, std::vector<uint32_t> &out) const
    {
        visit(lo, hi, [&](uint64_t key) { if (const auto it = m_cell_of.find(key); it != m_cell_of.end()) out.push_back(it->second); });
    }
    void sort_cells(std::vector<uint32_t> &cells) const
    {
        std::sort(cells.begin(), cells.end(), [this](uint32_t x, uint32_t y) { return m_cells[x].top > m_cells[y].top; });
    }
    Corners corners(size_t id) const
    {
        const UprightBead &bead = m_upright[id];
        const auto        &move = m_result.moves[bead.move];
        const Vec3d        a    = move_tip(m_result, bead.last, m_rotary), b = move_tip(m_result, bead.move, m_rotary);
        return bead_corners({ a + (double(bead.piece) / bead.pieces) * (b - a), Vec3d::UnitZ() },
                            { a + (double(bead.piece + 1) / bead.pieces) * (b - a), Vec3d::UnitZ() }, move.width, move.height);
    }
    static std::array<int, 3> cell_of(const Vec3d &p)
    {
        return { int(std::floor(p.x() / 4.)), int(std::floor(p.y() / 4.)), int(std::floor(p.z() / 4.)) };
    }
    template<class Fn> static void visit(const std::array<int, 3> &a, const std::array<int, 3> &b, Fn fn)
    {
        for (int z = a[2]; z <= b[2]; ++z)
            for (int y = a[1]; y <= b[1]; ++y)
                for (int x = a[0]; x <= b[0]; ++x)
                    fn((uint64_t(uint32_t(x) & 0x1FFFFF) << 42) | (uint64_t(uint32_t(y) & 0x1FFFFF) << 21) | (uint32_t(z) & 0x1FFFFF));
    }
    const GCodeProcessorResult           &m_result;
    uint64_t                              m_serial = 0;
    bool                                  m_rotary;
    std::vector<UprightBead>              m_upright;
    std::vector<std::pair<Vec3d, Vec3d>>  m_bounds;
    std::unordered_map<uint64_t, uint32_t> m_cell_of;
    std::vector<Cell>                     m_cells;
    std::vector<uint32_t>                 m_ids, m_order;
    std::vector<Node>                     m_nodes;
    double                                m_top = -Inf;
};

class TiltedBeads
{
public:
    struct Prefix { uint32_t beads = 0; double ceiling = -Inf, radius = 0.; Vec3d half { Vec3d::Zero() }; };
    struct Scratch
    {
        std::vector<uint32_t> seen;
        uint32_t query = 0;
        std::vector<std::pair<double, const void *>> cells;
        std::vector<std::pair<Vec3d, Vec3d>> bands;
        struct CellQuery
        {
            const void *grid = nullptr;
            uint32_t beads = 0;
            std::array<int, 6> bounds {};
            std::vector<const void *> cells;
        };
        std::vector<CellQuery> cell_queries;
        uint32_t best_bead = 0;
        bool     tolerated = false;
    };
    Prefix prefix() const { return m_prefix; }
    Corners bead(uint32_t id) const { return m_beads[id].corners(); }
    unsigned int bead_layer(uint32_t id) const { return m_beads[id].layer; }
    explicit TiltedBeads(const Nonplanar::HeadEnvelope &head)
    {
        Group nozzle;
        for (const auto &raw : head.boxes) {
            const auto box = prepared_box(raw, head);
            if (box.min.z() > box.max.z()) continue;
            const size_t id = m_boxes.size();
            const Vec2d radius = raw.min.head<2>().cwiseAbs().cwiseMax(raw.max.head<2>().cwiseAbs());
            const bool  allowed = box.nozzle && !box.infinite_x && !box.infinite_y && radius.norm() <= head.tip_allowance.radius;
            m_boxes.push_back({ box.min, box.max, raw.name, box.nozzle, box.infinite_x, box.infinite_y, allowed,
                                tip_ring(raw, head, box.nozzle, box.infinite_x || box.infinite_y) });
            const bool finite_nozzle = box.nozzle && !box.infinite_x && !box.infinite_y;
            Group &group = finite_nozzle ? nozzle : m_groups.emplace_back();
            group.infinite = box.infinite_x || box.infinite_y;
            group.nozzle = box.nozzle;
            group.add(id, box.min, box.max, finite_nozzle);
        }
        if (!nozzle.bands.empty()) m_groups.insert(m_groups.begin(), std::move(nozzle));
        m_allowance = head.tip_allowance;
    }
    void deposit(const ToolPose &a, const ToolPose &b, double width, double height, size_t run, unsigned int layer)
    {
        const double  depth   = std::min(height, width);
        const Corners corners = bead_corners(a, b, width, depth);
        Road bead { { corners[0], corners[2], corners[4], corners[6] }, { depth * a.axis, depth * b.axis }, Vec3d::Constant(Inf), Vec3d::Constant(-Inf) };
        for (const Vec3d &v : corners) {
            bead.lo = bead.lo.cwiseMin(v); bead.hi = bead.hi.cwiseMax(v);
            m_prefix.radius = std::max(m_prefix.radius, v.norm());
        }
        m_prefix.ceiling = std::max(m_prefix.ceiling, bead.hi.z());
        m_prefix.half = m_prefix.half.cwiseMax(0.5 * (bead.hi - bead.lo));
        bead.layer = layer;
        const uint32_t id = uint32_t(m_beads.size());
        m_beads.push_back(bead);
        ++m_prefix.beads;
        Axes axes;
        axes.n = a.axis.normalized();
        axes.side = axes.n.cross(b.tip - a.tip);
        axes.side = axes.side.squaredNorm() < 1e-20 ? axes.n.unitOrthogonal() : axes.side.normalized();
        axes.lo = Vec3d::Constant(Inf); axes.hi = Vec3d::Constant(-Inf);
        const Matrix3d u = axes.u();
        for (const Vec3d &v : corners) {
            const Vec3d p = u * v;
            axes.lo = axes.lo.cwiseMin(p); axes.hi = axes.hi.cwiseMax(p);
        }
        axes.face = axes.side.cross(b.tip - a.tip);
        axes.face = axes.face.squaredNorm() < 1e-20 ? axes.n : Vec3d(axes.face.normalized());
        axes.face_lo = Inf; axes.face_hi = -Inf;
        for (const Vec3d &v : corners) {
            axes.face_lo = std::min(axes.face_lo, axes.face.dot(v)); axes.face_hi = std::max(axes.face_hi, axes.face.dot(v));
        }
        m_axes.push_back(axes);
        if (m_chunks.empty() || m_chunks.back().run != run || m_chunks.back().count == ChunkBeads ||
            (m_chunks.back().hi.cwiseMax(bead.hi) - m_chunks.back().lo.cwiseMin(bead.lo)).maxCoeff() > ChunkSize + (bead.hi - bead.lo).maxCoeff()) {
            m_chunks.push_back({ bead.lo, bead.hi, id, 0, run });
        }
        Chunk &chunk = m_chunks.back();
        ++chunk.count;
        chunk.lo = chunk.lo.cwiseMin(bead.lo);
        chunk.hi = chunk.hi.cwiseMax(bead.hi);
        const uint32_t chunk_id = uint32_t(m_chunks.size() - 1);
        for (Grid *grid : { &m_fine, &m_coarse })
            visit(*grid, bead.lo, bead.hi, [&](Slot &cell) {
                cell.lo = cell.lo.cwiseMin(bead.lo);
                cell.hi = cell.hi.cwiseMax(bead.hi);
                if (cell.chunks.empty() || cell.chunks.back() != chunk_id) {
                    if (cell.blocks.empty() || cell.blocks.back().end - cell.blocks.back().begin == BlockChunks)
                        cell.blocks.push_back({ Vec3d::Constant(Inf), Vec3d::Constant(-Inf), uint32_t(cell.chunks.size()), uint32_t(cell.chunks.size()) });
                    cell.chunks.push_back(chunk_id);
                    ++cell.blocks.back().end;
                }
                Block &block = cell.blocks.back();
                block.lo = block.lo.cwiseMin(bead.lo);
                block.hi = block.hi.cwiseMax(bead.hi);
            });
    }
    double clearance(const Prefix &laid, Scratch &scratch, const ToolPose &pose, const Matrix3d &frame, const Vec3d &sweep, double turn,
                     size_t run, bool extruding, bool allowance, double cutoff, std::string &component, unsigned int layer,
                     int only = 0) const
    {
        double best = cutoff;
        size_t best_box = std::numeric_limits<size_t>::max();
        if (laid.beads == 0) return Inf;
        scratch.seen.resize(m_chunks.size(), 0);
        scratch.cell_queries.resize(m_groups.size());
        const Matrix3d to_work = frame.transpose(), abs_frame = frame.cwiseAbs();
        const double shrink = sweep.norm() + 0.5 * turn * std::hypot(m_allowance.radius, m_allowance.height);
        const double radius = m_allowance.radius - shrink, height = m_allowance.height - shrink;
        const bool tilted = to_work.col(2).z() < 1. - 1e-9 && allowance && radius > 0. && height > 0.;
        auto in_allowance = [&](const Corners &corners) {
            for (const Vec3d &v : corners)
                if (v.z() < pose.tip.z() || v.z() > pose.tip.z() + height ||
                    (v.head<2>() - pose.tip.head<2>()).squaredNorm() > radius * radius)
                    return false;
            return true;
        };
        const Vec3d slack = (abs_frame.transpose() * abs_frame - Matrix3d::Identity()) * laid.half;
        auto bound_head = [&](const Vec3d &bl, const Vec3d &bh, const Box *axes, double limit) {
            double g = Inf;
            for (const auto &[band_lo, band_hi] : scratch.bands) {
                g = std::min(g, axes ? gap(band_lo, band_hi, bl, bh, axes) : (band_lo - bh).cwiseMax(bl - band_hi).maxCoeff());
                if (g <= limit) break;
            }
            return g;
        };
        auto bound = [&](const Vec3d &lo, const Vec3d &hi, const Box *axes, double limit = -Inf) {
            const Vec3d centre = frame * (0.5 * (lo + hi) - pose.tip), half = abs_frame * (0.5 * (hi - lo));
            return bound_head(centre - half, centre + half, axes, limit);
        };
        for (const Group &group : m_groups) {
            if ((only == 1 && group.nozzle) || (only == 2 && !group.nozzle)) continue;
            const double reach = group.infinite ? laid.radius + pose.tip.norm() : group.radius;
            const Vec3d grow = sweep + Vec3d::Constant(0.5 * turn * reach);
            const Vec3d glo = group.lo - grow, ghi = group.hi + grow;
            const Box *axes = group.infinite ? &m_boxes[group.bands.front().boxes.front()] : nullptr;
            const bool own_run_clear = group.nozzle && extruding;
            scratch.bands.clear();
            for (const Band &band : group.bands) scratch.bands.emplace_back(band.lo - grow, band.hi + grow);
            Vec3d work_lo = Vec3d::Constant(-Inf), work_hi = Vec3d::Constant(Inf);
            auto measure = [&](uint32_t chunk_id) {
                const Chunk &chunk = m_chunks[chunk_id];
                if (chunk.first >= laid.beads || (own_run_clear && chunk.run == run)) return;
                if (!((chunk.lo.array() <= work_hi.array()).all() && (chunk.hi.array() >= work_lo.array()).all()) ||
                    bound(chunk.lo, chunk.hi, axes, best) > best) return;
                for (uint32_t id = chunk.first; id < std::min(chunk.first + chunk.count, laid.beads); ++id) {
                    const Road &bead = m_beads[id];
                    if (!((bead.lo.array() <= work_hi.array()).all() && (bead.hi.array() >= work_lo.array()).all())) continue;
                    const Axes    &road   = m_axes[id];
                    const Matrix3d road_u = road.u();
                    {
                        const Matrix3d turn_road = frame * road_u.transpose();
                        const Vec3d centre = turn_road * (0.5 * (road.lo + road.hi)) - frame * pose.tip;
                        const Vec3d half = turn_road.cwiseAbs() * (0.5 * (road.hi - road.lo));
                        if (bound_head(centre - half, centre + half, axes, best) > best) continue;
                    }
                    bool sat_ready = false;
                    Vec3d sat_tip, sat_face;
                    std::array<Vec3d, 3> sat_axes;
                    double sat_face_tip = 0.;
                    const Corners corners = bead.corners();
                    Vec3d bl = Vec3d::Constant(Inf), bh = Vec3d::Constant(-Inf);
                    for (const Vec3d &v : corners) {
                        const Vec3d q = frame * (v - pose.tip);
                        bl = bl.cwiseMin(q); bh = bh.cwiseMax(q);
                    }
                    const bool allowed_bead = tilted && in_allowance(corners);
                    for (size_t b = 0; b < group.bands.size(); ++b) {
                        const auto &[band_lo, band_hi] = scratch.bands[b];
                        if (gap(band_lo, band_hi, bl, bh, axes) > best) continue;
                        for (size_t index : group.bands[b].boxes) {
                            const Box &box = m_boxes[index];
                            if (box.nozzle && extruding && chunk.run == run) continue;
                            if (box.allowed && allowed_bead) continue;
                            double g = gap(box.lo - grow, box.hi + grow, bl, bh, &box);
                            if ((g < best || (g == best && index < best_box)) && !box.infinite_x && !box.infinite_y) {
                                const Vec3d centre = 0.5 * (box.lo + box.hi), half = 0.5 * (box.hi - box.lo) + grow;
                                if (!sat_ready) {
                                    sat_tip = road_u * pose.tip;
                                    for (int k = 0; k < 3; ++k)
                                        sat_axes[size_t(k)] = frame * road_u.row(k).transpose();
                                    sat_face = frame * road.face;
                                    sat_face_tip = road.face.dot(pose.tip);
                                    sat_ready = true;
                                }
                                const Vec3d &tip = sat_tip;
                                for (int k = 0; k < 3; ++k) {
                                    const Vec3d &u = sat_axes[size_t(k)];
                                    const double c = u.dot(centre), r = u.cwiseAbs().dot(half);
                                    g = std::max(g, std::max(road.lo[k] - tip[k] - (c + r), c - r - (road.hi[k] - tip[k])));
                                }
                                const Vec3d &u = sat_face;
                                const double c = u.dot(centre), r = u.cwiseAbs().dot(half), t = sat_face_tip;
                                g = std::max(g, std::max(road.face_lo - t - (c + r), c - r - (road.face_hi - t)));
                            }
                            if (box.ring && g < -ContactTolerance && g >= -SameLayerTolerance && bead.layer == layer) {
                                scratch.tolerated = true;
                                continue;
                            }
                            if (g < best || (g == best && index < best_box)) { best = g; best_box = index; scratch.best_bead = id; }
                        }
                    }
                }
            };
            if (group.infinite) {
                for (uint32_t id = 0; id < m_chunks.size() && m_chunks[id].first < laid.beads; ++id) measure(id);
                continue;
            }
            work_lo = Vec3d::Constant(Inf); work_hi = Vec3d::Constant(-Inf);
            for (int k = 0; k < 8; ++k) {
                const Vec3d v = pose.tip + to_work * Vec3d(k & 1 ? ghi.x() : glo.x(), k & 2 ? ghi.y() : glo.y(), k & 4 ? ghi.z() : glo.z());
                work_lo = work_lo.cwiseMin(v); work_hi = work_hi.cwiseMax(v);
            }
            work_lo -= slack; work_hi += slack;
            if (!measure_above_ceiling && work_lo.z() > laid.ceiling) continue;
            const uint32_t query = ++scratch.query;
            const Vec3d extent = (work_hi - work_lo) / FineCell;
            const Grid &grid = (extent.x() + 2.) * (extent.y() + 2.) * (extent.z() + 2.) <= 4096. ? m_fine : m_coarse;
            scratch.cells.clear();
            auto &cached = scratch.cell_queries[size_t(&group - m_groups.data())];
            const std::array<int, 6> bounds { int(std::floor(work_lo.x() / grid.cell)), int(std::floor(work_hi.x() / grid.cell)),
                                             int(std::floor(work_lo.y() / grid.cell)), int(std::floor(work_hi.y() / grid.cell)),
                                             int(std::floor(work_lo.z() / grid.cell)), int(std::floor(work_hi.z() / grid.cell)) };
            if (cached.grid != &grid || cached.beads != m_prefix.beads || cached.bounds != bounds) {
                cached.cells.clear();
                visit_find(grid, work_lo, work_hi, [&](const Slot &cell) { cached.cells.push_back(&cell); });
                cached.grid = &grid;
                cached.beads = m_prefix.beads;
                cached.bounds = bounds;
            }
            for (const void *address : cached.cells) {
                const Slot &cell = *static_cast<const Slot *>(address);
                if ((cell.lo.array() <= work_hi.array()).all() && (cell.hi.array() >= work_lo.array()).all())
                    scratch.cells.emplace_back(bound(cell.lo, cell.hi, axes), &cell);
            }
            std::sort(scratch.cells.begin(), scratch.cells.end(), [](const auto &x, const auto &y) { return x.first < y.first; });
            for (const auto &[cell_bound, address] : scratch.cells) {
                if (cell_bound > best) break;
                const Slot &cell = *static_cast<const Slot *>(address);
                for (const Block &block : cell.blocks) {
                    if (m_chunks[cell.chunks[block.begin]].first >= laid.beads) break;
                    if (bound(block.lo, block.hi, axes, best) > best) continue;
                    for (uint32_t k = block.begin; k < block.end; ++k)
                        if (const uint32_t id = cell.chunks[k]; scratch.seen[id] != query) { scratch.seen[id] = query; measure(id); }
                }
            }
        }
        if (best_box == std::numeric_limits<size_t>::max()) return Inf;
        component = m_boxes[best_box].name;
        return best;
    }
    struct NozzleSolid
    {
        double land_r = 0., land_h = 0., tan_half = 0., top_z = 0., top_r = 0.;
        bool   valid() const { return land_r > 0. && tan_half > 0. && top_z > land_h; }
        double sdf(double rho, double z) const
        {
            const std::array<Vec2d, 6> p { Vec2d(-land_r, 0.), Vec2d(land_r, 0.), Vec2d(land_r, land_h), Vec2d(top_r, top_z),
                                           Vec2d(-top_r, top_z), Vec2d(-land_r, land_h) };
            const Vec2d q(rho, z);
            double d = Inf;
            for (size_t i = 0; i < p.size(); ++i) {
                const Vec2d a = p[i], e = p[(i + 1) % p.size()] - a;
                const double t = std::clamp((q - a).dot(e) / e.squaredNorm(), 0., 1.);
                d = std::min(d, (q - a - t * e).norm());
            }
            const bool inside = z >= 0. && z <= top_z && std::abs(rho) <= (z < land_h ? land_r : land_r + (z - land_h) * tan_half);
            return inside ? -d : d;
        }
    };
    void exact_nozzle(const Prefix &laid, const std::vector<ToolPose> &poses, const std::vector<Matrix3d> &frames,
                      const NozzleSolid &nozzle, double &face, double &flank, uint32_t &struck) const
    {
        if (laid.beads == 0 || poses.empty()) return;
        const double reach = std::hypot(nozzle.top_r, nozzle.top_z);
        Vec3d lo = Vec3d::Constant(Inf), hi = Vec3d::Constant(-Inf);
        for (const ToolPose &pose : poses) lo = lo.cwiseMin(pose.tip), hi = hi.cwiseMax(pose.tip);
        lo -= Vec3d::Constant(reach), hi += Vec3d::Constant(reach);
        if (lo.z() > laid.ceiling) return;
        std::vector<uint32_t> chunks;
        visit_find(m_fine, lo, hi, [&](const Slot &cell) {
            if ((cell.lo.array() <= hi.array()).all() && (cell.hi.array() >= lo.array()).all())
                chunks.insert(chunks.end(), cell.chunks.begin(), cell.chunks.end());
        });
        std::sort(chunks.begin(), chunks.end());
        chunks.erase(std::unique(chunks.begin(), chunks.end()), chunks.end());
        constexpr double Step = 0.05;
        constexpr int    Arc  = 8;
        std::vector<Vec3d>  points;
        std::vector<size_t> near;
        for (const uint32_t chunk_id : chunks) {
            const Chunk &chunk = m_chunks[chunk_id];
            if (chunk.first >= laid.beads) continue;
            if (!((chunk.lo.array() <= hi.array()).all() && (chunk.hi.array() >= lo.array()).all())) continue;
            for (uint32_t id = chunk.first; id < std::min(chunk.first + chunk.count, laid.beads); ++id) {
                const Road &bead = m_beads[id];
                if (!((bead.lo.array() <= hi.array()).all() && (bead.hi.array() >= lo.array()).all())) continue;
                const Corners corners = bead.corners();
                Vec3d centre = Vec3d::Zero();
                for (const Vec3d &v : corners) centre += v / 8.;
                double r = 0.;
                for (const Vec3d &v : corners) r = std::max(r, (v - centre).norm());
                near.clear();
                for (size_t i = 0; i < poses.size(); ++i) {
                    const Vec3d uc = frames[i] * (centre - poses[i].tip);
                    if (uc.z() + r > ContactTolerance && nozzle.sdf(uc.head<2>().norm(), uc.z()) < r + ExactNozzleSlack) near.push_back(i);
                }
                if (near.empty()) continue;
                struct Section { Vec3d c, side, up; double core, rad; };
                std::array<Section, 2> s;
                for (int e = 0; e < 2; ++e) {
                    const Vec3d l = bead.top[size_t(2 * e)], rr = bead.top[size_t(2 * e + 1)], depth = bead.depth[size_t(e)];
                    const double w = (rr - l).norm(), h = depth.norm();
                    s[e].side = w > 1e-12 ? Vec3d((rr - l) / w) : Vec3d::Zero();
                    s[e].up   = h > 1e-12 ? Vec3d(depth / h) : Vec3d::Zero();
                    s[e].rad  = 0.5 * h;
                    s[e].core = std::max(0.5 * w - s[e].rad, 0.);
                    s[e].c    = 0.5 * (l + rr) - 0.5 * depth;
                }
                points.clear();
                const int along = std::max(1, int(std::ceil((s[1].c - s[0].c).norm() / Step)));
                const int flat  = std::max(1, int(std::ceil(2. * std::max(s[0].core, s[1].core) / Step)));
                for (int i = 0; i <= along; ++i) {
                    const double t = double(i) / along;
                    const Vec3d  c = (1. - t) * s[0].c + t * s[1].c, side = (1. - t) * s[0].side + t * s[1].side,
                                up = (1. - t) * s[0].up + t * s[1].up;
                    const double core = (1. - t) * s[0].core + t * s[1].core, rad = (1. - t) * s[0].rad + t * s[1].rad;
                    for (int k = 0; k <= Arc; ++k) {
                        const double a = M_PI * (double(k) / Arc - 0.5);
                        for (const double sign : { -1., 1. })
                            points.push_back(c + sign * (core + rad * std::cos(a)) * side + rad * std::sin(a) * up);
                    }
                    for (int k = 0; k <= flat; ++k) {
                        const double x = core * (2. * k / flat - 1.);
                        points.push_back(c + x * side + rad * up);
                        points.push_back(c + x * side - rad * up);
                    }
                }
                for (const size_t i : near)
                    for (const Vec3d &p : points) {
                        const Vec3d u = frames[i] * (p - poses[i].tip);
                        if (u.z() <= ContactTolerance) continue;
                        const double rho = u.head<2>().norm(), d = nozzle.sdf(rho, u.z());
                        if (rho > nozzle.land_r) {
                            if (ExactNozzleSlack - d > flank) flank = ExactNozzleSlack - d, struck = id;
                        } else if (d < -ContactTolerance && u.z() > face)
                            face = u.z(), struck = id;
                    }
            }
        }
    }
private:
    static constexpr double FineCell = 1., CoarseCell = 4., ChunkSize = 1.;
    static constexpr uint32_t ChunkBeads = 16, BlockChunks = 16;
    struct Box { Vec3d lo, hi; std::string name; bool nozzle, infinite_x, infinite_y, allowed, ring; };
    struct Band { Vec3d lo { Vec3d::Constant(Inf) }, hi { Vec3d::Constant(-Inf) }; std::vector<size_t> boxes; };
    struct Group
    {
        Vec3d lo { Vec3d::Constant(Inf) }, hi { Vec3d::Constant(-Inf) };
        std::vector<Band> bands;
        bool infinite = false, nozzle = false;
        double radius = 0.;
        void add(size_t id, const Vec3d &min, const Vec3d &max, bool banded)
        {
            auto it = std::find_if(bands.begin(), bands.end(), [&](const Band &b) {
                return banded && b.lo.z() == min.z() && b.hi.z() == max.z(); });
            Band &band = it != bands.end() ? *it : bands.emplace_back();
            band.boxes.push_back(id);
            band.lo = band.lo.cwiseMin(min); band.hi = band.hi.cwiseMax(max);
            lo = lo.cwiseMin(min); hi = hi.cwiseMax(max);
            radius = std::max(radius, min.cwiseAbs().cwiseMax(max.cwiseAbs()).norm());
        }
    };
    struct Chunk { Vec3d lo, hi; uint32_t first, count; size_t run; };
    struct Block { Vec3d lo, hi; uint32_t begin, end; };
    struct Slot { Vec3d lo { Vec3d::Constant(Inf) }, hi { Vec3d::Constant(-Inf) }; std::vector<uint32_t> chunks; std::vector<Block> blocks; };
    struct Grid { double cell; std::unordered_map<uint64_t, Slot> cells; };
    static double gap(const Vec3d &lo, const Vec3d &hi, const Vec3d &bl, const Vec3d &bh, const Box *box)
    {
        if (!box || !(box->infinite_x || box->infinite_y)) return (lo - bh).cwiseMax(bl - hi).maxCoeff();
        double g = -Inf;
        for (int axis = 0; axis < 3; ++axis) {
            if (box && ((axis == 0 && box->infinite_x) || (axis == 1 && box->infinite_y))) continue;
            g = std::max(g, std::max(lo[axis] - bh[axis], bl[axis] - hi[axis]));
        }
        return g;
    }
    static uint64_t key(int x, int y, int z)
    { return (uint64_t(uint32_t(x) & 0x1FFFFF) << 42) | (uint64_t(uint32_t(y) & 0x1FFFFF) << 21) | uint64_t(uint32_t(z) & 0x1FFFFF); }
    template<class Fn> static void visit(Grid &grid, const Vec3d &lo, const Vec3d &hi, Fn fn)
    {
        for (int z = int(std::floor(lo.z() / grid.cell)); z <= int(std::floor(hi.z() / grid.cell)); ++z)
            for (int y = int(std::floor(lo.y() / grid.cell)); y <= int(std::floor(hi.y() / grid.cell)); ++y)
                for (int x = int(std::floor(lo.x() / grid.cell)); x <= int(std::floor(hi.x() / grid.cell)); ++x)
                    fn(grid.cells[key(x, y, z)]);
    }
    template<class Fn> static void visit_find(const Grid &grid, const Vec3d &lo, const Vec3d &hi, Fn fn)
    {
        for (int z = int(std::floor(lo.z() / grid.cell)); z <= int(std::floor(hi.z() / grid.cell)); ++z)
            for (int y = int(std::floor(lo.y() / grid.cell)); y <= int(std::floor(hi.y() / grid.cell)); ++y)
                for (int x = int(std::floor(lo.x() / grid.cell)); x <= int(std::floor(hi.x() / grid.cell)); ++x)
                    if (auto it = grid.cells.find(key(x, y, z)); it != grid.cells.end()) fn(it->second);
    }
    std::vector<Box> m_boxes;
    std::vector<Group> m_groups;
    Nonplanar::TipAllowance m_allowance;
public:
    bool measure_above_ceiling = false;
private:
    struct Road
    {
        std::array<Vec3d, 4> top;
        std::array<Vec3d, 2> depth;
        Vec3d                lo, hi;
        unsigned int         layer = 0;
        Corners corners() const
        {
            Corners c;
            for (int k = 0; k < 4; ++k) {
                c[2 * k]     = top[k];
                c[2 * k + 1] = top[k] - depth[k / 2];
            }
            return c;
        }
    };
    ChunkedVector<Road> m_beads;
    std::vector<Chunk> m_chunks;
    struct Axes
    {
        Vec3d n, side, lo, hi;
        Vec3d face;
        double face_lo, face_hi;
        Matrix3d u() const
        {
            Matrix3d u;
            u.row(0) = n; u.row(1) = side; u.row(2) = side.cross(n);
            return u;
        }
    };
    ChunkedVector<Axes> m_axes;
    Grid m_fine { FineCell, {} }, m_coarse { CoarseCell, {} };
    Prefix m_prefix;
};
}

MaterialColumns::MaterialColumns(const BoundingBoxf &bbox, double pitch) : m_bbox(bbox), m_pitch(pitch)
{
    if (!std::isfinite(pitch) || pitch <= 0. || !bbox.defined || !bbox.min.allFinite() || !bbox.max.allFinite())
        throw RuntimeError("Invalid clearance grid bounds or cell size.");
    const Vec2d shape = (bbox.max - bbox.min) / pitch;
    if (shape.minCoeff() < 0. || shape.maxCoeff() > 100000. || shape.x() * shape.y() > 100000000.)
        throw RuntimeError("Clearance grid is too large. Check the G-code coordinates or increase the clearance cell size.");
    m_nx = std::max(1, int(std::ceil(shape.x())) + 1);
    m_ny = std::max(1, int(std::ceil(shape.y())) + 1);
    m_tile = std::max(1, int(std::floor(4. / pitch)));
    m_tx = (m_nx + m_tile - 1) / m_tile;
    m_tiles.assign(size_t(m_tx) * ((m_ny + m_tile - 1) / m_tile), -Inf);
    m_blocks.resize(m_tiles.size());
}

void MaterialColumns::cells(const BoundingBoxf &rect, int &x0, int &y0, int &x1, int &y1) const
{
    auto bound = [&](double value, double origin, int count, bool upper) {
        const double cell = (value - origin) / m_pitch;
        return cell < 0. ? 0 : cell >= double(count) ? count : int(cell) + int(upper);
    };
    x0 = bound(rect.min.x(), m_bbox.min.x(), m_nx, false); y0 = bound(rect.min.y(), m_bbox.min.y(), m_ny, false);
    x1 = bound(rect.max.x(), m_bbox.min.x(), m_nx, true); y1 = bound(rect.max.y(), m_bbox.min.y(), m_ny, true);
}

std::vector<double> MaterialColumns::tops(const BoundingBoxf &rect, Vec2d &origin, int &nx, double &pitch) const
{
    int x0, y0, x1, y1;
    cells(rect, x0, y0, x1, y1);
    pitch  = m_pitch;
    nx     = std::max(0, x1 - x0);
    origin = m_bbox.min + m_pitch * Vec2d(x0, y0);
    std::vector<double> out;
    if (x0 >= x1 || y0 >= y1)
        return out;
    out.reserve(size_t(nx) * size_t(y1 - y0));
    for (int y = y0; y < y1; ++y)
        for (int x = x0; x < x1; ++x)
            out.push_back(cell_top(x, y));
    return out;
}

void MaterialColumns::deposit(const Vec3d &a, const Vec3d &b, double width)
{
    const Vec2d r = Vec2d::Constant(0.5 * std::max(0., width));
    int x0, y0, x1, y1;
    cells(BoundingBoxf(a.head<2>().cwiseMin(b.head<2>()) - r, a.head<2>().cwiseMax(b.head<2>()) + r), x0, y0, x1, y1);
    const double z = std::max(a.z(), b.z());
    for (int y = y0; y < y1; ++y)
        for (int x = x0; x < x1;) {
            const int    tx = x / m_tile, end = std::min(x1, (tx + 1) * m_tile);
            const size_t t  = size_t(y / m_tile) * m_tx + tx;
            std::vector<double> &block = writable(t);
            double *row = block.data() + size_t(y % m_tile) * m_tile;
            for (; x < end; ++x) row[x - tx * m_tile] = std::max(row[x - tx * m_tile], z);
            double &row_top = block[size_t(m_tile) * m_tile + size_t(y % m_tile)];
            row_top    = std::max(row_top, z);
            m_tiles[t] = std::max(m_tiles[t], z);
        }
    if (x0 < x1 && y0 < y1) m_ceiling = std::max(m_ceiling, z);
}

double MaterialColumns::top_in_rect(const BoundingBoxf &rect) const { return top_above(rect, -Inf); }

std::vector<double> &MaterialColumns::writable(size_t t)
{
    std::shared_ptr<std::vector<double>> &block = m_blocks[t];
    if (!block)
        block = std::make_shared<std::vector<double>>(size_t(m_tile) * (m_tile + 1), -Inf);
    else if (block.use_count() > 1)
        block = std::make_shared<std::vector<double>>(*block);
    else
        std::atomic_thread_fence(std::memory_order_acquire);
    return *block;
}

std::vector<MaterialColumns> MaterialColumns::laid_before(const std::vector<const MaterialColumns *> &runs)
{
    std::vector<MaterialColumns> out;
    if (runs.empty()) return out;
    out.reserve(runs.size());
    for (size_t r = 0; r < runs.size(); ++r) {
        out.emplace_back(runs[r]->m_bbox, runs[r]->m_pitch);
        if (r > 0) out[r].m_ceiling = std::max(out[r - 1].m_ceiling, runs[r - 1]->m_ceiling);
    }
    tbb::parallel_for(tbb::blocked_range<size_t>(0, out.front().m_blocks.size(), 8), [&](const tbb::blocked_range<size_t> &range) {
        for (size_t t = range.begin(); t < range.end(); ++t)
            for (size_t r = 1; r < out.size(); ++r) {
                const auto &before = out[r - 1].m_blocks[t], &laid = runs[r - 1]->m_blocks[t];
                auto       &block  = out[r].m_blocks[t];
                if (!before || !laid || before == laid)
                    block = laid ? laid : before;
                else {
                    block = std::make_shared<std::vector<double>>(*before);
                    for (size_t i = 0; i < block->size(); ++i) (*block)[i] = std::max((*block)[i], (*laid)[i]);
                }
                out[r].m_tiles[t] = std::max(out[r - 1].m_tiles[t], runs[r - 1]->m_tiles[t]);
            }
    });
    return out;
}

double MaterialColumns::tile_bound(const BoundingBoxf &rect) const
{
    int x0, y0, x1, y1;
    cells(rect, x0, y0, x1, y1);
    double best = -Inf;
    if (x0 < x1 && y0 < y1)
        for (int ty = y0 / m_tile; ty <= (y1 - 1) / m_tile; ++ty)
            for (int tx = x0 / m_tile; tx <= (x1 - 1) / m_tile; ++tx) best = std::max(best, m_tiles[size_t(ty) * m_tx + tx]);
    return best;
}

double MaterialColumns::top_above(const BoundingBoxf &rect, double floor) const
{
    int x0, y0, x1, y1;
    cells(rect, x0, y0, x1, y1);
    if (x0 >= x1 || y0 >= y1) return floor;
    double best = floor;
    for (int ty = y0 / m_tile; ty <= (y1 - 1) / m_tile; ++ty)
        for (int tx = x0 / m_tile; tx <= (x1 - 1) / m_tile; ++tx) {
            const double tile = m_tiles[size_t(ty) * m_tx + tx];
            if (tile <= best) continue;
            const int ax = std::max(x0, tx * m_tile), bx = std::min(x1, (tx + 1) * m_tile);
            const int ay = std::max(y0, ty * m_tile), by = std::min(y1, (ty + 1) * m_tile);
            if (ax == tx * m_tile && bx == std::min(m_nx, (tx + 1) * m_tile) &&
                ay == ty * m_tile && by == std::min(m_ny, (ty + 1) * m_tile)) { best = tile; continue; }
            const double *block   = m_blocks[size_t(ty) * m_tx + tx]->data();
            const double *row_top = block + size_t(m_tile) * m_tile;
            for (int y = ay; y < by; ++y) {
                if (row_top[y - ty * m_tile] <= best)
                    continue;
                const double *row = block + size_t(y - ty * m_tile) * m_tile;
                for (int x = ax; x < bx; ++x) best = std::max(best, row[x - tx * m_tile]);
            }
        }
    return best;
}

double MaterialColumns::clearance(const Vec3d &tip, const Nonplanar::HeadEnvelope &head, std::string *component) const
{ return swept_clearance(tip, tip, head, component); }

MaterialColumns::PreparedHead MaterialColumns::prepare(const Nonplanar::HeadEnvelope &head)
{
    PreparedHead out;
    for (size_t i = 0; i < head.boxes.size(); ++i) {
        const auto box = prepared_box(head.boxes[i], head);
        if (box.min.z() > box.max.z()) continue;
        out.boxes.push_back({ box.min, box.max, box.infinite_x, box.infinite_y, i });
        if (!box.infinite_x && !box.infinite_y) {
            out.finite_min = out.finite_min.cwiseMin(box.min.head<2>());
            out.finite_max = out.finite_max.cwiseMax(box.max.head<2>());
        }
    }
    std::stable_sort(out.boxes.begin(), out.boxes.end(), [](const PreparedBox &l, const PreparedBox &r) { return l.min.z() < r.min.z(); });
    return out;
}

double MaterialColumns::swept_clearance(const Vec3d &a, const Vec3d &b, const Nonplanar::HeadEnvelope &head, std::string *component) const
{
    const PreparedHead prepared = prepare(head);
    int box = -1;
    const double gap = swept_clearance(a, b, prepared, Inf, &box);
    if (component) *component = box >= 0 ? head.boxes[prepared.boxes[size_t(box)].index].name : std::string();
    return gap;
}

double MaterialColumns::swept_clearance(const Vec3d &a, const Vec3d &b, const PreparedHead &head, double bound, int *box_index,
                                        int hint) const
{
    if (box_index) *box_index = -1;
    if (m_ceiling == -Inf) return bound;
    const std::vector<PreparedBox> &boxes = head.boxes;
    const double z  = std::min(a.z(), b.z());
    const Vec2d  ab_lo = a.head<2>().cwiseMin(b.head<2>()), ab_hi = a.head<2>().cwiseMax(b.head<2>());
    double local = -Inf;
    if (head.finite_min.x() <= head.finite_max.x()) {
        constexpr double Compact = 6.;
        const BoundingBoxf rect(ab_lo + head.finite_min, ab_hi + head.finite_max);
        local = tile_bound(rect);
        if (z + boxes.front().min.z() - local <= bound && (rect.max - rect.min).maxCoeff() < Compact)
            local = top_above(rect, -Inf);
    }
    auto gap = [&](size_t i, double limit, double &g) {
        const PreparedBox &box   = boxes[i];
        const double       floor = z + box.min.z();
        if (floor - (box.infinite_x || box.infinite_y ? m_ceiling : local) > limit) return false;
        Vec2d lo = ab_lo + box.min.head<2>(), hi = ab_hi + box.max.head<2>();
        if (box.infinite_x) { lo.x() = -Inf; hi.x() = Inf; }
        if (box.infinite_y) { lo.y() = -Inf; hi.y() = Inf; }
        const double threshold = floor - limit - 1e-9;
        const double top       = top_above(BoundingBoxf(lo, hi), threshold);
        if (!(top > threshold)) return false;
        g = floor - top;
        return g <= limit;
    };
    double best  = bound;
    int    found = -1;
    if (double g; hint >= 0 && size_t(hint) < boxes.size() && gap(size_t(hint), best, g) && g < best) { best = g; found = hint; }
    for (size_t i = 0; i < boxes.size(); ++i) {
        if (z + boxes[i].min.z() - m_ceiling > best) break;
        if (found >= 0 && !boxes[i].infinite_x && !boxes[i].infinite_y && boxes[i].index > boxes[size_t(found)].index &&
            z + boxes[i].min.z() - local >= best) continue;
        if (double g; int(i) != found && gap(i, best, g) &&
            (g < best || (found >= 0 && g == best && boxes[i].index < boxes[size_t(found)].index))) { best = g; found = int(i); }
    }
    if (box_index) *box_index = found;
    return found >= 0 ? best : bound;
}

double MaterialColumns::tilted_clearance(const Vec3d &tip, const Matrix3d &frame, const Nonplanar::HeadEnvelope &head) const
{
    double best = Inf;
    if (m_ceiling == -Inf) return best;
    const Vec3d up = frame.col(2);
    for (const auto &raw : head.boxes) {
        if (raw.infinite_x || raw.infinite_y) continue;
        const auto box = prepared_box(raw, head);
        if (box.min.z() > box.max.z()) continue;
        Vec3d lo = Vec3d::Constant(Inf), hi = Vec3d::Constant(-Inf);
        for (int k = 0; k < 8; ++k) {
            const Vec3d v = tip + frame.transpose() * Vec3d(k & 1 ? box.max.x() : box.min.x(), k & 2 ? box.max.y() : box.min.y(),
                                                            k & 4 ? box.max.z() : box.min.z());
            lo = lo.cwiseMin(v), hi = hi.cwiseMax(v);
        }
        if (lo.z() - m_ceiling >= best) continue;
        const BoundingBoxf rect(lo.head<2>(), hi.head<2>());
        if (! box.nozzle) {
            best = std::min(best, lo.z() - top_in_rect(rect));
            continue;
        }
        Vec3d bmin = box.min, bmax = box.max;
        bmin.head<2>().array() -= 0.71 * m_pitch;
        bmax.head<2>().array() += 0.71 * m_pitch;
        int x0, y0, x1, y1;
        cells(BoundingBoxf(rect.min - Vec2d::Constant(m_pitch), rect.max + Vec2d::Constant(m_pitch)), x0, y0, x1, y1);
        for (int y = y0; y < y1; ++y)
            for (int x = x0; x < x1; ++x) {
                const double top = cell_top(x, y);
                if (top == -Inf || lo.z() - top >= best) continue;
                const Vec3d m = frame * (Vec3d(m_bbox.min.x() + (x + 0.5) * m_pitch, m_bbox.min.y() + (y + 0.5) * m_pitch, top) - tip);
                double t0 = -Inf, t1 = Inf;
                bool   miss = false;
                for (int a = 0; a < 3 && ! miss; ++a) {
                    if (std::abs(up[a]) < 1e-12) {
                        miss = m[a] < bmin[a] || m[a] > bmax[a];
                        continue;
                    }
                    double p0 = (bmin[a] - m[a]) / up[a], p1 = (bmax[a] - m[a]) / up[a];
                    if (p0 > p1) std::swap(p0, p1);
                    t0 = std::max(t0, p0), t1 = std::min(t1, p1);
                }
                if (! miss && t0 <= t1)
                    best = std::min(best, t0);
            }
    }
    return best;
}

double safe_travel_z(const MaterialColumns &columns, const Nonplanar::HeadEnvelope &head, const Vec2d &a, const Vec2d &b, double hop, bool nozzle_only)
{
    struct Ready
    {
        bool                          set = false, nozzle_only = false;
        Nonplanar::HeadEnvelope       head;
        MaterialColumns::PreparedHead boxes;
    };
    thread_local std::array<Ready, 2> recent;
    thread_local size_t               turn = 0;
    const auto asked = std::find_if(recent.begin(), recent.end(), [&](const Ready &r) { return r.set && r.nozzle_only == nozzle_only && r.head == head; });
    Ready &ready = asked != recent.end() ? *asked : recent[turn++ % recent.size()];
    if (asked == recent.end()) {
        ready.head        = head;
        ready.nozzle_only = nozzle_only;
        ready.set         = true;
        auto travel_head  = head;
        for (auto &box : travel_head.boxes) box.nozzle = is_nozzle(box, head);
        if (nozzle_only) {
            travel_head.boxes.erase(std::remove_if(travel_head.boxes.begin(), travel_head.boxes.end(),
                [](const Nonplanar::HeadBox &box) { return !box.nozzle; }), travel_head.boxes.end());
            if (travel_head.boxes.empty())
                travel_head = Nonplanar::nozzle_land(head);
        }
        travel_head.tip_allowance = {};
        ready.boxes = MaterialColumns::prepare(travel_head);
    }
    const double gap = columns.swept_clearance(Vec3d(a.x(), a.y(), 0.), Vec3d(b.x(), b.y(), 0.), ready.boxes, Inf);
    return -gap + std::max(0., hop);
}

struct TableGuard::Data
{
    std::vector<TableObstacle>      obstacles;
    std::vector<Nonplanar::HeadBox> head;
    Vec3d                           lo { Vec3d::Constant(Inf) }, hi { Vec3d::Constant(-Inf) };
};

TableGuard::TableGuard(const Nonplanar::HeadEnvelope &head, const ToolKinematics &kinematics)
    : m_data(std::make_unique<Data>()), m_kinematics(kinematics), m_margin(head.margin)
{
    m_data->obstacles = table_obstacles(head, kinematics);
    auto strict = head;
    strict.tip_allowance = {};
    for (const auto &box : strict.boxes) {
        m_data->head.push_back(prepared_box(box, strict));
        m_data->lo = m_data->lo.cwiseMin(m_data->head.back().min);
        m_data->hi = m_data->hi.cwiseMax(m_data->head.back().max);
    }
}

TableGuard::~TableGuard() = default;

bool TableGuard::empty() const { return m_data->obstacles.empty(); }

double TableGuard::clearance(const JointPose &joints) const
{
    if (m_data->obstacles.empty()) return Inf;
    const ToolPose pose  = m_kinematics.forward(joints);
    const Matrix3d frame = m_kinematics.head_frame(joints);
    const auto    &geometry = static_cast<const RotaryKinematics &>(m_kinematics).geometry();
    const double   c = (joints.rot[1] - geometry.home[1]) * (geometry.reversed[1] ? -1. : 1.) * M_PI / 180.;
    const Matrix3d yaw = Eigen::AngleAxisd(c, Vec3d::UnitZ()).toRotationMatrix();
    const Vec3d    middle = 0.5 * (m_data->lo + m_data->hi), half = 0.5 * (m_data->hi - m_data->lo);
    bool           near = false;
    for (const auto &solid : m_data->obstacles) {
        const Matrix3d work_to_solid = solid.cradle ? yaw : Matrix3d::Identity();
        const Matrix3d rotation = work_to_solid * frame.transpose();
        const Vec3d    centre = work_to_solid * pose.tip + rotation * middle, radius = rotation.cwiseAbs() * half;
        near |= !((centre.array() + radius.array() < solid.min.array()).any() || (centre.array() - radius.array() > solid.max.array()).any());
    }
    if (!near) return Inf;
    std::string component;
    return table_clearance(m_data->obstacles, m_data->head, m_kinematics, joints, pose, frame, Vec3d::Zero(), 0., component) + m_margin;
}

ClearanceReport verify_clearance(const GCodeProcessorResult &result, const ClearanceParams &params,
                                 const ToolKinematics &kinematics, const std::function<void()> &throw_if_canceled)
{
    if (!std::isfinite(params.pitch) || params.pitch <= 0. || !std::isfinite(params.sweep) || params.sweep <= 0.)
        throw RuntimeError("Clearance cell and sweep sizes must be positive finite lengths.");
    ClearanceReport report;
    report.ran = true;
    report.per_move.assign(result.moves.size(), float(Inf));
    const auto obstacles = table_obstacles(params.head, kinematics);
    std::vector<Nonplanar::HeadBox> machine_head;
    if (!obstacles.empty()) {
        auto strict_head = params.head;
        strict_head.tip_allowance = {};
        for (const auto &box : strict_head.boxes) machine_head.push_back(prepared_box(box, strict_head));
    }
    report.omissions = { obstacles.empty() ? "Bed and machine self-collision are not modelled." :
                         "Only the declared table/cradle obstacles are modelled; other machine self-collision is omitted.", "Support stability and thermal effects are not modelled.",
                         "Nozzle contact with the current uninterrupted extrusion run is excluded." };
    if (!params.head.calibrated) report.omissions.emplace_back("Head geometry has not been calibrated on this printer.");
    if (result.moves.empty()) return report;
    BoundingBoxf bounds;
    double max_width = 0.;
    bool turned = false;
    for (const JointPose &joints : result.joints)
        turned |= joints.rot[0] != 0. || joints.rot[1] != 0.;
    bool direct_upright = true;
    if (kinematics.rotary_count() != 0 && !turned) {
        const JointPose zero;
        direct_upright = kinematics.head_frame(zero).isApprox(Matrix3d::Identity(), 1e-9) &&
                         kinematics.forward(zero).tip.isZero(1e-9);
        for (int axis = 0; axis < 3 && direct_upright; ++axis) {
            JointPose probe;
            probe.xyz[axis] = 1.;
            direct_upright = kinematics.forward(probe).tip.isApprox(probe.xyz, 1e-9);
        }
    }
    const bool rotary = kinematics.rotary_count() != 0 && (turned || !direct_upright || !obstacles.empty());
    for (size_t i = 0; i < result.moves.size(); ++i) {
        const auto &move = result.moves[i];
        if (move.timing_only) continue;
        if (!move.position.allFinite()) throw RuntimeError("Clearance verification found a non-finite G-code position.");
        bounds.merge(Vec2d(move_tip(result, i, rotary).head<2>()));
        max_width = std::max(max_width, double(move.width));
    }
    bounds.min.array() -= max_width + params.pitch; bounds.max.array() += max_width + params.pitch;
    Nonplanar::HeadEnvelope body = params.head, nozzle = params.head;
    for (auto &box : body.boxes) box.nozzle = is_nozzle(box, params.head);
    nozzle = body;
    body.boxes.erase(std::remove_if(body.boxes.begin(), body.boxes.end(), [](const auto &b) { return b.nozzle; }), body.boxes.end());
    nozzle.boxes.erase(std::remove_if(nozzle.boxes.begin(), nozzle.boxes.end(), [](const auto &b) { return !b.nozzle; }), nozzle.boxes.end());
    Nonplanar::HeadEnvelope contact_strict = nozzle;
    const double land_r = land_radius(nozzle);
    contact_strict.tip_allowance = {};
    Nonplanar::HeadEnvelope land_head = contact_strict, cone_head = contact_strict;
    land_head.boxes.clear();
    cone_head.boxes.clear();
    for (const Nonplanar::HeadBox &box : contact_strict.boxes) {
        const bool on_tip = !box.infinite_x && !box.infinite_y && box.min.z() <= 1e-9 &&
                            box.min.head<2>().cwiseAbs().cwiseMax(box.max.head<2>().cwiseAbs()).norm() <= land_r + 1e-9;
        (on_tip ? land_head : cone_head).boxes.push_back(box);
    }
    const MaterialColumns::PreparedHead body_boxes = MaterialColumns::prepare(body), strict_boxes = MaterialColumns::prepare(contact_strict),
                                       land_boxes = MaterialColumns::prepare(land_head), cone_boxes = MaterialColumns::prepare(cone_head);
    const Nonplanar::HeadEnvelope fine_cone = fine_nozzle(cone_head);
    const BeadGrid::PreparedHead cone_prisms = BeadGrid::prepare(cone_head), fine_prisms = BeadGrid::prepare(fine_cone),
                                 land_prisms = BeadGrid::prepare(land_head);
    const bool bar = params.contact_bar;
    Nonplanar::HeadEnvelope contact_allowed = nozzle;
    contact_allowed.tip_allowance.height = std::max(contact_allowed.tip_allowance.height, params.bead_eps);
    const MaterialColumns::PreparedHead allowed_boxes = MaterialColumns::prepare(contact_allowed);
    const BeadGrid::PreparedHead strict_prisms = BeadGrid::prepare(contact_strict), allowed_prisms = BeadGrid::prepare(contact_allowed);
    auto rotary_class = [&](const std::string &name) {
        auto in = [&](const Nonplanar::HeadEnvelope &head) {
            return std::any_of(head.boxes.begin(), head.boxes.end(), [&](const Nonplanar::HeadBox &box) { return box.name == name; });
        };
        return in(land_head) ? ClearanceHitClass::Land : in(cone_head) ? ClearanceHitClass::Cone : ClearanceHitClass::Body;
    };
    std::vector<float> move_height(result.moves.size(), 0.2f);
    for (size_t i = 0, last = 0; i < result.moves.size(); ++i) {
        if (result.moves[i].type == EMoveType::Extrude && result.moves[i].height > 0.f)
            last = i + 1;
        move_height[i] = last > 0 ? result.moves[last - 1].height : 0.2f;
    }
    double head_lever = 0.;
    bool infinite_head = false;
    for (const auto &raw : params.head.boxes) {
        const auto box = prepared_box(raw, params.head);
        head_lever = std::max(head_lever, box.min.cwiseAbs().cwiseMax(box.max.cwiseAbs()).norm());
        infinite_head |= box.infinite_x || box.infinite_y;
    }
    size_t first_print = result.moves.size(), last_print = 0;
    for (size_t i = 0; i < result.moves.size(); ++i)
        if (const auto &mv = result.moves[i]; !mv.timing_only && mv.type == EMoveType::Extrude && mv.extrusion_role != erCustom && mv.extrusion_role != erNone)
            first_print = std::min(first_print, i), last_print = i;

    struct Checked { uint32_t move, last, beads, run_start; uint32_t run : 31, extruding : 1; };
    std::vector<Checked> checked;
    checked.reserve(result.moves.size());
    bool unknown_pose = false;
    {
        size_t last_index = 0, run = 0;
        for (size_t i = 1; i < result.moves.size(); ++i) {
            const auto &move = result.moves[i];
            if (move.timing_only || move.type == EMoveType::Seam || move.type == EMoveType::Color_change || move.type == EMoveType::Tool_change ||
                move.type == EMoveType::Pause_Print || move.type == EMoveType::Custom_GCode) continue;
            const size_t from = move.clearance_from_unknown ? i : last_index;
            last_index = i;
            if (!move.clearance_pose_known) { unknown_pose = true; continue; }
            unknown_pose |= move.clearance_from_unknown;
            const bool extruding = move.type == EMoveType::Extrude;
            if (!move.clearance_from_unknown && !extruding && move.type != EMoveType::Retract && move.type != EMoveType::Unretract &&
                (move_tip(result, i, rotary) - move_tip(result, from, rotary)).squaredNorm() == 0. && result.joint(i).rot == result.joint(from).rot) continue;
            if (!extruding) ++run;
            checked.push_back({ uint32_t(i), uint32_t(from), 0, 0, uint32_t(run), extruding });
        }
    }

    struct Pending { Vec3d a, b; double width; };
    struct Sweep
    {
        MaterialColumns columns, previous;
        std::vector<Pending> pending;
        int body_hint = -1, strict_hint = -1, allowed_hint = -1, land_hint = -1, cone_hint = -1;
        void flush()
        {
            for (const auto &p : pending) previous.deposit(p.a, p.b, p.width);
            pending.clear();
        }
    };
    auto empty_sweep = [&]() { return Sweep { MaterialColumns(bounds, params.pitch), MaterialColumns(bounds, params.pitch) }; };
    Vec2d reach_min = body_boxes.finite_min.cwiseMin(strict_boxes.finite_min), reach_max = body_boxes.finite_max.cwiseMax(strict_boxes.finite_max);
    double infinite_floor = Inf, finite_floor = 0.;
    for (const auto *list : { &body_boxes, &strict_boxes, &allowed_boxes }) {
        if (list != &allowed_boxes || !bar) {
            for (const auto &box : list->boxes) {
                if (box.infinite_x || box.infinite_y)
                    infinite_floor = std::min(infinite_floor, box.min.z());
                else if (list != &allowed_boxes)
                    finite_floor = std::min(finite_floor, box.min.z());
            }
        }
    }
    std::atomic<size_t> unswept { 0 };
    const char *explain_env = research_switch("NP_EXPLAIN_MOVE");
    const size_t explain_move = explain_env != nullptr ? size_t(std::strtoull(explain_env, nullptr, 10)) : size_t(-1);
    const bool measure_planar = bar && research_switch("NP_VERIFY_UPRIGHT_PLANAR") != nullptr && std::string(research_switch("NP_VERIFY_UPRIGHT_PLANAR")) == "1";
    BeadGrid beads(result, rotary);
    struct Hits { std::vector<ClearanceHit> hits; double min_clearance = Inf, max_contact = 0.; size_t tolerated = 0, land_strict = 0, cone_grazes = 0; };
    const double tolerance = params.head.contact_tolerance;
    std::set<std::string> duct_boxes;
    for (const Nonplanar::HeadBox &box : params.head.boxes)
        if (box.duct) duct_boxes.insert(box.name);
    Nonplanar::HeadEnvelope tilted_head = params.head;
    if (bar) tilted_head.tip_allowance = { land_r, LandContactMax };
    if (measure_planar) tilted_head.tip_allowance = {};
    TiltedBeads::NozzleSolid nozzle_solid;
    if (bar && rotary && research_switch("NP_VERIFY_EXACT_NOZZLE") != nullptr && std::string(research_switch("NP_VERIFY_EXACT_NOZZLE")) == "1") {
        try {
            const auto cone = nlohmann::json::parse(params.head.extensions).at("coverage").at("nozzle_cone");
            nozzle_solid.land_r   = cone.at("tip_radius").get<double>();
            nozzle_solid.tan_half = std::tan(cone.at("half_angle_deg").get<double>() * M_PI / 180.);
            nozzle_solid.top_z    = cone.at("top_z").get<double>();
            nozzle_solid.top_r    = cone.at("radius_at_top").get<double>();
            nozzle_solid.land_h   = nozzle_solid.top_z - (nozzle_solid.top_r - nozzle_solid.land_r) / nozzle_solid.tan_half;
        } catch (const std::exception &) {
            nozzle_solid = {};
        }
        if (!nozzle_solid.valid())
            BOOST_LOG_TRIVIAL(warning) << "NP_VERIFY_EXACT_NOZZLE: the head has no coverage.nozzle_cone; the nozzle strips judge it";
    }
    const bool exact_nozzle = nozzle_solid.valid();
    if (exact_nozzle) tilted_head.tip_allowance = {};
    TiltedBeads tilted(tilted_head);
    tilted.measure_above_ceiling = measure_planar;
    std::vector<TiltedBeads::Prefix> laid_before;
    auto step = [&](Sweep &sweep, BeadGrid &bead_grid, size_t k, Hits *hits, TiltedBeads::Scratch *scratch = nullptr) {
        const Checked &c = checked[k];
        if (throw_if_canceled) throw_if_canceled();
        const auto &move = result.moves[c.move];
        const JointPose &move_joints = result.joint(c.move), &last_joints = result.joint(c.last);
        const unsigned char patch_shell = result.state(move).nonplanar_patch_shell;
        const bool extruding = c.extruding;
        const Vec3d a = move_tip(result, c.last, rotary), b = move_tip(result, c.move, rotary);
        const bool straight_lift = !extruding && a.head<2>() == b.head<2>() && b.z() >= a.z() && move_joints.rot == last_joints.rot;
        double displacement = (b - a).norm(), turn = 0., tip_lever = 0.;
        const TiltedBeads::Prefix &laid = rotary ? laid_before[k] : TiltedBeads::Prefix {};
        if (rotary) {
            const double angle = (std::abs(move_joints.rot[0] - last_joints.rot[0]) + std::abs(move_joints.rot[1] - last_joints.rot[1])) * M_PI / 180.;
            tip_lever = std::max(a.norm(), b.norm());
            if (const auto *kin = dynamic_cast<const RotaryKinematics *>(&kinematics))
                tip_lever += kin->geometry().pivot.norm() + kin->geometry().tool_mount.norm() + kin->geometry().tool_length + std::abs(kin->geometry().table_height);
            double lever = tip_lever + head_lever;
            if (infinite_head) lever += laid.radius;
            turn = angle;
            displacement = (move_joints.xyz - last_joints.xyz).norm() + angle * lever;
        }
        if (!std::isfinite(displacement) || displacement / params.sweep > 50000000.)
            throw RuntimeError("Clearance sweep is too large. Check the G-code coordinates and rotary angles.");
        const int count = std::max(1, int(std::ceil(displacement / params.sweep)));
        const bool planar_only = !measure_planar && !rotary && hits != nullptr && patch_shell == 0xFF && c.move >= first_print &&
            c.move <= last_print && [&]() {
                const double z = std::min(a.z(), b.z());
                const double ceiling = sweep.columns.ceiling();
                if (ceiling == -Inf) return true;
                if (ceiling > z + infinite_floor) return false;
                const Vec2d lo = a.head<2>().cwiseMin(b.head<2>()), hi = a.head<2>().cwiseMax(b.head<2>());
                if (!(reach_min.x() <= reach_max.x()) || sweep.columns.tile_bound(BoundingBoxf(lo + reach_min, hi + reach_max)) <= z + finite_floor)
                    return true;
                for (const auto *list : { &body_boxes, &strict_boxes })
                    for (const auto &box : list->boxes)
                        if (!box.infinite_x && !box.infinite_y &&
                            sweep.columns.tile_bound(BoundingBoxf(lo + box.min.head<2>(), hi + box.max.head<2>())) > z + box.min.z())
                            return false;
                return true;
            }();
        if (planar_only) ++unswept;
        if (hits != nullptr && !planar_only) {
            double best = Inf;
            ClearanceHit hit;
            hit.move_id = c.move; hit.gcode_line = move.gcode_id; hit.layer = move.layer_id;
            BeadGrid::Contact hit_struck, best_land_struck;
            std::string hit_bead;
            auto record = [&](double gap, const std::string &component, const Vec3d &tip, ClearanceHitClass cls) {
                if (gap < best) { best = gap; hit.component = component; hit.tip = tip; hit.cls = cls; }
            };
            const double land_allow = std::max({ std::min(LandContactMax, LandContactShare * double(move_height[c.move])),
                                                 params.cone_tolerance >= 0.12 ? params.cone_tolerance : 0., tolerance });
            double       best_land  = Inf;
            std::string  land_component;
            Vec3d        land_tip = Vec3d::Zero();
            bool lands_on_extrusion = false;
            if (!bar && !extruding && a.head<2>() == b.head<2>() && b.z() < a.z() && move_joints.rot == last_joints.rot)
                for (size_t k = size_t(c.move) + 1; k < result.moves.size(); ++k) {
                    if (result.moves[k].timing_only) continue;
                    const EMoveType type = result.moves[k].type;
                    if (type == EMoveType::Extrude || ((type == EMoveType::Travel || type == EMoveType::Wipe) &&
                        (move_tip(result, k, rotary) != b || result.joint(k).rot != move_joints.rot))) {
                        lands_on_extrusion = type == EMoveType::Extrude;
                        break;
                    }
                }
            const bool strict = !extruding && !straight_lift && !lands_on_extrusion && patch_shell == 0xFF;
            const size_t bead_limit = rotary ? bead_grid.size() : c.beads;
            bool tolerated = false;
            bool cone_graze = false;
            if (scratch) scratch->tolerated = false;
            Vec3d sample_start = rotary ? kinematics.forward(last_joints).tip : a;
            bool  nozzle_contact = false;
            for (int j = 0; j < count; ++j) {
                if ((j & 1023) == 0 && throw_if_canceled) throw_if_canceled();
                const double t0 = double(j) / count, t1 = double(j + 1) / count;
                const Vec3d p0 = a + t0 * (b - a), p1 = a + t1 * (b - a);
                std::string component;
                if (rotary) {
                    const JointPose q = lerp(last_joints, move_joints, 0.5 * (t0 + t1));
                    const ToolPose pose = kinematics.forward(q);
                    const Matrix3d frame = kinematics.head_frame(q);
                    const Vec3d sample_end = kinematics.forward(lerp(last_joints, move_joints, t1)).tip;
                    const double theta = turn / count, stride = (move_joints.xyz - last_joints.xyz).norm() / count;
                    const Vec3d grow = 0.5 * (frame * (sample_end - sample_start)).cwiseAbs() +
                                       Vec3d::Constant((theta * theta * tip_lever + 2. * theta * stride) / 8.);
                    sample_start = sample_end;
                    if (exact_nozzle && !nozzle_contact) {
                        std::string strip;
                        nozzle_contact = tilted.clearance(laid, *scratch, pose, frame, grow, theta, c.run, false, false, -ContactTolerance,
                                                          strip, move.layer_id, 2) < Inf;
                    }
                    const double bead_gap = tilted.clearance(laid, *scratch, pose, frame, grow, theta, c.run, extruding, bar || !strict, best,
                                                             component, move.layer_id, exact_nozzle ? 1 : 0);
                    if (explain_move == c.move) {
                        std::ostringstream line;
                        line << "explain move " << c.move << " sample " << j << "/" << count << " tip " << pose.tip.transpose() << " axis "
                             << pose.axis.transpose() << " grow " << grow.transpose() << " turn " << theta << " gap " << bead_gap << " " << component;
                        if (std::isfinite(bead_gap))
                            for (const Vec3d &v : tilted.bead(scratch->best_bead))
                                line << " | " << v.transpose();
                        BOOST_LOG_TRIVIAL(warning) << line.str();
                    }
                    static const bool log_struck = research_switch("NP_VERIFY_STRUCK") != nullptr;
                    if (log_struck && bead_gap < best && std::isfinite(bead_gap)) {
                        Vec3d centre = Vec3d::Zero();
                        for (const Vec3d &v : tilted.bead(scratch->best_bead))
                            centre += v / 8.;
                        hit_bead = "bead " + std::to_string(tilted.bead_layer(scratch->best_bead)) + " " + std::to_string(centre.x()) + " " +
                                   std::to_string(centre.y()) + " " + std::to_string(centre.z());
                    }
                    record(bead_gap, component, pose.tip, rotary_class(component));
                    const double machine_gap = table_clearance(obstacles, machine_head, kinematics, q, pose, frame, grow, theta, component);
                    if (log_struck && machine_gap < best)
                        hit_bead = "table";
                    record(machine_gap, component, pose.tip, ClearanceHitClass::Body);
                } else {
                    const auto sweep_of = [&](const BeadGrid::PreparedHead &prisms) {
                        return BeadGrid::Query { p0, p1, &prisms, c.run, bead_limit, c.run_start, move.layer_id, extruding };
                    };
                    int index = -1;
                    const double body_gap = sweep.columns.swept_clearance(p0, p1, body_boxes, best, &index, sweep.body_hint);
                    if (index >= 0) { record(body_gap, body.boxes[body_boxes.boxes[size_t(index)].index].name, p1, ClearanceHitClass::Body); sweep.body_hint = index; }
                    const MaterialColumns &laid_columns = extruding ? sweep.previous : sweep.columns;
                    if (!bar) {
                        int &hint = strict ? sweep.strict_hint : sweep.allowed_hint;
                        const auto &contact_boxes = strict ? strict_boxes : allowed_boxes;
                        double nozzle_gap = laid_columns.swept_clearance(p0, p1, contact_boxes, best, &index, hint);
                        if (index < 0) continue;
                        hint = index;
                        component = (strict ? contact_strict : contact_allowed).boxes[contact_boxes.boxes[size_t(index)].index].name;
                        if (nozzle_gap < -ContactTolerance)
                            nozzle_gap = std::max(nozzle_gap, bead_grid.clearance(sweep_of(strict ? strict_prisms : allowed_prisms), std::max(best, 0.), component, tolerated));
                        if (nozzle_gap < -ContactTolerance &&
                            std::any_of(cone_head.boxes.begin(), cone_head.boxes.end(), [&](const Nonplanar::HeadBox &b) { return b.name == component; })) {
                            std::string  fine_component;
                            bool         fine_tolerated = false;
                            const double fine = bead_grid.clearance(sweep_of(fine_prisms), std::max(best, 0.), fine_component, fine_tolerated);
                            if (fine > nozzle_gap)
                                nozzle_gap = fine, component = fine_component;
                        }
                        record(nozzle_gap, component, p1, ClearanceHitClass::Cone);
                        continue;
                    }
                    double cone_gap = laid_columns.swept_clearance(p0, p1, cone_boxes, best, &index, sweep.cone_hint);
                    if (index >= 0) {
                        sweep.cone_hint = index;
                        component = cone_head.boxes[cone_boxes.boxes[size_t(index)].index].name;
                        BeadGrid::Contact cone_struck;
                        if (cone_gap < -ContactTolerance) {
                            cone_gap = std::max(cone_gap, bead_grid.clearance(sweep_of(cone_prisms), std::max(best, 0.), component, tolerated, &cone_struck));
                            if (cone_gap < -ContactTolerance) {
                                std::string  fine_component;
                                bool         fine_tolerated = false;
                                BeadGrid::Contact fine_struck;
                                const double fine = bead_grid.clearance(sweep_of(fine_prisms), std::max(best, 0.), fine_component, fine_tolerated, &fine_struck);
                                if (fine > cone_gap)
                                    cone_gap = fine, component = fine_component, cone_struck = fine_struck;
                            }
                        }
                        if (bar && cone_gap < 0. && -cone_gap <= params.cone_tolerance) {
                            cone_graze = true;
                            cone_gap = 0.;
                        }
                        if (cone_gap < best)
                            hit_struck = cone_struck;
                        record(cone_gap, component, p1, ClearanceHitClass::Cone);
                    }
                    double land_gap = laid_columns.swept_clearance(p0, p1, land_boxes, best_land, &index, sweep.land_hint);
                    if (index >= 0) {
                        sweep.land_hint = index;
                        std::string lc = land_head.boxes[land_boxes.boxes[size_t(index)].index].name;
                        BeadGrid::Contact land_struck;
                        if (land_gap < -ContactTolerance)
                            land_gap = std::max(land_gap, bead_grid.clearance(sweep_of(land_prisms), std::max(best_land, 0.), lc, tolerated, &land_struck));
                        if (land_gap < best_land)
                            best_land = land_gap, land_component = std::move(lc), land_tip = p1, best_land_struck = land_struck;
                    }
                }
            }
            if (nozzle_contact) {
                constexpr double ExactNozzleStep = 0.02;
                const int    poses = std::clamp(int(std::ceil(displacement / ExactNozzleStep)), 1, 4000);
                double       face = 0., flank = 0.;
                uint32_t     struck = uint32_t(-1);
                std::vector<ToolPose> exact_poses;
                std::vector<Matrix3d> exact_frames;
                for (int i = 0; i <= poses; ++i) {
                    const JointPose q = lerp(last_joints, move_joints, double(i) / poses);
                    exact_poses.push_back(kinematics.forward(q));
                    exact_frames.push_back(kinematics.head_frame(q));
                }
                tilted.exact_nozzle(laid, exact_poses, exact_frames, nozzle_solid, face, flank, struck);
                if (struck != uint32_t(-1) && research_switch("NP_VERIFY_STRUCK") != nullptr) {
                    Vec3d centre = Vec3d::Zero();
                    for (const Vec3d &v : tilted.bead(struck)) centre += v / 8.;
                    hit_bead = "bead " + std::to_string(tilted.bead_layer(struck)) + " " + std::to_string(centre.x()) + " " +
                               std::to_string(centre.y()) + " " + std::to_string(centre.z());
                }
                if (flank > params.cone_tolerance) record(-flank, "nozzle_flank", b, ClearanceHitClass::Cone);
                if (face > 0. && -(face + ExactNozzleSlack) < best_land)
                    best_land = -(face + ExactNozzleSlack), land_component = "nozzle_face", land_tip = b;
            }
            const bool land_hit = best_land + land_allow < -ContactTolerance;
            if (land_hit && best_land + land_allow < best)
                hit.component = land_component, hit.tip = land_tip, hit.cls = ClearanceHitClass::Land;
            const double clearance = std::min(best + tolerance, best_land + land_allow);
            report.per_move[c.move] = float(clearance);
            if (bar && !(move.extrusion_role == erCustom && (c.move < first_print || c.move > last_print)) && duct_boxes.count(hit.component) == 0)
                hits->max_contact = std::max({ hits->max_contact, -best, -best_land });
            if (cone_graze) ++hits->cone_grazes;
            if (!(move.extrusion_role == erCustom && (c.move < first_print || c.move > last_print)))
                hits->min_clearance = std::min(hits->min_clearance, clearance);
            if (clearance < -ContactTolerance) {
                hit.penetration = land_hit && best_land + land_allow < best + tolerance ? -best_land : -best;
                hit.duct        = duct_boxes.count(hit.component) != 0;
                const uint32_t s = bead_grid.struck(land_hit && best_land + land_allow < best + tolerance ? best_land_struck : hit_struck);
                hit.struck_move  = s;
                if (static const char *path = research_switch("NP_VERIFY_STRUCK"); path != nullptr) {
                    static std::mutex struck_mutex;
                    const std::lock_guard<std::mutex> lock(struck_mutex);
                    std::ofstream out(path, std::ios::app);
                    out << hit.gcode_line << ' ' << c.move << ' ' << (s == uint32_t(-1) ? -1 : long(s)) << ' '
                        << (s == uint32_t(-1) ? -1 : long(result.moves[s].gcode_id)) << ' '
                        << (hit.cls == ClearanceHitClass::Land ? "land" : hit.cls == ClearanceHitClass::Cone ? "cone" : "body") << ' '
                        << hit.penetration << ' ' << hit.component << ' ' << hit.tip.x() << ' ' << hit.tip.y() << ' ' << hit.tip.z() << ' '
                        << (hit_bead.empty() ? "-" : hit_bead);
                    const char *road_ids = research_switch("NP_NATIVE_ROAD_IDS");
                    if (road_ids != nullptr && *road_ids != '\0' && std::string(road_ids) != "0")
                        out << ' ' << result.state(move).native_road_id;
                    out << '\n';
                }
                hits->hits.emplace_back(std::move(hit));
                ++hits->land_strict;
            } else {
                if (best_land < -StrictLandContact)
                    ++hits->land_strict;
                if (tolerated || (scratch && scratch->tolerated))
                    ++hits->tolerated;
            }
        }
        if (extruding && move.extrusion_role != erCustom && !(rotary && hits != nullptr)) {
            const int pieces = rotary ? std::max({ 1, int(std::ceil(turn * 180. / M_PI)), int(std::ceil((b - a).norm() / 0.5)) }) : count;
            for (int j = 0; j < pieces; ++j) {
                const double t0 = double(j) / pieces, t1 = double(j + 1) / pieces;
                const Vec3d p0 = a + t0 * (b - a), p1 = a + t1 * (b - a);
                if (rotary) tilted.deposit(kinematics.forward(lerp(last_joints, move_joints, t0)),
                                           kinematics.forward(lerp(last_joints, move_joints, t1)), move.width, move.height, c.run, move.layer_id);
                else {
                    sweep.columns.deposit(p0, p1, move.width);
                    if (hits != nullptr && !nozzle.boxes.empty()) sweep.pending.push_back({ p0, p1, move.width });
                }
            }
        }
    };

    std::vector<Hits> hits;
    if (rotary) {
        Sweep sweep = empty_sweep();
        laid_before.resize(checked.size());
        for (size_t k = 0; k < checked.size(); ++k) {
            laid_before[k] = tilted.prefix();
            step(sweep, beads, k, nullptr);
        }
        const size_t target = std::max<size_t>(256, checked.size() / size_t(8 * tbb::this_task_arena::max_concurrency()));
        const size_t ranges = (checked.size() + target - 1) / target;
        hits.resize(ranges);
        tbb::parallel_for(tbb::blocked_range<size_t>(0, ranges, 1), [&](const tbb::blocked_range<size_t> &range) {
            Sweep own = empty_sweep();
            TiltedBeads::Scratch scratch;
            for (size_t r = range.begin(); r < range.end(); ++r)
                for (size_t k = r * target; k < std::min(checked.size(), (r + 1) * target); ++k)
                    step(own, beads, k, &hits[r], &scratch);
        });
    } else {
        const size_t threads = size_t(tbb::this_task_arena::max_concurrency());
        const size_t coarse  = checked.size() / (2 * threads);
        const size_t fine    = coarse > 4096 ? coarse : std::max<size_t>(128, coarse / 4);
        const auto   split   = [&](size_t target) {
            std::vector<size_t> starts { 0 };
            for (size_t k = 1; k < checked.size(); ++k)
                if (!checked[k].extruding && k >= starts.back() + target) starts.push_back(k);
            starts.push_back(checked.size());
            return starts;
        };
        const auto snapshot_bytes = [&](const std::vector<size_t> &starts) {
            const MaterialColumns grid(bounds, params.pitch);
            std::vector<uint32_t> seen(grid.tile_count(), 0);
            size_t touched = 0;
            for (size_t r = 0; r + 1 < starts.size(); ++r)
                for (size_t k = starts[r]; k < starts[r + 1]; ++k) {
                    const Checked &c = checked[k];
                    if (!c.extruding || result.moves[c.move].extrusion_role == erCustom) continue;
                    grid.visit_tiles(move_tip(result, c.last, rotary), move_tip(result, c.move, rotary), result.moves[c.move].width, [&](size_t t) {
                        if (seen[t] != r + 1) seen[t] = uint32_t(r + 1), ++touched;
                    });
                }
            return touched * 2 * grid.tile_bytes();
        };
        constexpr size_t SnapshotBudget = size_t(512) << 20;
        std::vector<size_t> starts = split(fine);
        for (size_t target = fine, bytes = snapshot_bytes(starts); bytes > SnapshotBudget && starts.size() > 2; bytes = snapshot_bytes(starts)) {
            target = std::max(target + target / 4, size_t(std::ceil(double(target) * double(bytes) / double(SnapshotBudget))));
            starts = split(target);
        }
        const size_t runs = starts.size() - 1;
        std::vector<Sweep> deltas;
        deltas.reserve(runs);
        for (size_t r = 0; r < runs; ++r) deltas.push_back(empty_sweep());
        auto bead_pieces = [&](size_t k) {
            const Checked &c = checked[k];
            if (!c.extruding || result.moves[c.move].extrusion_role == erCustom || nozzle.boxes.empty())
                return 0;
            const Vec3d a = move_tip(result, c.last, rotary), b = move_tip(result, c.move, rotary);
            const int   samples = int(std::min(65535., std::max(1., std::ceil((b - a).norm() / params.sweep))));
            return int(std::clamp(std::ceil(std::abs(b.z() - a.z()) / std::max(params.bead_eps, EPSILON)), 1., double(samples)));
        };
        std::vector<uint32_t> run_laid(runs, 0);
        tbb::parallel_for(tbb::blocked_range<size_t>(0, runs, 1), [&](const tbb::blocked_range<size_t> &range) {
            for (size_t r = range.begin(); r < range.end(); ++r) {
                Sweep &delta = deltas[r];
                uint32_t laid = 0;
                for (size_t k = starts[r]; k < starts[r + 1]; ++k) {
                    Checked &c = checked[k];
                    c.beads = laid;
                    step(delta, beads, k, nullptr);
                    laid += uint32_t(bead_pieces(k));
                }
                run_laid[r] = laid;
            }
        });
        std::vector<Sweep> copies;
        copies.reserve(runs);
        {
            std::vector<const MaterialColumns *> columns;
            for (const Sweep &delta : deltas) columns.push_back(&delta.columns);
            std::vector<MaterialColumns> before = MaterialColumns::laid_before(columns);
            for (size_t r = 0; r < runs; ++r) {
                MaterialColumns previous = nozzle.boxes.empty() ? MaterialColumns(bounds, params.pitch) : before[r];
                copies.push_back({ std::move(before[r]), std::move(previous) });
            }
        }
        deltas.clear();
        size_t laid = 0;
        for (uint32_t n : run_laid) laid += n;
        beads.reserve(laid);
        for (size_t r = 0; r < runs; ++r) {
            const uint32_t offset = uint32_t(beads.size());
            for (size_t k = starts[r]; k < starts[r + 1]; ++k) {
                checked[k].beads += offset;
                checked[k].run_start = k > 0 && checked[k - 1].run == checked[k].run ? checked[k - 1].run_start : checked[k].beads;
                const int pieces = bead_pieces(k);
                for (int piece = 0; piece < pieces; ++piece)
                    beads.deposit_upright(checked[k].move, checked[k].last, checked[k].run, piece, pieces);
            }
        }
        beads.index();
        hits.resize(copies.size());
        tbb::parallel_for(tbb::blocked_range<size_t>(0, copies.size(), 1), [&](const tbb::blocked_range<size_t> &range) {
            for (size_t r = range.begin(); r < range.end(); ++r) {
                Sweep own = std::move(copies[r]);
                for (size_t k = starts[r]; k < starts[r + 1]; ++k) {
                    if (!checked[k].extruding && k != starts[r]) own.flush();
                    step(own, beads, k, &hits[r]);
                }
            }
        }, tbb::simple_partitioner());
    }

    size_t duct_hits = 0;
    for (const Hits &run : hits)
        for (const ClearanceHit &hit : run.hits)
            duct_hits += hit.duct && !(result.moves[hit.move_id].extrusion_role == erCustom && (hit.move_id < first_print || hit.move_id > last_print));
    const bool duct_grazes = duct_hits > 0 && duct_hits <= params.head.duct_graze_limit;
    report.duct_moves      = duct_hits;
    for (Hits &run : hits) {
        report.min_clearance = std::min(report.min_clearance, run.min_clearance);
        report.max_contact = std::max(report.max_contact, run.max_contact);
        report.tolerated_moves += run.tolerated;
        report.cone_graze_moves += run.cone_grazes;
        report.land_strict_moves += run.land_strict;
        for (ClearanceHit &hit : run.hits) {
            const size_t i = hit.move_id;
            if (result.moves[i].extrusion_role == erCustom && (i < first_print || i > last_print)) {
                ++report.machine_hit_moves;
                continue;
            }
            if (duct_grazes && hit.duct && hit.penetration <= params.head.contact_tolerance + DuctGrazeDepth) {
                ++report.duct_graze_moves;
                report.per_move[i] = 0.f;
                continue;
            }
            ++report.hit_moves;
            ++(hit.cls == ClearanceHitClass::Land ? report.hit_land_moves :
               hit.cls == ClearanceHitClass::Cone ? report.hit_cone_moves : report.hit_body_moves);
            ++(result.moves[i].type == EMoveType::Extrude ? report.hit_extrusion_moves : report.hit_travel_moves);
            report.worst.push_back(std::move(hit));
            std::sort(report.worst.begin(), report.worst.end(), [](const auto &x, const auto &y) { return x.penetration > y.penetration; });
            if (report.worst.size() > 256) report.worst.resize(256);
        }
    }
    if (unswept > 0)
        report.omissions.emplace_back("Planar moves with no material above their tip within the head's reach are not swept.");
    if (unknown_pose)
        report.omissions.emplace_back("Rotary homing poses are undefined; the first explicit XYZ endpoint is checked without inventing its incoming sweep.");
    return report;
}
namespace {
template<class T> uint32_t bits32(const T &value)
{
    static_assert(sizeof(T) == 4);
    uint32_t out;
    std::memcpy(&out, &value, 4);
    return out;
}
template<class T> bool same_bits(const T &a, const T &b) { return std::memcmp(&a, &b, sizeof(T)) == 0; }
bool same_params(const ClearanceParams &a, const ClearanceParams &b)
{
    return a.head == b.head && same_bits(a.head.contact_tolerance, b.head.contact_tolerance) && a.head.duct_graze_limit == b.head.duct_graze_limit &&
           same_bits(a.pitch, b.pitch) && same_bits(a.sweep, b.sweep) && same_bits(a.bead_eps, b.bead_eps) && a.contact_bar == b.contact_bar &&
           same_bits(a.cone_tolerance, b.cone_tolerance);
}
}

void ClearanceMemo::fingerprint(const GCodeProcessorResult &result, std::vector<MoveKey> &moves, std::vector<std::array<uint64_t, 5>> &joints)
{
    moves.clear();
    moves.reserve(result.moves.size());
    for (const auto &move : result.moves)
        moves.push_back({ bits32(move.position.x()), bits32(move.position.y()), bits32(move.position.z()), bits32(move.width),
                          bits32(move.height), move.gcode_id, move.layer_id, move.state,
                          uint32_t(uint8_t(move.type)) | uint32_t(uint8_t(move.extrusion_role)) << 8 | uint32_t(move.timing_only) << 16 |
                              uint32_t(move.clearance_pose_known) << 17 | uint32_t(move.clearance_from_unknown) << 18 });
    joints.clear();
    joints.reserve(result.joints.size());
    for (const JointPose &pose : result.joints) {
        static_assert(sizeof(JointPose) == 5 * sizeof(uint64_t));
        std::array<uint64_t, 5> &words = joints.emplace_back();
        std::memcpy(words.data(), &pose, sizeof(pose));
    }
}

ClearanceReport ClearanceMemo::verify(const GCodeProcessorResult &result, const ClearanceParams &params, const ToolKinematics &kinematics,
                                      const std::function<void()> &throw_if_canceled)
{
    static const bool diagnostics = research_switch("NP_VERIFY_STRUCK") != nullptr || research_switch("NP_EXPLAIN_MOVE") != nullptr ||
                                    research_switch("NP_NATIVE_ROAD_IDS") != nullptr;
    if (kinematics.rotary_count() != 0 || diagnostics)
        return verify_clearance(result, params, kinematics, throw_if_canceled);
    fingerprint(result, m_scratch_moves, m_scratch_joints);
    const auto *states = reinterpret_cast<const unsigned char *>(result.move_states.data());
    m_scratch_states.assign(states, states + result.move_states.size() * sizeof(result.move_states.front()));
    const std::type_index kind = typeid(kinematics);
    if (m_scratch_states != m_states || m_scratch_joints != m_joints || m_scratch_moves != m_moves) {
        m_checked.clear();
        m_moves.swap(m_scratch_moves);
        m_joints.swap(m_scratch_joints);
        m_states.swap(m_scratch_states);
    }
    for (const Checked &done : m_checked)
        if (done.kinematics == kind && same_params(params, done.params))
            return done.report;
    ClearanceReport report = verify_clearance(result, params, kinematics, throw_if_canceled);
    if (m_checked.size() == 2)
        m_checked.erase(m_checked.begin());
    m_checked.push_back({ params, kind, report });
    return report;
}

void mark_clearance_override(const Print &print, GCodeProcessorResult &result)
{
    result.clearance_report.clearance_override = Nonplanar::clearance_override_active(print.config());
}

NonplanarMode print_clearance_mode(const Print &print)
{
    if (Nonplanar::wave_enabled(print))
        return NonplanarMode::Off;
    const auto any = [&print](auto pred) {
        return std::any_of(print.objects().begin(), print.objects().end(), [&pred](const PrintObject *o) { return pred(o->config().nonplanar_mode.value); });
    };
    if (any([](NonplanarMode m) { return curved_tops_mode(m); }))
        return NonplanarMode::NonplanarTop;
    for (const NonplanarMode m : { NonplanarMode::SmoothMorph, NonplanarMode::ConformalLayers, NonplanarMode::Slant, NonplanarMode::OneShot,
                                   NonplanarMode::Auto })
        if (any([m](NonplanarMode o) { return o == m; }))
            return m;
    for (const PrintObject *object : print.objects())
        if (object->config().nonplanar_mode.value != NonplanarMode::Off)
            return object->config().nonplanar_mode.value;
    return NonplanarMode::Off;
}

ClearanceParams clearance_params(const PrintConfig &config, NonplanarMode mode, bool contact_bar)
{
    ClearanceParams params;
    params.head           = Nonplanar::resolve_head_envelope(config);
    params.contact_bar    = contact_bar;
    params.cone_tolerance = curved_cone_tolerance(mode);
    return params;
}

void check_export_clearance(Print &print, GCodeProcessorResult &result)
{
    const auto mode = Nonplanar::effective_collision_check(print);
    const bool contoured_auto = std::any_of(print.objects().begin(), print.objects().end(),
        [](const PrintObject *object) { return object->auto_z_contouring(); });
    if ((!result.nonplanar && !contoured_auto) || mode == NonplanarCollisionCheck::Off) return;
    const ClearanceParams params = clearance_params(print.config(), print_clearance_mode(print), false);
    auto kinematics = make_tool_kinematics(print.config());
    result.clearance_report = verify_clearance(result, params, *kinematics, [&print] { if (print.canceled()) throw CanceledException(); });
    result.clearance = result.clearance_report.per_move;
    mark_clearance_override(print, result);
    if (result.clearance_report.hit_moves == 0) return;
    const auto &hit = result.clearance_report.worst.front();
    const std::string message = Slic3r::format(_u8L("Moves that would hit printed material: %1% (worst %2$.3f mm, %3%, layer %4%, G-code line %5%)."),
                                               result.clearance_report.hit_moves, hit.penetration, Nonplanar::head_box_label(hit.component),
                                               hit.layer + 1, hit.gcode_line);
    print.active_step_add_warning(PrintStateBase::WarningLevel::CRITICAL, WarningCode{ "clearance_hits", {}, nlohmann::json{ { "moves", result.clearance_report.hit_moves } }.dump() }, message);
    if (mode == NonplanarCollisionCheck::Block)
        throw RuntimeError(message + " " + _u8L("Export blocked by the head clearance check. Review the path or set the check to Warn to export it."));
}
}
