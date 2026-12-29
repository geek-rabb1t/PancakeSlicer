#include "LayerSources.hpp"

#include "DeformSlice.hpp"
#include "GrainField.hpp"
#include "HeadEnvelope.hpp"
#include "HeightField.hpp"
#include "LayerField.hpp"
#include "LayerFieldOpt.hpp"
#include "Multiplanar.hpp"
#include "PatchTools.hpp"
#include "SurfaceClip.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/SLA/IndexedMesh.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/libslic3r.h"

#include <Eigen/Core>
#include <Eigen/IterativeLinearSolvers>
#include <Eigen/SparseCore>
#include <boost/log/trivial.hpp>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <algorithm>
#include <atomic>
#include <iomanip>
#include <sstream>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <queue>
#include <string>
#include <utility>
#include <vector>
#include <map>
#include <numeric>

namespace Slic3r::Nonplanar {

namespace {

constexpr double Inf = std::numeric_limits<double>::infinity();
constexpr double ConeAngle = 15.;
constexpr double TargetWeight = 1000.;
constexpr double CappedOff = 0.05;

double sample_clamped(const HeightField &f, const Vec2d &xy)
{
    const Vec2d  o  = (xy - f.origin()) / f.pitch();
    const double fx = std::clamp(o.x(), 0., double(f.nx() - 1)), fy = std::clamp(o.y(), 0., double(f.ny() - 1));
    const int    ix = std::min(int(fx), std::max(0, f.nx() - 2)), iy = std::min(int(fy), std::max(0, f.ny() - 2));
    const int    jx = std::min(ix + 1, f.nx() - 1), jy = std::min(iy + 1, f.ny() - 1);
    const double tx = fx - ix, ty = fy - iy;
    return (1. - ty) * ((1. - tx) * f.at(ix, iy) + tx * f.at(jx, iy)) + ty * ((1. - tx) * f.at(ix, jy) + tx * f.at(jx, jy));
}

}

SourceParams source_params(const PrintObject &object)
{
    const PrintConfig &pc = object.print()->config();
    SourceParams       P;
    P.h         = object.config().layer_height.value;
    P.first     = pc.initial_layer_print_height.value;
    P.nozzle    = pc.nozzle_diameter.values.empty() ? 0.4 : pc.nozzle_diameter.values.front();
    P.z0        = P.first + 2. * P.h;
    P.cap       = std::tan(Geometry::deg2rad(std::clamp(object.config().nonplanar_curved_max_angle.value, 0.5, 89.)));
    P.min_ratio = 0.5;
    P.max_ratio = std::min(1.5, 0.8 * P.nozzle / P.h);
    P.morph_layers = object.config().nonplanar_morph_layers.value;
    return P;
}

namespace {

HeightField top_of(const indexed_triangle_set &mesh, double margin)
{
    BoundingBoxf3 bb;
    for (const stl_vertex &v : mesh.vertices)
        bb.merge(v.cast<double>());
    const double extent = std::max(bb.size().x(), bb.size().y());
    const double pitch  = std::clamp(extent / 250., 0.5, 1.);
    HeightField  T(BoundingBoxf(bb.min.head<2>() - Vec2d(margin, margin), bb.max.head<2>() + Vec2d(margin, margin)), pitch);
    sla::IndexedMesh imesh(mesh);
    tbb::parallel_for(tbb::blocked_range<int>(0, T.ny()), [&](const tbb::blocked_range<int> &range) {
        for (int iy = range.begin(); iy < range.end(); ++iy)
            for (int ix = 0; ix < T.nx(); ++ix)
                T.at(ix, iy) = float(vertical_ray_hit(imesh, T.node(ix, iy), bb.max.z() + 1., -1.));
    });
    return T;
}

std::pair<double, double> range_over(const HeightField &S, const std::vector<char> &foot)
{
    double lo = Inf, hi = -Inf;
    for (size_t n = 0; n < foot.size(); ++n)
        if (foot[n])
            lo = std::min(lo, double(S.data()[n])), hi = std::max(hi, double(S.data()[n]));
    return lo <= hi ? std::make_pair(lo, hi) : std::make_pair(0., 0.);
}

HeightField solve_surface(const HeightField &T, const std::vector<int> &comp, int ncomp, const std::vector<double> *fixed,
                          std::vector<double> &zc)
{
    const int    nx = T.nx(), ny = T.ny();
    const size_t N  = size_t(nx) * ny;
    const int    nz = fixed != nullptr ? 0 : ncomp;
    using Triplet   = Eigen::Triplet<double>;
    std::vector<Triplet> tr;
    tr.reserve(N * 7 + size_t(ncomp));
    Eigen::VectorXd b = Eigen::VectorXd::Zero(Eigen::Index(N) + nz);
    auto edge = [&](size_t p, size_t q) {
        tr.emplace_back(Eigen::Index(p), Eigen::Index(p), 1.);
        tr.emplace_back(Eigen::Index(q), Eigen::Index(q), 1.);
        tr.emplace_back(Eigen::Index(p), Eigen::Index(q), -1.);
        tr.emplace_back(Eigen::Index(q), Eigen::Index(p), -1.);
    };
    for (int iy = 0; iy < ny; ++iy)
        for (int ix = 0; ix < nx; ++ix) {
            const size_t p = size_t(iy) * nx + ix;
            if (ix + 1 < nx)
                edge(p, p + 1);
            if (iy + 1 < ny)
                edge(p, p + nx);
            tr.emplace_back(Eigen::Index(p), Eigen::Index(p), 1e-6);
            const int c = comp[p];
            if (c < 0)
                continue;
            const double t = T.data()[p];
            tr.emplace_back(Eigen::Index(p), Eigen::Index(p), TargetWeight);
            if (fixed != nullptr) {
                b[Eigen::Index(p)] += TargetWeight * (t + (*fixed)[size_t(c)]);
            } else {
                const Eigen::Index z = Eigen::Index(N) + c;
                tr.emplace_back(z, z, TargetWeight);
                tr.emplace_back(Eigen::Index(p), z, -TargetWeight);
                tr.emplace_back(z, Eigen::Index(p), -TargetWeight);
                b[Eigen::Index(p)] += TargetWeight * t;
                b[z] -= TargetWeight * t;
            }
        }
    for (int c = 0; c < nz; ++c)
        tr.emplace_back(Eigen::Index(N) + c, Eigen::Index(N) + c, 1e-6);
    Eigen::SparseMatrix<double> A(Eigen::Index(N) + nz, Eigen::Index(N) + nz);
    A.setFromTriplets(tr.begin(), tr.end());
    double mean = 0.;
    size_t cnt  = 0;
    for (float v : T.data())
        if (!std::isnan(v))
            mean += v, ++cnt;
    mean = cnt > 0 ? mean / double(cnt) : 0.;
    Eigen::VectorXd x0(A.rows());
    for (size_t p = 0; p < N; ++p)
        x0[Eigen::Index(p)] = std::isnan(T.data()[p]) ? mean : T.data()[p];
    for (int c = 0; c < nz; ++c)
        x0[Eigen::Index(N) + c] = 0.;
    Eigen::ConjugateGradient<Eigen::SparseMatrix<double>, Eigen::Lower | Eigen::Upper> cg;
    cg.setMaxIterations(5000);
    cg.setTolerance(1e-9);
    cg.compute(A);
    const Eigen::VectorXd x = cg.solveWithGuess(b, x0);
    HeightField S = T;
    for (size_t p = 0; p < N; ++p)
        S.data()[p] = float(x[Eigen::Index(p)]);
    if (fixed != nullptr)
        zc = *fixed;
    else {
        zc.assign(size_t(ncomp), 0.);
        for (int c = 0; c < ncomp; ++c)
            zc[size_t(c)] = x[Eigen::Index(N) + c];
    }
    return S;
}

int label_components(const HeightField &T, const std::vector<char> &target, double cap, std::vector<int> &comp)
{
    const int nx = T.nx(), ny = T.ny();
    comp.assign(target.size(), -1);
    int                 ncomp = 0;
    std::vector<size_t> stack;
    const double        step = 2. * cap * T.pitch();
    for (size_t s = 0; s < target.size(); ++s) {
        if (!target[s] || comp[s] >= 0)
            continue;
        comp[s] = ncomp;
        stack.assign(1, s);
        while (!stack.empty()) {
            const size_t p = stack.back();
            stack.pop_back();
            const int ix = int(p % size_t(nx)), iy = int(p / size_t(nx));
            for (const auto &[dx, dy] : { std::pair(1, 0), std::pair(-1, 0), std::pair(0, 1), std::pair(0, -1) }) {
                const int jx = ix + dx, jy = iy + dy;
                if (jx < 0 || jy < 0 || jx >= nx || jy >= ny)
                    continue;
                const size_t q = size_t(jy) * nx + jx;
                if (target[q] && comp[q] < 0 && std::abs(T.data()[q] - T.data()[p]) <= step) {
                    comp[q] = ncomp;
                    stack.push_back(q);
                }
            }
        }
        ++ncomp;
    }
    return ncomp;
}

std::pair<double, double> ramp_of(double lo, double hi, bool balanced, const SourceParams &P)
{
    if (!balanced)
        return { -hi, std::max((hi - lo) / P.ka(), P.h) };
    const double ramp = std::max((hi - lo) / (P.ka() + P.kb()), P.h);
    return { -lo - P.ka() * ramp, ramp };
}

std::unique_ptr<OffsetLayerField> offset_field(HeightField S, const std::vector<char> &foot, double shift, double top_z,
                                               const SourceParams &P, std::string *why)
{
    const auto [lo0, hi0] = range_over(S, foot);
    const double lo = lo0 + shift, hi = hi0 + shift;
    for (float &v : S.data())
        v = float(std::clamp(double(v) + shift, lo, hi));
    const double ramp = std::max({ -lo / P.ka(), hi / P.kb(), P.h });
    if (P.z0 + ramp + P.h > top_z) {
        if (why != nullptr)
            *why = "the top's relief (" + std::to_string(hi - lo).substr(0, 4) + " mm) needs a " + std::to_string(ramp).substr(0, 4) +
                   " mm base ramp, more than the part's height allows";
        return nullptr;
    }
    return std::make_unique<OffsetLayerField>(std::move(S), P.z0, ramp);
}

std::vector<std::pair<double, double>> band_steps(const HeadEnvelope &head, const SourceParams &P)
{
    const double inflation = 0.6 * P.nozzle + 0.25 + 0.3;
    std::vector<std::pair<double, double>> steps;
    double prev_band = -1.;
    for (double deg = 0.25; deg <= Geometry::rad2deg(std::atan(P.cap)) + 1e-9; deg += 0.25) {
        const double slope = std::tan(Geometry::deg2rad(deg));
        const double band  = deform_band_height(head, slope, inflation);
        if (band != prev_band)
            steps.emplace_back(slope, band), prev_band = band;
        else
            steps.back().first = slope;
    }
    for (size_t i = 0; i + 1 < steps.size(); ++i)
        steps[i].first *= 0.85;
    if (steps.empty() || steps.back().first < P.cap)
        steps.emplace_back(P.cap, steps.empty() ? head_band_height(head) : steps.back().second);
    return steps;
}

struct QuickCurveSurface
{
    HeightField       S;
    double            shift = 0.;
    std::vector<char> target;
    double            followed = 0.;
    int               components = 0;
};

QuickCurveSurface quickcurve_surface(const HeightField &T, const std::vector<char> &foot, const SourceParams &P, double cap, bool balanced)
{
    const HeightField Tcap = slope_cap_minorant(T, std::atan(cap));
    const size_t      N    = T.data().size();
    auto targets = [&](double z_f) {
        std::vector<char> t(N, 0);
        for (int iy = 1; iy + 1 < T.ny(); ++iy)
            for (int ix = 1; ix + 1 < T.nx(); ++ix) {
                const size_t n = size_t(iy) * T.nx() + ix;
                const float  s = T.data()[n], c = Tcap.data()[n];
                if (!foot[n] || std::isnan(c) || s < z_f || s - c > CappedOff)
                    continue;
                const Vec2d g = T.gradient(T.node(ix, iy));
                t[n] = g.allFinite() && g.norm() <= cap;
            }
        return t;
    };
    QuickCurveSurface   out;
    std::vector<int>    comp;
    std::vector<double> zc;
    double              z_f = P.z0 + P.h;
    for (int round = 0; round < 6; ++round) {
        std::vector<char> next = targets(z_f);
        if (round > 0 && next == out.target)
            break;
        out.target     = std::move(next);
        out.components = label_components(T, out.target, cap, comp);
        if (out.components == 0)
            return out;
        out.S               = slope_cap_minorant(solve_surface(T, comp, out.components, nullptr, zc), std::atan(cap));
        const auto [lo, hi] = range_over(out.S, foot);
        z_f                 = P.z0 + ramp_of(lo, hi, balanced, P).second + P.h;
    }
    const auto [lo, hi] = range_over(out.S, foot);
    out.shift           = ramp_of(lo, hi, balanced, P).first;
    for (double &z : zc)
        z = -(P.first + P.h * std::round((-z - out.shift - P.first) / P.h)) - out.shift;
    out.S = slope_cap_minorant(solve_surface(T, comp, out.components, &zc, zc), std::atan(cap));
    const double tan_min = std::tan(Geometry::deg2rad(1.));
    for (size_t n = 0; n < N; ++n)
        if (out.target[n] && T.gradient(T.node(int(n % size_t(T.nx())), int(n / size_t(T.nx())))).norm() >= tan_min) {
            const double level = T.data()[n] - (out.S.data()[n] + out.shift);
            if (std::abs(level - (P.first + P.h * std::round((level - P.first) / P.h))) <= CappedOff)
                out.followed += T.pitch() * T.pitch();
        }
    return out;
}

std::unique_ptr<LayerField> build_quickcurve(const PrintObject &object, const indexed_triangle_set &mesh, const SourceParams &P,
                                             std::string *why)
{
    const HeightField T = top_of(mesh, 3.);
    const size_t      N = T.data().size();
    std::vector<char> foot(N, 0);
    double            top_z = 0., top_area = 0.;
    for (size_t n = 0; n < N; ++n)
        if (const float t = T.data()[n]; !std::isnan(t) && t > P.z0) {
            foot[n] = 1;
            top_z   = std::max(top_z, double(t));
            top_area += T.pitch() * T.pitch();
        }
    const HeadEnvelope                           head  = resolve_head_envelope(object.print()->config());
    const std::vector<std::pair<double, double>> steps = band_steps(head, P);
    struct Candidate { double cap, band; bool balanced; };
    std::vector<Candidate>         candidates;
    std::vector<QuickCurveSurface> surfaces;
    double                         best = 0.;
    for (size_t i = 0; i < steps.size(); ++i)
        for (const bool balanced : { false, true }) {
            const double cap = i + 1 == steps.size() || !balanced ? steps[i].first : steps[i].first / P.max_ratio;
            candidates.push_back({ cap, steps[i].second, balanced });
            surfaces.push_back(quickcurve_surface(T, foot, P, cap, balanced));
            best = std::max(best, surfaces.back().followed);
        }
    size_t pick = surfaces.size();
    for (size_t i = 0; i < surfaces.size(); ++i)
        if (surfaces[i].components > 0 && best > 0. && surfaces[i].followed >= 0.85 * best &&
            (pick == surfaces.size() || candidates[i].band > candidates[pick].band ||
             (candidates[i].band == candidates[pick].band && surfaces[i].followed > surfaces[pick].followed)))
            pick = i;
    if (pick == surfaces.size()) {
        if (why != nullptr)
            *why = "no top within the head's slope cap stands above the base ramp";
        return nullptr;
    }
    auto field = offset_field(std::move(surfaces[pick].S), foot, surfaces[pick].shift, top_z, P, why);
    if (field)
        BOOST_LOG_TRIVIAL(info) << "QuickCurve " << object.model_object()->name << ": cap " << Geometry::rad2deg(std::atan(candidates[pick].cap))
                                << " deg for " << candidates[pick].band << " mm bands, " << (candidates[pick].balanced ? "balanced" : "thin")
                                << " ramp, " << surfaces[pick].components << " top components, ramp "
                                << field->ramp() << " mm from z " << P.z0 << ", top followed " << surfaces[pick].followed << " of " << top_area
                                << " mm2 (best " << best << ")";
    return field;
}

std::unique_ptr<LayerField> build_conical(const indexed_triangle_set &mesh, const SourceParams &P, const std::string &name,
                                          std::string *why)
{
    HeightField       T = top_of(mesh, 3.);
    const size_t      N = T.data().size();
    std::vector<char> foot(N, 0);
    Vec2d             centre = Vec2d::Zero();
    double            area = 0., top_z = 0.;
    for (int iy = 0; iy < T.ny(); ++iy)
        for (int ix = 0; ix < T.nx(); ++ix) {
            const size_t n = size_t(iy) * T.nx() + ix;
            if (const float t = T.data()[n]; !std::isnan(t)) {
                centre += T.node(ix, iy);
                area += 1.;
                if (t > P.z0)
                    foot[n] = 1, top_z = std::max(top_z, double(t));
            }
        }
    if (area == 0.) {
        if (why != nullptr)
            *why = "the part has no footprint";
        return nullptr;
    }
    centre /= area;
    const double slope = std::min(std::tan(Geometry::deg2rad(ConeAngle)), P.cap);
    HeightField  S     = T;
    for (int iy = 0; iy < T.ny(); ++iy)
        for (int ix = 0; ix < T.nx(); ++ix)
            S.at(ix, iy) = float(-slope * (T.node(ix, iy) - centre).norm());
    const double shift = -range_over(S, foot).second;
    auto         field = offset_field(std::move(S), foot, shift, top_z, P, why);
    if (field)
        BOOST_LOG_TRIVIAL(info) << "Conical " << name << ": cone " << Geometry::rad2deg(std::atan(slope)) << " deg about (" << centre.x()
                                << ", " << centre.y() << "), ramp " << field->ramp() << " mm";
    return field;
}

class SolvedLayerField final : public LayerField
{
public:
    SolvedLayerField(StackLayerField f, double identity) : m_f(std::move(f)), m_identity(identity) {}
    double phi(const Vec3d &p) const override { return m_f.phi(p); }
    double z_at(const Vec2d &xy, double level) const override { return m_f.z_at(xy, level); }
    Vec3d  gradient(const Vec3d &p) const override { return m_f.gradient(p); }
    double identity_below() const override { return m_identity; }

private:
    StackLayerField m_f;
    double          m_identity;
};

std::unique_ptr<LayerField> build_optimized(const PrintObject &object, const indexed_triangle_set &mesh, const SourceParams &P,
                                            std::string *why)
{
    const HeadEnvelope head = resolve_head_envelope(object.print()->config());
    LayerFieldParams   lp;
    lp.layer_height      = P.h;
    lp.min_layer_height  = P.min_ratio * P.h;
    lp.max_layer_height  = P.max_ratio * P.h;
    lp.flat_base_height  = P.z0;
    lp.max_slope         = std::atan(P.cap);
    lp.head              = &head;
    lp.force_field       = object.requested_nonplanar_mode() != NonplanarMode::Auto;
    lp.throw_if_canceled = [&object]() { throw_if_canceled(object); };
    LayerFieldReport report;
    StackLayerField  f = solve_layer_field(mesh, lp, &report);
    BOOST_LOG_TRIVIAL(info) << "Optimized layer field " << object.model_object()->name << ": " << report.solve_seconds << " s, conformal top "
                            << report.planar.conformal_top << " -> " << report.field.conformal_top << ", overhang " << report.planar.overhang_area
                            << " -> " << report.field.overhang_area << " mm2";
    double dev = 0.;
    for (int k = 0; k < f.levels(); ++k)
        for (size_t n = 0; n < size_t(f.nx()) * f.ny(); ++n)
            dev = std::max(dev, std::abs(double(f.data()[size_t(k) * f.nx() * f.ny() + n]) - k * f.level_spacing()));
    if (f.empty() || dev < 0.01) {
        if (why != nullptr)
            *why = "the layer field solver keeps planar layers on this part: no top it can follow or overhang it can lean";
        return nullptr;
    }
    const double identity = P.first + P.h * std::floor((f.identity_below() - P.first) / P.h + 1e-6);
    return std::make_unique<SolvedLayerField>(std::move(f), std::max(identity, P.z0));
}

}

namespace {

constexpr double MorphMargin = 4.;
constexpr double SupportRoom = 0.05;

struct MorphPatch
{
    HeightField top, bottom, weight;
    std::vector<float> away;
    double level = 0., begin = 0., end = 0., depth = 0.;
    bool flat = false;
    bool blocked = false;
    bool followed = false;
};

struct FollowedTop
{
    double             level = 0., pitch = 1.;
    Vec2d              origin { Vec2d::Zero() };
    int                nx = 0, ny = 0;
    std::vector<float> top, away;

    explicit FollowedTop(const MorphPatch &patch) : level(patch.level), pitch(patch.top.pitch())
    {
        const HeightField &T = patch.top;
        int x0 = T.nx(), y0 = T.ny(), x1 = -1, y1 = -1;
        for (int y = 0; y < T.ny(); ++y)
            for (int x = 0; x < T.nx(); ++x)
                if (patch.away[size_t(y) * T.nx() + x] <= 3. * pitch) {
                    x0 = std::min(x0, x), x1 = std::max(x1, x);
                    y0 = std::min(y0, y), y1 = std::max(y1, y);
                }
        if (x1 < x0)
            return;
        origin = T.node(x0, y0);
        nx     = x1 - x0 + 1;
        ny     = y1 - y0 + 1;
        top.reserve(size_t(nx) * ny);
        away.reserve(size_t(nx) * ny);
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) {
                top.push_back(T.at(x, y));
                away.push_back(patch.away[size_t(y) * T.nx() + x]);
            }
    }

    std::optional<double> height(const Vec2d &p) const
    {
        const Vec2d u = (p - origin) / pitch;
        if (nx < 2 || ny < 2 || u.x() < 0. || u.y() < 0. || u.x() > nx - 1 || u.y() > ny - 1 ||
            away[size_t(std::lround(u.y())) * nx + size_t(std::lround(u.x()))] > 1.5 * pitch)
            return std::nullopt;
        const int    x = std::min(int(u.x()), nx - 2), y = std::min(int(u.y()), ny - 2);
        const double s = u.x() - x, t = u.y() - y;
        const size_t n = size_t(y) * nx + x;
        return (1. - t) * ((1. - s) * top[n] + s * top[n + 1]) + t * ((1. - s) * top[n + nx] + s * top[n + nx + 1]);
    }
};

class SmoothMorphField final : public LayerField
{
public:
    SmoothMorphField(StackLayerField field, double base, double offset, double slope, bool whole_levels)
        : m_field(std::move(field)), m_base(base), m_offset(offset), m_slope(slope), m_whole_levels(whole_levels) {}
    double phi(const Vec3d &p) const override
    {
        return p.z() <= m_base ? p.z() : m_field.phi(p - Vec3d(0., 0., m_offset)) + m_offset;
    }
    double z_at(const Vec2d &xy, double level) const override
    {
        return level <= m_base ? level : m_field.z_at(xy, level - m_offset) + m_offset;
    }
    Vec3d gradient(const Vec3d &p) const override
    {
        return p.z() <= m_base ? Vec3d::UnitZ() : m_field.gradient(p - Vec3d(0., 0., m_offset));
    }
    double identity_below() const override { return m_base; }
    double max_slope_near(const Vec2d &, double level) const override { return level <= m_base ? 0. : m_slope; }
    bool   whole_levels() const override { return m_whole_levels; }
    bool   level_per_layer() const override { return m_level_per_layer; }
    void   print_level_per_layer() { m_level_per_layer = true; }
    void   keep_tops(const std::vector<MorphPatch> &tops, double height)
    {
        m_height = height;
        for (const MorphPatch &top : tops)
            if (top.followed)
                m_tops.emplace_back(top);
    }
    std::optional<double> top_level(const Vec3d &p, double facing) const override
    {
        if (p.z() <= m_base || facing < 1. / std::sqrt(1. + m_slope * m_slope) - 1e-4)
            return std::nullopt;
        const double          level = this->phi(p);
        std::optional<double> out;
        double                nearest = 2. * m_height;
        for (const FollowedTop &top : m_tops) {
            if (std::abs(top.level - level) >= nearest)
                continue;
            const std::optional<double> surface = top.height(p.head<2>());
            if (!surface || std::abs(*surface - p.z()) > 0.5 * m_height)
                continue;
            nearest = std::abs(top.level - level);
            out     = top.level;
        }
        return out;
    }
private:
    StackLayerField m_field;
    double m_base, m_offset, m_slope;
    bool   m_whole_levels;
    bool   m_level_per_layer = false;
    std::vector<FollowedTop> m_tops;
    double m_height = 0.;
};

std::vector<float> distance_to(const std::vector<char> &from, int nx, int ny, double pitch)
{
    const int          n_max = std::max(nx, ny);
    const double       far_dist = 4. * double(n_max) * n_max;
    std::vector<double> d2(from.size()), f(static_cast<size_t>(n_max)), edge(static_cast<size_t>(n_max) + 1);
    std::vector<int>    site(static_cast<size_t>(n_max));
    for (size_t n = 0; n < from.size(); ++n)
        d2[n] = from[n] ? 0. : far_dist;
    auto pass = [&](size_t first, size_t stride, int count) {
        for (int i = 0; i < count; ++i)
            f[size_t(i)] = d2[first + size_t(i) * stride];
        auto cross = [&](int q, int p) { return ((f[size_t(q)] + double(q) * q) - (f[size_t(p)] + double(p) * p)) / (2. * (q - p)); };
        int k   = 0;
        site[0] = 0;
        edge[0] = -Inf;
        edge[1] = Inf;
        for (int q = 1; q < count; ++q) {
            double s = cross(q, site[size_t(k)]);
            while (s <= edge[size_t(k)]) {
                --k;
                s = cross(q, site[size_t(k)]);
            }
            ++k;
            site[size_t(k)]     = q;
            edge[size_t(k)]     = s;
            edge[size_t(k) + 1] = Inf;
        }
        k = 0;
        for (int i = 0; i < count; ++i) {
            while (edge[size_t(k) + 1] < i)
                ++k;
            const double d                  = i - site[size_t(k)];
            d2[first + size_t(i) * stride] = d * d + f[size_t(site[size_t(k)])];
        }
    };
    for (int x = 0; x < nx; ++x)
        pass(size_t(x), size_t(nx), ny);
    for (int y = 0; y < ny; ++y)
        pass(size_t(y) * nx, 1, nx);
    std::vector<float> out(from.size());
    for (size_t n = 0; n < out.size(); ++n)
        out[n] = float(std::sqrt(d2[n]) * pitch);
    return out;
}

void extend_surface(HeightField &surface, std::vector<int> &targets, const std::vector<char> &taken, double margin, double cap)
{
    const int          nx = surface.nx(), ny = surface.ny();
    const double       pitch = surface.pitch(), blend = 3.;
    std::vector<char>  known(targets.size(), 0);
    for (size_t n = 0; n < known.size(); ++n)
        known[n] = targets[n] >= 0;
    const std::vector<float> away = distance_to(known, nx, ny, pitch);
    const HeightField        from = surface;
    tbb::parallel_for(tbb::blocked_range<int>(0, ny), [&](const tbb::blocked_range<int> &range) {
        for (int y = range.begin(); y < range.end(); ++y)
            for (int x = 0; x < nx; ++x) {
                const size_t n = size_t(y) * nx + x;
                if (known[n] || taken[n] || away[n] > margin)
                    continue;
                const double    reach = away[n] + blend;
                const int       r     = int(std::ceil(reach / pitch));
                Eigen::Matrix3d A     = Eigen::Matrix3d::Zero();
                Eigen::Vector3d b     = Eigen::Vector3d::Zero();
                for (int j = std::max(0, y - r); j <= std::min(ny - 1, y + r); ++j)
                    for (int i = std::max(0, x - r); i <= std::min(nx - 1, x + r); ++i) {
                        const size_t m = size_t(j) * nx + i;
                        if (!known[m])
                            continue;
                        const double u = (i - x) * pitch, v = (j - y) * pitch, d = std::hypot(u, v);
                        if (d >= reach)
                            continue;
                        const double          w = (1. - d / reach) * (1. - d / reach);
                        const Eigen::Vector3d q(1., u, v);
                        A += w * q * q.transpose();
                        b += w * double(from.data()[m]) * q;
                    }
                if (A(0, 0) <= 0.)
                    continue;
                const Eigen::Vector3d mean = A.col(0) / A(0, 0);
                const double          z    = b[0] / A(0, 0);
                Eigen::Matrix2d       C    = A.block<2, 2>(1, 1) / A(0, 0) - mean.tail<2>() * mean.tail<2>().transpose();
                const Eigen::Vector2d c    = b.tail<2>() / A(0, 0) - z * mean.tail<2>();
                C.diagonal().array() += 0.01 * blend * pitch;
                Eigen::Vector2d g = C.inverse() * c;
                if (const double s = g.norm(); s > cap)
                    g *= cap / s;
                surface.data()[n] = float(z - g.dot(mean.tail<2>()));
                targets[n]        = 0;
            }
    });
}

}

HeadEnvelope morph_body(const HeadEnvelope &head, double inflation, bool mirror)
{
    HeadEnvelope out = head;
    out.boxes.clear();
    for (HeadBox box : head.boxes)
        if (!box.nozzle && !box.infinite_x && !box.infinite_y) {
            if (mirror) {
                const Vec3d lo = box.min;
                box.min.head<2>() = -box.max.head<2>();
                box.max.head<2>() = -lo.head<2>();
            }
            out.boxes.push_back(box);
        }
    out.lateral_margin += inflation;
    return out;
}

double banded_slope_cap(const HeadEnvelope &head, double inflation, double cap)
{
    for (const HeadBox &box : head.boxes) {
        if (box.infinite_x || box.infinite_y) continue;
        const double grow = box.nozzle ? 0. : head.lateral_margin;
        const double radius = std::hypot(std::max(std::abs(box.min.x()), std::abs(box.max.x())) + grow,
                                         std::max(std::abs(box.min.y()), std::abs(box.max.y())) + grow);
        double floor = box.min.z();
        if (box.nozzle && radius <= head.tip_allowance.radius) {
            floor = std::max(floor, head.tip_allowance.height);
            if (floor >= box.max.z()) continue;
        }
        cap = std::min(cap, std::max(0., floor + head.contact_tolerance - (box.nozzle ? 0. : head.margin)) / (radius + inflation));
    }
    return cap;
}

namespace {

std::vector<MorphPatch> morph_patches(const indexed_triangle_set &mesh, const HeightField &grid,
                                     const SourceParams &P, double cap, const HeadEnvelope &body)
{
    const auto neighbors = its_face_neighbors(mesh);
    std::vector<Vec3d> normals(mesh.indices.size(), Vec3d::Zero());
    std::vector<int> ids(mesh.indices.size(), -1);
    for (size_t i = 0; i < normals.size(); ++i) {
        const auto &f = mesh.indices[i];
        normals[i] = (mesh.vertices[f[1]] - mesh.vertices[f[0]]).cast<double>().cross(
                       (mesh.vertices[f[2]] - mesh.vertices[f[0]]).cast<double>());
        if (normals[i].norm() > 0.) normals[i].normalize();
    }
    std::vector<MorphPatch> patches;
    for (size_t i = 0; i < ids.size(); ++i) {
        if (ids[i] >= 0 || normals[i].z() <= 0.05) continue;
        const int id = int(patches.size());
        MorphPatch patch;
        patch.top = patch.bottom = grid;
        patch.weight = grid;
        std::fill(patch.top.data().begin(), patch.top.data().end(), HeightField::NoData);
        std::fill(patch.bottom.data().begin(), patch.bottom.data().end(), float(P.z0));
        std::fill(patch.weight.data().begin(), patch.weight.data().end(), 0.f);
        patches.push_back(std::move(patch));
        std::vector<int> queue{ int(i) };
        ids[i] = id;
        for (size_t n = 0; n < queue.size(); ++n)
            for (int j : neighbors[size_t(queue[n])])
                if (j >= 0 && ids[size_t(j)] < 0 && normals[size_t(j)].z() > 0.05 &&
                    normals[size_t(j)].dot(normals[size_t(queue[n])]) > std::cos(Geometry::deg2rad(30.))) {
                    ids[size_t(j)] = id;
                    queue.push_back(j);
                }
    }
    struct Sample { int patch; float top, bottom; };
    std::vector<std::vector<Sample>> columns(grid.data().size());
    double highest = 0.;
    for (const auto &v : mesh.vertices) highest = std::max(highest, double(v.z()));
    sla::IndexedMesh rays(mesh);
    tbb::parallel_for(tbb::blocked_range<int>(0, grid.ny()), [&](const tbb::blocked_range<int> &range) {
        for (int y = range.begin(); y < range.end(); ++y)
            for (int x = 0; x < grid.nx(); ++x) {
                const Vec2d xy = grid.node(x, y) + Vec2d(1e-5, 0.618e-5);
                const auto hits = rays.query_ray_hits(Vec3d(xy.x(), xy.y(), highest + 1.), -Vec3d::UnitZ());
                auto &col = columns[size_t(y) * grid.nx() + x];
                for (size_t k = 0; k < hits.size(); ++k) {
                    const auto &hit = hits[k];
                    if (hit.face() < 0 || ids[size_t(hit.face())] < 0) continue;
                    if (normals[size_t(hit.face())].z() < 1. / std::sqrt(1. + cap * cap)) continue;
                    const double top = hit.position().z();
                    if (top <= P.z0) continue;
                    double bottom = 0.;
                    for (size_t j = k + 1; j < hits.size(); ++j)
                        if (hits[j].position().z() < top - 1e-4 && hits[j].normal().z() < -0.05) {
                            bottom = hits[j].position().z();
                            break;
                        }
                    col.push_back({ ids[size_t(hit.face())], float(top), float(bottom) });
                }
            }
    });
    {
        const int    nx = grid.nx(), ny = grid.ny();
        const double step = grid.pitch() * cap + 0.05;
        std::vector<size_t> first(columns.size() + 1, 0);
        for (size_t n = 0; n < columns.size(); ++n)
            first[n + 1] = first[n] + columns[n].size();
        std::vector<size_t> parent(first.back());
        std::iota(parent.begin(), parent.end(), size_t(0));
        auto root = [&parent](size_t a) {
            while (parent[a] != a)
                a = parent[a] = parent[parent[a]];
            return a;
        };
        for (int y = 0; y < ny; ++y)
            for (int x = 0; x < nx; ++x) {
                const size_t n = size_t(y) * nx + x;
                for (const auto &[dx, dy] : { std::pair(1, 0), std::pair(0, 1) }) {
                    if (x + dx >= nx || y + dy >= ny)
                        continue;
                    const size_t m = size_t(y + dy) * nx + size_t(x + dx);
                    for (size_t a = 0; a < columns[n].size(); ++a)
                        for (size_t b = 0; b < columns[m].size(); ++b)
                            if (columns[n][a].patch == columns[m][b].patch && std::abs(columns[n][a].top - columns[m][b].top) <= step)
                                parent[root(first[n] + a)] = root(first[m] + b);
                }
            }
        std::map<size_t, size_t> patch_of;
        std::vector<MorphPatch> split;
        for (size_t n = 0; n < columns.size(); ++n)
            for (size_t a = 0; a < columns[n].size(); ++a) {
                const Sample &s = columns[n][a];
                const auto [it, added] = patch_of.try_emplace(root(first[n] + a), split.size());
                if (added) {
                    MorphPatch patch;
                    patch.top = patch.bottom = patch.weight = grid;
                    std::fill(patch.top.data().begin(), patch.top.data().end(), HeightField::NoData);
                    std::fill(patch.bottom.data().begin(), patch.bottom.data().end(), float(P.z0));
                    std::fill(patch.weight.data().begin(), patch.weight.data().end(), 0.f);
                    split.push_back(std::move(patch));
                }
                MorphPatch &p = split[it->second];
                if (p.weight.data()[n] > 0.f && p.top.data()[n] >= s.top)
                    continue;
                p.top.data()[n] = s.top;
                p.bottom.data()[n] = s.bottom;
                p.weight.data()[n] = 1.f;
            }
        patches = std::move(split);
    }
    for (auto &p : patches) {
        std::queue<size_t> queue;
        std::vector<int> distance(grid.data().size(), -1);
        std::vector<char> foot(grid.data().size(), 0);
        for (size_t n = 0; n < foot.size(); ++n)
            foot[n] = p.weight.data()[n] > 0.f;
        p.away = distance_to(foot, grid.nx(), grid.ny(), grid.pitch());
        const HeightField measured = p.top;
        std::vector<float> heights;
        for (size_t n = 0; n < measured.data().size(); ++n)
            if (p.weight.data()[n] > 0.f) heights.push_back(measured.data()[n]);
        std::sort(heights.begin(), heights.end());
        auto clear_above = [&](float c) {
            HeightField above = measured;
            for (float &v : above.data())
                if (!(v >= c)) v = HeightField::NoData;
            const HeightField reach = min_safe_tip_height(above, body, above);
            for (size_t n = 0; n < above.data().size(); ++n)
                if (!std::isnan(above.data()[n]) && reach.data()[n] > above.data()[n] + 0.01) return false;
            return true;
        };
        size_t lo = 0, hi = heights.empty() ? 0 : heights.size() - 1;
        while (lo < hi) {
            const size_t mid = (lo + hi) / 2;
            if (clear_above(heights[mid])) hi = mid; else lo = mid + 1;
        }
        const float c = heights.empty() ? 0.f : heights[lo];
        HeightField cone = measured;
        for (float &v : cone.data())
            v = v >= c ? -v : float(Inf);
        cone = slope_cap_minorant(cone, std::atan(cap));
        std::vector<int> targets(distance.size(), -1);
        double low = Inf, high = -Inf, floor = Inf;
        for (size_t n = 0; n < distance.size(); ++n)
            if (p.weight.data()[n] > 0.f) {
                queue.push(n); distance[n] = 0;
                floor = std::min(floor, double(p.bottom.data()[n]));
                if (-cone.data()[n] > measured.data()[n] + 0.01) continue;
                if (measured.data()[n] < c) {
                    p.blocked = true;
                    continue;
                }
                targets[n] = 0;
                low = std::min(low, double(p.top.data()[n]));
                high = std::max(high, double(p.top.data()[n]));
            }
        if (queue.empty()) continue;
        p.flat = high - low < 0.002;
        HeightField core = measured;
        for (size_t n = 0; n < targets.size(); ++n)
            if (targets[n] < 0) core.data()[n] = HeightField::NoData;
        if (p.flat) {
            std::fill(p.top.data().begin(), p.top.data().end(), float(high));
        } else {
            const std::vector<double> fixed{ 0. };
            std::vector<double> offsets;
            HeightField extended = core;
            std::vector<int> held = targets;
            extend_surface(extended, held, foot, MorphMargin, cap);
            p.top = solve_surface(extended, held, 1, &fixed, offsets);
            const HeightField lift = min_safe_tip_height(core, body, grid);
            for (size_t n = 0; n < targets.size(); ++n)
                p.top.data()[n] = targets[n] >= 0                                    ? core.data()[n] :
                                  std::max(p.weight.data()[n] > 0.f && measured.data()[n] < c ? c : p.top.data()[n],
                                           lift.data()[n]);
        }
        while (!queue.empty()) {
            const size_t n = queue.front(); queue.pop();
            const int x = int(n % size_t(grid.nx())), y = int(n / size_t(grid.nx()));
            for (const auto &d : { std::pair(1, 0), std::pair(-1, 0), std::pair(0, 1), std::pair(0, -1) }) {
                const int xx = x + d.first, yy = y + d.second;
                if (xx < 0 || yy < 0 || xx >= grid.nx() || yy >= grid.ny()) continue;
                const size_t j = size_t(yy) * grid.nx() + xx;
                if (distance[j] >= 0) continue;
                distance[j] = distance[n] + 1;
                p.bottom.data()[j] = p.bottom.data()[n];
                queue.push(j);
            }
        }
        p.top = slope_cap_minorant(head_lipschitz_minorant(p.top, body, 16), std::atan(cap));
        double deficit = 0.;
        for (size_t n = 0; n < targets.size(); ++n)
            if (targets[n] >= 0) deficit = std::max(deficit, double(core.data()[n] - p.top.data()[n]));
        p.followed = !p.blocked && deficit < 0.5 * P.h;
        for (size_t n = 0; n < targets.size(); ++n)
            p.followed = p.followed && (!foot[n] || targets[n] >= 0);
        BOOST_LOG_TRIVIAL(debug) << "Smooth morph patch: top " << high << ", followed down to " << c << ", targets lowered at most "
                                 << deficit << " mm";
        double highest_fit = -Inf;
        for (size_t n = 0; n < foot.size(); ++n)
            if (foot[n]) highest_fit = std::max(highest_fit, double(p.top.data()[n]));
        p.level = P.first + P.h * std::ceil((highest_fit - P.first - 1e-5) / P.h);
        p.level = std::max(p.level, P.z0 + P.h);
        const double relief = p.level - *std::min_element(p.top.data().begin(), p.top.data().end());
        p.depth = std::max(P.morph_layers * P.h, relief / 0.65);
        p.begin = std::max(P.z0, floor);
        p.end = p.level;
        for (size_t n = 0; n < distance.size(); ++n)
            if (distance[n] == 0)
                p.end = std::max(p.end, p.level + double(measured.data()[n] - p.top.data()[n]));
        p.depth = std::max(p.depth, 2. * relief);
        const double fade = std::max(1.5, 3. * relief / cap);
        for (size_t n = 0; n < distance.size(); ++n) {
            const double base = std::max(p.begin, std::min(double(p.bottom.data()[n]), p.level - P.h));
            p.bottom.data()[n] = float(base);
            p.top.data()[n] = float(std::max(double(p.top.data()[n]), base + 0.25 * (p.level - base)));
            const double t = std::clamp((p.away[n] - MorphMargin) / fade, 0., 1.);
            p.weight.data()[n] = float(1. - t * t * (3. - 2. * t));
        }
    }
    patches.erase(std::remove_if(patches.begin(), patches.end(), [](const MorphPatch &p) { return p.level <= 0.; }), patches.end());
    return patches;
}

HeightField top_of_grid(const indexed_triangle_set &mesh, const HeightField &grid)
{
    double highest = 0.;
    for (const stl_vertex &v : mesh.vertices)
        highest = std::max(highest, double(v.z()));
    HeightField      T = grid;
    sla::IndexedMesh imesh(mesh);
    tbb::parallel_for(tbb::blocked_range<int>(0, T.ny()), [&](const tbb::blocked_range<int> &range) {
        for (int iy = range.begin(); iy < range.end(); ++iy)
            for (int ix = 0; ix < T.nx(); ++ix)
                T.at(ix, iy) = float(vertical_ray_hit(imesh, T.node(ix, iy), highest + 1., -1.));
    });
    return T;
}

HeightField support_tops(const PrintObject &object, const indexed_triangle_set &mesh, const HeightField &grid, const SourceParams &P)
{
    const PrintObjectConfig &cfg       = object.config();
    const bool               automatic = is_auto(cfg.support_type.value);
    double highest = 0.;
    for (const stl_vertex &v : mesh.vertices)
        highest = std::max(highest, double(v.z()));
    const double     steep = std::cos(Geometry::deg2rad(std::max(60., double(cfg.support_threshold_angle.value))));
    HeightField      tops  = grid;
    sla::IndexedMesh rays(mesh);
    tbb::parallel_for(tbb::blocked_range<int>(0, grid.ny()), [&](const tbb::blocked_range<int> &range) {
        for (int y = range.begin(); y < range.end(); ++y)
            for (int x = 0; x < grid.nx(); ++x) {
                const size_t n  = size_t(y) * grid.nx() + x;
                tops.data()[n]  = HeightField::NoData;
                if (!automatic)
                    continue;
                const Vec2d xy = grid.node(x, y) + Vec2d(1e-5, 0.618e-5);
                for (const auto &hit : rays.query_ray_hits(Vec3d(xy.x(), xy.y(), highest + 1.), -Vec3d::UnitZ()))
                    if (hit.normal().normalized().z() < -steep && hit.position().z() > P.z0) {
                        tops.data()[n] = float(hit.position().z());
                        break;
                    }
            }
    });
    std::vector<Polygons> enforcers = object.slice_support_enforcers();
    object.project_and_append_custom_facets(false, EnforcerBlockerType::ENFORCER, enforcers);
    const auto layers = object.layers();
    for (size_t i = 1; i < layers.size(); ++i) {
        const bool whole = int(i) < cfg.enforce_support_layers.value;
        if (!whole && (i >= enforcers.size() || enforcers[i].empty()))
            continue;
        const double z = layers[i]->print_z - layers[i]->height;
        if (z <= P.z0)
            continue;
        const ExPolygons forced = diff_ex(whole ? layers[i]->lslices : intersection_ex(layers[i]->lslices, enforcers[i]),
                                          offset_ex(layers[i - 1]->lslices, float(scale_(0.02))));
        if (forced.empty())
            continue;
        const Mask in = rasterize(offset_ex(forced, float(scale_(0.75 * grid.pitch()))), grid);
        for (size_t n = 0; n < in.size(); ++n)
            if (in[n] && !(tops.data()[n] >= z))
                tops.data()[n] = float(z);
    }
    const int   r   = int(std::ceil((1.5 + std::max(0., cfg.support_expansion.value)) / grid.pitch()));
    HeightField out = tops;
    for (int y = 0; y < grid.ny(); ++y)
        for (int x = 0; x < grid.nx(); ++x)
            for (int j = std::max(0, y - r); j <= std::min(grid.ny() - 1, y + r); ++j)
                for (int i = std::max(0, x - r); i <= std::min(grid.nx() - 1, x + r); ++i)
                    if (const float z = tops.at(i, j); !std::isnan(z) && !(out.at(x, y) >= z))
                        out.at(x, y) = z;
    return out;
}

struct SupportLevels
{
    HeightField tops, part;
    int         count = 0;
};

using LevelHeight = GrainParams::LevelHeight;

std::optional<SupportLevels> support_levels(const PrintObject &object, const indexed_triangle_set &mesh, const HeightField &grid,
                                            const SourceParams &P)
{
    if (!object.has_support() || is_tree(object.config().support_type.value) || object.has_raft())
        return std::nullopt;
    SupportLevels support{ support_tops(object, mesh, grid, P), top_of_grid(mesh, grid) };
    double        highest = -Inf;
    for (const float z : support.tops.data())
        if (!std::isnan(z))
            highest = std::max(highest, double(z));
    support.count = highest > P.z0 ? int(std::ceil((highest - P.z0) / P.h)) : 0;
    return support;
}

bool levels_clear_support(const SupportLevels &support, const HeightField &grid, const SourceParams &P, const HeadEnvelope &head,
                          const LevelHeight &height, const LevelHeight &slack, bool tip_allowance = true, int every = 1)
{
    std::atomic<bool> clear{ true };
    tbb::parallel_for(tbb::blocked_range<int>(0, support.count / every + 1), [&](const tbb::blocked_range<int> &range) {
        for (int i = range.begin(); i < range.end() && clear; ++i) {
            const int k = i * every;
            if (k == 0) continue;
            const double level    = P.z0 + k * P.h;
            HeightField  material = support.tops;
            for (float &z : material.data())
                z = z >= level - P.h ? float(level) : HeightField::NoData;
            const HeightField safe = min_safe_tip_height(material, head, grid, tip_allowance);
            for (int y = 0; y < grid.ny() && clear; ++y)
                for (int x = 0; x < grid.nx(); ++x) {
                    const size_t n = size_t(y) * grid.nx() + x;
                    const double z = height(n, level);
                    if (z <= support.part.at(x, y) + P.h && safe.at(x, y) > z + slack(n, level)) {
                        clear = false;
                        break;
                    }
                }
        }
    });
    return clear;
}

std::unique_ptr<SmoothMorphField> morph_field(const PrintObject &object, const indexed_triangle_set &mesh, const HeightField &grid,
                                              const SourceParams &P, const HeadEnvelope &head, double inflation, double cap, bool banded,
                                              const SupportLevels *support, std::string *grain_note)
{
    const double pitch = grid.pitch();
    HeadEnvelope body = morph_body(head, inflation, false), body_mirror = morph_body(head, inflation, true);
    auto patches = morph_patches(mesh, grid, P, cap, body);
    const bool whole_levels = std::none_of(patches.begin(), patches.end(), [](const MorphPatch &p) { return p.blocked; });
    if (!whole_levels) {
        body.boxes.clear();
        body_mirror.boxes.clear();
        patches = morph_patches(mesh, grid, P, cap, body);
    }
    const double offset = P.first - P.h;
    double highest = 0.;
    for (const auto &v : mesh.vertices) highest = std::max(highest, double(v.z()));
    for (const auto &p : patches) highest = std::max(highest, p.end + p.depth);
    const int nk = int(std::ceil((highest - offset) / P.h)) + 2;
    StackLayerField field;
    field.reset(grid.origin(), pitch, grid.nx(), grid.ny(), P.h, nk, P.z0 - offset);
    const size_t N = grid.data().size();
    std::vector<std::vector<float>> levels(static_cast<size_t>(nk));
    tbb::parallel_for(tbb::blocked_range<int>(0, nk), [&](const tbb::blocked_range<int> &range) {
        for (int k = range.begin(); k < range.end(); ++k) {
            const double level = offset + k * P.h;
            if (level <= P.z0) continue;
            HeightField slice = grid, pins = grid;
            std::vector<double> sum(N, 0.), weights(N, 0.), reach(N, 0.);
            std::vector<float> nearest(N, float(Inf));
            double below_top = 1.;
            for (const auto &p : patches)
                if (level > p.begin && level <= p.end + 1e-5)
                    below_top = std::min(below_top, std::clamp((p.level - level) / (10. * P.h), 0., 1.));
            const double soft = 0.25 + below_top * MorphMargin / pitch;
            std::fill(pins.data().begin(), pins.data().end(), float(Inf));
            for (const auto &p : patches) {
                if (level <= p.begin || level > p.end + p.depth) continue;
                const double fade = std::clamp(1. - (level - p.end) / p.depth, 0., 1.);
                const double present = level > p.end + 1e-5 ? 1e-4 : 1.;
                for (size_t n = 0; n < N; ++n) {
                    if (p.weight.data()[n] <= 0.f) continue;
                    reach[n] = std::max(reach[n], double(p.weight.data()[n]));
                    const double away = p.away[n] / pitch + soft;
                    const double w = present / (away * away);
                    const double base = p.bottom.data()[n];
                    const double t = std::clamp((level - base) / (p.level - base), 0., 1.) * fade;
                    const double delta = p.top.data()[n] - p.level;
                    sum[n] += w * t * delta; weights[n] += w;
                    if (p.away[n] <= 1.001 * pitch && p.away[n] <= nearest[n] &&
                        ((p.flat && level >= p.level - 4. * P.h && level <= p.level + 1e-5) || std::abs(level - p.level) < 1e-5)) {
                        pins.data()[n] = float(-(p.flat ? level + delta : p.top.data()[n]));
                        nearest[n] = p.away[n];
                    }
                }
            }
            for (size_t n = 0; n < N; ++n)
                slice.data()[n] = float(weights[n] > 0. ? level + reach[n] * sum[n] / weights[n] : level);
            slice = slope_cap_minorant(head_lipschitz_minorant(slice, body, 8), std::atan(cap));
            pins = slope_cap_minorant(head_lipschitz_minorant(pins, body_mirror, 8), std::atan(cap));
            auto &z = levels[size_t(k)];
            z.resize(N);
            for (size_t n = 0; n < N; ++n)
                z[n] = std::max(slice.data()[n], -pins.data()[n]);
        }
    });
    for (int k = 0; k < nk; ++k) {
        const double level = offset + k * P.h;
        if (level <= P.z0) continue;
        for (size_t n = 0; n < N; ++n) {
            double z = levels[size_t(k)][n];
            if (k > 0) {
                const double prev = offset + field.data()[size_t(k - 1) * N + n];
                z = std::clamp(z, prev + 0.25 * P.h, prev + P.max_ratio * P.h);
            }
            field.data()[size_t(k) * N + n] = float(z - offset);
        }
    }
    BOOST_LOG_TRIVIAL(info) << "Smooth morph " << object.model_object()->name << ": " << patches.size()
                            << " local top patches, " << nk << " field levels, head " << head.id
                            << ", shell slope cap " << Geometry::rad2deg(std::atan(cap)) << " deg";
    if (const PrintObjectConfig &cfg = object.config(); cfg.nonplanar_grain.value != NonplanarGrain::Off) {
        GrainParams grain;
        grain.kind      = cfg.nonplanar_grain.value;
        grain.size      = cfg.nonplanar_grain_scale.value;
        grain.strength  = 0.01 * cfg.nonplanar_grain_strength.value;
        grain.seed      = cfg.nonplanar_grain_seed.value;
        grain.base      = P.z0;
        grain.offset    = offset;
        grain.max_ratio = P.max_ratio;
        grain.slope_cap = cap;
        grain.inflation = inflation;
        grain.head      = whole_levels && !banded ? &head : nullptr;
        if (support != nullptr && grain.head != nullptr)
            grain.clears_support = [&](const LevelHeight &bent, const LevelHeight &plain) {
                return levels_clear_support(*support, grid, P, head, bent,
                                            [&](size_t n, double level) { return bent(n, level) < plain(n, level) - 1e-4 ? -SupportRoom : Inf; },
                                            false, std::max(1, int(std::lround(0.4 / P.h))));
            };
        const GrainReport bent = bend_to_grain(field, mesh, grain);
        BOOST_LOG_TRIVIAL(info) << "Layer grain " << object.model_object()->name << ": " << cfg.nonplanar_grain.serialize() << ", " << bent.knots
                                << " knots, size " << bent.size << " mm, applied " << bent.applied << ", shift " << bent.max_shift
                                << " mm, slope " << Geometry::rad2deg(std::atan(bent.max_slope)) << " deg, layer ratio " << bent.min_ratio
                                << ".." << bent.max_ratio;
        if (grain_note != nullptr && grain.strength > 0.) {
            if (grain.kind == NonplanarGrain::Wood && bent.knots == 0)
                *grain_note = "No wall tall enough for a wood knot—grain skipped";
            else if (bent.applied < 0.75)
                *grain_note = "Lowered grain to " + std::to_string(int(std::lround(100. * bent.applied * grain.strength))) +
                              "% for clearance";
        }
    }
    auto out = std::make_unique<SmoothMorphField>(std::move(field), P.z0, offset, cap, whole_levels);
    out->keep_tops(patches, P.h);
    return out;
}

}

std::unique_ptr<LayerField> build_smooth_morph(const PrintObject &object, std::string *limit)
{
    const SourceParams P = source_params(object);
    const indexed_triangle_set mesh = slicing_frame_mesh(object);
    BoundingBoxf3 bbox;
    for (const auto &v : mesh.vertices) bbox.merge(v.cast<double>());
    const double pitch = std::clamp(std::max(bbox.size().x(), bbox.size().y()) / 250., 0.5, 1.);
    const HeightField grid(BoundingBoxf(bbox.min.head<2>() - Vec2d(3., 3.), bbox.max.head<2>() + Vec2d(3., 3.)), pitch, 0.f);
    const HeadEnvelope head = resolve_head_envelope(object.print()->config());
    const double inflation = 0.6 * P.nozzle + 0.25 + 0.3 + 0.5 * pitch;
    double cap = P.cap;
    const bool shared_plate = object.print()->objects().size() > 1 || object.instances().size() > 1;
    cap = banded_slope_cap(head, inflation, cap);
    const std::optional<SupportLevels> support = shared_plate ? std::nullopt : support_levels(object, mesh, grid, P);
    if (!shared_plate && (!object.has_support() || support)) {
        auto field = morph_field(object, mesh, grid, P, head, inflation, P.cap, false, support ? &*support : nullptr, limit);
        if (!object.has_support())
            return field;
        const LevelHeight height = [&](size_t n, double level) { return field->z_at(grid.node(int(n % grid.nx()), int(n / grid.nx())), level); };
        const bool   grained = object.config().nonplanar_grain.value != NonplanarGrain::Off;
        const double slack   = grained ? 0. : 0.5 * P.h;
        if (field->whole_levels() && levels_clear_support(*support, grid, P, head, height, [slack](size_t, double) { return slack; }, !grained)) {
            field->print_level_per_layer();
            return field;
        }
        if (!grained && cap >= P.cap - 1e-9)
            return field;
    }
    if (limit != nullptr)
        limit->clear();
    if (limit != nullptr && cap < P.cap - 1e-9) {
        std::ostringstream why;
        why << std::fixed << std::setprecision(1) << "Smooth morph capped tops at " << Geometry::rad2deg(std::atan(cap))
            << " deg (Max curved top angle: " << object.config().nonplanar_curved_max_angle.value << " deg) to clear "
            << (object.has_support() ? "support" : "other objects or copies") << " between bands";
        *limit = why.str();
    }
    std::string grain_note;
    auto        field = morph_field(object, mesh, grid, P, head, inflation, cap, true, nullptr, &grain_note);
    if (limit != nullptr && !grain_note.empty())
        *limit += limit->empty() ? grain_note : ". " + grain_note;
    return field;
}

OffsetLayerField::OffsetLayerField(HeightField S, double z0, double ramp) : m_S(std::move(S)), m_z0(z0), m_ramp(ramp) {}

double OffsetLayerField::s(const Vec2d &xy) const { return sample_clamped(m_S, xy); }

double OffsetLayerField::phi(const Vec3d &p) const
{
    if (p.z() <= m_z0)
        return p.z();
    return p.z() - this->s(p.head<2>()) * std::min(1., (p.z() - m_z0) / m_ramp);
}

double OffsetLayerField::z_at(const Vec2d &xy, double level) const
{
    if (level <= m_z0)
        return level;
    const double s = this->s(xy);
    if (level >= m_z0 + m_ramp - s)
        return level + s;
    return (level - s * m_z0 / m_ramp) / (1. - s / m_ramp);
}

Vec3d OffsetLayerField::gradient(const Vec3d &p) const
{
    if (p.z() <= m_z0)
        return Vec3d::UnitZ();
    const Vec2d  xy = p.head<2>();
    const double e  = 0.5 * m_S.pitch();
    const Vec2d  g((this->s(xy + Vec2d(e, 0.)) - this->s(xy - Vec2d(e, 0.))) / (2. * e),
                   (this->s(xy + Vec2d(0., e)) - this->s(xy - Vec2d(0., e))) / (2. * e));
    if (p.z() >= m_z0 + m_ramp)
        return Vec3d(-g.x(), -g.y(), 1.);
    const double t = (p.z() - m_z0) / m_ramp;
    return Vec3d(-g.x() * t, -g.y() * t, 1. - this->s(xy) / m_ramp);
}

double OffsetLayerField::max_slope_near(const Vec2d &xy, double level) const
{
    if (level <= m_z0)
        return 0.;
    const int  cx = int(std::floor((xy.x() - m_S.origin().x()) / m_S.pitch()));
    const int  cy = int(std::floor((xy.y() - m_S.origin().y()) / m_S.pitch()));
    const auto at = [this](int ix, int iy) { return double(m_S.at(std::clamp(ix, 0, m_S.nx() - 1), std::clamp(iy, 0, m_S.ny() - 1))); };
    double g = 0., s_max = -Inf;
    for (int iy = cy - 1; iy <= cy + 1; ++iy)
        for (int ix = cx - 1; ix <= cx + 1; ++ix) {
            const double x0 = at(ix + 1, iy) - at(ix, iy), x1 = at(ix + 1, iy + 1) - at(ix, iy + 1);
            const double y0 = at(ix, iy + 1) - at(ix, iy), y1 = at(ix + 1, iy + 1) - at(ix + 1, iy);
            for (const double gx : { x0, x1 })
                for (const double gy : { y0, y1 })
                    g = std::max(g, std::hypot(gx, gy));
            s_max = std::max({ s_max, at(ix, iy), at(ix + 1, iy), at(ix, iy + 1), at(ix + 1, iy + 1) });
        }
    return g / m_S.pitch() / std::max(1e-3, 1. - std::max(0., s_max) / m_ramp);
}

std::unique_ptr<LayerField> build_layer_source(const PrintObject &object, std::string *why)
{
    const SourceParams          P    = source_params(object);
    const std::string          &name = object.model_object()->name;
    const indexed_triangle_set  mesh = slicing_frame_mesh(object);
    switch (object.config().nonplanar_deform.value) {
    case NonplanarDeform::QuickCurve: return build_quickcurve(object, mesh, P, why);
    case NonplanarDeform::Conical: return build_conical(mesh, P, name, why);
    case NonplanarDeform::Optimized: return build_optimized(object, mesh, P, why);
    default: return nullptr;
    }
}

}
