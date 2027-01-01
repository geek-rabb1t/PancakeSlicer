#include "ConformalLayers.hpp"
#include "RingOrder.hpp"
#include "libslic3r/Nonplanar/Research.hpp"
#include "CurvedTopsSurface.hpp"

#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/LocalesUtils.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "Multiplanar.hpp"
#include "ConformalShells.hpp"
#include "libslic3r/GCode/ClearanceRepair.hpp"

#include <boost/log/trivial.hpp>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <limits>
#include <array>
#include <list>
#include <map>
#include <mutex>
#include <numeric>
#include <set>
#include <iterator>
#include <unordered_map>
#include <sstream>
#include <tuple>

namespace Slic3r::Nonplanar {

static double smoothstep(double t) { return t * t * (3. - 2. * t); }

static double ramp_rise(double t, double a)
{
    if (a <= 1e-6)
        return t;
    const double p = 1. / (1. - a);
    if (t < a)
        return p * t * t / (2. * a);
    if (t > 1. - a)
        return 1. - p * sqr(1. - t) / (2. * a);
    return p * (t - 0.5 * a);
}

double ConformalLayerField::column_phi(const Column &col, double z) const
{
    if (col.omega <= 0. || z <= col.zb)
        return z;
    const double zt = col.tf;
    if (z < zt) {
        const double W = std::max(zt - col.zb, 1e-9);
        return z + col.omega * (col.L - col.d - zt) * ramp_rise((z - col.zb) / W, col.ease);
    }
    const double f = col.L - col.d + col.d * (z - zt) / std::max(col.T - zt, 1e-9);
    return col.omega * f + (1. - col.omega) * z;
}

double ConformalLayerField::column_z(const Column &col, double level) const
{
    if (col.omega <= 0. || level <= col.zb)
        return level;
    const double zt   = col.tf;
    const double W    = std::max(zt - col.zb, 1e-9);
    const double mw   = col.omega * (col.L - col.d - zt);
    const double phit = zt + mw;
    if (level <= phit) {
        const double r = level - col.zb, a = col.ease;
        double       t;
        if (a <= 1e-6)
            t = r / (W + mw);
        else {
            const double p = 1. / (1. - a), A = mw * p / (2. * a);
            const auto   solve = [&](double rr) { return 2. * rr / (W + std::sqrt(std::max(W * W + 4. * A * rr, 0.))); };
            if (r <= a * W + 0.5 * mw * p * a)
                t = solve(r);
            else if (r <= (1. - a) * W + mw * (1. - 0.5 * p * a))
                t = (r + 0.5 * mw * p * a) / (W + mw * p);
            else
                t = 1. - solve(W + mw - r);
        }
        return col.zb + std::clamp(t, 0., 1.) * W;
    }
    return zt + (level - phit) / (col.omega * col.d / std::max(col.T - zt, 1e-9) + (1. - col.omega));
}

ConformalLayerField::Column ConformalLayerField::column(const Vec2d &xy) const
{
    const double fx = std::clamp((xy.x() - m_origin.x()) / m_pitch, 0., double(m_nx - 1) - 1e-9);
    const double fy = std::clamp((xy.y() - m_origin.y()) / m_pitch, 0., double(m_ny - 1) - 1e-9);
    const size_t i = size_t(fx), j = size_t(fy);
    const size_t idx0 = i * m_ny + j;
    const Column &a = m_cols[idx0], &b = m_cols[idx0 + m_ny], &c = m_cols[idx0 + 1], &d = m_cols[idx0 + m_ny + 1];
    if (a.omega == 0. && b.omega == 0. && c.omega == 0. && d.omega == 0.) {
        Column out;
        out.omega = 0.;
        return out;
    }
    const double tx = fx - double(i), ty = fy - double(j);
    const double one_tx = 1. - tx, one_ty = 1. - ty;
    const double wa = one_tx * one_ty, wb = tx * one_ty, wc = one_tx * ty, wd = tx * ty;
    Column out;
    out.T     = wa * a.T + wb * b.T + wc * c.T + wd * d.T;
    out.c     = wa * a.c + wb * b.c + wc * c.c + wd * d.c;
    out.L     = wa * a.L + wb * b.L + wc * c.L + wd * d.L;
    out.zb    = wa * a.zb + wb * b.zb + wc * c.zb + wd * d.zb;
    out.d     = wa * a.d + wb * b.d + wc * c.d + wd * d.d;
    out.tf    = wa * a.tf + wb * b.tf + wc * c.tf + wd * d.tf;
    out.omega = wa * a.omega + wb * b.omega + wc * c.omega + wd * d.omega;
    out.ease  = wa * a.ease + wb * b.ease + wc * c.ease + wd * d.ease;
    return out;
}

std::vector<double> ConformalLayerField::levels(double first, double top) const
{
    std::vector<double> out;
    const double band_from = std::max(first, m_level_anchor);
    for (size_t k = 0; first + double(k) * m_body_height < band_from - EPSILON; ++k)
        out.push_back(first + double(k) * m_body_height);
    const size_t n = size_t(std::max(1., std::ceil((top - band_from) / m_band_height - 1e-6) + 1.));
    for (size_t k = 0; k < n; ++k)
        out.push_back(band_from + double(k) * m_band_height);
    return out;
}

double ConformalLayerField::lowest_ramp_floor() const
{
    double lo = std::numeric_limits<double>::infinity();
    for (const Column &col : m_cols)
        if (col.omega > 0.)
            lo = std::min(lo, col.zb);
    return lo;
}

double ConformalLayerField::phi(const Vec3d &p) const
{
    const double fx = std::clamp((p.x() - m_origin.x()) / m_pitch, 0., double(m_nx - 1) - 1e-9);
    const double fy = std::clamp((p.y() - m_origin.y()) / m_pitch, 0., double(m_ny - 1) - 1e-9);
    const size_t i = size_t(fx), j = size_t(fy);
    const size_t idx0 = i * m_ny + j;
    const Column &a = m_cols[idx0], &b = m_cols[idx0 + m_ny], &c = m_cols[idx0 + 1], &d = m_cols[idx0 + m_ny + 1];
    if ((a.omega == 0. && b.omega == 0. && c.omega == 0. && d.omega == 0.) ||
        (p.z() <= a.zb && p.z() <= b.zb && p.z() <= c.zb && p.z() <= d.zb))
        return p.z();
    const double tx = fx - double(i), ty = fy - double(j);
    const double one_tx = 1. - tx, one_ty = 1. - ty;
    const double wa = one_tx * one_ty, wb = tx * one_ty, wc = one_tx * ty, wd = tx * ty;
    Column out;
    out.omega = wa * a.omega + wb * b.omega + wc * c.omega + wd * d.omega;
    if (out.omega <= 0.)
        return p.z();
    out.zb = wa * a.zb + wb * b.zb + wc * c.zb + wd * d.zb;
    if (p.z() <= out.zb)
        return p.z();
    out.T    = wa * a.T + wb * b.T + wc * c.T + wd * d.T;
    out.L    = wa * a.L + wb * b.L + wc * c.L + wd * d.L;
    out.d    = wa * a.d + wb * b.d + wc * c.d + wd * d.d;
    out.tf   = wa * a.tf + wb * b.tf + wc * c.tf + wd * d.tf;
    out.ease = wa * a.ease + wb * b.ease + wc * c.ease + wd * d.ease;
    return this->column_phi(out, p.z());
}

double ConformalLayerField::z_at(const Vec2d &xy, double level) const
{
    const double fx = std::clamp((xy.x() - m_origin.x()) / m_pitch, 0., double(m_nx - 1) - 1e-9);
    const double fy = std::clamp((xy.y() - m_origin.y()) / m_pitch, 0., double(m_ny - 1) - 1e-9);
    const size_t i = size_t(fx), j = size_t(fy);
    const size_t idx0 = i * m_ny + j;
    const Column &a = m_cols[idx0], &b = m_cols[idx0 + m_ny], &c = m_cols[idx0 + 1], &d = m_cols[idx0 + m_ny + 1];
    if ((a.omega == 0. && b.omega == 0. && c.omega == 0. && d.omega == 0.) ||
        (level <= a.zb && level <= b.zb && level <= c.zb && level <= d.zb))
        return level;
    const double tx = fx - double(i), ty = fy - double(j);
    const double one_tx = 1. - tx, one_ty = 1. - ty;
    const double wa = one_tx * one_ty, wb = tx * one_ty, wc = one_tx * ty, wd = tx * ty;
    Column out;
    out.omega = wa * a.omega + wb * b.omega + wc * c.omega + wd * d.omega;
    if (out.omega <= 0.)
        return level;
    out.zb = wa * a.zb + wb * b.zb + wc * c.zb + wd * d.zb;
    if (level <= out.zb)
        return level;
    out.T    = wa * a.T + wb * b.T + wc * c.T + wd * d.T;
    out.L    = wa * a.L + wb * b.L + wc * c.L + wd * d.L;
    out.d    = wa * a.d + wb * b.d + wc * c.d + wd * d.d;
    out.tf   = wa * a.tf + wb * b.tf + wc * c.tf + wd * d.tf;
    out.ease = wa * a.ease + wb * b.ease + wc * c.ease + wd * d.ease;
    return this->column_z(out, level);
}

namespace {

constexpr double Unset = -std::numeric_limits<double>::infinity();

void top_envelope(const indexed_triangle_set &mesh, const Vec2d &origin, double g, size_t nx, size_t ny, std::vector<double> &T,
                  std::vector<double> &c)
{
    T.assign(nx * ny, Unset);
    c.assign(nx * ny, 1.);
    for (const stl_triangle_vertex_indices &f : mesh.indices) {
        const Vec3d a = mesh.vertices[f[0]].cast<double>(), b = mesh.vertices[f[1]].cast<double>(), d = mesh.vertices[f[2]].cast<double>();
        const Vec3d n = (b - a).cross(d - a);
        if (n.norm() < 1e-12 || n.z() <= 1e-3 * n.norm())
            continue;
        const double nz = n.z() / n.norm();
        const double x0 = std::min({ a.x(), b.x(), d.x() }), x1 = std::max({ a.x(), b.x(), d.x() });
        const double y0 = std::min({ a.y(), b.y(), d.y() }), y1 = std::max({ a.y(), b.y(), d.y() });
        const long   i0 = std::max(0L, long(std::ceil((x0 - origin.x()) / g))), i1 = std::min(long(nx) - 1, long(std::floor((x1 - origin.x()) / g)));
        const long   j0 = std::max(0L, long(std::ceil((y0 - origin.y()) / g))), j1 = std::min(long(ny) - 1, long(std::floor((y1 - origin.y()) / g)));
        const double det = (b.x() - a.x()) * (d.y() - a.y()) - (d.x() - a.x()) * (b.y() - a.y());
        if (std::abs(det) < 1e-14)
            continue;
        for (long i = i0; i <= i1; ++i)
            for (long j = j0; j <= j1; ++j) {
                const double px = origin.x() + double(i) * g, py = origin.y() + double(j) * g;
                const double u  = ((px - a.x()) * (d.y() - a.y()) - (d.x() - a.x()) * (py - a.y())) / det;
                const double v  = ((b.x() - a.x()) * (py - a.y()) - (px - a.x()) * (b.y() - a.y())) / det;
                if (u < -1e-9 || v < -1e-9 || u + v > 1. + 1e-9)
                    continue;
                const double z = a.z() + u * (b.z() - a.z()) + v * (d.z() - a.z());
                double      &t = T[size_t(i) * ny + size_t(j)];
                if (z > t)
                    t = z, c[size_t(i) * ny + size_t(j)] = nz;
            }
    }
}

void nearest_source(const std::vector<char> &source, size_t nx, size_t ny, double g, std::vector<size_t> &nearest, std::vector<double> &dist)
{
    constexpr long Near = 128;
    static const std::vector<double> near_steps = [] {
        std::vector<double> out(size_t(Near * Near));
        for (long i = 0; i < Near; ++i)
            for (long j = 0; j < Near; ++j)
                out[size_t(i * Near + j)] = std::hypot(double(i), double(j));
        return out;
    }();
    const double *near_ptr = near_steps.data();
    const auto steps = [near_ptr](long i, long j) {
        i = std::abs(i), j = std::abs(j);
        return i < Near && j < Near ? near_ptr[size_t(i * Near + j)] : std::hypot(double(i), double(j));
    };
    const size_t N = nx * ny;
    nearest.assign(N, size_t(-1));
    dist.assign(N, std::numeric_limits<double>::infinity());
    std::vector<uint32_t> coord_i(N), coord_j(N);
    struct QItem { uint32_t k, i, j; };
    std::vector<QItem> queue;
    queue.reserve(N);
    for (size_t i = 0; i < nx; ++i) {
        const size_t base = i * ny;
        for (size_t j = 0; j < ny; ++j) {
            const size_t k = base + j;
            coord_i[k] = uint32_t(i);
            coord_j[k] = uint32_t(j);
            if (source[k]) {
                nearest[k] = k;
                dist[k] = 0.;
                queue.push_back({ uint32_t(k), uint32_t(i), uint32_t(j) });
            }
        }
    }
    const long lnx = long(nx), lny = long(ny);
    for (size_t next = 0; next < queue.size(); ++next) {
        const QItem cur = queue[next];
        const long i = long(cur.i), j = long(cur.j);
        const size_t s = nearest[cur.k];
        const long si = long(coord_i[s]), sj = long(coord_j[s]);
        const long ii0 = std::max(0L, i - 1), ii1 = std::min(lnx - 1, i + 1);
        const long jj0 = std::max(0L, j - 1), jj1 = std::min(lny - 1, j + 1);
        for (long ii = ii0; ii <= ii1; ++ii) {
            const size_t qbase = size_t(ii) * ny;
            const long di_s = ii - si;
            for (long jj = jj0; jj <= jj1; ++jj) {
                if (ii == i && jj == j) continue;
                const size_t q = qbase + size_t(jj);
                const double dd = g * steps(di_s, jj - sj);
                if (dd + 1e-9 < dist[q]) {
                    dist[q] = dd;
                    nearest[q] = s;
                    queue.push_back({ uint32_t(q), uint32_t(ii), uint32_t(jj) });
                }
            }
        }
    }
}

}

std::shared_ptr<const ConformalLayerField> build_conformal_layer_field(const indexed_triangle_set &mesh, const ConformalLayersParams &P)
{
    if (mesh.vertices.empty())
        return nullptr;
    BoundingBoxf3 box;
    for (const stl_vertex &v : mesh.vertices)
        box.merge(v.cast<double>());
    const double pad = 3.;
    const Vec2d  size(box.size().x() + 2. * pad, box.size().y() + 2. * pad);
    const double g  = std::max(P.pitch, std::sqrt(size.x() * size.y() / 4e6));
    auto         F  = std::make_shared<ConformalLayerField>();
    F->m_origin     = Vec2d(box.min.x() - pad, box.min.y() - pad);
    F->m_pitch      = g;
    F->m_nx         = size_t(std::ceil(size.x() / g)) + 1;
    F->m_ny         = size_t(std::ceil(size.y() / g)) + 1;
    const size_t nx = F->m_nx, ny = F->m_ny, N = nx * ny;
    const double h = P.layer_height, K = double(std::max(1, P.shells));
    F->m_shell_depth    = K * h;
    const double body   = P.body_height > 0. ? P.body_height : h;
    const double ident  = P.first_layer + double(std::max(1, P.flat_layers) - 1) * body;
    const double anchor = P.level_anchor > 0. ? P.level_anchor : P.first_layer;
    const double base   = std::max(ident, anchor);
    F->m_level_anchor = anchor, F->m_band_height = h, F->m_body_height = body;
    F->m_identity_below = ident;
    const double tan_max = std::tan(P.max_angle * M_PI / 180.);
    const double cos_max = std::cos(P.max_angle * M_PI / 180.);

    std::vector<double> T, c;
    top_envelope(mesh, F->m_origin, g, nx, ny, T, c);
    for (int pass = 0; pass < 2; ++pass)
        for (size_t i = 1; i + 1 < nx; ++i)
            for (size_t j = 1; j + 1 < ny; ++j) {
                const size_t k = i * ny + j;
                if (T[k] != Unset)
                    continue;
                const size_t nb[4] = { k - ny, k + ny, k - 1, k + 1 };
                int          set   = 0;
                double       hi    = Unset, cc = 1.;
                for (size_t q : nb)
                    if (T[q] != Unset) {
                        ++set;
                        if (T[q] > hi)
                            hi = T[q], cc = c[q];
                    }
                if (set >= 3)
                    T[k] = hi, c[k] = cc;
            }

    const double     MinRamp = P.min_ramp;
    constexpr double Gamma   = 0.25;
    constexpr double ThinRatio = 0.3;
    const double     ThickRatio = P.max_thickness > 0. ? std::min(1.7, P.max_thickness / h) : 1.7;
    const double s_lo = 1. / ThickRatio - 1., s_hi = 1. / ThinRatio - 1.;
    constexpr double MinWidth = 1.;
    std::vector<double> D(N, 0.);
    std::vector<char>   follow(N, 0);
    std::vector<char>   low(N, 0);
    std::vector<char>   unmet(N, 0);
    for (size_t k = 0; k < N; ++k) {
        if (T[k] == Unset || c[k] < cos_max - 1e-9)
            continue;
        const double kk = std::min(K, std::floor((T[k] - base - MinRamp) * c[k] / h + 1e-9));
        if (kk < 1.) {
            low[k] = T[k] > ident + 1e-6;
            continue;
        }
        D[k] = kk * h, follow[k] = 1;
    }
    {
        std::vector<char> outside(N);
        for (size_t k = 0; k < N; ++k)
            outside[k] = !follow[k];
        std::vector<size_t> nearest;
        std::vector<double> dist;
        nearest_source(outside, nx, ny, g, nearest, dist);
        std::vector<char> core(N);
        for (size_t k = 0; k < N; ++k)
            core[k] = follow[k] && dist[k] > 0.5 * MinWidth;
        nearest_source(core, nx, ny, g, nearest, dist);
        for (size_t k = 0; k < N; ++k)
            if (follow[k] && dist[k] > 0.5 * MinWidth + g)
                follow[k] = 0;
    }
    double reach_of[3][3], step_of[3][3];
    for (long di = -1; di <= 1; ++di)
        for (long dj = -1; dj <= 1; ++dj) {
            reach_of[di + 1][dj + 1] = g * std::hypot(double(di), double(dj)) * tan_max + 0.05;
            step_of[di + 1][dj + 1]  = Gamma * g * std::hypot(double(di), double(dj));
        }
    auto label = [&](std::vector<int> &comp, std::vector<std::vector<size_t>> &comps) {
        comp.assign(N, -1);
        comps.clear();
        for (size_t k0 = 0; k0 < N; ++k0) {
            if (!follow[k0] || comp[k0] >= 0)
                continue;
            comps.emplace_back();
            std::vector<size_t> stack { k0 };
            comp[k0] = int(comps.size()) - 1;
            while (!stack.empty()) {
                const size_t k = stack.back();
                stack.pop_back();
                comps.back().push_back(k);
                const long i = long(k / ny), j = long(k % ny);
                for (long di = -1; di <= 1; ++di)
                    for (long dj = -1; dj <= 1; ++dj) {
                        const long ii = i + di, jj = j + dj;
                        if (ii < 0 || jj < 0 || ii >= long(nx) || jj >= long(ny))
                            continue;
                        const size_t q = size_t(ii) * ny + size_t(jj);
                        if (follow[q] && comp[q] < 0 && std::abs(T[q] - T[k]) <= reach_of[di + 1][dj + 1])
                            comp[q] = comp[k], stack.push_back(q);
                    }
            }
        }
    };
    if (!P.struck.empty()) {
        constexpr double Reach = 4., Grow = 2., GrowMax = 8.;
        size_t     kept_flat = 0;
        double     z_max     = 0.;
        for (const Vec3d &p : P.struck) {
            std::set<int> rounds;
            for (const Vec3d &e : P.struck)
                if (e.z() < p.z() && (e.head<2>() - p.head<2>()).squaredNorm() < sqr(Reach))
                    rounds.insert(int(e.z()));
            const double reach = Reach + std::min(Grow * std::max(0., double(rounds.size()) - 2.), GrowMax);
            const long r = long(std::ceil(reach / g));
            const long i0 = long(std::floor((p.x() - F->m_origin.x()) / g)), j0 = long(std::floor((p.y() - F->m_origin.y()) / g));
            for (long i = std::max(0L, i0 - r); i <= std::min(long(nx) - 1, i0 + r); ++i)
                for (long j = std::max(0L, j0 - r); j <= std::min(long(ny) - 1, j0 + r); ++j)
                    if (const size_t q = size_t(i) * ny + size_t(j); follow[q] && sqr(double(i - i0)) + sqr(double(j - j0)) <= sqr(double(r)))
                        follow[q] = 0, ++kept_flat, z_max = std::max(z_max, T[q]);
        }
        if (kept_flat > 0) {
            ConformalTop top;
            top.area_mm2 = double(kept_flat) * g * g, top.z_max = z_max;
            top.fallback = "the print head met its curved layers there";
            F->tops.push_back(top);
        }
    }
    std::vector<int>                 comp;
    std::vector<std::vector<size_t>> comps;
    label(comp, comps);
    std::vector<double> floor_z(N, ident);
    const auto floors = [&]() {
        std::fill(floor_z.begin(), floor_z.end(), base);
        for (const std::vector<size_t> &cells : comps) {
            double tmin = std::numeric_limits<double>::infinity(), tmax = -tmin, shell_floor = tmin;
            for (size_t k : cells)
                tmin = std::min(tmin, T[k]), tmax = std::max(tmax, T[k]), shell_floor = std::min(shell_floor, T[k] - D[k] / c[k]);
            const double fz = std::max(base, shell_floor - std::max(1., (tmax - tmin) / 4.));
            for (size_t k : cells)
                floor_z[k] = fz;
        }
    };
    floors();
    std::vector<double> L(N, 0.), zb(N, 0.);
    const auto level_of = [&](double z) { return anchor + std::round((z - anchor) / h) * h; };
    const auto bounds = [&](size_t k) {
        const double wa = T[k] - D[k] / c[k] - floor_z[k], base = T[k] - D[k] * (1. / c[k] - 1.);
        return std::make_pair(base + s_lo * wa, base + s_hi * wa);
    };
    auto envelopes = [&](const std::vector<size_t> &cells, int ci, std::vector<double> &up, std::vector<double> &dn) {
        struct Nb { uint32_t q; double step; };
        struct CellNb { uint32_t k; uint8_t n; Nb nb[8]; };
        std::vector<CellNb> graph(cells.size());
        for (size_t idx = 0; idx < cells.size(); ++idx) {
            const size_t k = cells[idx];
            const auto [lo, hi] = bounds(k);
            up[k] = hi, dn[k] = lo;
            CellNb &cn = graph[idx];
            cn.k = uint32_t(k);
            cn.n = 0;
            const long i = long(k / ny), j = long(k % ny);
            for (long di = -1; di <= 1; ++di)
                for (long dj = -1; dj <= 1; ++dj) {
                    const long ii = i + di, jj = j + dj;
                    if ((di == 0 && dj == 0) || ii < 0 || jj < 0 || ii >= long(nx) || jj >= long(ny))
                        continue;
                    const size_t q = size_t(ii) * ny + size_t(jj);
                    if (comp[q] == ci)
                        cn.nb[cn.n++] = { uint32_t(q), step_of[di + 1][dj + 1] };
                }
        }
        const size_t nc = graph.size();
        for (int pass = 0; pass < 200; ++pass) {
            bool changed = false;
            for (int dir = 0; dir < 2; ++dir)
                for (size_t idx = 0; idx < nc; ++idx) {
                    const CellNb &cn = graph[dir == 0 ? idx : nc - 1 - idx];
                    const size_t k = cn.k;
                    double uk = up[k], dk = dn[k];
                    for (uint8_t m = 0; m < cn.n; ++m) {
                        const size_t q = cn.nb[m].q;
                        const double step = cn.nb[m].step;
                        if (up[q] + step < uk - 1e-9)
                            uk = up[q] + step, changed = true;
                        if (dn[q] - step > dk + 1e-9)
                            dk = dn[q] - step, changed = true;
                    }
                    up[k] = uk;
                    dn[k] = dk;
                }
            if (!changed)
                break;
        }
    };
    std::vector<double> up(N), dn(N);
    const auto target_of = [&](const std::vector<size_t> &cells) {
        double lo = std::numeric_limits<double>::infinity(), hi = -lo;
        for (size_t k : cells)
            lo = std::min(lo, T[k]), hi = std::max(hi, T[k]);
        const double balanced = level_of(0.5 * (lo + hi));
        std::map<long, size_t> votes;
        for (size_t k : cells) {
            const double d0 = D[k];
            double       a = std::numeric_limits<double>::infinity(), b = -a;
            for (double kk = std::max(1., d0 / h); kk >= 1.; kk -= 1.) {
                D[k] = kk * h;
                const auto [l, u] = bounds(k);
                a = std::min(a, l), b = std::max(b, u);
            }
            D[k] = d0;
            for (long n = long(std::ceil((a - anchor) / h - 1e-9)); n <= long(std::floor((b - anchor) / h + 1e-9)); ++n)
                ++votes[n];
        }
        double best = balanced;
        size_t most = 0;
        for (const auto &[n, v] : votes) {
            const double lv = anchor + double(n) * h;
            if (v > most || (v == most && std::abs(lv - balanced) < std::abs(best - balanced)))
                most = v, best = lv;
        }
        return best;
    };
    for (const std::vector<size_t> &cells : comps) {
        const double target = target_of(cells);
        for (size_t k : cells) {
            const double kmax = D[k] / h;
            for (double kk = kmax; kk >= 1.; kk -= 1.) {
                D[k] = kk * h;
                const auto [lo, hi] = bounds(k);
                if (target >= lo && target <= hi)
                    break;
            }
            if (const auto [lo, hi] = bounds(k); target < lo || target > hi)
                D[k] = h;
        }
    }
    for (int round = 0; round < 4; ++round) {
        size_t dropped = 0;
        for (size_t ci = 0; ci < comps.size(); ++ci) {
            envelopes(comps[ci], int(ci), up, dn);
            for (size_t k : comps[ci])
                if (dn[k] > up[k] + 1e-6) {
                    const auto [lo, hi] = bounds(k);
                    if (hi < dn[k] + 1e-6 || lo > up[k] - 1e-6)
                        follow[k] = 0, unmet[k] = 1, ++dropped;
                }
        }
        if (dropped == 0)
            break;
        label(comp, comps);
        floors();
    }
    std::vector<double> edge_dist;
    {
        std::vector<char> off(N);
        for (size_t k = 0; k < N; ++k)
            off[k] = !follow[k];
        std::vector<size_t> by;
        nearest_source(off, nx, ny, g, by, edge_dist);
    }
    constexpr double WallBand = 1.5;
    for (size_t ci = 0; ci < comps.size(); ++ci) {
        const std::vector<size_t> &cells = comps[ci];
        ConformalTop               top;
        top.area_mm2 = double(cells.size()) * g * g;
        top.z_min = std::numeric_limits<double>::infinity(), top.z_max = -top.z_min;
        for (size_t k : cells)
            top.z_min = std::min(top.z_min, T[k]), top.z_max = std::max(top.z_max, T[k]);
        if (top.area_mm2 < P.min_area) {
            top.fallback = "smaller than " + float_to_string_decimal_point(P.min_area) + " mm2";
            for (size_t k : cells)
                follow[k] = 0;
            F->tops.push_back(top);
            continue;
        }
        const double target = target_of(cells);
        top.level = target;
        envelopes(cells, int(ci), up, dn);
        for (size_t k : cells) {
            L[k] = dn[k] <= up[k] ? std::clamp(target, dn[k], up[k]) : 0.5 * (dn[k] + up[k]);
            const auto [lo, hi] = bounds(k);
            L[k] = std::clamp(L[k], lo, hi);
            const double full = std::max(T[k] - D[k] / c[k] - floor_z[k], 1e-3);
            const double m    = L[k] - (T[k] - D[k] * (1. / c[k] - 1.));
            const double need = std::min(full, std::max(MinRamp, 1.6 * (m >= 0. ? m / s_hi : m / s_lo)));
            const double rho  = WallBand + (full - need) / tan_max;
            const double W    = need + (full - need) * smoothstep(std::clamp((edge_dist[k] - WallBand) / (rho - WallBand + 1e-9), 0., 1.));
            zb[k]             = T[k] - D[k] / c[k] - W;
            top.ramp       = std::max(top.ramp, W);
            if (std::abs(L[k] - target) > 0.5 * h)
                top.stepped_mm2 += g * g;
        }
        F->tops.push_back(top);
    }
    {
        double low_area = 0., low_z = 0.;
        for (size_t k = 0; k < N; ++k)
            if (low[k] && !follow[k])
                low_area += g * g, low_z = std::max(low_z, T[k]);
        if (low_area > 0.) {
            ConformalTop top;
            top.area_mm2 = low_area, top.z_max = low_z;
            top.fallback = "too close to the flat base layers for a shell and a ramp";
            F->tops.push_back(top);
        }
        double unmet_area = 0., unmet_z = 0.;
        for (size_t k = 0; k < N; ++k)
            if (unmet[k] && !follow[k])
                unmet_area += g * g, unmet_z = std::max(unmet_z, T[k]);
        if (unmet_area > 0.) {
            ConformalTop top;
            top.area_mm2 = unmet_area, top.z_max = unmet_z;
            top.fallback = "its top's level could not reach it within the layers' thickness bounds";
            F->tops.push_back(top);
        }
    }
    std::vector<char> core(follow);
    std::vector<int>  top_of(N, -1);
    for (size_t k = 0; k < N; ++k)
        if (follow[k])
            top_of[k] = comp[k];
    {
        std::vector<size_t> nearest;
        std::vector<double> dist;
        nearest_source(follow, nx, ny, g, nearest, dist);
        for (size_t k = 0; k < N; ++k)
            if (!core[k] && T[k] != Unset && c[k] >= cos_max - 1e-9 && dist[k] <= 4. * g && nearest[k] != size_t(-1)) {
                const size_t s = nearest[k];
                const double dk = D[s];
                if (T[k] - dk / c[k] > zb[s] + 0.05 && std::abs(T[k] - T[s]) <= dist[k] * tan_max + 0.05)
                    core[k] = 1, D[k] = dk, L[k] = L[s], top_of[k] = comp[s],
                    zb[k] = std::min(std::max(base, std::min(zb[s], T[k] - dk / c[k] - 0.05)), T[k] - dk / c[k] - 0.01);
            }
    }
    std::vector<size_t> nearest;
    std::vector<double> dist;
    nearest_source(core, nx, ny, g, nearest, dist);
    F->m_cols.resize(N);
    for (size_t k = 0; k < N; ++k) {
        ConformalLayerField::Column &col = F->m_cols[k];
        if (nearest[k] == size_t(-1)) {
            col.omega = 0.;
            continue;
        }
        const size_t s = nearest[k];
        if (core[k]) {
            col.T = T[k], col.c = std::max(c[k], 0.5), col.L = L[k], col.zb = zb[k], col.d = D[k], col.tf = T[k] - D[k] / col.c, col.omega = 1.;
            continue;
        }
        col.T = T[s], col.c = std::max(c[s], 0.5), col.L = L[s], col.zb = zb[s], col.d = D[s], col.tf = T[s] - D[s] / col.c;
        const double rho = std::clamp(std::abs(L[s] - T[s]) / tan_max + 1., 1.5, 25.);
        col.omega        = smoothstep(std::clamp(1. - dist[k] / rho, 0., 1.));
    }
    {
        constexpr double StandClear = 1.;
        std::vector<char> standing(N, 0), higher(N, 0);
        bool any = false, any_higher = false;
        for (size_t k = 0; k < N; ++k)
            if (const size_t s = nearest[k]; !core[k] && T[k] != Unset && s != size_t(-1) &&
                (T[k] > T[s] + StandClear || (T[k] < T[s] - StandClear && T[k] > zb[s])))
                standing[k] = 1, any = true;
        for (size_t k = 0; k < N; ++k) {
            if (!core[k])
                continue;
            const long i = long(k / ny), j = long(k % ny);
            for (long di = -1; di <= 1; ++di)
                for (long dj = -1; dj <= 1; ++dj) {
                    const long ii = i + di, jj = j + dj;
                    if (ii < 0 || jj < 0 || ii >= long(nx) || jj >= long(ny))
                        continue;
                    if (const size_t q = size_t(ii) * ny + size_t(jj); core[q] && top_of[q] != top_of[k] && T[q] > T[k] + StandClear)
                        higher[q] = 1, any_higher = true;
                }
        }
        const auto fade_toward = [&](const std::vector<char> &source, bool lower_only) {
            std::vector<size_t> by;
            std::vector<double> away;
            nearest_source(source, nx, ny, g, by, away);
            for (size_t k = 0; k < N; ++k) {
                ConformalLayerField::Column &col = F->m_cols[k];
                if (col.omega > 0. && by[k] != size_t(-1) && (!lower_only || col.T < T[by[k]] - StandClear)) {
                    const double rho = std::clamp(std::abs(col.L - col.T) / tan_max + 1., 1.5, 25.);
                    col.omega        = std::min(col.omega, smoothstep(std::clamp(away[k] / rho, 0., 1.)));
                }
            }
        };
        if (any)
            fade_toward(standing, false);
        if (any_higher)
            fade_toward(higher, true);
    }
    int n_tops = 0;
    for (size_t k = 0; k < N; ++k)
        if (core[k])
            n_tops = std::max(n_tops, top_of[k] + 1);
    std::vector<std::array<long, 4>> top_box(size_t(n_tops), { long(nx), -1L, long(ny), -1L });
    for (size_t k = 0; k < N; ++k)
        if (core[k]) {
            auto &bx = top_box[size_t(top_of[k])];
            const long i = long(k / ny), j = long(k % ny);
            bx[0] = std::min(bx[0], i), bx[1] = std::max(bx[1], i), bx[2] = std::min(bx[2], j), bx[3] = std::max(bx[3], j);
        }
    const auto blur_core = [&](double ConformalLayerField::Column::*field, double sigma) {
        const long r = long(std::ceil(2. * sigma / g));
        std::vector<double> w(size_t(2 * r + 1));
        for (long d = -r; d <= r; ++d)
            w[size_t(d + r)] = std::exp(-0.5 * sqr(double(d) * g / sigma));
        std::vector<double> out(N, 0.), sum(N), wsum(N), tmp(N), wtmp(N);
        for (int t = 0; t < n_tops; ++t) {
            const auto &bx = top_box[size_t(t)];
            if (bx[1] < bx[0])
                continue;
            const long i0 = std::max(0L, bx[0] - r), i1 = std::min(long(nx) - 1, bx[1] + r);
            const long j0 = std::max(0L, bx[2] - r), j1 = std::min(long(ny) - 1, bx[3] + r);
            for (long i = i0; i <= i1; ++i)
                for (long j = j0; j <= j1; ++j) {
                    const size_t k = size_t(i) * ny + size_t(j);
                    const bool   own = core[k] && top_of[k] == t;
                    sum[k] = own ? F->m_cols[k].*field : 0., wsum[k] = own ? 1. : 0.;
                }
            {
                const double *wptr = w.data();
                const double *sptr = sum.data();
                const double *wsptr = wsum.data();
                double *tptr = tmp.data();
                double *wtptr = wtmp.data();
                tbb::parallel_for(tbb::blocked_range<long>(i0, i1 + 1, 8), [&](const tbb::blocked_range<long> &range) {
                    for (long i = range.begin(); i < range.end(); ++i) {
                        const long from = std::max(-r, i0 - i), to = std::min(r, i1 - i);
                        const size_t row_k = size_t(i) * ny;
                        double *tr = tptr + row_k, *wtr = wtptr + row_k;
                        for (long j = j0; j <= j1; ++j) tr[j] = 0., wtr[j] = 0.;
                        for (long d = from; d <= to; ++d) {
                            const double wd = wptr[size_t(d + r)];
                            const size_t qrow = size_t(i + d) * ny;
                            const double *sr = sptr + qrow, *wsr = wsptr + qrow;
                            for (long j = j0; j <= j1; ++j) {
                                tr[j] += wd * sr[j];
                                wtr[j] += wd * wsr[j];
                            }
                        }
                    }
                });
                tbb::parallel_for(tbb::blocked_range<long>(i0, i1 + 1, 8), [&](const tbb::blocked_range<long> &range) {
                    for (long i = range.begin(); i < range.end(); ++i) {
                        const size_t row_k = size_t(i) * ny;
                        const double *tr = tptr + row_k, *wtr = wtptr + row_k;
                        double *sr = sum.data() + row_k, *wsr = wsum.data() + row_k;
                        for (long j = j0; j <= j1; ++j) {
                            const long from = std::max(-r, j0 - j), to = std::min(r, j1 - j);
                            double a = 0., b = 0.;
                            for (long d = from; d <= to; ++d) {
                                const double wd = wptr[size_t(d + r)];
                                a += wd * tr[j + d];
                                b += wd * wtr[j + d];
                            }
                            sr[j] = a;
                            wsr[j] = b;
                        }
                    }
                });
            }
            for (long i = i0; i <= i1; ++i)
                for (long j = j0; j <= j1; ++j)
                    if (const size_t k = size_t(i) * ny + size_t(j); core[k] && top_of[k] == t && wsum[k] > 0.)
                        out[k] = sum[k] / wsum[k];
        }
        return out;
    };
    {
        const auto ramp_ok = [&](const ConformalLayerField::Column &col, double d) {
            const double W = col.T - d / col.c - col.zb, M = col.L - d - col.zb;
            return M > 1e-3 && W >= ThinRatio * M - 1e-9 && W <= ThickRatio * M + 1e-9;
        };
        const std::vector<double> d = blur_core(&ConformalLayerField::Column::d, 2.);
        for (size_t k = 0; k < N; ++k)
            if (core[k]) {
                ConformalLayerField::Column &col = F->m_cols[k];
                const double d0 = col.d;
                for (double t : { 1., 0.75, 0.5, 0.25 })
                    if (ramp_ok(col, d0 + t * (d[k] - d0))) {
                        col.d = d0 + t * (d[k] - d0);
                        break;
                    }
                col.tf = col.T - col.d / col.c;
            }
    }
    if (P.round_sigma > 0.) {
        const std::vector<double> tf = blur_core(&ConformalLayerField::Column::tf, P.round_sigma);
        for (size_t k = 0; k < N; ++k)
            if (core[k]) {
                ConformalLayerField::Column &col = F->m_cols[k];
                double lo = col.zb + 0.05, hi = col.T - 0.6 * col.d / col.c;
                if (P.max_thickness > 0.) {
                    const double r = P.max_thickness / h;
                    lo = std::max(lo, col.T - r * col.d / col.c);
                    hi = std::min(hi, col.zb + r * std::max(col.L - col.d - col.zb, 0.));
                }
                col.tf = lo <= hi ? std::clamp(tf[k], lo, hi) : col.T - col.d / col.c;
            }
    }
    const auto joins = [&](size_t a, size_t b) {
        const size_t sa = nearest[a], sb = nearest[b];
        return top_of[sa] == top_of[sb] || (std::abs(L[sa] - L[sb]) <= 0.5 * h && std::abs(T[sa] - T[sb]) <= 1.);
    };
    {
        std::vector<char> seam(N, 0);
        bool              any = false;
        for (size_t k = 0; k < N; ++k) {
            if (nearest[k] == size_t(-1) || core[k])
                continue;
            const long i = long(k / ny), j = long(k % ny);
            for (long di = -1; di <= 1 && !seam[k]; ++di)
                for (long dj = -1; dj <= 1; ++dj) {
                    const long ii = i + di, jj = j + dj;
                    if (ii < 0 || jj < 0 || ii >= long(nx) || jj >= long(ny))
                        continue;
                    if (const size_t q = size_t(ii) * ny + size_t(jj); nearest[q] != size_t(-1) && !joins(k, q)) {
                        seam[k] = 1, any = true;
                        break;
                    }
                }
        }
        if (any) {
            std::vector<size_t> by;
            std::vector<double> away;
            nearest_source(seam, nx, ny, g, by, away);
            for (size_t k = 0; k < N; ++k) {
                ConformalLayerField::Column &col = F->m_cols[k];
                if (!core[k] && col.omega > 0. && by[k] != size_t(-1)) {
                    const double rho = std::clamp(std::abs(col.L - col.T) / tan_max + 1., 1.5, 25.);
                    col.omega        = std::min(col.omega, smoothstep(std::clamp(away[k] / rho, 0., 1.)));
                }
            }
        }
    }
    {
        std::vector<size_t> free;
        for (size_t k = 0; k < N; ++k)
            if (!core[k] && F->m_cols[k].omega > 0.)
                free.push_back(k);
        struct Links { std::array<uint32_t, 8> to; int n = 0; };
        std::vector<Links> links(free.size());
        tbb::parallel_for(tbb::blocked_range<size_t>(0, free.size(), 256), [&](const tbb::blocked_range<size_t> &range) {
            for (size_t f = range.begin(); f < range.end(); ++f) {
                const long i = long(free[f] / ny), j = long(free[f] % ny);
                for (long di = -1; di <= 1; ++di)
                    for (long dj = -1; dj <= 1; ++dj) {
                        const long ii = i + di, jj = j + dj;
                        if ((di == 0 && dj == 0) || ii < 0 || jj < 0 || ii >= long(nx) || jj >= long(ny))
                            continue;
                        const size_t q = size_t(ii) * ny + size_t(jj);
                        if (nearest[q] != size_t(-1) && joins(free[f], q))
                            links[f].to[size_t(links[f].n++)] = uint32_t(q);
                    }
            }
        });
        for (int it = 0; it < 80 && !free.empty(); ++it)
            for (size_t f = 0; f < free.size(); ++f) {
                const size_t k = free[f];
                const int    n = links[f].n;
                ConformalLayerField::Column sum;
                sum.T = sum.c = sum.L = sum.zb = sum.d = sum.tf = 0.;
                for (int l = 0; l < n; ++l) {
                    const ConformalLayerField::Column &o = F->m_cols[links[f].to[size_t(l)]];
                    sum.T += o.T, sum.c += o.c, sum.L += o.L, sum.zb += o.zb, sum.d += o.d, sum.tf += o.tf;
                }
                if (n == 0)
                    continue;
                ConformalLayerField::Column &col = F->m_cols[k];
                col.T = sum.T / n, col.c = sum.c / n, col.L = sum.L / n, col.zb = sum.zb / n, col.d = sum.d / n, col.tf = sum.tf / n;
            }
    }
    for (ConformalLayerField::Column &col : F->m_cols)
        if (col.omega > 0.) {
            const double rr   = (col.L - col.d - col.tf) / std::max(col.tf - col.zb, 1e-9);
            const double pmax = rr > 1e-9 ? s_hi / rr : rr < -1e-9 ? s_lo / rr : 1e9;
            col.ease          = std::clamp(1. - 1. / std::max(pmax, 1.), 0., 0.25);
        }
    if (const char *dump = research_switch("NP_CONFORMAL_DUMP"); dump != nullptr && *dump != 0) {
        FILE *f = std::fopen(dump, "w");
        if (f) {
            std::fprintf(f, "# x y T c L zb omega shell_depth=%g identity=%g\n", F->m_shell_depth, ident);
            for (size_t k = 0; k < N; ++k) {
                const auto &col = F->m_cols[k];
                std::fprintf(f, "%.3f %.3f %.4f %.4f %.4f %.4f %.4f %.4f\n", F->m_origin.x() + double(k / ny) * g, F->m_origin.y() + double(k % ny) * g,
                             col.T, col.c, col.L, col.zb, col.omega, col.d);
            }
            std::fclose(f);
        }
    }
    size_t followed = 0;
    for (const ConformalTop &t : F->tops)
        followed += t.fallback.empty();
    if (followed == 0)
        return F->tops.empty() ? nullptr : F;
    return F;
}

ConformalVariant conformal_variant(const PrintObjectConfig &config, int step)
{
    struct Rung { bool rounded, capped, flat; };
    static const Rung ladder[] = { { true, false, false }, { false, false, false }, { false, true, false }, { true, true, false },
                                   { false, false, true } };
    static_assert(std::size(ladder) == ConformalSteps + 1);
    const Rung      &rung     = ladder[std::clamp(step, 0, int(std::size(ladder)) - 1)];
    const double     rounding = config.nonplanar_conformal_rounding.value;
    ConformalVariant v;
    v.flat        = rung.flat;
    v.round_sigma = rung.flat ? 0. : rung.rounded ? rounding : std::min(2., rounding);
    v.cap_deg     = rung.capped ? config.nonplanar_conformal_fallback_angle.value : 0.;
    return v;
}

std::string conformal_variant_text(const ConformalVariant &v)
{
    if (v.flat)
        return "flat";
    return "shells rounded over " + float_to_string_decimal_point(v.round_sigma) + " mm" +
           (v.cap_deg > 0. ? ", " + float_to_string_decimal_point(v.cap_deg) + " degree cap" : std::string());
}

static std::shared_ptr<const ConformalLayerField> shared_layer_field(const indexed_triangle_set &mesh, const ConformalLayersParams &asked)
{
    struct Entry { ConformalLayersParams params; indexed_triangle_set mesh; std::weak_ptr<const ConformalLayerField> field; };
    static std::mutex       mutex;
    static std::list<Entry> cache;
    const auto key = [](const ConformalLayersParams &p) {
        return std::tie(p.max_angle, p.shells, p.min_ramp, p.layer_height, p.first_layer, p.body_height, p.level_anchor, p.flat_layers, p.pitch,
                        p.min_area, p.round_sigma, p.max_thickness, p.struck);
    };
    {
        std::lock_guard<std::mutex> lock(mutex);
        cache.remove_if([](const Entry &entry) { return entry.field.expired(); });
        for (const Entry &entry : cache)
            if (key(entry.params) == key(asked) && entry.mesh.vertices == mesh.vertices && entry.mesh.indices == mesh.indices)
                if (auto field = entry.field.lock())
                    return field;
    }
    ConformalLayersParams                      P     = asked;
    std::shared_ptr<const ConformalLayerField> field = build_conformal_layer_field(mesh, P);
    if (field && P.body_height > 0.) {
        if (const double floor_min = field->lowest_ramp_floor(); std::isfinite(floor_min)) {
            P.level_anchor = P.first_layer + std::floor((floor_min - P.first_layer) / P.body_height + 1e-9) * P.body_height;
            field          = build_conformal_layer_field(mesh, P);
        }
    }
    if (field) {
        std::lock_guard<std::mutex> lock(mutex);
        cache.push_front({ asked, mesh, field });
    }
    return field;
}

std::shared_ptr<const ConformalLayerField> conformal_layers_field(const PrintObject &object, std::string *summary)
{
    const PrintObjectConfig &oc = object.config();
    const PrintRegionConfig &rc = object.printing_region(0).config();
    ConformalLayersParams    P;
    P.layer_height = oc.layer_height.value;
    P.first_layer  = object.print()->config().initial_layer_print_height.value;
    const int step = conformal_cap_step(*object.model_object());
    const ConformalVariant variant = conformal_variant(oc, step);
    P.max_angle    = std::clamp(oc.nonplanar_curved_max_angle.value, 1., 45.);
    if (variant.cap_deg > 0.)
        P.max_angle = std::min(P.max_angle, variant.cap_deg);
    P.min_area    = oc.nonplanar_curved_min_area.value;
    P.round_sigma = variant.round_sigma;
    P.max_thickness = 0.75 * object.print()->config().nozzle_diameter.get_at(0);
    P.struck      = conformal_struck_points(*object.model_object());
    if (variant.flat) {
        if (summary)
            *summary = "conformal layers: flat (the export check found the head meeting the curved layers)";
        return nullptr;
    }
    P.shells       = curved_top_layers(object);
    constexpr double FineBand = 0.2;
    const indexed_triangle_set mesh = slicing_frame_mesh(object);
    if (P.layer_height > FineBand + EPSILON) {
        P.body_height  = P.layer_height;
        P.layer_height = FineBand;
    }
    P.min_ramp = std::max(1, oc.nonplanar_conformal_ramp_layers.value) * P.layer_height;
    const std::shared_ptr<const ConformalLayerField> field = shared_layer_field(mesh, P);
    std::ostringstream out;
    size_t followed = 0;
    double area     = 0.;
    if (field)
        for (const ConformalTop &t : field->tops)
            if (t.fallback.empty())
                ++followed, area += t.area_mm2;
    out << "conformal layers: " << followed << " tops followed (" << int(std::round(area)) << " mm2), cap " << P.max_angle << " deg, "
        << P.shells << " shells";
    if (field)
        for (const ConformalTop &t : field->tops)
            if (!t.fallback.empty())
                out << "; flat top " << int(std::round(t.area_mm2)) << " mm2 at z " << t.z_max << ": " << t.fallback;
    if (summary)
        *summary = out.str();
    BOOST_LOG_TRIVIAL(info) << object.model_object()->name << ": " << out.str();
    return followed > 0 ? field : nullptr;
}

bool conformal_requested(const PrintObject &object)
{
    const auto *set = object.model_object()->config.get().option<ConfigOptionEnum<NonplanarMode>>("nonplanar_mode");
    return (set ? set->value : object.print()->default_object_config().nonplanar_mode.value) == NonplanarMode::ConformalLayers;
}

std::string conformal_planar_limit(const PrintObject &object, std::string &reason)
{
    if (conformal_cap_step(*object.model_object()) >= ConformalSteps) {
        reason = "Careful! Conformal layers would bump the print head in " + std::to_string(conformal_flat_hits(*object.model_object())) +
                 " moves; printed with flat layers";
        return "access";
    }
    if (object.config().nonplanar_mode.value != NonplanarMode::ConformalLayers || !object.conformal().patches.empty())
        return {};
    std::string summary;
    conformal_layers_field(object, &summary);
    const bool base = summary.find("too close to the flat base") != std::string::npos;
    if (!base && summary.find("could not reach") != std::string::npos) {
        reason = "Conformal layers: the top surface height varies too much to fit inside a single layer's thickness limits.";
        return "bounds";
    }
    reason = base ? "Conformal layers: the top surfaces sit too close to the flat base layers to squeeze in a curved shell and transition ramp." :
                    "Conformal layers: none of the top surfaces are big enough to curve (" +
                        float_to_string_decimal_point(object.config().nonplanar_curved_min_area.value) + " mm2)";
    return base ? "base" : "area";
}

double conformal_band_height(const HeadEnvelope &head, double layer_height)
{
    double lowest = std::numeric_limits<double>::infinity();
    for (const HeadBox &b : head.boxes)
        if (!b.nozzle)
            lowest = std::min(lowest, b.min.z());
    if (!std::isfinite(lowest))
        return std::numeric_limits<double>::infinity();
    return std::max(layer_height, lowest - head.margin - layer_height - 0.4 + head.contact_tolerance);
}

std::string contour_solid_angles(const LayerField &field, const std::vector<ExPolygons> &domains, const std::vector<double> &levels,
                                 double flat_angle, bool sparse, double *dominant)
{
    std::array<double, 18> votes {};
    constexpr double Step = 2., Eps = 0.25, MinSlope = 0.035;
    std::ostringstream out;
    struct Slopes { double sxx = 0., sxy = 0., syy = 0., slope = 0.; size_t n = 0; };
    std::vector<Slopes> sums(std::min(domains.size(), levels.size()));
    tbb::parallel_for(size_t(0), sums.size(), [&](size_t k) {
        auto &[sxx, sxy, syy, slope, n] = sums[k];
        const BoundingBox bb = get_extents(domains[k]);
        if (bb.defined)
            for (double x = unscale<double>(bb.min.x()) + 0.5 * Step; x < unscale<double>(bb.max.x()); x += Step)
                for (double y = unscale<double>(bb.min.y()) + 0.5 * Step; y < unscale<double>(bb.max.y()); y += Step) {
                    const Point p = Point::new_scale(x, y);
                    if (!std::any_of(domains[k].begin(), domains[k].end(), [&p](const ExPolygon &e) { return e.contains(p); }))
                        continue;
                    const double gx = (field.z_at(Vec2d(x + Eps, y), levels[k]) - field.z_at(Vec2d(x - Eps, y), levels[k])) / (2. * Eps);
                    const double gy = (field.z_at(Vec2d(x, y + Eps), levels[k]) - field.z_at(Vec2d(x, y - Eps), levels[k])) / (2. * Eps);
                    sxx += gx * gx, sxy += gx * gy, syy += gy * gy, slope += std::hypot(gx, gy), ++n;
                }
    });
    for (size_t k = 0; k < sums.size(); ++k) {
        const auto &[sxx, sxy, syy, slope, n] = sums[k];
        double angle = flat_angle + 90. * double(k % 2);
        if (n > 0 && slope / double(n) > MinSlope) {
            const double steepest = 0.5 * std::atan2(2. * sxy, sxx - syy) * 180. / M_PI;
            angle = steepest + 90. + (sparse ? (k % 2 ? 45. : -45.) : 0.);
            const double contour = std::fmod(std::fmod(steepest + 90., 180.) + 180., 180.);
            votes[size_t(contour / 10.) % 18] += slope;
        }
        angle = std::fmod(std::fmod(angle, 180.) + 180., 180.);
        out << (k ? "," : "") << std::lround(angle);
    }
    if (dominant != nullptr) {
        double total = 0.;
        for (double v : votes)
            total += v;
        const size_t best = size_t(std::max_element(votes.begin(), votes.end()) - votes.begin());
        *dominant = total > 0. && votes[best] > 0.7 * total ? 10. * double(best) + 5. : -1.;
    }
    return out.str();
}

size_t layer_order_head_conflicts(const std::vector<FieldRoad> &roads, size_t layers, const HeadEnvelope &head)
{
    constexpr double Cell = 1.;
    BoundingBoxf box;
    double       zlo = std::numeric_limits<double>::infinity(), zhi = -zlo;
    for (const FieldRoad &r : roads)
        if (r.path)
            for (const Vec3d &t : r.tip)
                box.merge(t.head<2>()), zlo = std::min(zlo, t.z()), zhi = std::max(zhi, t.z());
    if (!box.defined || layers == 0)
        return 0;
    const size_t nx = size_t(std::ceil(box.size().x() / Cell)) + 1, ny = size_t(std::ceil(box.size().y() / Cell)) + 1;
    const auto   cell = [&](const Vec3d &t) {
        return size_t(std::floor((t.x() - box.min.x()) / Cell)) * ny + size_t(std::floor((t.y() - box.min.y()) / Cell));
    };
    struct Reach { long di, dj; double h; };
    std::vector<Reach> kernel;
    const long         r = long(std::ceil(std::max(box.size().x(), box.size().y()) / Cell));
    for (long di = -r; di <= r; ++di)
        for (long dj = -r; dj <= r; ++dj) {
            const double dx = double(di) * Cell, dy = double(dj) * Cell;
            double       h  = std::numeric_limits<double>::infinity();
            for (const HeadBox &b : head.boxes) {
                if (b.nozzle)
                    continue;
                const double m = head.lateral_margin + 0.5 * Cell;
                if ((b.infinite_x || (dx >= b.min.x() - m && dx <= b.max.x() + m)) && (b.infinite_y || (dy >= b.min.y() - m && dy <= b.max.y() + m)))
                    h = std::min(h, b.min.z() - head.margin);
            }
            if (h < zhi - zlo)
                kernel.push_back({ di, dj, h });
        }
    if (kernel.empty())
        return 0;
    std::sort(kernel.begin(), kernel.end(), [](const Reach &a, const Reach &b) { return a.h < b.h; });
    const double kernel_min_h = kernel.front().h;
    struct Spot { size_t cell; double low, high; };
    std::vector<std::vector<const FieldRoad *>> laid(layers);
    for (const FieldRoad &rd : roads)
        if (rd.path)
            laid[std::min(rd.layer, layers - 1)].push_back(&rd);
    std::vector<std::vector<Spot>> spots(layers);
    const size_t chunks = std::min(layers, size_t(4 * tbb::this_task_arena::max_concurrency()));
    const auto   chunk_begin = [&](size_t c) { return c * layers / chunks; };
    const double none = -std::numeric_limits<double>::infinity();
    std::vector<std::vector<double>> tops(chunks + 1);
    tops[0].assign(nx * ny, none);
    tbb::parallel_for(tbb::blocked_range<size_t>(0, chunks, 1), [&](const tbb::blocked_range<size_t> &range) {
        for (size_t c = range.begin(); c < range.end(); ++c) {
            std::vector<double> &top = tops[c + 1];
            top.assign(nx * ny, none);
            for (size_t k = chunk_begin(c); k < chunk_begin(c + 1); ++k) {
                std::vector<Spot> &at = spots[k];
                for (const FieldRoad *rd : laid[k])
                    for (const Vec3d &t : rd->tip)
                        at.push_back({ cell(t), t.z(), t.z() });
                std::sort(at.begin(), at.end(), [](const Spot &a, const Spot &b) { return a.cell < b.cell; });
                size_t kept = 0;
                for (size_t i = 0; i < at.size(); ++i)
                    if (kept > 0 && at[kept - 1].cell == at[i].cell)
                        at[kept - 1].low = std::min(at[kept - 1].low, at[i].low), at[kept - 1].high = std::max(at[kept - 1].high, at[i].high);
                    else
                        at[kept++] = at[i];
                at.resize(kept);
                for (const Spot &s : at)
                    top[s.cell] = std::max(top[s.cell], s.high);
            }
        }
    });
    for (size_t c = 1; c < chunks; ++c)
        for (size_t i = 0; i < tops[c].size(); ++i)
            tops[c][i] = std::max(tops[c][i], tops[c - 1][i]);
    std::vector<size_t> conflicts(chunks, 0);
    tbb::parallel_for(tbb::blocked_range<size_t>(0, chunks, 1), [&](const tbb::blocked_range<size_t> &range) {
        for (size_t c = range.begin(); c < range.end(); ++c) {
            std::vector<double> &top = tops[c];
            double top_max = none;
            for (double v : top)
                if (v > top_max) top_max = v;
            const long lnx = long(nx), lny = long(ny);
            for (size_t k = chunk_begin(c); k < chunk_begin(c + 1); ++k) {
                for (const Spot &s : spots[k]) {
                    if (s.high > top[s.cell]) top[s.cell] = s.high;
                    if (s.high > top_max) top_max = s.high;
                }
                for (const Spot &s : spots[k]) {
                    const double thresh = s.low + head.contact_tolerance;
                    if (top_max - kernel_min_h <= thresh)
                        continue;
                    const long i = long(s.cell / ny), j = long(s.cell % ny);
                    for (const Reach &q : kernel) {
                        if (top_max - q.h <= thresh)
                            break;
                        const long ii = i + q.di, jj = j + q.dj;
                        if (ii < 0 || jj < 0 || ii >= lnx || jj >= lny)
                            continue;
                        if (top[size_t(ii) * ny + size_t(jj)] - q.h > thresh) {
                            ++conflicts[c];
                            break;
                        }
                    }
                }
            }
        }
    });
    return std::accumulate(conflicts.begin(), conflicts.end(), size_t(0));
}

TopRoads top_roads(const PrintRegionConfig &config)
{
    if (config.nonplanar_top_order.value != NonplanarTopOrder::Follow)
        return {};
    const InfillPattern pattern  = config.top_surface_pattern.value;
    const bool          separate = pattern == ipConcentric || pattern == ipMonotonicLine;
    return { separate || pattern == ipMonotonic, separate, pattern == ipMonotonic || pattern == ipMonotonicLine };
}

void link_roads(ExtrusionEntitiesPtr &roads, const ExPolygons *area, double fill_reach,
                const std::function<double(const Vec2d &)> &surface, bool join_tops, bool separate_tops)
{
    constexpr double LinkMax = 1.5, LinkWalls = 3.5, LinkRise = 0.3, LinkStep = 0.6, LinkBow = 0.05;
    for (size_t i = 1; i < roads.size(); ++i) {
        auto *prev = static_cast<ExtrusionPathConformal *>(roads[i - 1]);
        auto *next = static_cast<ExtrusionPathConformal *>(roads[i]);
        if (!join_tops && (prev->role() == erTopSolidInfill || next->role() == erTopSolidInfill))
            continue;
        if (separate_tops && prev->role() == erTopSolidInfill && next->role() == erTopSolidInfill)
            continue;
        const Point3 &a = prev->polyline.points.back(), &b = next->polyline.points.front();
        const Vec3d   d = unscale(b) - unscale(a);
        const bool   fills = prev->role() == erInternalInfill && next->role() == erInternalInfill;
        const double reach = is_perimeter(prev->role()) && is_perimeter(next->role()) ? LinkWalls :
                             fills                                                     ? std::max(LinkMax, fill_reach) :
                                                                                         LinkMax;
        if (d.head<2>().norm() > reach || std::abs(d.z()) > LinkRise || d.norm() < 1e-4)
            continue;
        if (area != nullptr) {
            bool over = true;
            for (double t = 0.15; t < 0.9 && over; t += 0.1) {
                const Point p((a.cast<double>() + t * (b - a).cast<double>()).head<2>().cast<coord_t>());
                over = std::any_of(area->begin(), area->end(), [&p](const ExPolygon &e) { return e.contains(p); });
            }
            if (!over)
                continue;
        }
        Points3 link{ a };
        if (surface) {
            const int n   = int(std::ceil(d.head<2>().norm() / LinkStep));
            double    bow = 0.;
            for (int k = 1; k < n; ++k) {
                const Vec3d  p = unscale(a) + d * (double(k) / n);
                const double z = surface(p.head<2>());
                bow            = std::max(bow, std::abs(z - p.z()));
                link.push_back(Point3::new_scale(p.x(), p.y(), z));
            }
            if (bow < LinkBow)
                link.resize(1);
        }
        next->polyline.points.insert(next->polyline.points.begin(), link.begin(), link.end());
        const auto extend = [&link](auto &values) {
            if (!values.empty()) {
                const auto front = values.front();
                values.insert(values.begin(), link.size(), front);
            }
        };
        extend(next->bead_height);
        extend(next->tool_axis);
        extend(next->bead_width);
    }
}

FieldOrder band_order_roads(std::vector<FieldRoad> &roads, size_t layers, double band, BandOrderStats *stats,
                            const std::vector<std::pair<Vec3d, Vec3d>> *precede, const std::vector<ExPolygons> *domains, bool top_rings, TopRoads tops)
{
    FieldOrder out;
    if (layers == 0)
        return out;
    std::vector<std::pair<size_t, size_t>> before;
    if (precede != nullptr && !precede->empty()) {
        const auto road_at = [&](const Vec3d &p) {
            size_t best = size_t(-1);
            double bd   = sqr(0.4);
            for (size_t r = 0; r < roads.size(); ++r) {
                const std::vector<Vec3d> &tip = roads[r].tip;
                if (!roads[r].path)
                    continue;
                for (size_t i = 0; i + 1 < tip.size(); ++i) {
                    const Vec3d  ab = tip[i + 1] - tip[i];
                    const double l2 = ab.head<2>().squaredNorm();
                    const double t  = l2 > 0. ? std::clamp((p - tip[i]).head<2>().dot(ab.head<2>()) / l2, 0., 1.) : 0.;
                    const Vec3d  q  = tip[i] + t * ab;
                    if (const double d = (q - p).head<2>().squaredNorm(); d < bd && std::abs(q.z() - p.z()) < 0.12)
                        bd = d, best = r;
                }
            }
            return best;
        };
        for (const auto &[hit, struck] : *precede)
            if (const size_t h = road_at(hit), s = road_at(struck); h != size_t(-1) && s != size_t(-1) && h != s)
                before.emplace_back(h, s);
    }
    std::unordered_map<const ExtrusionEntity *, size_t> road_of;
    const bool banded = std::isfinite(band) && band > 0.;
    double offset = 0.;
    if (banded) {
        std::array<size_t, 24> cuts {};
        tbb::parallel_for(size_t(0), cuts.size(), [&](size_t s) {
            const double o = band * double(s) / 24.;
            for (const FieldRoad &r : roads)
                if (r.path)
                    for (size_t i = 1; i < r.tip.size(); ++i)
                        cuts[s] += std::floor((r.tip[i].z() - o) / band) != std::floor((r.tip[i - 1].z() - o) / band);
        });
        offset = band * double(std::min_element(cuts.begin(), cuts.end()) - cuts.begin()) / 24.;
    }
    const auto band_of = [&](double z) { return banded ? long(std::floor((z - offset) / band)) : 0L; };
    std::map<std::pair<long, size_t>, ExtrusionEntitiesPtr> groups;
    size_t cut_roads = 0;
    for (FieldRoad &road : roads) {
        const size_t n = road.tip.size();
        if (!road.path || n < 2)
            continue;
        const size_t k = std::min(road.layer, layers - 1);
        if (banded) {
            const ExtrusionPathConformal &src = *road.path;
            ExtrusionPathConformal dense(src);
            dense.polyline.points.clear(), dense.bead_height.clear(), dense.tool_axis.clear(), dense.bead_width.clear();
            std::vector<Vec3d> tips;
            const auto push = [&](size_t i, size_t j, double t) {
                const Point3 &a = src.polyline.points[i], &b = src.polyline.points[j];
                dense.polyline.points.emplace_back(Point3((a.cast<double>() + t * (b - a).cast<double>()).cast<coord_t>()));
                tips.push_back(road.tip[i] + t * (road.tip[j] - road.tip[i]));
                if (!src.bead_height.empty()) dense.bead_height.push_back(float((1. - t) * src.bead_height[i] + t * src.bead_height[j]));
                if (!src.tool_axis.empty()) dense.tool_axis.push_back(((1.f - float(t)) * src.tool_axis[i] + float(t) * src.tool_axis[j]).normalized());
                if (!src.bead_width.empty()) dense.bead_width.push_back(float((1. - t) * src.bead_width[i] + t * src.bead_width[j]));
            };
            for (size_t i = 0; i < n; ++i) {
                push(i, i, 0.);
                if (i + 1 == n)
                    break;
                const double za = road.tip[i].z(), zb = road.tip[i + 1].z();
                long         ba = band_of(za), bb = band_of(zb);
                for (long b = std::min(ba, bb) + 1; b <= std::max(ba, bb); ++b) {
                    const double zc = offset + double(b) * band;
                    const double t  = (zc - za) / (zb - za);
                    if (t > 1e-6 && t < 1. - 1e-6)
                        push(i, i + 1, t);
                }
            }
            if (tips.size() > n) {
                *road.path = std::move(dense);
                road.tip   = std::move(tips);
            }
        }
        const size_t m = road.tip.size();
        std::vector<std::pair<size_t, size_t>> runs;
        const auto seg_band = [&](size_t i) { return band_of(0.5 * (road.tip[i].z() + road.tip[i + 1].z())); };
        for (size_t s = 0; s + 1 < m;) {
            size_t e = s + 1;
            while (e + 1 < m && seg_band(e) == seg_band(s))
                ++e;
            if (!runs.empty() && e - s < 2)
                runs.back().second = e;
            else
                runs.emplace_back(s, e);
            s = e;
        }
        const size_t ri = size_t(&road - roads.data());
        if (runs.size() <= 1) {
            road_of[road.path.get()] = ri;
            groups[{ m >= 2 ? seg_band(0) : band_of(road.tip.front().z()), k }].push_back(road.path.release());
            continue;
        }
        ++cut_roads;
        for (const auto &[s0, e0] : runs) {
            ExtrusionEntity *piece = field_sub_path(*road.path, s0, e0);
            road_of[piece] = ri;
            groups[{ seg_band(s0), k }].push_back(piece);
        }
        road.path.reset();
    }
    const auto mean_z = [](const ExtrusionEntity *e) {
        const auto &pts = static_cast<const ExtrusionPathConformal *>(e)->polyline.points;
        double      s   = 0.;
        for (const Point3 &p : pts)
            s += unscale<double>(p.z());
        return s / double(std::max<size_t>(1, pts.size()));
    };
    Point3 pos(0, 0, 0);
    bool   placed = false;
    long   last_band = std::numeric_limits<long>::min();
    size_t bands = 0;
    struct IslandPlan
    {
        double                                         min_z = std::numeric_limits<double>::infinity();
        Vec2d                                          center = Vec2d::Zero();
        bool                                           is_support_bucket = false;
        std::array<ExtrusionEntitiesPtr, 4>            sets;
        std::array<std::vector<double>, 4>             zs;
        std::array<size_t, 4>                          chosen { 2, 3, 1, 0 };
        bool                                           pair_walls = false;
    };
    struct Parts
    {
        size_t                       layer;
        const ExtrusionEntitiesPtr  *entities;
        std::vector<IslandPlan>      islands;
    };
    std::vector<Parts> parts;
    parts.reserve(groups.size());
    for (const auto &[key, entities] : groups) {
        if (key.first != last_band)
            ++bands, last_band = key.first;
        parts.push_back({ key.second, &entities });
    }
    tbb::parallel_for(tbb::blocked_range<size_t>(0, parts.size(), 1), [&](const tbb::blocked_range<size_t> &range) {
        constexpr double Reach = 0.55, Rise = 0.03;
        const auto cell_key = [](double x, double y) {
            return (int64_t(std::floor(x / Reach)) << 32) ^ (int64_t(std::floor(y / Reach)) & 0xffffffff);
        };
        auto sample_entity = [&](const ExtrusionEntity *e, std::unordered_map<int64_t, std::vector<Vec3d>> &dst) {
            const auto &pl = static_cast<const ExtrusionPathConformal *>(e)->polyline.points;
            for (size_t i = 1; i < pl.size(); ++i) {
                const Vec3d a = unscale(pl[i - 1]), b = unscale(pl[i]);
                const int   m = std::max(1, int(std::ceil((b - a).head<2>().norm() / 0.25)));
                for (int j = 0; j <= m; ++j) {
                    const Vec3d q = a + (b - a) * (double(j) / m);
                    dst[cell_key(q.x(), q.y())].push_back(q);
                }
            }
        };
        auto count_conflicts = [&](const std::unordered_map<int64_t, std::vector<Vec3d>> &pa,
                                   const std::unordered_map<int64_t, std::vector<Vec3d>> &pb) {
            size_t n = 0;
            for (const auto &[k, list] : pb)
                for (const Vec3d &q : list) {
                    bool hit = false;
                    for (int dx = -1; dx <= 1 && !hit; ++dx)
                        for (int dy = -1; dy <= 1 && !hit; ++dy)
                            if (auto it = pa.find(cell_key(q.x() + dx * Reach, q.y() + dy * Reach)); it != pa.end())
                                for (const Vec3d &p : it->second)
                                    if ((p - q).head<2>().squaredNorm() < Reach * Reach && p.z() > q.z() + Rise) {
                                        hit = true;
                                        break;
                                    }
                    n += hit;
                }
            return n;
        };
        for (size_t g = range.begin(); g < range.end(); ++g) {
            const ExtrusionEntitiesPtr &ents  = *parts[g].entities;
            const size_t                layer = parts[g].layer;
            const ExPolygons           *dom   = domains != nullptr && layer < domains->size() ? &(*domains)[layer] : nullptr;
            const size_t                M     = dom != nullptr ? dom->size() : 0;

            std::vector<size_t> bucket(ents.size(), 0);
            size_t              num_buckets = 1;
            if (M >= 2) {
                std::vector<BoundingBox> bbs(M);
                for (size_t m = 0; m < M; ++m)
                    bbs[m] = get_extents((*dom)[m].contour);
                const coord_t pad = coord_t(scale_(0.6));
                num_buckets = M + 1;
                for (size_t ei = 0; ei < ents.size(); ++ei) {
                    const ExtrusionEntity *e = ents[ei];
                    if (is_support(e->role())) {
                        bucket[ei] = M;
                        continue;
                    }
                    const auto &pts = static_cast<const ExtrusionPathConformal *>(e)->polyline.points;
                    const std::array<Point, 3> probes {
                        pts[pts.size() / 2].to_point(),
                        pts.front().to_point(),
                        pts.back().to_point()
                    };
                    size_t assigned = M;
                    for (const Point &p : probes) {
                        for (size_t m = 0; m < M; ++m)
                            if (bbs[m].contains(p) && (*dom)[m].contains(p)) {
                                assigned = m;
                                break;
                            }
                        if (assigned < M)
                            break;
                    }
                    if (assigned == M) {
                        double best_d2 = double(pad) * double(pad);
                        const Point &p = probes[0];
                        for (size_t m = 0; m < M; ++m) {
                            BoundingBox inf = bbs[m];
                            inf.offset(pad);
                            if (!inf.contains(p))
                                continue;
                            auto check_poly = [&](const Polygon &poly) {
                                const Points &vp = poly.points;
                                for (size_t k = 0; k < vp.size(); ++k) {
                                    const Vec2d a = vp[k].cast<double>();
                                    const Vec2d b = vp[(k + 1) % vp.size()].cast<double>();
                                    const Vec2d ab = b - a;
                                    const double l2 = ab.squaredNorm();
                                    const double t = l2 > 0. ? std::clamp((p.cast<double>() - a).dot(ab) / l2, 0., 1.) : 0.;
                                    const double d2 = (a + t * ab - p.cast<double>()).squaredNorm();
                                    if (d2 < best_d2) {
                                        best_d2 = d2;
                                        assigned = m;
                                    }
                                }
                            };
                            check_poly((*dom)[m].contour);
                            for (const Polygon &h : (*dom)[m].holes)
                                check_poly(h);
                        }
                    }
                    bucket[ei] = assigned;
                }
                std::vector<size_t> parent(M);
                std::iota(parent.begin(), parent.end(), 0);
                auto find_root = [&](size_t x) {
                    while (parent[x] != x)
                        x = parent[x] = parent[parent[x]];
                    return x;
                };
                std::unordered_map<int64_t, std::vector<std::pair<Vec3d, size_t>>> grid;
                for (size_t ei = 0; ei < ents.size(); ++ei) {
                    if (bucket[ei] >= M)
                        continue;
                    const auto &pl = static_cast<const ExtrusionPathConformal *>(ents[ei])->polyline.points;
                    for (size_t i = 1; i < pl.size(); ++i) {
                        const Vec3d a = unscale(pl[i - 1]), b = unscale(pl[i]);
                        const int   s = std::max(1, int(std::ceil((b - a).head<2>().norm() / 0.25)));
                        for (int j = 0; j <= s; ++j) {
                            const Vec3d q = a + (b - a) * (double(j) / s);
                            grid[cell_key(q.x(), q.y())].emplace_back(q, bucket[ei]);
                        }
                    }
                }
                for (const auto &[k, list] : grid)
                    for (const auto &[q, bq] : list)
                        for (int dx = -1; dx <= 1; ++dx)
                            for (int dy = -1; dy <= 1; ++dy)
                                if (auto it = grid.find(cell_key(q.x() + dx * Reach, q.y() + dy * Reach)); it != grid.end())
                                    for (const auto &[p, bp] : it->second)
                                        if (find_root(bp) != find_root(bq) &&
                                            (p - q).head<2>().squaredNorm() < Reach * Reach &&
                                            std::abs(p.z() - q.z()) > Rise)
                                            parent[find_root(bp)] = find_root(bq);
                for (size_t ei = 0; ei < ents.size(); ++ei)
                    if (bucket[ei] < M)
                        bucket[ei] = find_root(bucket[ei]);
            }

            std::vector<size_t> remap(num_buckets, size_t(-1));
            std::vector<IslandPlan> islands;
            for (size_t ei = 0; ei < ents.size(); ++ei) {
                const size_t b = bucket[ei];
                if (remap[b] == size_t(-1)) {
                    remap[b] = islands.size();
                    islands.emplace_back();
                    islands.back().is_support_bucket = (M >= 2 && b == M);
                }
                IslandPlan &isl = islands[remap[b]];
                ExtrusionEntity *e = ents[ei];
                const size_t role_idx = e->role() == erExternalPerimeter ? 0 : is_perimeter(e->role()) ? 1 : is_solid_infill(e->role()) ? 2 : 3;
                const double ez = mean_z(e);
                isl.sets[role_idx].push_back(e);
                isl.zs[role_idx].push_back(ez);
                isl.min_z = std::min(isl.min_z, ez);
            }

            for (IslandPlan &isl : islands) {
                BoundingBox bb;
                for (size_t si = 0; si < 4; ++si)
                    for (const ExtrusionEntity *e : isl.sets[si])
                        for (const Point3 &p : static_cast<const ExtrusionPathConformal *>(e)->polyline.points)
                            bb.merge(p.to_point());
                if (bb.defined)
                    isl.center = 0.5 * (bb.min.cast<double>() + bb.max.cast<double>());

                const size_t active_sets = size_t(std::count_if(isl.sets.begin(), isl.sets.end(), [](const ExtrusionEntitiesPtr &p) { return !p.empty(); }));
                if (active_sets > 1) {
                    std::array<std::unordered_map<int64_t, std::vector<Vec3d>>, 4> pts;
                    for (size_t si = 0; si < 4; ++si)
                        for (const ExtrusionEntity *e : isl.sets[si])
                            sample_entity(e, pts[si]);
                    std::array<std::array<size_t, 4>, 4> c {};
                    for (size_t x = 0; x < 4; ++x)
                        for (size_t y = 0; y < 4; ++y)
                            if (x != y && !isl.sets[x].empty() && !isl.sets[y].empty())
                                c[x][y] = count_conflicts(pts[x], pts[y]);
                    auto perm_cost = [&c](const std::array<size_t, 4> &p) {
                        size_t n = 0;
                        for (size_t x = 0; x < 4; ++x)
                            for (size_t y = x + 1; y < 4; ++y)
                                n += c[p[x]][p[y]];
                        return n;
                    };
                    std::array<size_t, 4> best_perm { 2, 3, 1, 0 };
                    size_t best = perm_cost(best_perm);
                    if (best > 0) {
                        std::array<size_t, 4> perm { 0, 1, 2, 3 };
                        do {
                            const size_t n = perm_cost(perm);
                            if (n < best)
                                best = n, best_perm = perm;
                        } while (std::next_permutation(perm.begin(), perm.end()));
                    }
                    isl.chosen = best_perm;
                    isl.pair_walls = c[1][0] == 0 && c[0][1] == 0 && !isl.sets[0].empty() && !isl.sets[1].empty() &&
                                     (isl.sets[0].size() + isl.sets[1].size() >= 3);
                }
            }
            parts[g].islands = std::move(islands);
        }
    });
    auto optimize_step = [&tops](std::vector<std::vector<ExtrusionEntity *>> &chains, const Vec2d &start_pos, bool has_start, bool reversible,
                            const Vec2d &end_pos, bool has_end, double exit_free, double exit_penalty) {
        const size_t n = chains.size();
        if (n == 0)
            return;
        struct Item {
            std::vector<ExtrusionEntity *> ents;
            Vec2d                          in;
            Vec2d                          out;
            bool                           rev;
        };
        auto entry_xy = [](const std::vector<ExtrusionEntity *> &v) -> Vec2d {
            const Point3 &p = static_cast<const ExtrusionPathConformal *>(v.front())->polyline.points.front();
            return Vec2d(double(p.x()), double(p.y()));
        };
        auto exit_xy = [](const std::vector<ExtrusionEntity *> &v) -> Vec2d {
            const Point3 &p = static_cast<const ExtrusionPathConformal *>(v.back())->polyline.points.back();
            return Vec2d(double(p.x()), double(p.y()));
        };
        auto flip_item = [](Item &it) {
            std::reverse(it.ents.begin(), it.ents.end());
            for (ExtrusionEntity *e : it.ents)
                e->reverse();
            std::swap(it.in, it.out);
        };
        auto exit_hop = [has_end, &end_pos, exit_free, exit_penalty](const Vec2d &from) {
            if (!has_end)
                return 0.;
            const double d = (end_pos - from).norm();
            return d >= exit_free ? d + exit_penalty : d;
        };
        std::vector<Item> items;
        items.reserve(n);
        for (auto &ch : chains) {
            bool can_rev = reversible && std::all_of(ch.begin(), ch.end(), [&tops](const ExtrusionEntity *e) {
                return !is_perimeter(e->role()) && e->can_reverse() && !(tops.one_way && e->role() == erTopSolidInfill);
            });
            const Vec2d in_xy  = entry_xy(ch);
            const Vec2d out_xy = exit_xy(ch);
            Item it { std::move(ch), in_xy, out_xy, can_rev };
            if (it.rev) {
                const coord_t z0 = static_cast<const ExtrusionPathConformal *>(it.ents.front())->polyline.points.front().z();
                const coord_t z1 = static_cast<const ExtrusionPathConformal *>(it.ents.back())->polyline.points.back().z();
                if (z0 > z1 + scale_(0.2)) {
                    flip_item(it);
                    it.rev = false;
                } else if (z1 > z0 + scale_(0.2)) {
                    it.rev = false;
                }
            }
            items.push_back(std::move(it));
        }
        if (n == 1) {
            if (items[0].rev && has_end) {
                const double c0 = (has_start ? (items[0].in - start_pos).norm() : 0.) + exit_hop(items[0].out);
                const double c1 = (has_start ? (items[0].out - start_pos).norm() : 0.) + exit_hop(items[0].in);
                if (c1 + scale_(0.02) < c0)
                    flip_item(items[0]);
            } else if (items[0].rev && has_start) {
                if ((items[0].out - start_pos).squaredNorm() < (items[0].in - start_pos).squaredNorm())
                    flip_item(items[0]);
            }
            chains[0] = std::move(items[0].ents);
            return;
        }
        std::vector<Item> ordered;
        ordered.reserve(n);
        std::vector<bool> used(n, false);
        Vec2d cur = start_pos;
        bool  placed_cur = has_start;
        for (size_t step = 0; step < n; ++step) {
            size_t best = 0;
            bool   flip = false;
            double bd   = std::numeric_limits<double>::infinity();
            for (size_t q = 0; q < n; ++q) {
                if (used[q])
                    continue;
                const double d0 = placed_cur ? (items[q].in - cur).squaredNorm() : 0.;
                if (d0 < bd)
                    bd = d0, best = q, flip = false;
                if (placed_cur && items[q].rev) {
                    const double d1 = (items[q].out - cur).squaredNorm();
                    if (d1 < bd)
                        bd = d1, best = q, flip = true;
                }
            }
            used[best] = true;
            if (flip)
                flip_item(items[best]);
            cur = items[best].out;
            placed_cur = true;
            ordered.push_back(std::move(items[best]));
        }
        constexpr size_t reach = 48;
        constexpr size_t longest_run = 3;
        const double min_gain = scale_(0.02);
        auto hop = [](const Vec2d &a, const Vec2d &b) { return (b - a).norm(); };
        auto turn_run = [&ordered, &flip_item](size_t first, size_t last) {
            std::reverse(ordered.begin() + first, ordered.begin() + last + 1);
            for (size_t i = first; i <= last; ++i)
                flip_item(ordered[i]);
        };
        for (int pass = 0; pass < 3; ++pass) {
            bool improved = false;
            for (size_t first = 0; first < n; ++first) {
                if (!has_start && first == 0)
                    continue;
                const Vec2d from = first > 0 ? ordered[first - 1].out : start_pos;
                const double entry = hop(from, ordered[first].in);
                double best_gain = min_gain;
                size_t best_last = n;
                for (size_t last = first; last < std::min(n, first + reach) && ordered[last].rev; ++last) {
                    const double next_old = last + 1 < n ? hop(ordered[last].out, ordered[last + 1].in) : exit_hop(ordered[last].out);
                    const double next_new = last + 1 < n ? hop(ordered[first].in, ordered[last + 1].in) : exit_hop(ordered[first].in);
                    const double gain = entry + next_old - hop(from, ordered[last].out) - next_new;
                    if (gain > best_gain)
                        best_gain = gain, best_last = last;
                }
                if (best_last < n) {
                    turn_run(first, best_last);
                    improved = true;
                }
            }
            for (size_t run = 1; run <= longest_run; ++run)
                for (size_t first = 0; first + run <= n; ++first) {
                    const size_t last = first + run - 1;
                    const bool has_prev = first > 0 || has_start;
                    const Vec2d prev_pt = first > 0 ? ordered[first - 1].out : start_pos;
                    const double cut_in  = has_prev ? hop(prev_pt, ordered[first].in) : 0.;
                    const double cut_out = last + 1 < n ? hop(ordered[last].out, ordered[last + 1].in) : exit_hop(ordered[last].out);
                    const double bridge  = last + 1 < n ? (has_prev ? hop(prev_pt, ordered[last + 1].in) : 0.) : (has_prev ? exit_hop(prev_pt) : 0.);
                    const double saved   = cut_in + cut_out - bridge;
                    const bool turnable  = std::all_of(ordered.begin() + first, ordered.begin() + last + 1, [](const Item &it) { return it.rev; });
                    double best_gain = min_gain;
                    size_t best_pos  = n + 1;
                    bool   best_turn = false;
                    const size_t lo = first > reach ? first - reach : 0;
                    const size_t hi = std::min(n, last + reach);
                    for (size_t pos_idx = lo; pos_idx <= hi; ++pos_idx) {
                        if (pos_idx >= first && pos_idx <= last + 1)
                            continue;
                        const bool ins_has_prev = pos_idx > 0 || has_start;
                        const Vec2d ins_prev = pos_idx > 0 ? ordered[pos_idx - 1].out : start_pos;
                        const double old_edge = pos_idx < n ? (ins_has_prev ? hop(ins_prev, ordered[pos_idx].in) : 0.) : (ins_has_prev ? exit_hop(ins_prev) : 0.);
                        const double open = saved + old_edge;
                        const double cost_s = (ins_has_prev ? hop(ins_prev, ordered[first].in) : 0.) +
                                              (pos_idx < n ? hop(ordered[last].out, ordered[pos_idx].in) : exit_hop(ordered[last].out));
                        const double gain_s = open - cost_s;
                        double gain_t = -1.;
                        if (turnable) {
                            const double cost_t = (ins_has_prev ? hop(ins_prev, ordered[last].out) : 0.) +
                                                  (pos_idx < n ? hop(ordered[first].in, ordered[pos_idx].in) : exit_hop(ordered[first].in));
                            gain_t = open - cost_t;
                        }
                        if (std::max(gain_s, gain_t) > best_gain) {
                            best_gain = std::max(gain_s, gain_t);
                            best_pos  = pos_idx;
                            best_turn = gain_t > gain_s;
                        }
                    }
                    if (best_pos > n)
                        continue;
                    if (best_turn)
                        turn_run(first, last);
                    if (best_pos > last + 1)
                        std::rotate(ordered.begin() + first, ordered.begin() + last + 1, ordered.begin() + best_pos);
                    else
                        std::rotate(ordered.begin() + best_pos, ordered.begin() + first, ordered.begin() + last + 1);
                    improved = true;
                }
            if (!improved)
                break;
        }
        chains.clear();
        chains.reserve(n);
        for (auto &it : ordered)
            chains.push_back(std::move(it.ents));
    };
    out.groups.resize(parts.size());
    for (size_t g = 0; g < parts.size(); ++g) {
        ExtrusionEntityCollection &group = out.groups[g];
        out.group_layers.push_back(parts[g].layer);
        auto &islands = parts[g].islands;
        std::vector<size_t> island_order;
        island_order.reserve(islands.size());
        std::vector<size_t> part_islands, support_islands;
        for (size_t ii = 0; ii < islands.size(); ++ii)
            (islands[ii].is_support_bucket ? support_islands : part_islands).push_back(ii);
        std::stable_sort(part_islands.begin(), part_islands.end(), [&](size_t a, size_t b) { return islands[a].min_z < islands[b].min_z; });
        for (size_t s = 0; s < part_islands.size();) {
            size_t e = s + 1;
            while (e < part_islands.size() && islands[part_islands[e]].min_z < islands[part_islands[s]].min_z + 0.5)
                ++e;
            std::vector<size_t> rem(part_islands.begin() + s, part_islands.begin() + e);
            Vec2d cur = pos.to_point().cast<double>();
            bool  has_cur = placed;
            while (!rem.empty()) {
                size_t best = 0;
                double bd = std::numeric_limits<double>::infinity();
                for (size_t q = 0; q < rem.size(); ++q) {
                    const double d = has_cur ? (islands[rem[q]].center - cur).squaredNorm() : 0.;
                    if (d < bd)
                        bd = d, best = q;
                }
                island_order.push_back(rem[best]);
                cur = islands[rem[best]].center;
                has_cur = true;
                rem.erase(rem.begin() + std::ptrdiff_t(best));
            }
            s = e;
        }
        for (size_t ii : support_islands)
            island_order.push_back(ii);

        const size_t layer = parts[g].layer;
        const ExPolygons *dom = domains != nullptr && layer < domains->size() ? &(*domains)[layer] : nullptr;

        auto emit_role_chains = [&](std::vector<std::pair<double, std::vector<ExtrusionEntity *>>> &left, bool reversible,
                                    const Vec2d &end_pos, bool has_end, double exit_free, double exit_penalty) {
            std::stable_sort(left.begin(), left.end(), [](const auto &a, const auto &b) { return a.first < b.first; });
            for (size_t s = 0; s < left.size();) {
                size_t e = s + 1;
                while (e < left.size() && left[e].first < left[s].first + 0.1)
                    ++e;
                std::vector<std::vector<ExtrusionEntity *>> step;
                step.reserve(e - s);
                for (size_t q = s; q < e; ++q)
                    step.push_back(std::move(left[q].second));
                const bool last_bucket = (e == left.size());
                optimize_step(step, Vec2d(double(pos.x()), double(pos.y())), placed, reversible,
                              end_pos, has_end && last_bucket, exit_free, exit_penalty);
                for (auto &ch : step)
                    for (ExtrusionEntity *pick : ch) {
                        pos    = static_cast<ExtrusionPathConformal *>(pick)->polyline.points.back();
                        placed = true;
                        group.entities.push_back(pick);
                    }
                s = e;
            }
        };

        for (size_t ord_idx = 0; ord_idx < island_order.size(); ++ord_idx) {
            IslandPlan &isl = islands[island_order[ord_idx]];
            auto next_anchor = [&](size_t next_ci, Vec2d &anchor, double &exit_free, double &exit_penalty) -> bool {
                for (size_t c = next_ci; c < 4; ++c) {
                    const size_t r = isl.chosen[c];
                    if (isl.sets[r].empty())
                        continue;
                    if (isl.sets[r].size() == 1) {
                        const Point3 &p = static_cast<const ExtrusionPathConformal *>(isl.sets[r][0])->polyline.points.front();
                        anchor = Vec2d(double(p.x()), double(p.y()));
                        exit_free = (r <= 1) ? scale_(1.95) : std::numeric_limits<double>::max();
                        exit_penalty = (r <= 1) ? scale_(50.) : 0.;
                        return true;
                    }
                    return false;
                }
                if (ord_idx + 1 < island_order.size()) {
                    anchor = islands[island_order[ord_idx + 1]].center;
                    exit_free = std::numeric_limits<double>::max();
                    exit_penalty = 0.;
                    return true;
                }
                return false;
            };
            ExtrusionEntitiesPtr waves, walls;
            std::vector<double>  wall_zs;
            for (size_t i = 0; i < isl.sets[1].size(); ++i) {
                ExtrusionEntity *e = isl.sets[1][i];
                if (static_cast<const ExtrusionPathConformal *>(e)->wave_overhang) {
                    waves.push_back(e);
                } else {
                    walls.push_back(e);
                    wall_zs.push_back(isl.zs[1][i]);
                }
            }
            isl.sets[1] = std::move(walls);
            isl.zs[1]   = std::move(wall_zs);
            for (size_t ci = 0; ci < 4; ++ci) {
                const size_t part = isl.chosen[ci];
                if (part <= 1) {
                    for (ExtrusionEntity *e : waves) {
                        pos    = static_cast<ExtrusionPathConformal *>(e)->polyline.points.back();
                        placed = true;
                        group.entities.push_back(e);
                    }
                    waves.clear();
                }
                if (isl.pair_walls && part == 1 && ci + 1 < 4 && isl.chosen[ci + 1] == 0) {
                    const ExtrusionEntitiesPtr &outers = isl.sets[0];
                    const ExtrusionEntitiesPtr &inners = isl.sets[1];
                    struct WallChain {
                        double                         z;
                        std::vector<ExtrusionEntity *> ents;
                    };
                    std::vector<WallChain> chains;
                    chains.reserve(outers.size() + inners.size());
                    for (size_t oi = 0; oi < outers.size(); ++oi)
                        chains.push_back({ isl.zs[0][oi], { outers[oi] } });
                    std::vector<bool> used_in(inners.size(), false);
                    const double max_pair_d2 = sqr(scale_(2.0));
                    for (int round = 0; round < 4; ++round) {
                        struct Match { double d2; size_t ii; size_t ci; };
                        std::vector<Match> matches;
                        for (size_t k = 0; k < inners.size(); ++k) {
                            if (used_in[k])
                                continue;
                            const Point in_end = static_cast<const ExtrusionPathConformal *>(inners[k])->polyline.points.back().to_point();
                            const double iz = isl.zs[1][k];
                            for (size_t c = 0; c < chains.size(); ++c) {
                                if (std::abs(iz - chains[c].z) > 0.1)
                                    continue;
                                const Point ch_start = static_cast<const ExtrusionPathConformal *>(chains[c].ents.front())->polyline.points.front().to_point();
                                const double d2 = (ch_start - in_end).cast<double>().squaredNorm();
                                if (d2 >= max_pair_d2)
                                    continue;
                                if (dom != nullptr) {
                                    const Point mid((in_end.x() + ch_start.x()) / 2, (in_end.y() + ch_start.y()) / 2);
                                    if (!std::any_of(dom->begin(), dom->end(), [&mid](const ExPolygon &ep) { return ep.contains(mid); }))
                                        continue;
                                }
                                matches.push_back({ d2, k, c });
                            }
                        }
                        if (matches.empty())
                            break;
                        std::sort(matches.begin(), matches.end(), [](const Match &a, const Match &b) { return a.d2 < b.d2; });
                        std::vector<bool> chain_taken(chains.size(), false);
                        bool any = false;
                        for (const Match &m : matches) {
                            if (used_in[m.ii] || chain_taken[m.ci])
                                continue;
                            used_in[m.ii] = true;
                            chain_taken[m.ci] = true;
                            chains[m.ci].ents.insert(chains[m.ci].ents.begin(), inners[m.ii]);
                            chains[m.ci].z = std::min(chains[m.ci].z, isl.zs[1][m.ii]);
                            any = true;
                        }
                        if (!any)
                            break;
                    }
                    for (size_t k = 0; k < inners.size(); ++k)
                        if (!used_in[k])
                            chains.push_back({ isl.zs[1][k], { inners[k] } });
                    std::vector<std::pair<double, std::vector<ExtrusionEntity *>>> left;
                    left.reserve(chains.size());
                    for (auto &ch : chains)
                        left.emplace_back(ch.z, std::move(ch.ents));
                    Vec2d anchor = Vec2d::Zero();
                    double ef = std::numeric_limits<double>::max(), ep = 0.;
                    const bool has_end = next_anchor(ci + 2, anchor, ef, ep);
                    emit_role_chains(left, false, anchor, has_end, ef, ep);
                    ++ci;
                    continue;
                }
                std::vector<std::pair<double, std::vector<ExtrusionEntity *>>> left;
                left.reserve(isl.sets[part].size());
                const double touch_d2 = sqr(scale_(0.02));
                std::pair<double, std::vector<ExtrusionEntity *>> ordered_tops{ std::numeric_limits<double>::infinity(), {} };
                for (size_t i = 0; i < isl.sets[part].size(); ++i) {
                    ExtrusionEntity *cur_e = isl.sets[part][i];
                    const double     cur_z = isl.zs[part][i];
                    if (tops.keep_order && cur_e->role() == erTopSolidInfill) {
                        ordered_tops.first = std::min(ordered_tops.first, cur_z);
                        ordered_tops.second.push_back(cur_e);
                        continue;
                    }
                    if (!left.empty()) {
                        ExtrusionEntity *prev_e = left.back().second.back();
                        const Point3 &pb = static_cast<const ExtrusionPathConformal *>(prev_e)->polyline.points.back();
                        const Point3 &cf = static_cast<const ExtrusionPathConformal *>(cur_e)->polyline.points.front();
                        if (prev_e->role() == cur_e->role() &&
                            (cf - pb).cast<double>().head<2>().squaredNorm() < touch_d2 &&
                            std::abs(unscale<double>(cf.z() - pb.z())) < 0.05 &&
                            std::abs(cur_z - left.back().first) < 0.08) {
                            left.back().second.push_back(cur_e);
                            continue;
                        }
                    }
                    left.emplace_back(cur_z, std::vector<ExtrusionEntity *>{ cur_e });
                }
                if (!ordered_tops.second.empty())
                    left.push_back(std::move(ordered_tops));
                Vec2d anchor = Vec2d::Zero();
                double ef = std::numeric_limits<double>::max(), ep = 0.;
                const bool has_end = next_anchor(ci + 1, anchor, ef, ep);
                emit_role_chains(left, part >= 2, anchor, has_end, ef, ep);
            }
        }
    }
    tbb::parallel_for(tbb::blocked_range<size_t>(0, parts.size(), 1), [&](const tbb::blocked_range<size_t> &range) {
        for (size_t g = range.begin(); g < range.end(); ++g) {
            ExtrusionEntityCollection &group = out.groups[g];
            for (const auto &[h, s] : before) {
                auto &v = group.entities;
                const auto road_is = [&](size_t r) { return [&road_of, r](const ExtrusionEntity *e) { auto it = road_of.find(e); return it != road_of.end() && it->second == r; }; };
                const auto first_s = std::find_if(v.begin(), v.end(), road_is(s));
                if (first_s == v.end())
                    continue;
                ExtrusionEntitiesPtr moved;
                std::copy_if(first_s, v.end(), std::back_inserter(moved), road_is(h));
                if (moved.empty())
                    continue;
                v.erase(std::remove_if(first_s, v.end(), road_is(h)), v.end());
                v.insert(std::find_if(v.begin(), v.end(), road_is(s)), moved.begin(), moved.end());
            }
            constexpr double SimplifyTolerance = 0.01;
            for (ExtrusionEntity *e : group.entities)
                static_cast<ExtrusionPathConformal *>(e)->simplify(SimplifyTolerance);
            const size_t layer = parts[g].layer;
            const ExPolygons *islands = domains != nullptr && layer < domains->size() ? &(*domains)[layer] : nullptr;
            if (top_rings)
                order_top_rings(group.entities, islands);
            link_roads(group.entities, islands, 0., {}, !top_rings, tops.separate);
        }
    });
    if (stats) {
        stats->band      = band;
        stats->offset    = offset;
        stats->bands     = bands;
        stats->groups    = out.groups.size();
        stats->cut_roads = cut_roads;
    }
    return out;
}

}
