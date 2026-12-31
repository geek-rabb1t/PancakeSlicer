#include "RingOrder.hpp"

#include "ShellSeams.hpp"
#include "libslic3r/libslic3r.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <memory>
#include <utility>

namespace Slic3r::Nonplanar {

namespace {

constexpr double Inf = std::numeric_limits<double>::infinity();

double curved_climb(const ExtrusionEntitiesPtr &pieces)
{
    constexpr double Step = 1., Grade = 0.03, Turn = 0.025;
    std::vector<Vec3d> at;
    double             left = 0.;
    for (const ExtrusionEntity *e : pieces) {
        const Points3 &pts = static_cast<const ExtrusionPathConformal *>(e)->polyline.points;
        for (size_t i = 1; i < pts.size(); ++i) {
            const Vec3d  a = unscale(pts[i - 1]), b = unscale(pts[i]);
            const double l = (b - a).head<2>().norm();
            double       s = left;
            for (; s < l; s += Step)
                at.push_back(a + (b - a) * (s / l));
            left = s - l;
        }
    }
    double sum = 0.;
    for (size_t i = 2; i + 2 < at.size(); ++i) {
        const Vec3d  u = at[i] - at[i - 2], v = at[i + 2] - at[i];
        const double grade = (u.z() + v.z()) / (4. * Step);
        if (std::abs(grade) > Grade && std::abs(std::atan2(cross2(Vec2d(u.head<2>()), Vec2d(v.head<2>())), u.head<2>().dot(v.head<2>()))) > Turn)
            sum += grade > 0. ? Step : -Step;
    }
    return sum;
}

ExtrusionPathConformal *path_between(const ExtrusionPathConformal &path, double from, double to)
{
    const Points3 &pts    = path.polyline.points;
    const bool     widths = path.bead_width.size() == pts.size();
    PathRun        out;
    const auto     add = [&](size_t i, double t) {
        const Vec3d q = t <= 0. ? unscale(pts[i]) : Vec3d(unscale(pts[i]) + t * (unscale(pts[i + 1]) - unscale(pts[i])));
        out.pts.emplace_back(t <= 0. ? pts[i] : Point3(coord_t(scale_(q.x())), coord_t(scale_(q.y())), coord_t(scale_(q.z()))));
        const size_t j = t <= 0. ? i : i + 1;
        out.heights.push_back(path.bead_height[i] + float(t) * (path.bead_height[j] - path.bead_height[i]));
        if (widths)
            out.widths.push_back(path.bead_width[i] + float(t) * (path.bead_width[j] - path.bead_width[i]));
    };
    double done = 0.;
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
        const double l = (unscale(pts[i + 1]) - unscale(pts[i])).head<2>().norm();
        if (done >= to)
            break;
        if (done + l > from) {
            if (out.pts.empty())
                add(i, done < from ? (from - done) / l : 0.);
            if (done + l > to)
                add(i, (to - done) / l);
            else
                add(i + 1, 0.);
        }
        done += l;
    }
    if (out.pts.size() < 2)
        return nullptr;
    auto *piece                 = new ExtrusionPathConformal(path);
    piece->polyline.points      = std::move(out.pts);
    piece->bead_height          = std::move(out.heights);
    piece->bead_width           = std::move(out.widths);
    return piece;
}

void press_ring_to_walls(ExtrusionEntitiesPtr &ring, const ExtrusionEntitiesPtr &walls)
{
    constexpr double Level = 0.02, Steep = 0.08, Blend = 3., Reach = 0.6, MaxRise = 0.08, MinPress = 0.01;
    struct Climb { double at, length, press; };
    std::vector<Climb> climbs;
    double             length = 0.;
    for (const ExtrusionEntity *e : ring) {
        const Points3 &pts = static_cast<const ExtrusionPathConformal *>(e)->polyline.points;
        for (size_t i = 1; i < pts.size(); ++i) {
            const Vec3d  d = unscale(pts[i]) - unscale(pts[i - 1]);
            const double l = d.head<2>().norm();
            if (l > 0.)
                climbs.push_back({ length + 0.5 * l, l, std::clamp((d.z() / l - Level) / (Steep - Level), 0., 1.) });
            length += l;
        }
    }
    const auto press_at = [&climbs](double s) {
        double sum = 0., weight = 0.;
        for (auto it = std::lower_bound(climbs.begin(), climbs.end(), s - Blend, [](const Climb &c, double v) { return c.at < v; });
             it != climbs.end() && it->at < s + Blend; ++it) {
            const double w = (Blend - std::abs(it->at - s)) * it->length;
            sum += w * it->press;
            weight += w;
        }
        return weight > 0. ? sum / weight : 0.;
    };
    const auto wall_side = [&walls](const Vec3d &p, double width) {
        Vec2d  side = Vec2d::Zero();
        double best = Inf;
        for (const ExtrusionEntity *e : walls) {
            if (e->role() != erExternalPerimeter)
                continue;
            const auto    &wall  = *static_cast<const ExtrusionPathConformal *>(e);
            const double   reach = Reach * (width + wall.width);
            const Points3 &pts   = wall.polyline.points;
            for (size_t i = 1; i < pts.size(); ++i) {
                const Vec3d  a = unscale(pts[i - 1]), d = unscale(pts[i]) - a;
                const double l2 = d.head<2>().squaredNorm();
                const double t  = l2 > 0. ? std::clamp((p - a).head<2>().dot(d.head<2>()) / l2, 0., 1.) : 0.;
                const Vec3d  q  = a + t * d;
                const double r  = (q - p).head<2>().norm();
                if (r > EPSILON && r < std::min(best, reach) && std::abs(q.z() - p.z()) < MaxRise)
                    best = r, side = (q - p).head<2>() / r;
            }
        }
        return side;
    };
    double at = 0.;
    for (ExtrusionEntity *e : ring) {
        auto              &path = *static_cast<ExtrusionPathConformal *>(e);
        Points3           &pts  = path.polyline.points;
        std::vector<float> widths(pts.size(), path.width);
        bool               any = false;
        Vec3d              prev = unscale(pts.front());
        for (size_t i = 0; i < pts.size(); ++i) {
            const Vec3d p = unscale(pts[i]);
            at += (p - prev).head<2>().norm();
            prev = p;
            const double press = press_at(at);
            const Vec2d  side  = press > MinPress ? wall_side(p, path.width) : Vec2d(Vec2d::Zero());
            if (side == Vec2d::Zero())
                continue;
            const Vec2d q = p.head<2>() + 0.5 * RingPress * press * side;
            pts[i]        = Point3(coord_t(scale_(q.x())), coord_t(scale_(q.y())), pts[i].z());
            widths[i] += float(RingPress * press);
            any = true;
        }
        if (any && path.bead_width.empty())
            path.bead_width = std::move(widths);
    }
}

void relieve_tips(ExtrusionEntitiesPtr &ring, Points3 &tips)
{
    constexpr double Opposed = -0.5, Step = 0.15, TipFill = 0.5, MaxTip = 2., Relief = 0.85, MaxRelief = 0.88;
    struct Side { Vec2d a, b, dir; };
    std::vector<Side> sides;
    for (const ExtrusionEntity *e : ring) {
        const Points3 &pts = static_cast<const ExtrusionPathConformal *>(e)->polyline.points;
        for (size_t i = 1; i < pts.size(); ++i) {
            const Vec2d a = unscale(pts[i - 1]).head<2>(), b = unscale(pts[i]).head<2>();
            if (const double l = (b - a).norm(); l > EPSILON)
                sides.push_back({ a, b, (b - a) / l });
        }
    }
    const auto from_side = [](const Vec2d &p, const Side &side) {
        const Vec2d d = side.b - side.a;
        return (side.a + std::clamp((p - side.a).dot(d) / d.squaredNorm(), 0., 1.) * d - p).norm();
    };
    for (ExtrusionEntity *e : ring) {
        auto               &path = *static_cast<ExtrusionPathConformal *>(e);
        const Points3       &pts = path.polyline.points;
        const bool           own = path.bead_width.size() == pts.size();
        PathRun              out;
        bool                 any = false;
        const auto           add = [&](const Vec3d &p, float height, double width) {
            out.pts.emplace_back(coord_t(scale_(p.x())), coord_t(scale_(p.y())), coord_t(scale_(p.z())));
            out.heights.push_back(height);
            out.widths.push_back(float(width));
        };
        for (size_t i = 0; i + 1 < pts.size(); ++i) {
            const Vec3d  a = unscale(pts[i]), b = unscale(pts[i + 1]), d = b - a;
            const double l = d.head<2>().norm();
            const float  ha = path.bead_height[i], hb = path.bead_height[i + 1];
            const double wa = own ? path.bead_width[i] : path.width, wb = own ? path.bead_width[i + 1] : path.width;
            const Vec2d  dir     = l > EPSILON ? Vec2d(d.head<2>() / l) : Vec2d(Vec2d::Zero());
            const double spacing = path.width - (1. - 0.25 * PI) * 0.5 * (ha + hb);
            std::vector<const Side *> facing;
            if (l > EPSILON && spacing > 0.)
                for (const Side &side : sides)
                    if (side.dir.dot(dir) < Opposed &&
                        std::min({ from_side(a.head<2>(), side), from_side(b.head<2>(), side), from_side(side.a, { a.head<2>(), b.head<2>(), dir }),
                                   from_side(side.b, { a.head<2>(), b.head<2>(), dir }) }) < spacing)
                        facing.push_back(&side);
            const auto relief = [&](const Vec3d &p) {
                double gap = spacing;
                for (const Side *side : facing)
                    gap = std::min(gap, from_side(p.head<2>(), *side));
                return std::min(Relief * (spacing - gap), MaxRelief * spacing);
            };
            if (facing.empty()) {
                if (out.pts.empty() || out.pts.back() != pts[i])
                    add(a, ha, wa);
                add(b, hb, wb);
                continue;
            }
            any = true;
            const int count = std::max(1, int(std::ceil(l / Step)));
            for (int k = 0; k <= count; ++k) {
                const double t = double(k) / count;
                const Vec3d  p = a + t * d;
                add(p, ha + float(t) * (hb - ha), wa + t * (wb - wa) - relief(p));
            }
            if (i + 2 >= pts.size())
                continue;
            const Vec3d  next = unscale(pts[i + 2]) - b;
            const double m    = next.head<2>().norm();
            if (m <= EPSILON || dir.dot(next.head<2>()) / m >= Opposed)
                continue;
            const Vec2d  point = dir - Vec2d(next.head<2>() / m);
            const double sine  = std::sqrt(std::max(0., 0.5 * (1. + dir.dot(next.head<2>()) / m)));
            const double reach = std::min(MaxTip, TipFill * 0.5 * spacing / std::max(sine, 1e-3));
            tips.push_back(pts[i + 1]);
            if (reach > std::min(l, m))
                continue;
            const Vec2d tip = b.head<2>() + reach * point.normalized();
            add(Vec3d(tip.x(), tip.y(), b.z() + 0.5 * reach * (d.z() / l - next.z() / m)), hb, wb - MaxRelief * spacing);
            add(b, hb, wb - MaxRelief * spacing);
        }
        if (!any)
            continue;
        path.polyline.points = std::move(out.pts);
        path.bead_height     = std::move(out.heights);
        path.bead_width      = std::move(out.widths);
    }
}

void taper_ring(ExtrusionPathConformal &path)
{
    constexpr double Length = 1., Floor = 0.3;
    if (path.bead_width.empty())
        path.bead_width.assign(path.polyline.points.size(), path.width);
    const double whole = unscale<double>(path.length());
    const double from  = std::max(0., whole - Length);
    std::unique_ptr<ExtrusionPathConformal> head(path_between(path, 0., from)), end(path_between(path, from, whole + 1.));
    if (end == nullptr)
        return;
    Points3            pts     = head != nullptr ? head->polyline.points : Points3();
    std::vector<float> heights = head != nullptr ? head->bead_height : std::vector<float>();
    std::vector<float> widths  = head != nullptr ? head->bead_width : std::vector<float>();
    double             done    = 0.;
    for (size_t i = 0; i < end->polyline.points.size(); ++i) {
        if (i > 0)
            done += (unscale(end->polyline.points[i]) - unscale(end->polyline.points[i - 1])).head<2>().norm();
        const double round = (1. - 0.25 * PI) * end->bead_height[i];
        const double keep  = 1. - (1. - Floor) * std::min(1., done / Length);
        if (i == 0 && head != nullptr)
            continue;
        pts.push_back(end->polyline.points[i]);
        heights.push_back(end->bead_height[i]);
        widths.push_back(float(round + keep * (end->bead_width[i] - round)));
    }
    path.polyline.points = std::move(pts);
    path.bead_height     = std::move(heights);
    path.bead_width      = std::move(widths);
}

void finish_rings(std::vector<ExtrusionEntitiesPtr> &rings, const std::vector<Points3> &tips, size_t last)
{
    constexpr double Length = 40., Blend = 15., Less = 0.2, Step = 2., Joined = 0.01, FirstTip = 10., NextTip = 4.5;
    Points3 line;
    Vec3d   from = unscale(static_cast<const ExtrusionPathConformal *>(rings[last].back())->polyline.points.back());
    for (size_t r = last + 1; r-- > 0;) {
        const Point3 *next = nullptr;
        double        best = line.empty() ? FirstTip : NextTip;
        for (const Point3 &tip : tips[r])
            if (const double d = (unscale(tip) - from).norm(); d < best)
                best = d, next = &tip;
        if (next == nullptr) {
            if (line.empty() && last - r < 2)
                continue;
            break;
        }
        line.push_back(*next);
        from = unscale(*next);
    }
    if (line.size() < 3)
        return;
    double left = 0.;
    Vec3d  at   = unscale(static_cast<const ExtrusionPathConformal *>(rings[last].back())->polyline.points.back());
    for (size_t r = last + 1; r-- > 0 && left < Length;) {
        bool joined = true;
        for (size_t k = rings[r].size(); k-- > 0 && left < Length;) {
            auto &path = *static_cast<ExtrusionPathConformal *>(rings[r][k]);
            if ((unscale(path.polyline.points.back()) - at).norm() > (r == last ? Joined : 3. * path.width)) {
                joined = false;
                break;
            }
            at = unscale(path.polyline.points.front());
            PathRun out;
            const bool own = path.bead_width.size() == path.polyline.points.size();
            for (size_t i = path.polyline.points.size(); i-- > 0;) {
                const Vec3d  b = unscale(path.polyline.points[i]);
                const Vec3d  a = i + 1 < path.polyline.points.size() ? unscale(path.polyline.points[i + 1]) : b;
                const double l = (b - a).norm();
                const int    n = std::max(1, left < Length ? int(std::ceil(l / Step)) : 1);
                const size_t j = i + 1 < path.polyline.points.size() ? i + 1 : i;
                for (int s = 1; s <= n; ++s) {
                    const double t      = double(s) / n;
                    const float  height = path.bead_height[j] + float(t) * (path.bead_height[i] - path.bead_height[j]);
                    const double width  = own ? path.bead_width[j] + t * (path.bead_width[i] - path.bead_width[j]) : path.width;
                    const double round  = (1. - 0.25 * PI) * height;
                    const double keep   = 1. - Less * std::clamp((Length - left - t * l) / Blend, 0., 1.);
                    const Vec3d  p      = a + t * (b - a);
                    out.pts.emplace_back(s == n ? path.polyline.points[i] : Point3(coord_t(scale_(p.x())), coord_t(scale_(p.y())), coord_t(scale_(p.z()))));
                    out.heights.push_back(height);
                    out.widths.push_back(float(round + keep * std::max(0., width - round)));
                }
                left += l;
            }
            std::reverse(out.pts.begin(), out.pts.end());
            std::reverse(out.heights.begin(), out.heights.end());
            std::reverse(out.widths.begin(), out.widths.end());
            path.polyline.points = std::move(out.pts);
            path.bead_height     = std::move(out.heights);
            path.bead_width      = std::move(out.widths);
        }
        if (!joined)
            break;
    }
    static_cast<ExtrusionPathConformal *>(rings[last].back())->smooth_after = std::move(line);
}

void prime_ring(ExtrusionPathConformal &path)
{
    constexpr float Flow = 0.5f;
    const PathRun   run  = path_run(path, RingPrime, false);
    path.polyline.points.insert(path.polyline.points.begin(), run.pts.rbegin(), run.pts.rend());
    path.bead_height.insert(path.bead_height.begin(), run.heights.rbegin(), run.heights.rend());
    for (size_t i = 0; i < run.pts.size(); ++i)
        path.bead_height[i] *= Flow;
    if (!path.bead_width.empty())
        path.bead_width.insert(path.bead_width.begin(), run.widths.rbegin(), run.widths.rend());
}

bool join_scrap(ExtrusionPathConformal &path, const ExtrusionPathConformal &next)
{
    constexpr double Scrap = 0.3;
    if (std::min(unscale<double>(path.length()), unscale<double>(next.length())) > Scrap || path.role() != next.role() ||
        path.polyline.points.back() != next.polyline.points.front())
        return false;
    const auto widths = [](const ExtrusionPathConformal &p) {
        return p.bead_width.empty() ? std::vector<float>(p.polyline.points.size(), p.width) : p.bead_width;
    };
    if (!path.bead_width.empty() || !next.bead_width.empty()) {
        path.bead_width                = widths(path);
        const std::vector<float> added = widths(next);
        path.bead_width.insert(path.bead_width.end(), added.begin() + 1, added.end());
    }
    path.polyline.points.insert(path.polyline.points.end(), next.polyline.points.begin() + 1, next.polyline.points.end());
    path.bead_height.insert(path.bead_height.end(), next.bead_height.begin() + 1, next.bead_height.end());
    return true;
}

void weave_rings(std::vector<ExtrusionEntitiesPtr> &rings, const ExtrusionEntitiesPtr &walls, bool tilted_layers)
{
    constexpr double Step = 0.25, FineStep = 0.02, Window = 2., Flat = 0.03, Corner = 0.2, Follow = 2., CloseFollow = 2., Stray = 0.1, MaxLink = 3., MinLength = 4., ShortRing = 10., LinkRise = 0.3, SeamCut = 0.5, TiltedSeamCut = 0.325, LinkLead = 0.05, MinLinkFlow = 0.3;
    const double seam_cut = tilted_layers ? TiltedSeamCut : SeamCut;
    const auto road = [](const ExtrusionEntity *e) { return static_cast<const ExtrusionPathConformal *>(e); };
    ExtrusionPathConformal *tail      = nullptr;
    bool                    backwards = false;
    Vec2d                   seam      = Vec2d::Zero();
    std::vector<Points3>    tips(rings.size());
    const auto link_tail = [&](const Point3 &to, double width, double opening) {
        const Vec3d  from = unscale(tail->polyline.points.back()), d = unscale(to) - from;
        const double l    = d.head<2>().norm();
        if (l > MaxLink * width || std::abs(d.z()) > LinkRise)
            return false;
        const auto add = [&](const Point3 &p, float bead) {
            tail->polyline.points.push_back(p);
            tail->bead_height.push_back(tail->bead_height.back());
            if (!tail->bead_width.empty())
                tail->bead_width.push_back(bead);
        };
        if (!tilted_layers || l < 4. * LinkLead) {
            add(to, tail->bead_width.empty() ? 0.f : tail->bead_width.back());
            return true;
        }
        if (tail->bead_width.empty())
            tail->bead_width.assign(tail->polyline.points.size(), tail->width);
        const double round = (1. - 0.25 * PI) * tail->bead_height.back();
        const float  thin  = float(round + std::clamp(opening / l, MinLinkFlow, 1.) * (tail->width - round));
        const Vec3d  lead  = from + d * (LinkLead / l);
        add(Point3(coord_t(scale_(lead.x())), coord_t(scale_(lead.y())), coord_t(scale_(lead.z()))), thin);
        add(to, thin);
        return true;
    };
    for (ExtrusionEntitiesPtr &ring : rings) {
        Points3            &ring_tips = tips[size_t(&ring - rings.data())];
        std::vector<Vec3d>  pts;
        std::vector<double> at, starts;
        double              length = 0.;
        const double        width  = road(ring.front())->width;
        bool                plain  = true;
        for (const ExtrusionEntity *e : ring) {
            const ExtrusionPathConformal &path = *road(e);
            plain &= path.tool_axis.empty() && !path.preserve_points && path.bead_height.size() == path.polyline.points.size();
            starts.push_back(length);
            for (const Point3 &p : path.polyline.points) {
                const Vec3d q = unscale(p);
                if (!pts.empty())
                    length += (q - pts.back()).head<2>().norm();
                pts.push_back(q);
                at.push_back(length);
            }
        }
        const double gap = (pts.front() - pts.back()).head<2>().norm();
        if (!plain || length < MinLength || gap > MaxLink * width) {
            if (plain && gap <= MaxLink * width)
                relieve_tips(ring, ring_tips);
            if (tilted_layers && plain && tail != nullptr)
                link_tail(road(ring.front())->polyline.points.front(), width, width);
            tail = nullptr;
            continue;
        }
        const double whole = length + gap;
        pts.push_back(pts.front());
        at.push_back(whole);
        const auto where = [&](double s) -> Vec3d {
            s -= whole * std::floor(s / whole);
            const size_t i = std::clamp<size_t>(size_t(std::upper_bound(at.begin(), at.end(), s) - at.begin()), 1, at.size() - 1);
            const double l = at[i] - at[i - 1];
            return l > 0. ? Vec3d(pts[i - 1] + (s - at[i - 1]) / l * (pts[i] - pts[i - 1])) : pts[i];
        };
        const double reach = tilted_layers ? CloseFollow * width : Follow;
        const auto find = [&](bool follow) {
            double     best = -1., score = -Inf;
            const auto weigh = [&](double s) {
                const Vec3d  p = where(s), a = where(s - Window), b = where(s + Window);
                const double stray = follow ? (p.head<2>() - seam).norm() : 0.;
                if (stray > reach)
                    return;
                const Vec2d  u = (p - a).head<2>(), v = (b - p).head<2>();
                const double turn = std::abs(std::atan2(cross2(u, v), u.dot(v)));
                const double sc   = (turn > Corner ? turn + (!tilted_layers && std::abs(b.z() - a.z()) < 2. * Window * Flat ? PI : 0.) : 0.) - Stray * stray;
                if (sc > score)
                    score = sc, best = s;
            };
            for (double s = 0.; s < whole; s += Step)
                weigh(s);
            if (tilted_layers && best >= 0.)
                for (double s = best - Step, to = best + Step; s <= to; s += FineStep)
                    weigh(s);
            return best;
        };
        double cut = tail != nullptr ? find(true) : -1.;
        if (cut < 0.) {
            tail      = nullptr;
            backwards = false;
            cut       = find(false);
        }
        seam = where(cut).head<2>();

        const double         lo = cut + seam_cut * width, hi = cut + whole - seam_cut * width;
        ExtrusionEntitiesPtr pieces;
        for (int turn = 0; turn < 2; ++turn)
            for (size_t k = 0; k < ring.size(); ++k) {
                const double from = starts[k] + turn * whole, to = (k + 1 < ring.size() ? starts[k + 1] : length) + turn * whole;
                ExtrusionPathConformal *piece = to > lo && from < hi ? path_between(*road(ring[k]), std::max(0., lo - from), std::min(to, hi) - from) : nullptr;
                if (piece == nullptr)
                    continue;
                if (k == 0 && turn == 1 && !pieces.empty()) {
                    auto &last = *static_cast<ExtrusionPathConformal *>(pieces.back());
                    if (last.polyline.points.back() != piece->polyline.points.front()) {
                        last.polyline.points.push_back(piece->polyline.points.front());
                        last.bead_height.push_back(last.bead_height.back());
                        if (!last.bead_width.empty())
                            last.bead_width.push_back(last.bead_width.back());
                    }
                }
                if (tilted_layers && !pieces.empty() && join_scrap(*static_cast<ExtrusionPathConformal *>(pieces.back()), *piece))
                    delete piece;
                else
                    pieces.push_back(piece);
            }
        if (pieces.empty()) {
            tail = nullptr;
            continue;
        }
        for (ExtrusionEntity *e : ring)
            delete e;
        ring = std::move(pieces);
        if (backwards) {
            std::reverse(ring.begin(), ring.end());
            for (ExtrusionEntity *e : ring)
                e->reverse();
        }
        bool joined = false;
        if (tail == nullptr)
            press_ring_to_walls(ring, walls);
        relieve_tips(ring, ring_tips);
        if (tail != nullptr)
            joined = link_tail(road(ring.front())->polyline.points.front(), width, 2. * seam_cut * width);
        if (!joined)
            prime_ring(*static_cast<ExtrusionPathConformal *>(ring.front()));
        tail      = static_cast<ExtrusionPathConformal *>(ring.back());
        backwards = !backwards;
    }
    for (size_t r = 0; r < rings.size(); ++r) {
        double length = 0.;
        for (const ExtrusionEntity *e : rings[r])
            length += unscale<double>(e->length());
        auto        &path  = *static_cast<ExtrusionPathConformal *>(rings[r].back());
        const double reach = MaxLink * path.width;
        if (length < ShortRing && path.tool_axis.empty() && !path.preserve_points && path.bead_height.size() == path.polyline.points.size() &&
            (r + 1 == rings.size() || (unscale(rings[r + 1].front()->first_point()) - unscale(path.last_point())).norm() > reach)) {
            taper_ring(path);
            finish_rings(rings, tips, r);
        }
    }
}

}

PathRun path_run(const ExtrusionPathConformal &path, double length, bool from_back)
{
    PathRun      out;
    const size_t n      = path.polyline.points.size();
    const bool   widths = path.bead_width.size() == n;
    auto at = [&](size_t k) { return from_back ? n - 1 - k : k; };
    auto pos = [&](size_t k) { return unscale(path.polyline.points[at(k)]); };
    double done = 0.;
    for (size_t k = 1; k < n && done < length; ++k) {
        const double l = (pos(k) - pos(k - 1)).norm();
        const double t = l > 0. ? std::min(1., (length - done) / l) : 1.;
        const Vec3d  q = pos(k - 1) + t * (pos(k) - pos(k - 1));
        out.pts.emplace_back(coord_t(scale_(q.x())), coord_t(scale_(q.y())), coord_t(scale_(q.z())));
        out.heights.emplace_back(path.bead_height[at(k - 1)] + float(t) * (path.bead_height[at(k)] - path.bead_height[at(k - 1)]));
        if (widths)
            out.widths.emplace_back(path.bead_width[at(k - 1)] + float(t) * (path.bead_width[at(k)] - path.bead_width[at(k - 1)]));
        done += t * l;
    }
    return out;
}

bool order_rings_uphill(ExtrusionEntitiesPtr &entities, const Point &from, const ExtrusionEntitiesPtr *weave_beside, bool tilted_layers)
{
    constexpr double Step = 0.5, Reach = 0.6, Rise = 0.03, MinDrop = 0.1, MaxGap = 1., Beside = 0.45, MinShared = 5., MeanRise = 0.005, EdgeFirst = 0.3, NetRise = 0.6;
    struct Ring
    {
        ExtrusionEntitiesPtr pieces;
        double               z_min  = Inf;
        bool                 closed = false;
        bool                 fixed  = false;

        void reverse()
        {
            std::reverse(pieces.begin(), pieces.end());
            for (ExtrusionEntity *e : pieces)
                e->reverse();
        }
    };
    std::vector<Ring> rings;
    for (ExtrusionEntity *e : entities) {
        const auto *path = static_cast<const ExtrusionPathConformal *>(e);
        if (rings.empty() ||
            static_cast<const ExtrusionPathConformal *>(rings.back().pieces.back())->polyline.points.back() != path->polyline.points.front())
            rings.emplace_back();
        rings.back().pieces.push_back(e);
        for (const Point3 &p : path->polyline.points)
            rings.back().z_min = std::min(rings.back().z_min, unscale<double>(p.z()));
    }
    if (rings.size() < 2)
        return false;

    std::map<std::pair<int, int>, std::vector<std::pair<Vec3d, int>>> grid;
    const auto cell = [](const Vec3d &p) { return std::pair(int(std::floor(p.x() / Reach)), int(std::floor(p.y() / Reach))); };
    for (size_t r = 0; r < rings.size(); ++r)
        for (const ExtrusionEntity *e : rings[r].pieces) {
            const Points3 &pts = static_cast<const ExtrusionPathConformal *>(e)->polyline.points;
            for (size_t i = 1; i < pts.size(); ++i) {
                const Vec3d a = unscale(pts[i - 1]), b = unscale(pts[i]);
                const int   n = std::max(1, int(std::ceil((b - a).norm() / Step)));
                for (int k = 0; k < n; ++k) {
                    const Vec3d p = a + (b - a) * ((k + 0.5) / n);
                    grid[cell(p)].emplace_back(p, int(r));
                }
            }
        }
    std::map<std::pair<int, int>, double> rise, shared, steps;
    for (const auto &[at, samples] : grid)
        for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy) {
                const auto it = grid.find({ at.first + dx, at.second + dy });
                if (it == grid.end())
                    continue;
                for (const auto &[p, r] : samples)
                    for (const auto &[q, s] : it->second) {
                        const double d = r < s ? (p - q).head<2>().norm() : Inf;
                        if (d < Reach && std::abs(q.z() - p.z()) > Rise) {
                            rise[{ r, s }] += q.z() - p.z();
                            steps[{ r, s }] += std::abs(q.z() - p.z());
                        }
                        if (d < Beside)
                            shared[{ r, s }] += Step;
                    }
            }

    std::vector<std::vector<std::pair<int, double>>> above(rings.size());
    std::vector<double>                              waiting(rings.size(), 0.);
    std::vector<int>                                 below(rings.size(), 0);
    bool                                             sloped = false;
    for (const auto &[pair, sum] : rise) {
        const auto along = shared.find(pair);
        if (std::abs(sum) < std::max(MinDrop, along == shared.end() ? 0. : MeanRise * along->second / Step))
            continue;
        if (tilted_layers && std::abs(sum) < NetRise * steps[pair])
            continue;
        const int lo = sum > 0. ? pair.first : pair.second, hi = sum > 0. ? pair.second : pair.first;
        above[lo].emplace_back(hi, std::abs(sum));
        waiting[hi] += std::abs(sum);
        ++below[hi];
        sloped = true;
    }
    if (!sloped && weave_beside == nullptr)
        return false;
    std::vector<double> lengths(rings.size(), 0.);
    for (size_t r = 0; r < rings.size(); ++r)
        for (const ExtrusionEntity *e : rings[r].pieces)
            lengths[r] += unscale<double>(e->length());
    std::vector<std::vector<int>> beside(rings.size());
    for (const auto &[pair, length] : shared)
        if (length >= std::max(MinShared, 0.2 * std::min(lengths[size_t(pair.first)], lengths[size_t(pair.second)]))) {
            beside[size_t(pair.first)].push_back(pair.second);
            beside[size_t(pair.second)].push_back(pair.first);
        }

    for (Ring &ring : rings) {
        const Vec2d origin = unscale(ring.pieces.front()->first_point());
        if ((unscale(ring.pieces.back()->last_point()) - origin).norm() > MaxGap)
            continue;
        double length = 0., area = 0.;
        for (const ExtrusionEntity *e : ring.pieces) {
            const Points3 &pts = static_cast<const ExtrusionPathConformal *>(e)->polyline.points;
            for (size_t i = 1; i < pts.size(); ++i) {
                const Vec2d a = unscale(pts[i - 1].to_point()) - origin, b = unscale(pts[i].to_point()) - origin;
                length += (b - a).norm();
                area += 0.5 * cross2(a, b);
            }
        }
        ring.closed = length > 4. * MaxGap;
        if (ring.closed && area < 0.)
            ring.reverse();
    }
    double climb = 0.;
    for (const Ring &ring : rings)
        if (ring.closed)
            climb += curved_climb(ring.pieces);
    for (Ring &ring : rings) {
        if (ring.closed && climb > 0.)
            ring.reverse();
        const Points3 &head = static_cast<const ExtrusionPathConformal *>(ring.pieces.front())->polyline.points;
        const Points3 &tail = static_cast<const ExtrusionPathConformal *>(ring.pieces.back())->polyline.points;
        const double   drop = unscale<double>(head.front().z() - tail.back().z());
        if (!ring.closed && drop < -MinDrop)
            ring.reverse();
        ring.fixed = ring.closed || std::abs(drop) > MinDrop;
    }

    std::vector<char>    done(rings.size(), 0);
    std::vector<int>     depth(rings.size(), 0);
    const auto           spread_from = [&](size_t first) {
        std::fill(depth.begin(), depth.end(), int(rings.size()));
        depth[first] = 0;
        std::vector<int> front{ int(first) };
        for (size_t i = 0; i < front.size(); ++i)
            for (const int next : beside[size_t(front[i])])
                if (depth[size_t(next)] == int(rings.size())) {
                    depth[size_t(next)] = depth[size_t(front[i])] + 1;
                    front.push_back(next);
                }
    };
    std::vector<ExtrusionEntitiesPtr> order;
    order.reserve(rings.size());
    Point at = from;
    for (size_t n = 0; n < rings.size(); ++n) {
        int    best = -1;
        bool   flip = false;
        double bd   = Inf;
        for (size_t r = 0; r < rings.size(); ++r) {
            if (done[r] || below[r] > 0 || (n > 0 && std::any_of(beside[r].begin(), beside[r].end(), [&](int s) {
                    return !done[size_t(s)] && below[size_t(s)] <= 0 && depth[size_t(s)] < depth[r];
                })))
                continue;
            const Point  first = rings[r].pieces.front()->first_point(), end = rings[r].pieces.back()->last_point();
            const double df = (first - at).cast<double>().norm(), de = rings[r].fixed ? Inf : (end - at).cast<double>().norm();
            const double d  = n == 0 ? rings[r].z_min + EdgeFirst * double(std::min<size_t>(beside[r].size(), 2)) : std::min(df, de);
            if (d < bd)
                bd = d, best = int(r), flip = de < df;
        }
        if (best < 0)
            for (size_t r = 0; r < rings.size(); ++r)
                if (!done[r] && waiting[r] < bd)
                    bd = waiting[r], best = int(r);
        Ring &ring = rings[size_t(best)];
        if (flip)
            ring.reverse();
        order.push_back(ring.pieces);
        at         = ring.pieces.back()->last_point();
        done[best] = 1;
        if (n == 0)
            spread_from(size_t(best));
        for (const auto &[hi, sum] : above[size_t(best)]) {
            --below[size_t(hi)];
            waiting[size_t(hi)] -= sum;
        }
    }
    if (weave_beside != nullptr)
        weave_rings(order, *weave_beside, tilted_layers);
    entities.clear();
    for (const ExtrusionEntitiesPtr &pieces : order)
        entities.insert(entities.end(), pieces.begin(), pieces.end());
    return true;
}

void order_top_rings(ExtrusionEntitiesPtr &entities, const ExPolygons *islands)
{
    const size_t                      count = islands != nullptr ? islands->size() : 0;
    std::vector<ExtrusionEntitiesPtr> tops(count + 1);
    std::vector<size_t>               at(count + 1, 0);
    ExtrusionEntitiesPtr              rest;
    for (ExtrusionEntity *e : entities) {
        if (e->role() != erTopSolidInfill) {
            rest.push_back(e);
            continue;
        }
        const Points3 &pts = static_cast<const ExtrusionPathConformal *>(e)->polyline.points;
        const Point    p   = pts[pts.size() / 2].to_point();
        size_t         i   = 0;
        while (i < count && !(*islands)[i].contains(p))
            ++i;
        static_cast<ExtrusionPathConformal *>(e)->tool_axis.clear();
        tops[i].push_back(e);
        at[i] = rest.size();
    }
    std::vector<size_t> order;
    for (size_t i = 0; i < tops.size(); ++i)
        if (!tops[i].empty())
            order.push_back(i);
    std::stable_sort(order.begin(), order.end(), [&at](size_t a, size_t b) { return at[a] < at[b]; });
    const ExtrusionEntitiesPtr no_walls;
    ExtrusionEntitiesPtr       out;
    size_t                     done = 0;
    for (const size_t i : order) {
        out.insert(out.end(), rest.begin() + std::ptrdiff_t(done), rest.begin() + std::ptrdiff_t(at[i]));
        done = at[i];
        order_rings_uphill(tops[i], out.empty() ? tops[i].front()->first_point() : out.back()->last_point(), &no_walls, true);
        out.insert(out.end(), tops[i].begin(), tops[i].end());
    }
    out.insert(out.end(), rest.begin() + std::ptrdiff_t(done), rest.end());
    entities = std::move(out);
}

}
