#include "ThumbnailData.hpp"
#include <vector>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <limits>
#include <string>
#include <utility>
#include <admesh/stl.h>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_reduce.h>
#include "libslic3r/Point.hpp"
#include "libslic3r/BoundingBox.hpp"

namespace Slic3r {

void ThumbnailData::set(unsigned int w, unsigned int h)
{
    if ((w == 0) || (h == 0))
        return;

    if ((width != w) || (height != h))
    {
        width = w;
        height = h;
        pixels.clear();
        pixels = std::vector<unsigned char>(width * height * 4, 255);
    }
}

void ThumbnailData::reset()
{
    width = 0;
    height = 0;
    pixels.clear();
}

bool ThumbnailData::is_valid() const
{
    return (width != 0) && (height != 0) && ((unsigned int)pixels.size() == 4 * width * height);
}

ThumbnailData render_thumbnail(const indexed_triangle_set &mesh, unsigned width, unsigned height, bool top,
                               const std::vector<std::string> &colours, const std::vector<int> &filaments)
{
    std::vector<std::array<unsigned char, 3>> palette(std::max<size_t>(colours.size(), 1), {0x00, 0xAE, 0x42});
    for (size_t i = 0; i < colours.size(); ++i)
        if (colours[i].size() >= 7 && colours[i].front() == '#')
            for (size_t c = 0; c < 3; ++c)
                palette[i][c] = static_cast<unsigned char>(std::strtoul(colours[i].substr(1 + 2 * c, 2).c_str(), nullptr, 16));
    ThumbnailData thumb;
    thumb.set(width, height);
    std::fill(thumb.pixels.begin(), thumb.pixels.end(), 0);
    const Vec3d  toward = top ? Vec3d(0., 0., 1.) : Vec3d(Vec3d(0.45, -1., 0.8).normalized());
    const Vec3d  right  = top ? Vec3d(1., 0., 0.) : Vec3d(Vec3d(0., 0., 1.).cross(toward).normalized());
    const Vec3d  up     = toward.cross(right);
    const Vec3d  light = Vec3d(-0.3, -0.5, 1.).normalized();
    std::vector<Vec3d> p(mesh.vertices.size());
    tbb::parallel_for(tbb::blocked_range<size_t>(0, p.size(), 16384), [&](const tbb::blocked_range<size_t> &range) {
        for (size_t i = range.begin(); i < range.end(); ++i) {
            const Vec3d v = mesh.vertices[i].cast<double>();
            p[i]          = Vec3d(v.dot(right), v.dot(up), v.dot(toward));
        }
    });
    const BoundingBoxf box = tbb::parallel_reduce(tbb::blocked_range<size_t>(0, p.size(), 16384), BoundingBoxf(),
        [&p](const tbb::blocked_range<size_t> &range, BoundingBoxf part) {
            for (size_t i = range.begin(); i < range.end(); ++i)
                part.merge(Vec2d(p[i].x(), p[i].y()));
            return part;
        },
        [](BoundingBoxf a, const BoundingBoxf &b) {
            a.merge(b);
            return a;
        });
    if (! box.defined)
        return thumb;
    const double scale = 0.9 * std::min(width / std::max(box.size().x(), 1e-3), height / std::max(box.size().y(), 1e-3));
    const Vec2d  mid   = box.center();
    tbb::parallel_for(tbb::blocked_range<size_t>(0, p.size(), 16384), [&](const tbb::blocked_range<size_t> &range) {
        for (size_t i = range.begin(); i < range.end(); ++i)
            p[i] = Vec3d((p[i].x() - mid.x()) * scale + 0.5 * width, (p[i].y() - mid.y()) * scale + 0.5 * height, p[i].z());
    });
    const int        band = std::max(1, int(height) / 16), bands = (int(height) + band - 1) / band;
    constexpr size_t faces_at_once = 16384;
    const size_t     groups = (mesh.indices.size() + faces_at_once - 1) / faces_at_once;
    const auto       rows_of = [&](const stl_triangle_vertex_indices &f) {
        const double a = p[f[0]].y(), b = p[f[1]].y(), d = p[f[2]].y();
        return std::make_pair(std::max(0, int(std::floor(std::min({ a, b, d })))), std::min(int(height) - 1, int(std::ceil(std::max({ a, b, d })))));
    };
    std::vector<std::vector<uint32_t>> faces(groups * bands);
    tbb::parallel_for(size_t(0), groups, [&](const size_t group) {
        for (size_t face = group * faces_at_once; face < std::min((group + 1) * faces_at_once, mesh.indices.size()); ++face) {
            const auto [y0, y1] = rows_of(mesh.indices[face]);
            for (int k = y0 / band; y0 <= y1 && k <= y1 / band; ++k)
                faces[group * bands + k].emplace_back(uint32_t(face));
        }
    });
    std::vector<double> depth(size_t(width) * height, -std::numeric_limits<double>::max());
    tbb::parallel_for(0, bands, [&](const int k) {
        const int first_row = k * band, last_row = std::min(int(height), first_row + band) - 1;
        for (size_t group = 0; group < groups; ++group)
            for (const uint32_t face : faces[group * bands + k]) {
                const stl_triangle_vertex_indices &f = mesh.indices[face];
                const size_t filament = face < filaments.size() && filaments[face] > 0 ? size_t(filaments[face] - 1) : 0;
                const std::array<unsigned char, 3> &rgb = palette[filament < palette.size() ? filament : 0];
                const auto [low, high] = rows_of(f);
                const int y0 = std::max(low, first_row), y1 = std::min(high, last_row);
                const Vec3d &a = p[f[0]], &b = p[f[1]], &d = p[f[2]];
                const double area = (b.x() - a.x()) * (d.y() - a.y()) - (d.x() - a.x()) * (b.y() - a.y());
                if (std::abs(area) < 1e-12)
                    continue;
                double shade = -1.;
                const int    x0 = std::max(0, int(std::floor(std::min({ a.x(), b.x(), d.x() })))), x1 = std::min(int(width) - 1, int(std::ceil(std::max({ a.x(), b.x(), d.x() }))));
                for (int y = y0; y <= y1; ++y)
                    for (int x = x0; x <= x1; ++x) {
                        const double px = x + 0.5, py = y + 0.5;
                        const double w0 = ((b.x() - px) * (d.y() - py) - (d.x() - px) * (b.y() - py)) / area;
                        const double w1 = ((d.x() - px) * (a.y() - py) - (a.x() - px) * (d.y() - py)) / area;
                        const double w2 = 1. - w0 - w1;
                        if (w0 < 0. || w1 < 0. || w2 < 0.)
                            continue;
                        const double z = w0 * a.z() + w1 * b.z() + w2 * d.z();
                        double      &zb = depth[size_t(y) * width + x];
                        if (z <= zb)
                            continue;
                        zb                = z;
                        if (shade < 0.) {
                            const Vec3d n = (mesh.vertices[f[1]] - mesh.vertices[f[0]]).cast<double>().cross((mesh.vertices[f[2]] - mesh.vertices[f[0]]).cast<double>()).normalized();
                            shade         = 0.35 + 0.65 * std::abs(n.dot(light));
                        }
                        unsigned char *px4 = &thumb.pixels[4 * (size_t(y) * width + x)];
                        for (size_t c = 0; c < 3; ++c)
                            px4[c] = static_cast<unsigned char>(rgb[c] * shade);
                        px4[3] = 255;
                    }
            }
    });
    return thumb;
}

}
