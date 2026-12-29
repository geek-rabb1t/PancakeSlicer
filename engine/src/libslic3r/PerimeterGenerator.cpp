#include "PerimeterGenerator.hpp"
#include "SVG.hpp"
#include "Arachne/utils/ExtrusionLine.hpp"
#include "Arachne/utils/ExtrusionJunction.hpp"
#include "BridgeDetector.hpp"
#include "ClipperUtils.hpp"
#include "ClipperPrepared.hpp"
#include "ClipperZUtils.hpp"
#include "ExPolygon.hpp"
#include "ExtrusionEntity.hpp"
#include "ExtrusionEntityCollection.hpp"
#include "Feature/FuzzySkin/FuzzySkin.hpp"
#include "Polygon.hpp"
#include "Polyline.hpp"
#include "Point.hpp"
#include "Flow.hpp"
#include "PrintConfig.hpp"
#include "ShortestPath.hpp"
#include "Surface.hpp"
#include "VariableWidth.hpp"
#include "Arachne/WallToolPaths.hpp"
#include "WaveOverhangs/WaveOverhangs.hpp"
#include "Geometry/ConvexHull.hpp"
#include "ExPolygonCollection.hpp"
#include "Geometry.hpp"
#include "Line.hpp"
#include <algorithm>
#include <cmath>
#include <cassert>
#include <cstddef>
#include <limits>
#include <iterator>
#include <map>
#include <unordered_map>
#include <tuple>
#include <unordered_set>
#include <thread>
#include <vector>
#include "libslic3r.h"
#include <utility>
#include "libslic3r/AABBTreeLines.hpp"
#include "BoundingBox.hpp"
#include "MultiMaterialSegmentation.hpp"
#include "SurfaceCollection.hpp"
#include <oneapi/tbb/parallel_invoke.h>
static const int overhang_sampling_number = 6;
static const double narrow_loop_length_threshold = 10;
static constexpr double SMALLER_EXT_INSET_OVERLAP_TOLERANCE = 0.22;

namespace Slic3r {
    
using namespace Slic3r::Feature::FuzzySkin;

class PerimeterGeneratorLoop {
public:
    Polygon                             polygon;
    bool                                is_contour;
    bool is_smaller_width_perimeter;
    unsigned short                      depth;
    bool                                is_thin_wall_hole = false;
    bool                                is_narrow_wall_hole = false;
    std::vector<PerimeterGeneratorLoop> children;

    PerimeterGeneratorLoop(const Polygon &polygon, unsigned short depth, bool is_contour, bool is_small_width_perimeter = false) :
        polygon(polygon), is_contour(is_contour), is_smaller_width_perimeter(is_small_width_perimeter), depth(depth) {}
    bool is_external() const { return this->depth == 0; }
    bool is_internal_contour() const;
};

using PerimeterGeneratorLoops = std::vector<PerimeterGeneratorLoop>;

template<class _T>
static bool detect_steep_overhang(const PrintRegionConfig *config,
                                  bool                     is_contour,
                                  const BoundingBox       &extrusion_bboxs,
                                  double                   extrusion_width,
                                  const _T                 extrusion,
                                  const ExPolygons        *lower_slices,
                                  bool                    &steep_overhang_contour,
                                  bool                    &steep_overhang_hole)
{
    double threshold = config->overhang_reverse_threshold.get_abs_value(extrusion_width);
    if (threshold < EPSILON) {
        if (is_contour) {
            steep_overhang_contour = true;
        } else {
            steep_overhang_hole = true;
        }

        return true;
    }

    Polygons lower_slcier_chopped = ClipperUtils::clip_clipper_polygons_with_subject_bbox(*lower_slices, extrusion_bboxs, true);

    double off = threshold - 0.5 * extrusion_width;

    auto limiton_polygons = offset(lower_slcier_chopped, float(scale_(off)));

    auto remain_polylines = diff_pl(extrusion, limiton_polygons);
    if (!remain_polylines.empty()) {
        if (is_contour) {
            steep_overhang_contour = true;
        } else {
            steep_overhang_hole = true;
        }

        return true;
    }

    return false;
}

static ExtrusionEntityCollection traverse_loops(const PerimeterGenerator &perimeter_generator, const PerimeterGeneratorLoops &loops, ThickPolylines &thin_walls,
    bool &steep_overhang_contour, bool &steep_overhang_hole)
{
    ExtrusionEntityCollection   coll;
    
    bool overhangs_reverse = perimeter_generator.config->overhang_reverse &&
                             perimeter_generator.layer_id % 2 == 1;

    for (const PerimeterGeneratorLoop &loop : loops) {
        bool is_external = loop.is_external();
        bool is_small_width = loop.is_smaller_width_perimeter;

        ExtrusionRole role;
        ExtrusionLoopRole loop_role;
        role = is_external ? erExternalPerimeter : erPerimeter;
        if (loop.is_internal_contour()) {
            loop_role = elrInternal;
        } else {
            loop_role = loop.is_contour? elrDefault : elrHole;
        }

        const std::vector<Polygons> *lower_polygons_series;
        double extrusion_mm3_per_mm;
        double extrusion_width;
        if (is_external) {
            if (is_small_width) {
                lower_polygons_series = &perimeter_generator.m_smaller_external_lower_polygons_series;
                extrusion_mm3_per_mm = perimeter_generator.smaller_width_ext_mm3_per_mm();
                extrusion_width = perimeter_generator.smaller_ext_perimeter_flow.width();
            } else {
                lower_polygons_series = &perimeter_generator.m_external_lower_polygons_series;
                extrusion_mm3_per_mm = perimeter_generator.ext_mm3_per_mm();
                extrusion_width = perimeter_generator.ext_perimeter_flow.width();
            }
        } else {
            lower_polygons_series = &perimeter_generator.m_lower_polygons_series;
            extrusion_mm3_per_mm = perimeter_generator.mm3_per_mm();
            extrusion_width = perimeter_generator.perimeter_flow.width();
        }

        const Polygon polygon = apply_fuzzy_skin(loop.polygon, perimeter_generator, loop.depth, loop.is_contour);

        ExtrusionPaths paths;
        if (perimeter_generator.config->detect_overhang_wall && perimeter_generator.layer_id > perimeter_generator.object_config->raft_layers) {
            BoundingBox bbox(polygon.points);
            bbox.offset(SCALED_EPSILON);

            if (overhangs_reverse && perimeter_generator.has_fuzzy_skin) {
                if (loop.is_contour) {
                    steep_overhang_contour = true;
                } else if (perimeter_generator.has_fuzzy_hole) {
                    steep_overhang_hole = true;
                }
            }
            bool found_steep_overhang = (loop.is_contour && steep_overhang_contour) || (!loop.is_contour && steep_overhang_hole);
            if (overhangs_reverse && !found_steep_overhang) {
                detect_steep_overhang(perimeter_generator.config, loop.is_contour, bbox, extrusion_width, Polygons{polygon}, perimeter_generator.lower_slices,
                                      steep_overhang_contour, steep_overhang_hole);
            }

            Polylines remain_polines;

            Polygons lower_polygons_series_clipped = ClipperUtils::clip_clipper_polygons_with_subject_bbox(lower_polygons_series->back(), bbox);

            Polylines inside_polines = intersection_pl({polygon}, lower_polygons_series_clipped);


            remain_polines = diff_pl({polygon}, lower_polygons_series_clipped);

            if (!inside_polines.empty())
                extrusion_paths_append(
                    paths,
                    std::move(inside_polines),
                    role,
                    extrusion_mm3_per_mm,
                    extrusion_width,
                    (float)perimeter_generator.layer_height);
            
            if (remain_polines.size() != 0) {
                extrusion_paths_append(paths, std::move(remain_polines),
                                       erOverhangPerimeter, perimeter_generator.mm3_per_mm_overhang(),
                                       perimeter_generator.overhang_flow.width(),
                                       perimeter_generator.overhang_flow.height());
            }

            if(paths.empty()) continue;
            Point start_pt = Point(paths.front().first_point().x(), paths.front().first_point().y());
            chain_and_reorder_extrusion_paths(paths, &start_pt);
        } else {
            if (overhangs_reverse && perimeter_generator.layer_id > perimeter_generator.object_config->raft_layers) {
                steep_overhang_contour = true;
                steep_overhang_hole    = true;
            }

            ExtrusionPath path(role);
            path.polyline = Polyline3(polygon.split_at_first_point());
            path.mm3_per_mm = extrusion_mm3_per_mm;
            path.width = extrusion_width;
            path.height     = (float)perimeter_generator.layer_height;
            paths.emplace_back(std::move(path));
        }

        coll.append(ExtrusionLoop(std::move(paths), loop_role));
    }

    if (! thin_walls.empty()) {
        for (auto& thin_wall : thin_walls) {
            Arachne::ExtrusionLine el(0, true);
            el.junctions.reserve(thin_wall.points.size());
            for (int i = 0; i < thin_wall.points.size(); i++) {
                el.junctions.emplace_back(thin_wall.points[i], thin_wall.width[i], 0);
            }

            apply_fuzzy_skin(&el, perimeter_generator, true, thin_wall.is_closed());

            thin_wall = Arachne::to_thick_polyline(el);
        }

        variable_width(thin_walls, erExternalPerimeter, perimeter_generator.ext_perimeter_flow, coll.entities);
        thin_walls.clear();
    }

	Point zero_point(0, 0);
	std::vector<std::pair<size_t, bool>> chain = chain_extrusion_entities(coll.entities, &zero_point);
    ExtrusionEntityCollection out;
    for (const std::pair<size_t, bool> &idx : chain) {
		assert(coll.entities[idx.first] != nullptr);
        if (idx.first >= loops.size()) {
			out.entities.reserve(out.entities.size() + 1);
            out.entities.emplace_back(coll.entities[idx.first]);
			coll.entities[idx.first] = nullptr;
            if (idx.second)
				out.entities.back()->reverse();
        } else {
            const PerimeterGeneratorLoop &loop = loops[idx.first];
            assert(thin_walls.empty());
            ExtrusionEntityCollection children = traverse_loops(perimeter_generator, loop.children, thin_walls, steep_overhang_contour, steep_overhang_hole);
            out.entities.reserve(out.entities.size() + children.entities.size() + 1);
            ExtrusionLoop *eloop = static_cast<ExtrusionLoop*>(coll.entities[idx.first]);
            coll.entities[idx.first] = nullptr;

            if ((perimeter_generator.config->wall_direction == WallDirection::CounterClockwise) == (loop.is_contour || loop.is_thin_wall_hole))
                eloop->make_counter_clockwise();
            else
                eloop->make_clockwise();

            eloop->inset_idx = loop.depth;
            if (loop.is_contour) {
                out.append(std::move(children.entities));
                out.entities.emplace_back(eloop);
            } else {
                out.entities.emplace_back(eloop);
                out.append(std::move(children.entities));
            }
        }
    }
    return out;
}

static bool is_whole_path(const ClipperZUtils::ZPaths &pieces, const ClipperZUtils::ZPath &path)
{
    if (pieces.size() != 1 || pieces.front().size() != path.size())
        return false;
    const auto same_place = [](const ClipperZUtils::ZPoint &a, const ClipperZUtils::ZPoint &b) { return a.x() == b.x() && a.y() == b.y(); };
    return std::equal(path.begin(), path.end(), pieces.front().begin(), same_place) || std::equal(path.begin(), path.end(), pieces.front().rbegin(), same_place);
}

static ClipperZUtils::ZPaths clip_extrusion(const ClipperZUtils::ZPath& subject, const ClipperZUtils::ZPaths& clip, ClipType clipType)
{
    auto zfill = [](const ClipperZUtils::ZPoint& e1bot, const ClipperZUtils::ZPoint& e1top, const ClipperZUtils::ZPoint& e2bot,
        const ClipperZUtils::ZPoint& e2top, ClipperZUtils::ZPoint& pt) {
            ClipperZUtils::ZPoint start = e1bot;
            ClipperZUtils::ZPoint end = e1top;

            if (start.z() <= 0 && end.z() <= 0) {
                start = e2bot;
                end = e2top;
            }

            assert(start.z() >= 0 && end.z() >= 0);

            double length_sqr = (end - start).cast<double>().squaredNorm();
            double dist_sqr = (pt - start).cast<double>().squaredNorm();
            double t = std::sqrt(dist_sqr / length_sqr);

            pt.z() = start.z() + coord_t((end.z() - start.z()) * t);
        };

    ClipperZUtils::ZPaths clipped_paths = ClipperZUtils::clip_zpaths(clipType, ClipperZUtils::ZPaths{ subject }, true, clip, zfill);

    for (ClipperZUtils::ZPath& path : clipped_paths)
        for (ClipperZUtils::ZPoint& c_pt : path)
            if (c_pt.z() == 0) {
                if (subject.size() <= 2)
                    continue;

                const Point pt(c_pt.x(), c_pt.y());
                Point       projected_pt_min;
                auto        it_min = subject.begin();
                auto        dist_sqr_min = std::numeric_limits<double>::max();
                Point       prev(subject.front().x(), subject.front().y());
                for (auto it = std::next(subject.begin()); it != subject.end(); ++it) {
                    Point curr(it->x(), it->y());
                    Point projected_pt = pt.projection_onto(Line(prev, curr));
                    if (double dist_sqr = (projected_pt - pt).cast<double>().squaredNorm(); dist_sqr < dist_sqr_min) {
                        dist_sqr_min = dist_sqr;
                        projected_pt_min = projected_pt;
                        it_min = std::prev(it);
                    }
                    prev = curr;
                }

                assert(dist_sqr_min <= SCALED_EPSILON);
                assert(std::next(it_min) != subject.end());

                const Point  pt_a(it_min->x(), it_min->y());
                const Point  pt_b(std::next(it_min)->x(), std::next(it_min)->y());
                const double line_len = (pt_b - pt_a).cast<double>().norm();
                const double dist = (projected_pt_min - pt_a).cast<double>().norm();
                c_pt.z() = coord_t(double(it_min->z()) + (dist / line_len) * double(std::next(it_min)->z() - it_min->z()));
            }

    assert([&clipped_paths = std::as_const(clipped_paths)]() -> bool {
        for (const ClipperZUtils::ZPath& path : clipped_paths)
            for (const ClipperZUtils::ZPoint& pt : path)
                if (pt.z() <= 0)
                    return false;
        return true;
    }());

    return clipped_paths;
}

static double clipper_z_path_length(const ClipperZUtils::ZPath &path)
{
    double len = 0.;
    for (size_t i = 1; i < path.size(); ++ i)
        len += (Vec2d(double(path[i].x()), double(path[i].y())) - Vec2d(double(path[i - 1].x()), double(path[i - 1].y()))).norm();
    return len;
}

struct PerimeterGeneratorArachneExtrusion
{
    Arachne::ExtrusionLine* extrusion = nullptr;
    bool is_contour = false;
};

static ExtrusionEntityCollection traverse_extrusions(const PerimeterGenerator& perimeter_generator, std::vector<PerimeterGeneratorArachneExtrusion>& pg_extrusions,
    bool &steep_overhang_contour, bool &steep_overhang_hole)
{
    bool overhangs_reverse = perimeter_generator.config->overhang_reverse &&
                             perimeter_generator.layer_id % 2 == 1;

    ExtrusionEntityCollection extrusion_coll;
    for (PerimeterGeneratorArachneExtrusion& pg_extrusion : pg_extrusions) {
        Arachne::ExtrusionLine* extrusion = pg_extrusion.extrusion;
        if (extrusion->empty())
            continue;

        const bool    is_external = extrusion->inset_idx == 0;
        ExtrusionRole role = is_external ? erExternalPerimeter : erPerimeter;

        const bool  is_contour = !extrusion->is_closed || pg_extrusion.is_contour;
        apply_fuzzy_skin(extrusion, perimeter_generator, is_contour, extrusion->is_closed);

        ExtrusionPaths paths;
        if (perimeter_generator.config->detect_overhang_wall && perimeter_generator.layer_id > perimeter_generator.object_config->raft_layers) {
            ClipperZUtils::ZPath extrusion_path;
            extrusion_path.reserve(extrusion->size());
            BoundingBox extrusion_path_bbox;
            for (const Arachne::ExtrusionJunction &ej : extrusion->junctions) {
                extrusion_path.emplace_back(ej.p.x(), ej.p.y(), ej.w);
                extrusion_path_bbox.merge(Point(ej.p.x(), ej.p.y()));
            }

            ClipperZUtils::ZPaths lower_slices_paths;
            {
                lower_slices_paths.reserve(perimeter_generator.lower_slices_polygons().size());
                Points clipped;
                extrusion_path_bbox.offset(SCALED_EPSILON);
                for (const Polygon &poly : perimeter_generator.lower_slices_polygons()) {
                    clipped.clear();
                    ClipperUtils::clip_clipper_polygon_with_subject_bbox(poly.points, extrusion_path_bbox, clipped);
                    if (!clipped.empty()) {
                        lower_slices_paths.emplace_back();
                        ClipperZUtils::ZPath &out = lower_slices_paths.back();
                        out.reserve(clipped.size());
                        for (const Point &pt : clipped)
                          out.emplace_back(pt.x(), pt.y(), 0);
                    }
                }
            }

            const ClipperZUtils::ZPaths supported = clip_extrusion(extrusion_path, lower_slices_paths, ctIntersection);
            const bool fully_supported = is_whole_path(supported, extrusion_path);
            extrusion_paths_append(paths, supported, role,
                                   is_external ? perimeter_generator.ext_perimeter_flow : perimeter_generator.perimeter_flow);

            if (overhangs_reverse && perimeter_generator.has_fuzzy_skin) {
                if (pg_extrusion.is_contour) {
                    steep_overhang_contour = true;
                } else if (perimeter_generator.has_fuzzy_hole) {
                    steep_overhang_hole = true;
                }
            }
            bool found_steep_overhang = (pg_extrusion.is_contour && steep_overhang_contour) || (!pg_extrusion.is_contour && steep_overhang_hole);
            if (overhangs_reverse && !found_steep_overhang) {
                std::map<double, ExtrusionPaths> recognization_paths;
                for (const ExtrusionPath &path : paths) {
                    if (recognization_paths.count(path.width))
                        recognization_paths[path.width].emplace_back(std::move(path));
                    else
                        recognization_paths.insert(std::pair<double, ExtrusionPaths>(path.width, {std::move(path)}));
                }
                for (const auto &it : recognization_paths) {
                    Polylines be_clipped;

                    for (const ExtrusionPath &p : it.second) {
                        be_clipped.emplace_back(p.polyline.to_polyline());
                    }

                    BoundingBox extrusion_bboxs = get_extents(be_clipped);

                    if (detect_steep_overhang(perimeter_generator.config, pg_extrusion.is_contour, extrusion_bboxs, it.first, be_clipped, perimeter_generator.lower_slices,
                        steep_overhang_contour, steep_overhang_hole)) {
                        break;
                    }
                }
            }

            if (!fully_supported)
                extrusion_paths_append(paths, clip_extrusion(extrusion_path, lower_slices_paths, ctDifference), erOverhangPerimeter,
                    perimeter_generator.overhang_flow);

            if (!paths.empty()) {
                Point start_point = paths.front().first_point();
                if (!extrusion->is_closed) {
                    struct PointInfo
                    {
                        size_t occurrence = 0;
                        bool   is_overhang = false;
                    };
                    std::unordered_map<Point, PointInfo, PointHash> point_occurrence;
                    for (const ExtrusionPath& path : paths) {
                        Point first_p = path.polyline.first_point().to_point();
                        Point last_p  = path.polyline.last_point().to_point();
                        ++point_occurrence[first_p].occurrence;
                        ++point_occurrence[last_p].occurrence;
                        if (path.role() == erOverhangPerimeter) {
                            point_occurrence[first_p].is_overhang = true;
                            point_occurrence[last_p].is_overhang = true;
                        }
                    }

                    for (const std::pair<Point, PointInfo> pt : point_occurrence)
                        if (pt.second.occurrence == 1) {
                            start_point = pt.first;
                            if (!pt.second.is_overhang) {
                                start_point = pt.first;
                                break;
                            }
                        }
                }

                chain_and_reorder_extrusion_paths(paths, &start_point);

                if (overhangs_reverse) {
                    for (const ExtrusionPath& path : paths) {
                        if (path.role() == erOverhangPerimeter) {
                            if (pg_extrusion.is_contour)
                                steep_overhang_contour = true;
                            else
                                steep_overhang_hole = true;
                            break;
                        }
                    }
                }
            }
        }
        else {
            if (overhangs_reverse && perimeter_generator.layer_id > perimeter_generator.object_config->raft_layers) {
                steep_overhang_contour = true;
                steep_overhang_hole    = true;
            }

            extrusion_paths_append(paths, *extrusion, role, is_external ? perimeter_generator.ext_perimeter_flow : perimeter_generator.perimeter_flow);
        }

        if (!paths.empty()) {
            if (extrusion->is_closed) {
                ExtrusionLoop extrusion_loop(std::move(paths), pg_extrusion.is_contour ? elrDefault : elrHole);
                extrusion_loop.inset_idx = extrusion->inset_idx;
                if ((perimeter_generator.config->wall_direction == WallDirection::CounterClockwise) ==
                    (pg_extrusion.is_contour || pg_extrusions.size() == 2))
                    extrusion_loop.make_counter_clockwise();
                else
                    extrusion_loop.make_clockwise();
                for (auto it = std::next(extrusion_loop.paths.begin()); it != extrusion_loop.paths.end(); ++it) {
                    assert(it->polyline.points.size() >= 2);
                    assert(std::prev(it)->polyline.last_point() == it->polyline.first_point());
                }
                assert(extrusion_loop.paths.front().first_point() == extrusion_loop.paths.back().last_point());
                extrusion_coll.append(std::move(extrusion_loop));
                const bool thin_wall_hole = !pg_extrusion.is_contour && pg_extrusions.size() == 2;
                if (thin_wall_hole && perimeter_generator.config->wall_sequence != WallSequence::OuterInner &&
                    !perimeter_generator.outer_walls_first_for_brim())
                    std::reverse(extrusion_coll.entities.begin(), extrusion_coll.entities.end());
            }
            else {
                for (auto it = std::next(paths.begin()); it != paths.end(); ++it) {
                    assert(it->polyline.points.size() >= 2);
                    assert(std::prev(it)->polyline.last_point() == it->polyline.first_point());
                }
                ExtrusionMultiPath multi_path;
                multi_path.inset_idx = extrusion->inset_idx;
                multi_path.paths.emplace_back(std::move(paths.front()));

                for (auto it_path = std::next(paths.begin()); it_path != paths.end(); ++it_path) {
                    if (multi_path.paths.back().last_point() != it_path->first_point()) {
                        extrusion_coll.append(ExtrusionMultiPath(std::move(multi_path)));
                        multi_path = ExtrusionMultiPath();
                        multi_path.inset_idx = extrusion->inset_idx;
                    }
                    multi_path.paths.emplace_back(std::move(*it_path));
                }

                extrusion_coll.append(ExtrusionMultiPath(std::move(multi_path)));
            }
        }
    }

    return extrusion_coll;
}

static bool has_top_shell_layers(const PrintRegionConfig &config)
{
    return config.top_shell_layers.value > 0;
}

static bool has_bottom_shell_layers(const PrintRegionConfig &config)
{
    return config.bottom_shell_layers.value > 0;
}

static bool top_fill_replaces_inner_walls(const PrintRegionConfig &config)
{
    return has_top_shell_layers(config) && config.top_surface_density.value > 0 && config.top_surface_expansion.value > 0;
}

enum class TopOverlap { None, Partial, Full };

static bool point_over_top(const Point &p, const ExPolygons &top_region, const BoundingBox &top_region_bbox)
{
    if (! top_region_bbox.contains(p))
        return false;
    for (const ExPolygon &ex : top_region)
        if (ex.contains(p, false))
            return true;
    return false;
}

static TopOverlap classify_over_top(const Points &pts, const ExPolygons &top_region, const BoundingBox &top_region_bbox)
{
    size_t inside = 0;
    for (const Point &p : pts)
        if (point_over_top(p, top_region, top_region_bbox))
            ++ inside;
    return inside == 0 ? TopOverlap::None : inside == pts.size() ? TopOverlap::Full : TopOverlap::Partial;
}

static TopOverlap classify_over_top(const Arachne::ExtrusionLine &el, const ExPolygons &top_region, const BoundingBox &top_region_bbox)
{
    size_t inside = 0;
    for (const Arachne::ExtrusionJunction &j : el.junctions)
        if (point_over_top(j.p, top_region, top_region_bbox))
            ++ inside;
    return inside == 0 ? TopOverlap::None : inside == el.junctions.size() ? TopOverlap::Full : TopOverlap::Partial;
}

static void clip_inner_walls_over_top(std::vector<Arachne::VariableWidthLines> &inner_perimeters, const ExPolygons &top_region, coord_t perimeter_width, Polygons &kept_over_top)
{
    const BoundingBox top_region_bbox = get_extents(top_region).inflated(SCALED_EPSILON);
    auto covered_by = [](const Arachne::ExtrusionLine &el) {
        Polyline centerline;
        centerline.points.reserve(el.junctions.size());
        coord_t width = 0;
        for (const Arachne::ExtrusionJunction &j : el.junctions) {
            centerline.points.emplace_back(j.p);
            width = std::max(width, j.w);
        }
        return offset(centerline, float(width) / 2.f);
    };
    ClipperZUtils::ZPaths top_paths_z;
    for (const Polygon &poly : to_polygons(offset_ex(top_region, float(perimeter_width) / 2.f))) {
        top_paths_z.emplace_back();
        ClipperZUtils::ZPath &out = top_paths_z.back();
        out.reserve(poly.points.size());
        for (const Point &pt : poly.points)
            out.emplace_back(pt.x(), pt.y(), 0);
    }
    for (Arachne::VariableWidthLines &inner_perimeter : inner_perimeters) {
        Arachne::VariableWidthLines kept;
        kept.reserve(inner_perimeter.size());
        for (Arachne::ExtrusionLine &el : inner_perimeter) {
            if (el.empty())
                continue;
            const TopOverlap overlap = classify_over_top(el, top_region, top_region_bbox);
            if (overlap == TopOverlap::None) {
                kept.emplace_back(std::move(el));
                continue;
            }
            if (overlap == TopOverlap::Full)
                continue;
            ClipperZUtils::ZPath subject;
            subject.reserve(el.size());
            for (const Arachne::ExtrusionJunction &j : el.junctions)
                subject.emplace_back(j.p.x(), j.p.y(), j.w);
            ClipperZUtils::ZPaths pieces = clip_extrusion(subject, top_paths_z, ctDifference);

            auto same_pt = [](const ClipperZUtils::ZPoint &p, const ClipperZUtils::ZPoint &q) {
                return std::abs(p.x() - q.x()) <= SCALED_EPSILON && std::abs(p.y() - q.y()) <= SCALED_EPSILON;
            };
            for (size_t i = 0; i < pieces.size(); ++ i) {
                for (size_t j = i + 1; j < pieces.size();) {
                    ClipperZUtils::ZPath &a = pieces[i];
                    ClipperZUtils::ZPath &b = pieces[j];
                    if (same_pt(a.front(), b.front()) || same_pt(a.front(), b.back()))
                        std::reverse(a.begin(), a.end());
                    if (same_pt(a.back(), b.back()))
                        std::reverse(b.begin(), b.end());
                    if (same_pt(a.back(), b.front())) {
                        a.insert(a.end(), b.begin() + 1, b.end());
                        pieces.erase(pieces.begin() + j);
                        j = i + 1;
                    } else
                        ++ j;
                }
            }

            double kept_length = 0.;
            for (const ClipperZUtils::ZPath &path : pieces)
                kept_length += clipper_z_path_length(path);
            if (clipper_z_path_length(subject) - kept_length < 2. * double(perimeter_width)) {
                append(kept_over_top, covered_by(el));
                kept.emplace_back(std::move(el));
                continue;
            }

            for (const ClipperZUtils::ZPath &path : pieces) {
                Arachne::ExtrusionLine clipped(el.inset_idx, el.is_odd);
                clipped.junctions.reserve(path.size());
                for (const ClipperZUtils::ZPoint &pt : path)
                    clipped.junctions.emplace_back(Point(pt.x(), pt.y()), coord_t(pt.z()), el.inset_idx);
                if (clipped.size() >= 2 && clipped.getLength() >= perimeter_width)
                    kept.emplace_back(std::move(clipped));
            }
        }
        inner_perimeter = std::move(kept);
    }
}

static coord_t widest_bead(const std::vector<Arachne::VariableWidthLines> &walls)
{
    coord_t widest = 0;
    for (const Arachne::VariableWidthLines &group : walls)
        for (const Arachne::ExtrusionLine &el : group)
            for (const Arachne::ExtrusionJunction &j : el.junctions)
                widest = std::max(widest, j.w);
    return widest;
}

static double length_off_reference(const std::vector<Arachne::VariableWidthLines> &walls, const Arachne::VariableWidthLines &reference,
                                   const ExPolygons &excluded, coord_t tolerance)
{
    auto append_centerlines = [](const Arachne::VariableWidthLines &lines, Polylines &out) {
        for (const Arachne::ExtrusionLine &el : lines) {
            if (el.junctions.size() < 2)
                continue;
            Polyline &centerline = out.emplace_back();
            centerline.points.reserve(el.junctions.size());
            for (const Arachne::ExtrusionJunction &j : el.junctions)
                centerline.points.emplace_back(j.p);
        }
    };
    Polylines wall_centerlines;
    Polylines reference_centerlines;
    for (const Arachne::VariableWidthLines &group : walls)
        append_centerlines(group, wall_centerlines);
    append_centerlines(reference, reference_centerlines);

    Polylines off_reference = diff_pl(wall_centerlines, offset(reference_centerlines, float(tolerance)));
    if (! excluded.empty())
        off_reference = diff_pl(off_reference, excluded);
    return total_length(off_reference);
}

static Polygons walls_footprint(const Arachne::VariableWidthLines &walls)
{
    Polygons footprint;
    for (const Arachne::ExtrusionLine &el : walls)
        for (size_t i = 1; i < el.junctions.size(); ++ i) {
            const Arachne::ExtrusionJunction &a     = el.junctions[i - 1];
            const Arachne::ExtrusionJunction &b     = el.junctions[i];
            const coord_t                     width = std::max(a.w, b.w);
            if (width > 0)
                append(footprint, offset(Polyline(a.p, b.p), float(width) / 2.f));
        }
    return union_(footprint);
}

void PerimeterGenerator::split_top_surfaces(const ExPolygons &orig_polygons, ExPolygons &top_fills,
                                            ExPolygons &non_top_polygons, ExPolygons &fill_clip) const {
    coord_t perimeter_width = this->perimeter_flow.scaled_width();
    coord_t perimeter_spacing = this->perimeter_flow.scaled_spacing();

    coord_t ext_perimeter_width = this->ext_perimeter_flow.scaled_width();
    coord_t ext_perimeter_spacing = this->ext_perimeter_flow.scaled_spacing();

    bool has_gap_fill = this->config->gap_infill_speed.get_at(get_extruder_index(*print_config, this->config->outer_wall_filament_id - 1)) > 0;

    coord_t offset_top_surface =
        scale_(0.9 * (config->wall_loops.value == 0
                          ? 0.
                          : unscaled(double(ext_perimeter_width +
                                            perimeter_spacing * int(int(config->wall_loops.value) - int(1))))));
    if (offset_top_surface >
        0.9 * (config->wall_loops.value <= 1 ? 0. : (perimeter_spacing * (config->wall_loops.value - 1))))
        offset_top_surface -=
            coord_t(0.9 * (config->wall_loops.value <= 1 ? 0. : (perimeter_spacing * (config->wall_loops.value - 1))));
    else
        offset_top_surface = 0;
    BoundingBox last_box = get_extents(orig_polygons);
    last_box.offset(SCALED_EPSILON);

    double min_width_top_surface = std::max(double(ext_perimeter_spacing / 2. + 10), top_width_scale * scale_(config->min_width_top_surface.get_abs_value(unscale_(perimeter_width))));

    Polygons upper_polygons_series_clipped;
    if (object_config->interface_shells) {
        auto upper_slicer_same_region = to_expolygons(this->upper_slices_same_region->surfaces);
        upper_polygons_series_clipped = ClipperUtils::clip_clipper_polygons_with_subject_bbox(upper_slicer_same_region, last_box);
    } else
        upper_polygons_series_clipped = ClipperUtils::clip_clipper_polygons_with_subject_bbox(*this->upper_slices, last_box);

    upper_polygons_series_clipped          = offset(upper_polygons_series_clipped, min_width_top_surface);

    fill_clip = offset_ex(orig_polygons, -double(ext_perimeter_spacing));
    ExPolygons grown_lower_slices;
    ExPolygons bridge_checker;
    auto nozzle_diameter = this->print_config->nozzle_diameter.get_at(this->config->outer_wall_filament_id - 1);
    if (this->lower_slices != NULL) {
        Polygons lower_polygons_series_clipped =
            ClipperUtils::clip_clipper_polygons_with_subject_bbox(*this->lower_slices, last_box);
        double bridge_offset = std::max(double(ext_perimeter_spacing), (double(perimeter_width)));
        const float bridge_margin =
            std::min(float(scale_(BRIDGE_INFILL_MARGIN)), float(scale_(nozzle_diameter * BRIDGE_INFILL_MARGIN / 0.4)));
        bridge_checker = offset_ex(diff_ex(orig_polygons, lower_polygons_series_clipped, ApplySafetyOffset::Yes),
                                   1.5 * bridge_offset + bridge_margin + perimeter_spacing / 2.);
    }
    ExPolygons delete_bridge = diff_ex(orig_polygons, bridge_checker, ApplySafetyOffset::Yes);

    ExPolygons top_polygons = diff_ex(delete_bridge, upper_polygons_series_clipped, ApplySafetyOffset::Yes);

    ExPolygons temp_gap = diff_ex(top_polygons, fill_clip);
    ExPolygons inner_polygons =
        diff_ex(orig_polygons,
                offset_ex(top_polygons, offset_top_surface + min_width_top_surface - double(ext_perimeter_spacing / 2.)),
                ApplySafetyOffset::Yes);
    top_polygons = diff_ex(fill_clip, inner_polygons, ApplySafetyOffset::Yes);
    top_fills = union_ex(top_fills, top_polygons);
    double infill_spacing_unscaled = this->config->sparse_infill_line_width.get_abs_value(nozzle_diameter);
    if (infill_spacing_unscaled == 0) infill_spacing_unscaled = Flow::auto_extrusion_width(frInfill, nozzle_diameter);
    fill_clip = offset_ex(orig_polygons, double(ext_perimeter_spacing / 2.) - scale_(infill_spacing_unscaled / 2.));

    non_top_polygons = intersection_ex(inner_polygons, orig_polygons);
    if (has_gap_fill)
        non_top_polygons = union_ex(non_top_polygons, temp_gap);
}

bool paths_touch(const ExtrusionPath &path_one, const ExtrusionPath &path_two, double limit_distance)
{
    AABBTreeLines::LinesDistancer<Line> lines_two{path_two.as_polyline().lines()};
    for (size_t pt_idx = 0; pt_idx < path_one.polyline.size(); pt_idx++) {
        Point pt = path_one.polyline.points[pt_idx].to_point();
        if (lines_two.distance_from_lines<false>(pt) < limit_distance) {
            return true;
        }
    }
    AABBTreeLines::LinesDistancer<Line> lines_one{path_one.as_polyline().lines()};
    for (size_t pt_idx = 0; pt_idx < path_two.polyline.size(); pt_idx++) {
        Point pt = path_two.polyline.points[pt_idx].to_point();
        if (lines_one.distance_from_lines<false>(pt) < limit_distance) {
            return true;
        }
    }
    return false;
}

Polylines reconnect_polylines(const Polylines &polylines, double limit_distance)
{
    if (polylines.empty())
        return polylines;

    std::unordered_map<size_t, Polyline> connected;
    connected.reserve(polylines.size());
    for (size_t i = 0; i < polylines.size(); i++) {
        if (!polylines[i].empty()) {
            connected.emplace(i, polylines[i]);
        }
    }

    for (size_t a = 0; a < polylines.size(); a++) {
        if (connected.find(a) == connected.end()) {
            continue;
        }
        Polyline &base = connected.at(a);
        for (size_t b = a + 1; b < polylines.size(); b++) {
            if (connected.find(b) == connected.end()) {
                continue;
            }
            Polyline &next = connected.at(b);
            if ((base.last_point() - next.first_point()).cast<double>().squaredNorm() < limit_distance * limit_distance) {
                base.append(std::move(next));
                connected.erase(b);
            } else if ((base.last_point() - next.last_point()).cast<double>().squaredNorm() < limit_distance * limit_distance) {
                base.points.insert(base.points.end(), next.points.rbegin(), next.points.rend());
                connected.erase(b);
            } else if ((base.first_point() - next.last_point()).cast<double>().squaredNorm() < limit_distance * limit_distance) {
                next.append(std::move(base));
                base = std::move(next);
                base.reverse();
                connected.erase(b);
            } else if ((base.first_point() - next.first_point()).cast<double>().squaredNorm() < limit_distance * limit_distance) {
                base.reverse();
                base.append(std::move(next));
                base.reverse();
                connected.erase(b);
            }
        }
    }

    Polylines result;
    for (auto &ext : connected) {
        result.push_back(std::move(ext.second));
    }

    return result;
}

ExtrusionPaths sort_extra_perimeters(const ExtrusionPaths& extra_perims, int index_of_first_unanchored, double extrusion_spacing)
{
    if (extra_perims.empty()) return {};

    std::vector<std::unordered_set<size_t>> dependencies(extra_perims.size());
    for (size_t path_idx = 0; path_idx < extra_perims.size(); path_idx++) {
        for (size_t prev_path_idx = 0; prev_path_idx < path_idx; prev_path_idx++) {
            if (paths_touch(extra_perims[path_idx], extra_perims[prev_path_idx], extrusion_spacing * 1.5f)) {
                       dependencies[path_idx].insert(prev_path_idx);        
            }
        }
    }

    std::vector<bool> processed(extra_perims.size(), false);
    for (int path_idx = 0; path_idx < index_of_first_unanchored; path_idx++) {
        processed[path_idx] = true;
    }

    for (size_t i = index_of_first_unanchored; i < extra_perims.size(); i++) {
        bool change = false;
        for (size_t path_idx = index_of_first_unanchored; path_idx < extra_perims.size(); path_idx++) {
            if (processed[path_idx])
                       continue;
            auto processed_dep = std::find_if(dependencies[path_idx].begin(), dependencies[path_idx].end(),
                                              [&](size_t dep) { return processed[dep]; });
            if (processed_dep != dependencies[path_idx].end()) {
                for (auto it = dependencies[path_idx].begin(); it != dependencies[path_idx].end();) {
                    if (!processed[*it]) {
                        dependencies[*it].insert(path_idx);
                        dependencies[path_idx].erase(it++);
                    } else {
                        ++it;
                    }
                }
                processed[path_idx] = true;
                change              = true;
            }
        }
        if (!change) {
            break;
        }
    }

    Point current_point = extra_perims.begin()->first_point();

    ExtrusionPaths sorted_paths{};
    size_t         null_idx = size_t(-1);
    size_t         next_idx = null_idx;
    bool           reverse  = false;
    while (true) {
        if (next_idx == null_idx) {
            double dist = std::numeric_limits<double>::max();
            for (size_t path_idx = 0; path_idx < extra_perims.size(); path_idx++) {
                if (!dependencies[path_idx].empty())
                    continue;
                const auto &path   = extra_perims[path_idx];
                double      dist_a = (path.first_point() - current_point).cast<double>().squaredNorm();
                if (dist_a < dist) {
                    dist     = dist_a;
                    next_idx = path_idx;
                    reverse  = false;
                }
                double dist_b = (path.last_point() - current_point).cast<double>().squaredNorm();
                if (dist_b < dist) {
                    dist     = dist_b;
                    next_idx = path_idx;
                    reverse  = true;
                }
            }
            if (next_idx == null_idx) {
                       break;
            }
        } else {
            ExtrusionPath path = extra_perims[next_idx];
            if (reverse) {
                path.reverse();
            }
            sorted_paths.push_back(path);
            assert(dependencies[next_idx].empty());
            dependencies[next_idx].insert(null_idx);
            current_point = sorted_paths.back().last_point();
            for (size_t path_idx = 0; path_idx < extra_perims.size(); path_idx++) {
                dependencies[path_idx].erase(next_idx);
            }
            double dist = std::numeric_limits<double>::max();
            next_idx    = null_idx;

            for (size_t path_idx = next_idx + 1; path_idx < extra_perims.size(); path_idx++) {
                if (!dependencies[path_idx].empty()) {
                    continue;
                }
                const ExtrusionPath &next_path = extra_perims[path_idx];
                double               dist_a    = (next_path.first_point() - current_point).cast<double>().squaredNorm();
                if (dist_a < dist) {
                    dist     = dist_a;
                    next_idx = path_idx;
                    reverse  = false;
                }
                double dist_b = (next_path.last_point() - current_point).cast<double>().squaredNorm();
                if (dist_b < dist) {
                    dist     = dist_b;
                    next_idx = path_idx;
                    reverse  = true;
                }
            }
            if (dist > scaled(5.0)) {
                next_idx = null_idx;
            }
        }
    }

    ExtrusionPaths reconnected;
    reconnected.reserve(sorted_paths.size());
    for (const ExtrusionPath &path : sorted_paths) {
        if (!reconnected.empty() && (reconnected.back().last_point() - path.first_point()).cast<double>().squaredNorm() <
                                        extrusion_spacing * extrusion_spacing * 4.0) {
            reconnected.back().polyline.points.insert(reconnected.back().polyline.points.end(), path.polyline.points.begin(),
                                                      path.polyline.points.end());
        } else {
            reconnected.push_back(path);
        }
    }

    ExtrusionPaths filtered;
    filtered.reserve(reconnected.size());
    for (ExtrusionPath &p : reconnected) {
        if (p.length() > 3 * extrusion_spacing) {
            filtered.push_back(p);
        }
    }

    return filtered;
}

#define EXTRA_PERIMETER_OFFSET_PARAMETERS jtSquare, 0.
std::tuple<std::vector<ExtrusionPaths>, Polygons> generate_extra_perimeters_over_overhangs(ExPolygons               infill_area,
                                                                                           const Polygons          &lower_slices_polygons,
                                                                                           int                      perimeter_count,
                                                                                           const Flow              &overhang_flow,
                                                                                           double                   scaled_resolution,
                                                                                           const PrintObjectConfig &object_config,
                                                                                           const PrintConfig       &print_config)
{
    coord_t anchors_size = std::min(coord_t(scale_(EXTERNAL_INFILL_MARGIN)), overhang_flow.scaled_spacing() * (perimeter_count + 1));

    BoundingBox infill_area_bb = get_extents(infill_area).inflated(SCALED_EPSILON);
    Polygons optimized_lower_slices = ClipperUtils::clip_clipper_polygons_with_subject_bbox(lower_slices_polygons, infill_area_bb);
    Polygons overhangs  = diff(infill_area, optimized_lower_slices);

    if (overhangs.empty()) { return {}; }

    AABBTreeLines::LinesDistancer<Line> lower_layer_aabb_tree{to_lines(optimized_lower_slices)};
    Polygons                            anchors             = intersection(infill_area, optimized_lower_slices);
    Polygons                            inset_anchors       = diff(anchors,
                                                                   expand(overhangs, anchors_size + 0.1 * overhang_flow.scaled_width(), EXTRA_PERIMETER_OFFSET_PARAMETERS));
    Polygons                            inset_overhang_area = diff(infill_area, inset_anchors);

#ifdef EXTRA_PERIM_DEBUG_FILES
    {
        BoundingBox bbox = get_extents(inset_overhang_area);
        bbox.offset(scale_(1.));
        ::Slic3r::SVG svg(debug_out_path("inset_overhang_area").c_str(), bbox);
        for (const Line &line : to_lines(inset_anchors)) svg.draw(line, "purple", scale_(0.25));
        for (const Line &line : to_lines(inset_overhang_area)) svg.draw(line, "red", scale_(0.15));
        svg.Close();
    }
#endif

    Polygons inset_overhang_area_left_unfilled;

    std::vector<ExtrusionPaths> extra_perims;
    for (const ExPolygon &overhang : union_ex(to_expolygons(inset_overhang_area))) {
        Polygons overhang_to_cover = to_polygons(overhang);
        Polygons expanded_overhang_to_cover = expand(overhang_to_cover, 1.1 * overhang_flow.scaled_spacing());
        Polygons shrinked_overhang_to_cover = shrink(overhang_to_cover, 0.1 * overhang_flow.scaled_spacing());

        Polygons real_overhang = intersection(overhang_to_cover, overhangs);
        if (real_overhang.empty()) {
            inset_overhang_area_left_unfilled.insert(inset_overhang_area_left_unfilled.end(), overhang_to_cover.begin(),
                                                     overhang_to_cover.end());
            continue;
        }
        ExtrusionPaths &overhang_region = extra_perims.emplace_back();

        Polygons anchoring         = intersection(expanded_overhang_to_cover, inset_anchors);
        Polygons perimeter_polygon = offset(union_(expand(overhang_to_cover, 0.1 * overhang_flow.scaled_spacing()), anchoring),
                                            -overhang_flow.scaled_spacing() * 0.6);

        Polygon anchoring_convex_hull = Geometry::convex_hull(anchoring);
        double  unbridgeable_area     = area(diff(real_overhang, {anchoring_convex_hull}));

        auto [dir, unsupp_dist] = detect_bridging_direction(real_overhang, anchors);

#ifdef EXTRA_PERIM_DEBUG_FILES
        {
            BoundingBox bbox = get_extents(anchoring_convex_hull);
            bbox.offset(scale_(1.));
            ::Slic3r::SVG svg(debug_out_path("bridge_check").c_str(), bbox);
            for (const Line &line : to_lines(perimeter_polygon)) svg.draw(line, "purple", scale_(0.25));
            for (const Line &line : to_lines(real_overhang)) svg.draw(line, "red", scale_(0.20));
            for (const Line &line : to_lines(anchoring_convex_hull)) svg.draw(line, "green", scale_(0.15));
            for (const Line &line : to_lines(anchoring)) svg.draw(line, "yellow", scale_(0.10));
            for (const Line &line : to_lines(diff_ex(perimeter_polygon, {anchoring_convex_hull}))) svg.draw(line, "black", scale_(0.10));
            for (const Line &line : to_lines(diff_pl(to_polylines(diff(real_overhang, anchors)), expand(anchors, float(SCALED_EPSILON)))))
                svg.draw(line, "blue", scale_(0.30));
            svg.Close();
        }
#endif

        if (unbridgeable_area < 0.2 * area(real_overhang) && unsupp_dist < total_length(real_overhang) * 0.2) {
            inset_overhang_area_left_unfilled.insert(inset_overhang_area_left_unfilled.end(),overhang_to_cover.begin(),overhang_to_cover.end());
            perimeter_polygon.clear();
        } else {
            int continuation_loops = 2;
            while (continuation_loops >= 0) {
                auto prev = perimeter_polygon;
                Polylines perimeter = intersection_pl(to_polylines(perimeter_polygon), shrinked_overhang_to_cover);

                perimeter_polygon = union_(perimeter_polygon, anchoring);
                perimeter_polygon = intersection(offset(perimeter_polygon, -overhang_flow.scaled_spacing()), expanded_overhang_to_cover);

                if (perimeter_polygon.empty()) {
                    Polygons shrinked = intersection(offset(prev, -0.3 * overhang_flow.scaled_spacing()), expanded_overhang_to_cover);
                    if (!shrinked.empty()) {
                        extrusion_paths_append(overhang_region, reconnect_polylines(perimeter, overhang_flow.scaled_spacing()),
                                               ExtrusionRole::erOverhangPerimeter, overhang_flow.mm3_per_mm(), overhang_flow.width(),
                                               overhang_flow.height());
                    }

                    Polylines  fills;
                    ExPolygons gap = shrinked.empty() ? offset_ex(prev, overhang_flow.scaled_spacing() * 0.5) : to_expolygons(shrinked);

                    for (const ExPolygon &ep : gap) {
                        ep.medial_axis(0.75 * overhang_flow.scaled_width(), 3.0 * overhang_flow.scaled_spacing(), &fills);
                    }
                    if (!fills.empty()) {
                        fills = intersection_pl(fills, shrinked_overhang_to_cover);
                        extrusion_paths_append(overhang_region, reconnect_polylines(fills, overhang_flow.scaled_spacing()),
                                               ExtrusionRole::erOverhangPerimeter, overhang_flow.mm3_per_mm(), overhang_flow.width(),
                                               overhang_flow.height());
                    }
                    break;
                } else {
                    extrusion_paths_append(overhang_region, reconnect_polylines(perimeter, overhang_flow.scaled_spacing()),
                                           ExtrusionRole::erOverhangPerimeter, overhang_flow.mm3_per_mm(), overhang_flow.width(),
                                           overhang_flow.height());
                }

                if (intersection(perimeter_polygon, real_overhang).empty()) { continuation_loops--; }

                if (prev == perimeter_polygon) {
#ifdef EXTRA_PERIM_DEBUG_FILES
                    BoundingBox bbox = get_extents(perimeter_polygon);
                    bbox.offset(scale_(5.));
                    ::Slic3r::SVG svg(debug_out_path("perimeter_polygon").c_str(), bbox);
                    for (const Line &line : to_lines(perimeter_polygon)) svg.draw(line, "blue", scale_(0.25));
                    for (const Line &line : to_lines(overhang_to_cover)) svg.draw(line, "red", scale_(0.20));
                    for (const Line &line : to_lines(real_overhang)) svg.draw(line, "green", scale_(0.15));
                    for (const Line &line : to_lines(anchoring)) svg.draw(line, "yellow", scale_(0.10));
                    svg.Close();
#endif
                    break;
                }
            }

            perimeter_polygon = expand(perimeter_polygon, 0.5 * overhang_flow.scaled_spacing());
            perimeter_polygon = union_(perimeter_polygon, anchoring);
            inset_overhang_area_left_unfilled.insert(inset_overhang_area_left_unfilled.end(), perimeter_polygon.begin(),perimeter_polygon.end());

#ifdef EXTRA_PERIM_DEBUG_FILES
            BoundingBox bbox = get_extents(inset_overhang_area);
            bbox.offset(scale_(2.));
            ::Slic3r::SVG svg(debug_out_path("pre_final").c_str(), bbox);
            for (const Line &line : to_lines(perimeter_polygon)) svg.draw(line, "blue", scale_(0.05));
            for (const Line &line : to_lines(anchoring)) svg.draw(line, "green", scale_(0.05));
            for (const Line &line : to_lines(overhang_to_cover)) svg.draw(line, "yellow", scale_(0.05));
            for (const Line &line : to_lines(inset_overhang_area_left_unfilled)) svg.draw(line, "red", scale_(0.05));
            svg.Close();
#endif
            overhang_region.erase(std::remove_if(overhang_region.begin(), overhang_region.end(),
                                                 [](const ExtrusionPath &p) { return p.empty(); }),
                                  overhang_region.end());

            if (!overhang_region.empty()) {
                bool first_overhang_is_closed_and_anchored =
                    (overhang_region.front().first_point() == overhang_region.front().last_point() &&
                     !intersection_pl(overhang_region.front().polyline.to_polyline(), optimized_lower_slices).empty());
                     
                auto is_anchored = [&lower_layer_aabb_tree](const ExtrusionPath &path) {
                    return lower_layer_aabb_tree.distance_from_lines<true>(path.first_point()) <= 0 ||
                           lower_layer_aabb_tree.distance_from_lines<true>(path.last_point()) <= 0;
                };
                if (!first_overhang_is_closed_and_anchored) {
                    std::reverse(overhang_region.begin(), overhang_region.end());
                } else {
                    size_t min_dist_idx = 0;
                    double min_dist = std::numeric_limits<double>::max();
                    for (size_t i = 0; i < overhang_region.front().polyline.size(); i++) {
                        Point p = overhang_region.front().polyline.points[i].to_point();
                        if (double d = lower_layer_aabb_tree.distance_from_lines<true>(p) < min_dist) {
                            min_dist = d;
                            min_dist_idx = i;
                        }
                    }
                    std::rotate(overhang_region.front().polyline.begin(), overhang_region.front().polyline.begin() + min_dist_idx,
                                overhang_region.front().polyline.end());
                }
                auto first_unanchored          = std::stable_partition(overhang_region.begin(), overhang_region.end(), is_anchored);
                int  index_of_first_unanchored = first_unanchored - overhang_region.begin();
                overhang_region = sort_extra_perimeters(overhang_region, index_of_first_unanchored, overhang_flow.scaled_spacing());
            }
        }
    }

#ifdef EXTRA_PERIM_DEBUG_FILES
    BoundingBox bbox = get_extents(inset_overhang_area);
    bbox.offset(scale_(2.));
    ::Slic3r::SVG svg(debug_out_path(("final" + std::to_string(rand())).c_str()).c_str(), bbox);
    for (const Line &line : to_lines(inset_overhang_area_left_unfilled)) svg.draw(line, "blue", scale_(0.05));
    for (const Line &line : to_lines(inset_overhang_area)) svg.draw(line, "green", scale_(0.05));
    for (const Line &line : to_lines(diff(inset_overhang_area, inset_overhang_area_left_unfilled))) svg.draw(line, "yellow", scale_(0.05));
    svg.Close();
#endif

    inset_overhang_area_left_unfilled = union_(inset_overhang_area_left_unfilled);

    return {extra_perims, diff(inset_overhang_area, inset_overhang_area_left_unfilled)};
}

static std::tuple<std::vector<ExtrusionPaths>, Polygons> generate_wave_overhang_paths(
    ExPolygons               infill_area,
    const Polygons          &lower_slices_polygons,
    int                      perimeter_count,
    const PrintRegionConfig &region_config,
    const Flow              &overhang_flow,
    double                   scaled_resolution)
{
    WaveOverhangs::CommonParams params;
    params.perimeter_count        = perimeter_count;
    params.line_spacing           = region_config.wave_overhang_line_spacing.value;
    params.line_width             = overhang_flow.nozzle_diameter();
    params.overhang_flow          = overhang_flow;
    params.scaled_resolution      = scaled_resolution;
    params.spacing_mode           = (region_config.wave_overhang_spacing_mode == wosmProgressive)
                                        ? WaveOverhangs::SpacingMode::Progressive
                                        : WaveOverhangs::SpacingMode::Uniform;
    switch (region_config.wave_overhang_seam_mode.value) {
    case woseAligned: params.seam_mode = WaveOverhangs::SeamMode::Aligned; break;
    case woseRandom:  params.seam_mode = WaveOverhangs::SeamMode::Random;  break;
    case woseAlternating:
    default:          params.seam_mode = WaveOverhangs::SeamMode::Alternating; break;
    }
    params.min_length_mm        = region_config.wave_overhang_min_length.value;
    params.max_iterations       = region_config.wave_overhang_max_iterations.value;
    params.perimeter_overlap    = region_config.wave_overhang_perimeter_overlap.value;
    params.minimum_wave_width   = region_config.wave_overhang_minimum_width.value;
    params.pattern              = region_config.wave_overhang_pattern.value;
    params.min_new_area         = region_config.wave_overhang_min_new_area.value;
    params.use_instead_of_bridges = region_config.wave_overhangs_instead_of_bridges.value;
    params.corner_taper_enable    = region_config.wave_overhang_corner_taper_enable.value;
    params.line_spacing_corner    = region_config.wave_overhang_line_spacing_corner.value;
    params.corner_taper_distance  = region_config.wave_overhang_corner_taper_distance.value;
    params.corner_angle_threshold = region_config.wave_overhang_corner_angle_threshold.value;

    if (infill_area.empty())
        return { {}, {} };

    WaveOverhangs::GenerateResult res = WaveOverhangs::generate(infill_area, lower_slices_polygons, params);
    return { std::move(res.paths), std::move(res.residual) };
}

static ExtrusionEntityCollection clip_inner_perimeters_in_zone(const ExtrusionEntityCollection &src,
                                                               const PreparedClip              &clip_region,
                                                               const BoundingBox               &clip_region_bbox,
                                                               int                              preserve_outer_count)
{
    ExtrusionEntityCollection out;
    out.no_sort = src.no_sort;
    if (clip_region.empty()) {
        out.append(src.entities);
        return out;
    }
    BoundingBox clip_bbox = clip_region_bbox;
    clip_bbox.offset(SCALED_EPSILON);

    auto disjoint = [&](const ExtrusionEntity *e) {
        Points pts;
        e->collect_points(pts);
        if (pts.empty())
            return true;
        BoundingBox b(pts);
        return !clip_bbox.overlap(b);
    };

    auto clip_paths = [&](const ExtrusionPaths &src_paths, ExtrusionPaths &dst_paths) -> bool {
        bool changed = false;
        dst_paths.reserve(dst_paths.size() + src_paths.size());
        for (const ExtrusionPath &p : src_paths) {
            if (p.polyline.points.size() < 2) {
                dst_paths.emplace_back(p);
                continue;
            }
            const Polyline flat = p.polyline.to_polyline();
            Polylines kept = diff_pl(Polylines{flat}, clip_region);
            if (kept.size() == 1 && kept.front().points == flat.points) {
                dst_paths.emplace_back(p);
                continue;
            }
            changed = true;
            const double half_w = scale_(double(p.width) * 0.5);
            const Point &orig_a = flat.points.front();
            const Point &orig_b = flat.points.back();
            auto is_orig_end = [&](const Point &pt) {
                return (pt - orig_a).cast<double>().norm() < SCALED_EPSILON || (pt - orig_b).cast<double>().norm() < SCALED_EPSILON;
            };
            for (Polyline &pl : kept) {
                if (pl.points.size() < 2)
                    continue;
                const bool cut_start = !is_orig_end(pl.points.front());
                const bool cut_end   = !is_orig_end(pl.points.back());
                const double cap_drain_length = (cut_start + cut_end) * half_w + double(SCALED_EPSILON);
                if (half_w > 0. && (cut_start || cut_end) && pl.length() <= cap_drain_length)
                    continue;
                if (cut_start) {
                    pl.clip_start(half_w);
                    if (pl.points.size() < 2)
                        continue;
                }
                if (cut_end) {
                    pl.clip_end(half_w);
                    if (pl.points.size() < 2)
                        continue;
                }
                ExtrusionPath np(p);
                np.polyline = Polyline3(pl);
                dst_paths.emplace_back(std::move(np));
            }
        }
        return changed;
    };

    for (const ExtrusionEntity *ent : src.entities) {
        if (!ent)
            continue;
        // fall through to the normal clip so anything of theirs inside the wave-covered
        if (ent->inset_idx >= 0 && ent->inset_idx < preserve_outer_count) {
            out.append(*ent);
            continue;
        }
        if (disjoint(ent)) {
            out.append(*ent);
            continue;
        }
        if (const ExtrusionLoop *loop = dynamic_cast<const ExtrusionLoop*>(ent)) {
            ExtrusionPaths kept_paths;
            if (!clip_paths(loop->paths, kept_paths)) {
                out.append(*ent);
                continue;
            }
            if (kept_paths.empty())
                continue;
            ExtrusionMultiPath mp(std::move(kept_paths));
            mp.inset_idx = ent->inset_idx;
            out.append(std::move(mp));
        } else if (const ExtrusionMultiPath *mp = dynamic_cast<const ExtrusionMultiPath*>(ent)) {
            ExtrusionPaths kept_paths;
            if (!clip_paths(mp->paths, kept_paths)) {
                out.append(*ent);
                continue;
            }
            if (kept_paths.empty())
                continue;
            ExtrusionMultiPath new_mp(std::move(kept_paths));
            new_mp.inset_idx = ent->inset_idx;
            out.append(std::move(new_mp));
        } else if (const ExtrusionPath *path = dynamic_cast<const ExtrusionPath*>(ent)) {
            Polylines kept = diff_pl(Polylines{path->polyline.to_polyline()}, clip_region);
            for (Polyline &pl : kept) {
                if (pl.points.size() < 2)
                    continue;
                ExtrusionPath np(*path);
                np.polyline = Polyline3(pl);
                np.inset_idx = ent->inset_idx;
                out.append(std::move(np));
            }
        } else if (const ExtrusionEntityCollection *coll = dynamic_cast<const ExtrusionEntityCollection*>(ent)) {
            ExtrusionEntityCollection clipped = clip_inner_perimeters_in_zone(*coll, clip_region, clip_region_bbox, preserve_outer_count);
            if (!clipped.empty())
                out.append(std::move(clipped));
        } else {
            out.append(*ent);
        }
    }
    return out;
}


static Polylines wall_runs_inside(const Polyline &wall, const Polygons &zone)
{
    Polylines runs = intersection_pl(wall, zone);
    if (runs.size() < 2 || wall.first_point() != wall.last_point())
        return runs;
    auto at_start = [&wall](const Polyline &run) { return run.first_point() == wall.first_point() || run.last_point() == wall.first_point(); };
    auto head = std::find_if(runs.begin(), runs.end(), at_start);
    auto tail = head == runs.end() ? head : std::find_if(head + 1, runs.end(), at_start);
    if (tail != runs.end()) {
        if (head->first_point() == wall.first_point())
            head->reverse();
        if (tail->last_point() == wall.first_point())
            tail->reverse();
        head->append(std::move(*tail));
        runs.erase(tail);
    }
    return runs;
}

ExPolygons PerimeterGenerator::open_walls_for_bridges(const ExPolygon &island)
{
    m_bridged_gaps.clear();
    if (m_spiral_vase || this->lower_slices == nullptr || !has_bottom_shell_layers(*this->config) || this->config->wall_loops < 2 || this->config->wave_overhangs_instead_of_bridges ||
        (this->wave_overhangs && this->object_config->enable_support) || this->loops->entities.size() <= m_island_loops_begin)
        return {};

    const float      width = float(this->perimeter_flow.scaled_width());
    const Polygons   lower = ClipperUtils::clip_clipper_polygons_with_subject_bbox(*this->lower_slices, get_extents(island).inflated(SCALED_EPSILON));
    const ExPolygons gaps  = opening_ex(diff_ex(ExPolygons{ island }, lower), width);
    if (gaps.empty())
        return {};

    ExtrusionEntityCollection &walls = *static_cast<ExtrusionEntityCollection *>(this->loops->entities.back());
    Polylines inner_walls;
    for (const ExtrusionEntity *wall : walls.flatten().entities)
        if (wall->inset_idx > 0)
            inner_walls.emplace_back(wall->as_polyline());

    const Polygons room = offset(island, -float(this->ext_perimeter_flow.scaled_spacing()));
    Polygons       opened;
    for (const ExPolygon &gap : gaps) {
        const Polygons around   = offset(gap, width);
        const Polygons anchors  = intersection(intersection(around, lower), room);
        const Polygon  hull     = Geometry::convex_hull(anchors);
        const bool     unheld_hole = std::any_of(gap.holes.begin(), gap.holes.end(), [&anchors, width](Polygon hole) {
            hole.make_counter_clockwise();
            return intersection(offset(hole, 0.1f * width), anchors).empty();
        });
        auto [direction, floating] = detect_bridging_direction(to_polygons(gap), lower);
        if (const double angle = Geometry::deg2rad(this->config->bridge_angle.value); angle > 0.)
            direction = this->config->relative_bridge_angle ? Vec2d(Eigen::Rotation2Dd(angle) * direction) : Vec2d(std::cos(angle), std::sin(angle));
        if (unheld_hole || floating > 0.2 * total_length(to_polygons(gap)) || area(diff(to_polygons(gap), Polygons{ hull })) > 0.2 * gap.area())
            continue;

        Polylines blocking;
        for (const Polyline &wall : inner_walls)
            for (Polyline &run : wall_runs_inside(wall, around)) {
                double across = 0.;
                for (const Line &line : run.lines())
                    across += std::abs(cross2(direction, (line.b - line.a).cast<double>().eval()));
                if (run.length() > 8. * width && across > 0.2 * run.length())
                    blocking.emplace_back(std::move(run));
            }
        if (blocking.empty())
            continue;
        append(opened, offset(blocking, 0.5f * float(this->perimeter_flow.scaled_spacing()) + float(SCALED_EPSILON)));
        append(m_bridged_gaps, around);
    }
    if (opened.empty())
        return {};

    opened = union_(opened);
    ExtrusionEntityCollection kept = clip_inner_perimeters_in_zone(walls, PreparedClip(opened), get_extents(opened), 1);
    walls.swap(kept);
    if (this->gap_fill != nullptr && !this->gap_fill->entities.empty()) {
        append(opened, intersection(this->gap_fill->polygons_covered_by_width(10.f), m_bridged_gaps));
        ExtrusionEntityCollection kept_gap_fill = clip_inner_perimeters_in_zone(*this->gap_fill, PreparedClip(m_bridged_gaps), get_extents(m_bridged_gaps), 0);
        this->gap_fill->swap(kept_gap_fill);
    }
    return closing_ex(opened, float(scale_(0.1)));
}

void PerimeterGenerator::apply_extra_perimeters(ExPolygons &infill_area, const ExPolygon &island_region)
{
    const bool use_wave_overhangs = this->wave_overhangs;
    const bool gate_extra_perims  = this->config->extra_perimeters_on_overhangs || use_wave_overhangs;
    if (!m_spiral_vase && this->lower_slices != nullptr && this->config->detect_overhang_wall && gate_extra_perims &&
        this->config->wall_loops > 0 && this->layer_id > this->object_config->raft_layers) {
        const int wave_outer = std::max(0, this->config->wave_overhang_outer_perimeters.value);
        int effective_wall_loops = this->config->wall_loops;
        const bool is_topmost_layer = (this->upper_slices == nullptr);
        if (is_topmost_layer && this->config->only_one_wall_top && effective_wall_loops > 1)
            effective_wall_loops = 1;
        const int effective_outer = std::min(wave_outer, effective_wall_loops);
        ExPolygons wave_infill = infill_area;
        if (use_wave_overhangs) {
            const float inset = effective_outer > 0
                ? float(this->perimeter_flow.scaled_spacing()) * float(effective_outer)
                : 0.0f;
            wave_infill = effective_outer > 0
                ? offset_ex(ExPolygons{island_region}, -inset)
                : ExPolygons{island_region};
        }
        const auto generate = [&](const ExPolygons &area) {
            return use_wave_overhangs
                ? generate_wave_overhang_paths(area, this->lower_slices_polygons(),
                                               std::max(1, this->config->wall_loops - effective_outer), *this->config,
                                               this->overhang_flow, this->m_scaled_resolution)
                : generate_extra_perimeters_over_overhangs(area, this->lower_slices_polygons(),
                                                            this->config->wall_loops, this->overhang_flow,
                                                            this->m_scaled_resolution, *this->object_config, *this->print_config);
        };
        auto [extra_perimeters, filled_area] = generate(wave_infill);
        if (!m_bridged_gaps.empty() && !intersection(filled_area, m_bridged_gaps).empty())
            std::tie(extra_perimeters, filled_area) = generate(diff_ex(wave_infill, m_bridged_gaps));

        if (use_wave_overhangs) {
            const double flow_mm3_per_mm = this->config->wave_overhang_flow_mm3_per_mm.value;
            for (ExtrusionPaths &region : extra_perimeters)
                for (ExtrusionPath &path : region)
                    if (path.wave_overhang)
                        path.mm3_per_mm = flow_mm3_per_mm;
        }
        const bool island_has_loops = !this->loops->entities.empty() &&
            (!use_wave_overhangs || this->loops->entities.size() > m_island_loops_begin);
        if (!extra_perimeters.empty() && island_has_loops) {
            ExtrusionEntityCollection *this_islands_perimeters = static_cast<ExtrusionEntityCollection *>(this->loops->entities.back());
            ExtrusionEntityCollection  new_perimeters{};
            new_perimeters.no_sort = this_islands_perimeters->no_sort;
            for (const ExtrusionPaths &paths : extra_perimeters) {
                new_perimeters.append(paths);
            }
            Polygons fill_carve = filled_area;
            if (use_wave_overhangs && !filled_area.empty()) {
                const Polygons island_polys = to_polygons(ExPolygons{island_region});
                const Polygons lower_raw    = to_polygons(*this->lower_slices);
                const coord_t  half_width   = coord_t(this->overhang_flow.scaled_width() / 2);
                const Polygons overhang_zone = WaveOverhangs::detail::painted_overhang_zone(island_polys, lower_raw, filled_area, half_width);
                const Polygons &painted = filled_area;
                Polygons       clip_polygons, carved_overhang, carved_fill;
                tbb::parallel_invoke(
                    [&]() {
                        const coord_t anchor_margin = coord_t(this->perimeter_flow.scaled_spacing() * 1.5);
                        clip_polygons = union_(expand(overhang_zone, anchor_margin, jtRound, 0.), painted);
                    },
                    [&]() {
                        const coord_t fill_overshoot_compensation = coord_t(this->overhang_flow.scaled_width() * 1.25);
                        if (! overhang_zone.empty())
                            carved_overhang = expand(overhang_zone, fill_overshoot_compensation, jtRound, 0.);
                    },
                    [&]() {
                        if (! overhang_zone.empty())
                            carved_fill = expand(painted, half_width, jtRound, 0.);
                    });
                if (! overhang_zone.empty())
                    fill_carve = union_(carved_overhang, carved_fill);
                if (!m_bridged_gaps.empty())
                    clip_polygons = diff(clip_polygons, m_bridged_gaps);
                const BoundingBox  clip_bbox = get_extents(clip_polygons);
                const PreparedClip clip_region(clip_polygons);
                ExtrusionEntityCollection clipped =
                    clip_inner_perimeters_in_zone(*this_islands_perimeters, clip_region, clip_bbox, wave_outer);
                new_perimeters.append(std::move(clipped.entities));
                if (this->gap_fill != nullptr && !this->gap_fill->entities.empty()) {
                    ExtrusionEntityCollection clipped_gaps = clip_inner_perimeters_in_zone(*this->gap_fill, clip_region, clip_bbox, 0);
                    this->gap_fill->swap(clipped_gaps);
                }
            } else {
                new_perimeters.append(this_islands_perimeters->entities);
            }
            this_islands_perimeters->swap(new_perimeters);

            if (!m_bridged_gaps.empty())
                fill_carve = diff(fill_carve, m_bridged_gaps);

            SurfaceCollection orig_surfaces = *this->fill_surfaces;
            this->fill_surfaces->clear();
            for (const auto &surface : orig_surfaces.surfaces) {
                auto new_surfaces = diff_ex({surface.expolygon}, fill_carve);
                this->fill_surfaces->append(new_surfaces, surface);
            }

            if (use_wave_overhangs) {
                append(this->out_wave_overhang_floor_polygons, fill_carve);
            }

            if (use_wave_overhangs) {
                append(this->out_wave_overhang_covered_polygons, fill_carve);
            }
        }
    }
}

static void reorient_perimeters(ExtrusionEntityCollection &entities, bool steep_overhang_contour, bool steep_overhang_hole, bool reverse_internal_only)
{
    if (steep_overhang_hole || steep_overhang_contour) {
        for (auto entity : entities) {
            if (entity->is_loop()) {
                ExtrusionLoop *eloop = static_cast<ExtrusionLoop *>(entity);
                bool need_reverse = ((eloop->loop_role() & elrHole) == elrHole) ? steep_overhang_hole : steep_overhang_contour;
                
                bool isExternal = false;
                if(reverse_internal_only){
                    for(auto path : eloop->paths){
                        if(path.role() == erExternalPerimeter){
                            isExternal = true;
                            break;
                        }
                    }
                }
                
                if (need_reverse && !isExternal) {
                    eloop->reverse();
                }
            }
        }
    }
}

static bool is_unsupported_loop(const ExtrusionEntity *entity)
{
    if (!entity->is_loop())
        return false;
    const ExtrusionPaths &paths = static_cast<const ExtrusionLoop *>(entity)->paths;
    return !paths.empty() && std::all_of(paths.begin(), paths.end(),
                                         [](const ExtrusionPath &path) { return path.role() == erOverhangPerimeter; });
}

static void defer_unsupported_loops(const PerimeterGenerator &perimeter_generator, ExtrusionEntityCollection &entities)
{
    if (!perimeter_generator.config->unsupported_wall_last)
        return;

    ExtrusionEntitiesPtr &src = entities.entities;
    auto first_deferred = std::stable_partition(src.begin(), src.end(),
                                                [](const ExtrusionEntity *entity) { return !is_unsupported_loop(entity); });
    if (first_deferred == src.end())
        return;

    std::stable_sort(first_deferred, src.end(),
                     [](const ExtrusionEntity *lhs, const ExtrusionEntity *rhs) { return lhs->inset_idx > rhs->inset_idx; });

    auto collect_lines = [](const ExtrusionEntity *entity, Lines &out) {
        Polylines polylines;
        entity->collect_polylines(polylines);
        append(out, to_lines(polylines));
    };

    Lines anchored;
    for (auto it = src.begin(); it != first_deferred; ++it)
        collect_lines(*it, anchored);

    std::vector<ExtrusionLoop *> unattached;
    for (auto it = first_deferred; it != src.end(); ++it)
        unattached.emplace_back(static_cast<ExtrusionLoop *>(*it));

    const double touch_distance = 1.5 * std::max(perimeter_generator.ext_perimeter_flow.scaled_spacing(),
                                                 perimeter_generator.perimeter_flow.scaled_spacing());
    while (!anchored.empty()) {
        AABBTreeLines::LinesDistancer<Line> distancer{std::move(anchored)};
        anchored.clear();
        for (ExtrusionLoop *&loop : unattached) {
            if (loop == nullptr)
                continue;
            const Points points = loop->as_polyline().points;
            if (std::any_of(points.begin(), points.end(),
                            [&distancer, touch_distance](const Point &point) { return distancer.distance_from_lines<false>(point) < touch_distance; })) {
                collect_lines(loop, anchored);
                loop = nullptr;
            }
        }
    }

    for (ExtrusionLoop *loop : unattached)
        if (loop != nullptr)
            loop->print_after_infill = true;
}

static Flow smaller_outer_wall_flow(const Flow &flow)
{
    return flow.with_width(SCALING_FACTOR * (flow.scaled_width() - 0.5 * SMALLER_EXT_INSET_OVERLAP_TOLERANCE * flow.scaled_spacing()));
}

static void append_outer_wall_centers(const ExPolygon &island, const Flow &flow, ExPolygons &centers, ExPolygons &smaller_centers, ThickPolylines *thin_walls = nullptr)
{
    const coord_t width       = flow.scaled_width();
    const coord_t min_spacing = coord_t(flow.scaled_spacing() * (1 - SMALLER_EXT_INSET_OVERLAP_TOLERANCE));
    if (island.area() < (double)(width + min_spacing) * scale_(narrow_loop_length_threshold) &&
        offset2_ex(ExPolygons{ island }, -float(width / 2. + min_spacing / 2.), +float(min_spacing / 2.)).empty()) {
        const Flow smaller_flow = smaller_outer_wall_flow(flow);
        ExPolygons offsets = offset_ex(island, -float(smaller_flow.scaled_width() / 2.));
        const float min_separation = float(smaller_flow.scaled_spacing() * (1 - SMALLER_EXT_INSET_OVERLAP_TOLERANCE));
        if (thin_walls && !offsets.empty() && offset_ex(offsets, -0.5f * min_separation).empty()) {
            const size_t before = thin_walls->size();
            island.medial_axis(scale_(flow.nozzle_diameter() / 3), width + min_spacing, thin_walls);
            if (thin_walls->size() > before)
                return;
        }
        append(smaller_centers, std::move(offsets));
    } else
        append(centers, offset_ex(island, -float(width / 2.)));
}

static ExPolygons outer_wall_centers(const ExPolygons &islands, const Flow &flow)
{
    ExPolygons centers;
    for (const ExPolygon &island : islands)
        append_outer_wall_centers(island, flow, centers, centers);
    return centers;
}

void PerimeterGenerator::process_classic()
{
    group_region_by_fuzzify(*this);

    m_mm3_per_mm               		= this->perimeter_flow.mm3_per_mm();
    coord_t perimeter_width         = this->perimeter_flow.scaled_width();
    coord_t perimeter_spacing       = this->perimeter_flow.scaled_spacing();

    m_ext_mm3_per_mm           		= this->ext_perimeter_flow.mm3_per_mm();
    coord_t ext_perimeter_width     = this->ext_perimeter_flow.scaled_width();

    coord_t ext_perimeter_spacing   = this->ext_perimeter_flow.scaled_spacing();
    coord_t ext_perimeter_spacing2;
    if(config->precise_outer_wall && config->wall_sequence == WallSequence::InnerOuter)
        ext_perimeter_spacing2 = scaled<coord_t>(0.5f * (this->ext_perimeter_flow.width() + this->perimeter_flow.width()));
    else
        ext_perimeter_spacing2 = scaled<coord_t>(0.5f * (this->ext_perimeter_flow.spacing() + this->perimeter_flow.spacing()));

    m_mm3_per_mm_overhang      		= this->overhang_flow.mm3_per_mm();

    coord_t solid_infill_spacing    = this->solid_infill_flow.scaled_spacing();

    if (this->lower_slices != nullptr && this->config->detect_overhang_wall) {
        double nozzle_diameter = this->print_config->nozzle_diameter.get_at(this->config->outer_wall_filament_id - 1);
        m_lower_slices_polygons = offset(*this->lower_slices, float(scale_(+nozzle_diameter / 2)));
    }

    coord_t min_spacing         = coord_t(perimeter_spacing      * (1 - INSET_OVERLAP_TOLERANCE));
    coord_t ext_min_spacing     = coord_t(ext_perimeter_spacing  * (1 - INSET_OVERLAP_TOLERANCE));
    bool    has_gap_fill 		= this->config->gap_infill_speed.get_at(get_extruder_index(*print_config, this->config->outer_wall_filament_id - 1)) > 0;
    const double gap_fill_min_width = 0.2 * std::min(perimeter_width, ext_perimeter_width) * (1 - INSET_OVERLAP_TOLERANCE);

    this->smaller_ext_perimeter_flow = smaller_outer_wall_flow(this->ext_perimeter_flow);
    m_ext_mm3_per_mm_smaller_width = this->smaller_ext_perimeter_flow.mm3_per_mm();

    m_lower_polygons_series = generate_lower_polygons_series(this->perimeter_flow.width());
    if (ext_perimeter_width == perimeter_width){
        m_external_lower_polygons_series = m_lower_polygons_series;
    } else {
        m_external_lower_polygons_series = generate_lower_polygons_series(this->ext_perimeter_flow.width());
    }
    m_smaller_external_lower_polygons_series = generate_lower_polygons_series(this->smaller_ext_perimeter_flow.width());
    Surfaces all_surfaces = this->slices->surfaces;

    process_no_bridge(all_surfaces, perimeter_spacing, ext_perimeter_width);
    double surface_simplify_resolution = (print_config->enable_arc_fitting && !this->has_fuzzy_skin) ? 0.2 * m_scaled_resolution : m_scaled_resolution;
    ExPolygons surface_exp;
    for (const Surface &surface : all_surfaces)
        surface_exp.push_back(surface.expolygon);
    std::vector<size_t> surface_order = chain_expolygons(surface_exp);
    const bool only_one_wall_top         = this->config->only_one_wall_top && has_top_shell_layers(*this->config);
    const bool only_one_wall_first_layer = this->config->only_one_wall_first_layer && has_bottom_shell_layers(*this->config);
    ExPolygons part_above, walls_above;
    if (this->upper_ext_perimeter_flow && !this->config->detect_thin_wall && this->upper_slices_same_region != nullptr) {
        const Flow &flow = *this->upper_ext_perimeter_flow;
        const float grow = std::max(float(scale_(0.05)), 0.5f * float(ext_perimeter_width - flow.scaled_width()) + float(scale_(0.03)));
        part_above  = to_expolygons(this->upper_slices_same_region->surfaces);
        walls_above = diff_ex(outer_wall_centers(part_above, flow.with_width(flow.width() - 0.02f)),
                              offset_ex(outer_wall_centers(part_above, this->ext_perimeter_flow), float(ext_perimeter_width / 2. + scale_(0.05))));
        part_above  = walls_above.empty() ? ExPolygons() : offset_ex(part_above, grow);
    }
    for (size_t order_idx = 0; order_idx < surface_order.size(); order_idx++) {
        const Surface &surface = all_surfaces[surface_order[order_idx]];
        m_island_loops_begin = this->loops->entities.size();
        int loop_number = this->config->wall_loops + short(surface.extra_perimeters) - 1;
        int sparse_infill_density = this->config->sparse_infill_density.value;
        if (this->config->alternate_extra_wall && this->layer_id % 2 == 1 && !m_spiral_vase && sparse_infill_density > 0)
            loop_number++;
        if (this->layer_id == object_config->raft_layers && only_one_wall_first_layer)
            loop_number = 0;
        if (loop_number > 0 && only_one_wall_top && this->upper_slices == nullptr)
            loop_number = 0;

        ExPolygons last        = union_ex(surface.expolygon.simplify_p(surface_simplify_resolution));
        if (!walls_above.empty()) {
            ExPolygons missing = intersection_ex(diff_ex(walls_above, offset_ex(outer_wall_centers(last, this->ext_perimeter_flow), float(ext_perimeter_width / 2. + scale_(0.05)))), last);
            missing.erase(std::remove_if(missing.begin(), missing.end(), [ext_perimeter_width](const ExPolygon &wall) {
                return get_extents(wall).size().maxCoeff() < ext_perimeter_width;
            }), missing.end());
            if (!missing.empty())
                last = union_ex(last, intersection_ex(offset_ex(missing, float(ext_perimeter_width / 2. + scale_(0.01))), part_above));
        }
        ExPolygons gaps;
        ExPolygons top_fills;
        ExPolygons fill_clip;
        ExPolygons one_wall_top_region;
        ExPolygons one_wall_top_reclaimed;
        Polygons   one_wall_top_kept_bands;
        bool       apply_one_wall_top = false;
        if (loop_number >= 0) {
            std::vector<PerimeterGeneratorLoops> contours(loop_number+1);
            std::vector<PerimeterGeneratorLoops> holes(loop_number+1);
            ThickPolylines thin_walls;
            for (int i = 0;; ++ i) {
                ExPolygons offsets;
                ExPolygons offsets_with_smaller_width;
                if (i == 0) {
                    if (this->config->detect_thin_wall) {
                        offsets = offset2_ex(last,
                            -float(ext_perimeter_width / 2. + ext_min_spacing / 2. - 1),
                            +float(ext_min_spacing / 2. - 1));
                        coord_t min_width = coord_t(scale_(this->ext_perimeter_flow.nozzle_diameter() / 3));
                        ExPolygons expp = opening_ex(
                            diff_ex(last, offset(offsets, float(ext_perimeter_width / 2.) + ClipperSafetyOffset)),
                            float(min_width / 2.));
                        for (ExPolygon &ex : expp)
                            ex.medial_axis(min_width, ext_perimeter_width + ext_perimeter_spacing2, &thin_walls);
                    } else {
                        for (const ExPolygon& expolygon : last)
                            append_outer_wall_centers(expolygon, this->ext_perimeter_flow, offsets, offsets_with_smaller_width,
                                                      m_spiral_vase ? nullptr : &thin_walls);
                    }
                    if (m_spiral_vase && (offsets.size() > 1 || offsets_with_smaller_width.size() > 1)) {
                        keep_largest_contour_only(offsets);
                        if (offsets.empty())
                            keep_largest_contour_only(offsets_with_smaller_width);
                        else
                            offsets_with_smaller_width.clear();
                    }
                } else {
                    coord_t distance = (i == 1) ? ext_perimeter_spacing2 : perimeter_spacing;
                    offsets = offset2_ex(last,
                        -float(distance + min_spacing / 2. - 1.),
                        float(min_spacing / 2. - 1.));
                    if (has_gap_fill)
                        append(gaps, diff_ex(
                            offset(last,    - float(0.5 * distance)),
                            offset(offsets,   float(0.5 * distance + 10))));
                }
                if (offsets.empty() && offsets_with_smaller_width.empty()) {
                    loop_number = i - 1;
                    last.clear();
                    break;
                } else if (i > loop_number) {
                    break;
                }
                {
                    for (const ExPolygon& expolygon : offsets) {
                        contours[i].emplace_back(expolygon.contour, i, true);

                        if (!expolygon.holes.empty()) {
                            holes[i].reserve(holes[i].size() + expolygon.holes.size());
                            for (const Polygon& hole : expolygon.holes)
                                holes[i].emplace_back(hole, i, false);
                        }
                    }

                    if (i == 0) {
                        for (const ExPolygon& expolygon : offsets_with_smaller_width) {
                            contours[i].emplace_back(PerimeterGeneratorLoop(expolygon.contour, i, true, true));
                            if (!expolygon.holes.empty()) {
                                holes[i].reserve(holes[i].size() + expolygon.holes.size());
                                for (const Polygon& hole : expolygon.holes)
                                    holes[i].emplace_back(PerimeterGeneratorLoop(hole, i, false, true));
                            }
                        }
                    }
                }

                last = std::move(offsets);

                if (i == 0 && ! holes[0].empty()) {
                    auto reach = [&last](double room) {
                        return to_polygons(offset2_ex(last, -float(room), float(room) + float(SCALED_EPSILON)));
                    };
                    auto out_of_reach = [](const Polygon &hole, const Polygons &reach) {
                        return intersection_pl(Polylines{ hole.split_at_first_point() },
                            ClipperUtils::clip_clipper_polygons_with_subject_bbox(reach, get_extents(hole).inflated(SCALED_EPSILON))).empty();
                    };
                    const bool     narrow_holes_ordered = this->config->wall_sequence == WallSequence::InnerOuterInner;
                    const Polygons gap_fill_reach       = reach(0.5 * (ext_perimeter_spacing2 + gap_fill_min_width));
                    const Polygons inner_wall_reach     = narrow_holes_ordered ? reach(ext_perimeter_spacing2 + min_spacing / 2.) : Polygons();
                    for (PerimeterGeneratorLoop &hole : holes[0]) {
                        hole.is_thin_wall_hole   = out_of_reach(hole.polygon, gap_fill_reach);
                        hole.is_narrow_wall_hole = narrow_holes_ordered && out_of_reach(hole.polygon, inner_wall_reach);
                    }
                }

                if (i == 0 && i!=loop_number && only_one_wall_top && !surface.is_bridge() && this->upper_slices != NULL) {
                    if (top_fill_replaces_inner_walls(*this->config)) {
                        ExPolygons non_top_polygons;
                        this->split_top_surfaces(last, top_fills, non_top_polygons, fill_clip);
                        apply_one_wall_top = !top_fills.empty();
                        if (apply_one_wall_top)
                            one_wall_top_region = diff_ex(last, non_top_polygons);
                    } else {
                        this->split_top_surfaces(last, top_fills, last, fill_clip);
                    }
                }

                if (i == loop_number && (! has_gap_fill || this->config->sparse_infill_density.value == 0)) {
                	break;
                }
            }

            if (apply_one_wall_top) {
                const BoundingBox top_region_bbox   = get_extents(one_wall_top_region).inflated(SCALED_EPSILON);
                const double      grazing_tolerance = 2. * double(perimeter_width);
                auto wall_band = [perimeter_spacing](const Polygon &poly) {
                    Polygon centerline = poly;
                    centerline.make_counter_clockwise();
                    return diff(offset(centerline, float(perimeter_spacing) / 2.f),
                                offset(centerline, -float(perimeter_spacing) / 2.f));
                };
                Polygons dropped_wall_bands;
                auto reduce_over_top = [&](PerimeterGeneratorLoops &loops) {
                    loops.erase(std::remove_if(loops.begin(), loops.end(), [&](const PerimeterGeneratorLoop &loop) {
                        const TopOverlap overlap = classify_over_top(loop.polygon.points, one_wall_top_region, top_region_bbox);
                        if (overlap == TopOverlap::None)
                            return false;
                        if (overlap == TopOverlap::Partial &&
                            total_length(intersection_pl(Polylines{ loop.polygon.split_at_first_point() }, one_wall_top_region)) < grazing_tolerance) {
                            append(one_wall_top_kept_bands, wall_band(loop.polygon));
                            return false;
                        }
                        append(dropped_wall_bands, wall_band(loop.polygon));
                        return true;
                    }), loops.end());
                };
                for (int d = 1; d <= loop_number; ++ d) {
                    reduce_over_top(contours[d]);
                    reduce_over_top(holes[d]);
                }
                if (! gaps.empty())
                    gaps = diff_ex(gaps, one_wall_top_region);
                if (! dropped_wall_bands.empty())
                    one_wall_top_reclaimed = diff_ex(dropped_wall_bands, one_wall_top_region);
            }

            for (int d = 0; d <= loop_number; ++ d) {
                PerimeterGeneratorLoops &holes_d = holes[d];
                for (int i = 0; i < (int)holes_d.size(); ++ i) {
                    const PerimeterGeneratorLoop &loop = holes_d[i];
                    for (int t = d + 1; t <= loop_number; ++ t) {
                        for (int j = 0; j < (int)holes[t].size(); ++ j) {
                            PerimeterGeneratorLoop &candidate_parent = holes[t][j];
                            if (candidate_parent.polygon.contains(loop.polygon.first_point())) {
                                candidate_parent.children.push_back(loop);
                                holes_d.erase(holes_d.begin() + i);
                                -- i;
                                goto NEXT_LOOP;
                            }
                        }
                    }
                    for (int t = loop_number; t >= 0; -- t) {
                        for (int j = 0; j < (int)contours[t].size(); ++ j) {
                            PerimeterGeneratorLoop &candidate_parent = contours[t][j];
                            if (candidate_parent.polygon.contains(loop.polygon.first_point())) {
                                candidate_parent.children.push_back(loop);
                                holes_d.erase(holes_d.begin() + i);
                                -- i;
                                goto NEXT_LOOP;
                            }
                        }
                    }
                    NEXT_LOOP: ;
                }
            }
            for (int d = loop_number; d >= 1; -- d) {
                PerimeterGeneratorLoops &contours_d = contours[d];
                for (int i = 0; i < (int)contours_d.size(); ++ i) {
                    const PerimeterGeneratorLoop &loop = contours_d[i];
                    for (int t = d - 1; t >= 0; -- t) {
                        for (size_t j = 0; j < contours[t].size(); ++ j) {
                            PerimeterGeneratorLoop &candidate_parent = contours[t][j];
                            if (candidate_parent.polygon.contains(loop.polygon.first_point())) {
                                candidate_parent.children.push_back(loop);
                                contours_d.erase(contours_d.begin() + i);
                                -- i;
                                goto NEXT_CONTOUR;
                            }
                        }
                    }
                    NEXT_CONTOUR: ;
                }
            }
            bool steep_overhang_contour = false;
            bool steep_overhang_hole    = false;
            if (!config->overhang_reverse) {
                steep_overhang_contour = true;
                steep_overhang_hole    = true;
            }
            ExtrusionEntityCollection entities = traverse_loops(*this, contours.front(), thin_walls, steep_overhang_contour, steep_overhang_hole);
            if (config->overhang_reverse) {
                reorient_perimeters(entities, steep_overhang_contour, steep_overhang_hole,
                                    this->config->overhang_reverse_internal_only);
            }

            bool is_outer_wall_first = this->config->wall_sequence == WallSequence::OuterInner;
            const PerimeterGeneratorLoops &island_loops = contours.front();
            const bool narrow_wall_hole_island = island_loops.size() == 1 && island_loops.front().children.size() == 1 &&
                                                 island_loops.front().children.front().is_narrow_wall_hole;
            if (is_outer_wall_first || this->outer_walls_first_for_brim())
                entities.reverse();
            else if ((this->config->wall_sequence == WallSequence::InnerOuterInner) && layer_id > 0 && !narrow_wall_hole_island){
                entities.reverse();
                if(entities.entities.size()>2){
                    int position = 0;
                    int arr_i, arr_j = 0;
                    int outer, first_internal, second_internal, max_internal, current_perimeter;
                    ExtrusionEntityCollection reordered_extrusions, skipped_extrusions;
                    bool found_second_internal = false;
                    
                    for(auto extrusion_to_reorder : entities.entities){
                        switch (extrusion_to_reorder->inset_idx) {
                            case 0:
                                if(found_second_internal){
                                    for(auto extrusion_skipped : skipped_extrusions)
                                        reordered_extrusions.append(*extrusion_skipped);
                                    skipped_extrusions.clear();
                                }
                                reordered_extrusions.append(*extrusion_to_reorder);
                                break;
                            case 1:
                                reordered_extrusions.append(*extrusion_to_reorder);
                                break;
                            default:
                                skipped_extrusions.append(*extrusion_to_reorder);
                                found_second_internal = true;
                                break;
                        }
                    }
                    if(entities.entities.size()>reordered_extrusions.size()){
                        for(auto extrusion_skipped : skipped_extrusions)
                            reordered_extrusions.append(*extrusion_skipped);
                        skipped_extrusions.clear();
                    }
                    
                    while (position < reordered_extrusions.size()) {
                        outer = first_internal = second_internal = current_perimeter = -1;
                        max_internal = reordered_extrusions.size()-1;
                        for (arr_i = position; arr_i < reordered_extrusions.size(); ++arr_i) {
                            switch (reordered_extrusions.entities[arr_i]->inset_idx) {
                                case 0:
                                    if (outer == -1)
                                        outer = arr_i;
                                    break;
                                case 1:
                                    if (first_internal==-1 && arr_i>outer && outer!=-1){
                                        first_internal = arr_i;
                                    }
                                    break;
                                case 2:
                                    if (second_internal == -1 && arr_i > first_internal && outer!=-1){
                                        second_internal = arr_i;
                                    }
                                    break;
                            }
                            if(outer >-1 && first_internal>-1 && second_internal>-1 && reordered_extrusions.entities[arr_i]->inset_idx == 0){
                                arr_i=arr_i-1;
                                max_internal = arr_i;
                                break;
                            }
                        }
                    
                        if (outer > -1 && first_internal > -1 && second_internal > -1) {
                            ExtrusionEntityCollection inner_outer_extrusions;
            
                            for (arr_j = max_internal; arr_j >=position; --arr_j){
                                if(arr_j >= second_internal){
                                    inner_outer_extrusions.append(*reordered_extrusions.entities[arr_j]);
                                    current_perimeter++;
                                }
                            }
                            
                            for (arr_j = position; arr_j < second_internal; ++arr_j){
                                inner_outer_extrusions.append(*reordered_extrusions.entities[arr_j]);
                            }
                            
                            for(arr_j = position; arr_j <= max_internal; ++arr_j)
                                entities.replace(arr_j, *inner_outer_extrusions.entities[arr_j-position]);
                        } else
                            break;
                        position = arr_i + 1;
                    }
                }
            }
            
            defer_unsupported_loops(*this, entities);

            if (! entities.empty())
                this->loops->append(entities);

        }
        if (! gaps.empty()) {
            double min = gap_fill_min_width;
            double max = 2. * perimeter_spacing;
            ExPolygons gaps_ex = diff_ex(
                opening_ex(gaps, float(min / 2.)),
                offset2_ex(gaps, - float(max / 2.), float(max / 2. + ClipperSafetyOffset)));
            ThickPolylines polylines;
            for (ExPolygon& ex : gaps_ex) {
                ex.douglas_peucker(surface_simplify_resolution);
                ex.medial_axis(min, max, &polylines);
            }

#ifdef GAPS_OF_PERIMETER_DEBUG_TO_SVG
            {
                static int irun = 0;
                BoundingBox bbox_svg;
                bbox_svg.merge(get_extents(gaps_ex));
                {
                    std::stringstream stri;
                    stri << "debug_gaps_ex_" << irun << ".svg";
                    SVG svg(stri.str(), bbox_svg);
                    svg.draw(to_polylines(gaps_ex), "blue", 0.5);
                    svg.Close();
                }
                ++ irun;
            }
#endif
            polylines.erase(std::remove_if(polylines.begin(), polylines.end(),
                [&](const ThickPolyline& p) {
                    return p.length() < scale_(config->filter_out_gap_fill.value);
                }), polylines.end());


            if (! polylines.empty()) {
				ExtrusionEntityCollection gap_fill;
				variable_width(polylines, erGapFill, this->solid_infill_flow, gap_fill.entities);
                Polygons gap_fill_covered = gap_fill.polygons_covered_by_width(10.f);
                last = diff_ex(last, gap_fill_covered);
                if (! one_wall_top_reclaimed.empty())
                    one_wall_top_reclaimed = diff_ex(one_wall_top_reclaimed, gap_fill_covered);
                this->gap_fill->append(std::move(gap_fill.entities));

			}
        }

        coord_t inset =
            (loop_number < 0) ? 0 :
            (loop_number == 0) ?
                ext_perimeter_spacing / 2 :
                perimeter_spacing / 2;
        
        coord_t infill_peri_overlap = 0;
        coord_t top_infill_peri_overlap = 0;
        if (inset > 0) {
            if(this->layer_id == 0 || this->upper_slices == nullptr){
                infill_peri_overlap = coord_t(scale_(this->top_bottom_overlap(unscale<double>(inset + solid_infill_spacing / 2))));
            }else{
                infill_peri_overlap = coord_t(scale_(this->config->infill_wall_overlap.get_abs_value(unscale<double>(inset + solid_infill_spacing / 2))));
                top_infill_peri_overlap = coord_t(scale_(this->top_bottom_overlap(unscale<double>(inset + solid_infill_spacing / 2))));
            }
            inset -= infill_peri_overlap;
        }
        Polygons pp;
        for (ExPolygon &ex : last)
            ex.simplify_p(m_scaled_resolution, &pp);
        ExPolygons not_filled_exp = union_ex(pp);
        coord_t min_perimeter_infill_spacing = coord_t(solid_infill_spacing * (1. - INSET_OVERLAP_TOLERANCE));

        ExPolygons infill_exp = offset2_ex(
            not_filled_exp,
            float(-inset - min_perimeter_infill_spacing / 2.),
            float(min_perimeter_infill_spacing / 2.));
        ExPolygons top_infill_exp = intersection_ex(fill_clip, offset_ex(top_fills, double(ext_perimeter_spacing / 2)));
        if (!one_wall_top_kept_bands.empty())
            top_infill_exp = diff_ex(top_infill_exp, one_wall_top_kept_bands);
        if (!top_fills.empty()) {
            infill_exp = union_ex(infill_exp, offset_ex(top_infill_exp, double(top_infill_peri_overlap)));
        }
        if (!one_wall_top_reclaimed.empty())
            infill_exp = union_ex(infill_exp, one_wall_top_reclaimed);
        const ExPolygons opened = this->open_walls_for_bridges(surface.expolygon);
        if (!opened.empty())
            infill_exp = union_ex(infill_exp, offset_ex(opened, double(infill_peri_overlap)));
        this->fill_surfaces->append(infill_exp, stInternal);

        apply_extra_perimeters(infill_exp, surface.expolygon);

        {
            ExPolygons polyWithoutOverlap;
            if (min_perimeter_infill_spacing / 2 > infill_peri_overlap)
                polyWithoutOverlap = offset2_ex(
                    not_filled_exp,
                    float(-inset - min_perimeter_infill_spacing / 2.),
                    float(min_perimeter_infill_spacing / 2 - infill_peri_overlap));
            else
                polyWithoutOverlap = offset_ex(
                    not_filled_exp,
                    double(-inset - infill_peri_overlap));
            if (!top_fills.empty())
                polyWithoutOverlap = union_ex(polyWithoutOverlap, top_infill_exp);
            if (!one_wall_top_reclaimed.empty())
                polyWithoutOverlap = union_ex(polyWithoutOverlap, one_wall_top_reclaimed);
            if (!opened.empty())
                polyWithoutOverlap = union_ex(polyWithoutOverlap, opened);
            this->fill_no_overlap->insert(this->fill_no_overlap->end(), polyWithoutOverlap.begin(), polyWithoutOverlap.end());
        }

    }
}

void PerimeterGenerator::add_infill_contour_for_arachne( ExPolygons        infill_contour,
                                                         int                loops,
                                                         coord_t            ext_perimeter_spacing,
                                                         coord_t            perimeter_spacing,
                                                         coord_t            min_perimeter_infill_spacing,
                                                         coord_t            spacing,
                                                         bool               is_inner_part)
{
    if( offset_ex(infill_contour, -float(spacing / 2.)).empty() )
    {
        infill_contour.clear();
    }

    coord_t insert = (loops < 0) ? 0: ext_perimeter_spacing;
    if (is_inner_part || loops > 0)
        insert = perimeter_spacing;

    insert = coord_t(scale_(this->config->infill_wall_overlap.get_abs_value(unscale<double>(insert))));

    Polygons inner_pp;
    for (ExPolygon &ex : infill_contour)
        ex.simplify_p(m_scaled_resolution, &inner_pp);

    this->fill_surfaces->append(offset2_ex(union_ex(inner_pp), float(-min_perimeter_infill_spacing / 2.), float(insert + min_perimeter_infill_spacing / 2.)), stInternal);

    append(*this->fill_no_overlap, offset2_ex(union_ex(inner_pp), float(-min_perimeter_infill_spacing / 2.), float(+min_perimeter_infill_spacing / 2.)));
}

void PerimeterGenerator::process_no_bridge(Surfaces& all_surfaces, coord_t perimeter_spacing, coord_t ext_perimeter_width)
{

    if (this->config->counterbore_hole_bridging == chbNone || this->config->counterbore_hole_bridging == chbStepped)
        return;
    if (this->lower_slices != NULL && !this->lower_slices->empty()) {
        const coordf_t bridged_infill_margin = scale_(BRIDGE_INFILL_MARGIN);

        for (size_t surface_idx = 0; surface_idx < all_surfaces.size(); surface_idx++) {
            Surface* surface = &all_surfaces[surface_idx];
            ExPolygons last = { surface->expolygon };
            ExPolygons unsupported = diff_ex(last, *this->lower_slices, ApplySafetyOffset::Yes);
            if (!unsupported.empty()) {
                ExPolygons unsupported_filtered = opening_ex(unsupported, perimeter_spacing);

                if (!unsupported_filtered.empty()) {
                    ExPolygons support = diff_ex(last, unsupported, ApplySafetyOffset::Yes);
                    if (!unsupported.empty()) {
                        int numploy = 0;
                        ExPolygonCollection lower_island(support);
                        ExPolygons bridgeable;
                        for (ExPolygon unsupported : unsupported_filtered) {
                            BridgeDetector detector{ unsupported,
                                                    lower_island.expolygons,
                                                    perimeter_spacing / 4};
                            const double custom_angle_deg = this->config->bridge_angle.value;
                            const bool   relative_angle   = this->config->relative_bridge_angle.value;
                            const double detect_angle_rad = (custom_angle_deg > 0.0 && !relative_angle)
                                ? Geometry::deg2rad(custom_angle_deg) +
                                      (this->config->align_infill_direction_to_model ? this->m_model_rotation_rad : 0.0)
                                : 0.0;
                            if (detector.detect_angle(detect_angle_rad))
                                expolygons_append(bridgeable, union_ex(detector.coverage(-1, true)));
                        }
                        if (!bridgeable.empty() && !surface->expolygon.holes.empty()) {
                            const coordf_t bridge_anchor_offset = std::min({bridged_infill_margin, coordf_t(perimeter_spacing), coordf_t(ext_perimeter_width)});

                            if (this->config->counterbore_hole_bridging.value == chbFilled) {
                                unsupported_filtered = offset_ex(unsupported_filtered, -perimeter_spacing);
                                for (size_t i = 0; i < unsupported_filtered.size();) {
                                    ExPolygon& poly_unsupp = *(unsupported_filtered.begin() + i);
                                    Polygons contour_simplified = poly_unsupp.contour.simplify(perimeter_spacing);
                                    ExPolygon poly_unsupp_bigger = poly_unsupp;
                                    Polygons contour_bigger = offset(poly_unsupp_bigger.contour, bridged_infill_margin);
                                    if (contour_bigger.size() == 1) poly_unsupp_bigger.contour = contour_bigger[0];

                                    if (contour_simplified.size() == 1 && contour_bigger.size() == 1 && contour_simplified[0].concave_points().size() == 0
                                        && intersection_ex(bridgeable, ExPolygons{ poly_unsupp }).size() > 0
                                        && diff_ex(ExPolygons{ poly_unsupp_bigger }, union_ex(last, offset_ex(bridgeable, bridged_infill_margin + perimeter_spacing / 2)), ApplySafetyOffset::Yes).size() == 0
                                    ) {
                                        i++;
                                    } else {
                                        unsupported_filtered.erase(unsupported_filtered.begin() + i);
                                    }
                                }

                                unsupported_filtered = offset_ex(unsupported_filtered, perimeter_spacing + bridge_anchor_offset);
                                unsupported_filtered = intersection_ex(last, unsupported_filtered);

                                for (ExPolygon& expol : unsupported_filtered) {
                                    const float hole_wall_width = float(ext_perimeter_width / 2);
                                    for (size_t hole_idx = 0; hole_idx < expol.holes.size();) {
                                        Polygon hole_area_contour = expol.holes[hole_idx];
                                        hole_area_contour.make_counter_clockwise();

                                        const ExPolygons hole_area = { ExPolygon(hole_area_contour) };
                                        ExPolygons hole_wall_area = diff_ex(
                                            offset_ex(hole_area_contour, hole_wall_width),
                                            hole_area,
                                            ApplySafetyOffset::Yes);
                                        hole_wall_area = intersection_ex(hole_wall_area, ExPolygons{ expol }, ApplySafetyOffset::Yes);
                                        if (!hole_wall_area.empty() &&
                                            intersection_ex(hole_wall_area, *this->lower_slices, ApplySafetyOffset::Yes).empty())
                                            expol.holes.erase(expol.holes.begin() + hole_idx);
                                        else
                                            ++hole_idx;
                                    }

                                    for (size_t surface_idx_other = 0; surface_idx_other < all_surfaces.size(); surface_idx_other++) {
                                        if (surface_idx == surface_idx_other) continue;
                                        if (intersection_ex(ExPolygons() = { expol }, ExPolygons() = { all_surfaces[surface_idx_other].expolygon }).size() > 0) {
                                            ExPolygons new_poly = offset2_ex(ExPolygons{ all_surfaces[surface_idx_other].expolygon }, double(-bridged_infill_margin - perimeter_spacing), double(perimeter_spacing));
                                            if (new_poly.size() == 1) {
                                                all_surfaces[surface_idx_other].expolygon = new_poly[0];
                                                expol.holes.push_back(new_poly[0].contour);
                                                expol.holes.back().make_clockwise();
                                            } else {
                                                for (size_t idx = 0; idx < new_poly.size(); idx++) {
                                                    Surface new_surf = all_surfaces[surface_idx_other];
                                                    new_surf.expolygon = new_poly[idx];
                                                    all_surfaces.push_back(new_surf);
                                                    expol.holes.push_back(new_poly[idx].contour);
                                                    expol.holes.back().make_clockwise();
                                                }
                                                all_surfaces.erase(all_surfaces.begin() + surface_idx_other);
                                                if (surface_idx_other < surface_idx) {
                                                    surface_idx--;
                                                    surface = &all_surfaces[surface_idx];
                                                }
                                                surface_idx_other--;
                                            }
                                        }
                                    }
                                }
                            } else {

                                const ExPolygons remaining = diff_ex(last, unsupported_filtered, ApplySafetyOffset::Yes);

                                ExPolygons bridgeable_filtered;

                                for (ExPolygon& poly : bridgeable) {
                                    poly.simplify(perimeter_spacing, &bridgeable_filtered);
                                }
                                bridgeable_filtered = opening_ex(bridgeable_filtered, ext_perimeter_width);

                                bridgeable_filtered = union_ex(offset_ex(remaining, perimeter_spacing), bridgeable_filtered);
                                bridgeable_filtered = offset_ex(bridgeable_filtered, -perimeter_spacing);
                                bridgeable_filtered = diff_ex(bridgeable_filtered, remaining, ApplySafetyOffset::Yes);
                                bridgeable_filtered = opening_ex(bridgeable_filtered, ext_perimeter_width / 2);
                                bridgeable_filtered = offset_ex(bridgeable_filtered, perimeter_spacing);
                                bridgeable_filtered = diff_ex(bridgeable_filtered, offset_ex(remaining, -bridge_anchor_offset));

                                ExPolygons bridge_anchor_areas = intersection_ex(remaining, offset_ex(unsupported_filtered, bridge_anchor_offset));
                                unsupported_filtered = union_ex(bridgeable_filtered, bridge_anchor_areas);
                                unsupported_filtered = opening_ex(unsupported_filtered, bridge_anchor_offset);
                                if (!unsupported_filtered.empty())
                                    last = remaining;
                            }
                        } else {
                            unsupported_filtered.clear();
                        }
                    }

                    if (!unsupported_filtered.empty()) {

                        this->fill_surfaces->append(
                            unsupported_filtered,
                            stInternal);

                        last = diff_ex(last, unsupported_filtered, ApplySafetyOffset::Yes);
                        for (int i = 0; i < last.size(); i++) {
                            if (intersection_ex(support, ExPolygons() = { last[i] }).empty()) {
                                this->fill_surfaces->append(
                                    ExPolygons() = { last[i] },
                                    stInternal);
                                last.erase(last.begin() + i);
                                i--;
                            }
                        }
                    }
                }
            }
            if (last.size() == 0) {
                all_surfaces.erase(all_surfaces.begin() + surface_idx);
                surface_idx--;
            } else {
                surface->expolygon = last[0];
                for (size_t idx = 1; idx < last.size(); idx++) {
                    all_surfaces.emplace_back(*surface, last[idx]);
                }
            }
        }
    }
}

static bool arachne_lines_touch(const Arachne::ExtrusionLine &a, const Arachne::ExtrusionLine &b, double min_threshold)
{
    auto one_way = [min_threshold](const Arachne::ExtrusionLine &from, const Arachne::ExtrusionLine &to) {
        for (const Arachne::ExtrusionJunction &j : from.junctions) {
            const Vec2d p = j.p.cast<double>();
            for (size_t k = 0; k + 1 < to.junctions.size(); ++k) {
                const Arachne::ExtrusionJunction &j0 = to.junctions[k];
                const Arachne::ExtrusionJunction &j1 = to.junctions[k + 1];
                const Vec2d  s0  = j0.p.cast<double>();
                const Vec2d  seg = j1.p.cast<double>() - s0;
                const double l2  = seg.squaredNorm();
                const double t   = l2 > 0. ? std::clamp((p - s0).dot(seg) / l2, 0., 1.) : 0.;
                const double w   = double(j0.w) + t * double(j1.w - j0.w);
                const double touch_distance = std::max(min_threshold, 0.5 * (double(j.w) + w));
                if ((s0 + t * seg - p).norm() <= touch_distance)
                    return true;
            }
        }
        return false;
    };
    return one_way(a, b) || one_way(b, a);
}

static void renumber_inner_walls_by_depth(const Arachne::VariableWidthLines &outer_walls, std::vector<Arachne::VariableWidthLines> &inner_walls,
                                          coord_t outer_touch, coord_t inner_touch)
{
    std::vector<Arachne::ExtrusionLine> lines;
    for (Arachne::VariableWidthLines &group : inner_walls)
        for (Arachne::ExtrusionLine &el : group)
            if (!el.empty())
                lines.emplace_back(std::move(el));
    if (lines.empty())
        return;

    auto grown_bbox = [](const Arachne::ExtrusionLine &el) {
        BoundingBox bbox;
        coord_t     widest = 0;
        for (const Arachne::ExtrusionJunction &j : el.junctions) {
            bbox.merge(j.p);
            widest = std::max(widest, j.w);
        }
        return bbox.inflated(widest);
    };
    std::vector<BoundingBox> line_bboxes;
    line_bboxes.reserve(lines.size());
    for (const Arachne::ExtrusionLine &el : lines)
        line_bboxes.emplace_back(grown_bbox(el));
    const double rounding        = double(scaled<coord_t>(0.001));
    const double outer_threshold = double(outer_touch) + rounding;
    const double inner_threshold = double(inner_touch) + rounding;
    auto touch = [&lines, &line_bboxes, inner_threshold](size_t a, size_t b) {
        return line_bboxes[a].overlap(line_bboxes[b]) && arachne_lines_touch(lines[a], lines[b], inner_threshold);
    };

    std::vector<size_t> depth(lines.size(), 0);
    std::vector<size_t> frontier;
    for (const Arachne::ExtrusionLine &outer : outer_walls) {
        const BoundingBox outer_bbox = grown_bbox(outer);
        for (size_t i = 0; i < lines.size(); ++i)
            if (depth[i] == 0 && lines[i].inset_idx == 1 && outer_bbox.overlap(line_bboxes[i]) && arachne_lines_touch(outer, lines[i], outer_threshold)) {
                depth[i] = 1;
                frontier.push_back(i);
            }
    }
    std::vector<size_t> numbered = frontier;
    for (size_t level = 1; !frontier.empty(); ++level) {
        std::vector<size_t> next;
        for (size_t i = 0; i < lines.size(); ++i)
            if (depth[i] == 0 && lines[i].inset_idx == level + 1)
                for (size_t f : frontier)
                    if (touch(f, i)) {
                        depth[i] = level + 1;
                        next.push_back(i);
                        break;
                    }
        numbered.insert(numbered.end(), next.begin(), next.end());
        frontier = std::move(next);
    }

    frontier = std::move(numbered);
    while (!frontier.empty()) {
        std::vector<size_t> next;
        for (size_t i = 0; i < lines.size(); ++i) {
            if (depth[i] != 0)
                continue;
            size_t deepest = 0;
            for (size_t f : frontier)
                if (depth[f] > deepest && touch(f, i))
                    deepest = depth[f];
            if (deepest > 0) {
                depth[i] = deepest + 1;
                next.push_back(i);
            }
        }
        frontier = std::move(next);
    }

    inner_walls.clear();
    for (size_t i = 0; i < lines.size(); ++i) {
        if (depth[i] > 0)
            lines[i].inset_idx = depth[i];
        if (inner_walls.size() < lines[i].inset_idx)
            inner_walls.resize(lines[i].inset_idx);
        inner_walls[lines[i].inset_idx - 1].emplace_back(std::move(lines[i]));
    }
}

std::vector<int> findAllTouchingPerimeters(const std::vector<PerimeterGeneratorArachneExtrusion>& entities, const std::unordered_set<int>& referenceIndices, size_t threshold_external, size_t threshold_internal , size_t considered_inset_idx) {
    std::unordered_set<int> touchingIndices;

    for (const int refIdx : referenceIndices) {
        const auto& referenceEntity = entities[refIdx];
        for (size_t i = 0; i < entities.size(); ++i) {
            if (referenceIndices.count(i) > 0) continue;
            const auto& entity = entities[i];
            if (entity.extrusion->inset_idx == 0) continue;

            if (entity.extrusion->inset_idx != considered_inset_idx) {
                continue;
            }
            
            const double threshold = double(referenceEntity.extrusion->inset_idx == 0 ? threshold_external : threshold_internal);
            if (arachne_lines_touch(*referenceEntity.extrusion, *entity.extrusion, threshold)) {
                touchingIndices.insert(i);
            }
        }
    }
    return std::vector<int>(touchingIndices.begin(), touchingIndices.end());
}

std::vector<PerimeterGeneratorArachneExtrusion> reorderPerimetersByProximity(std::vector<PerimeterGeneratorArachneExtrusion> entities, size_t threshold_external, size_t threshold_internal) {
    std::vector<PerimeterGeneratorArachneExtrusion> reordered;
    std::unordered_set<int> includedIndices;

    auto reorderFromReference = [&](int referenceIndex) {
        std::vector<int> outerIndices{referenceIndex};
        std::vector<int> firstLevelTouchingIndices;
        for (size_t next = 0; next < outerIndices.size(); ++next)
            for (int idx : findAllTouchingPerimeters(entities, {outerIndices[next]}, threshold_external, threshold_internal, 1)) {
                if (std::find(firstLevelTouchingIndices.begin(), firstLevelTouchingIndices.end(), idx) != firstLevelTouchingIndices.end())
                    continue;
                firstLevelTouchingIndices.push_back(idx);
                for (size_t i = 0; i < entities.size(); ++i)
                    if (entities[i].extrusion->inset_idx == 0 && includedIndices.count(int(i)) == 0 &&
                        std::find(outerIndices.begin(), outerIndices.end(), int(i)) == outerIndices.end() &&
                        arachne_lines_touch(*entities[i].extrusion, *entities[idx].extrusion, double(threshold_external)))
                        outerIndices.push_back(int(i));
            }
        std::stable_partition(outerIndices.begin(), outerIndices.end(),
                              [&entities](int idx) { return entities[idx].extrusion->is_closed && !entities[idx].is_contour; });
        if (!firstLevelTouchingIndices.empty()) {
            auto maxIt = std::max_element(firstLevelTouchingIndices.begin(), firstLevelTouchingIndices.end(), [&entities](int a, int b) {
                return entities[a].extrusion->getLength() < entities[b].extrusion->getLength();
            });
            std::iter_swap(maxIt, firstLevelTouchingIndices.end() - 1);
        }
        for (int idx : outerIndices) {
            reordered.push_back(entities[idx]);
            includedIndices.insert(idx);
        }

        for (int idx : firstLevelTouchingIndices) {
            if (includedIndices.count(idx) == 0) {
                reordered.push_back(entities[idx]);
                includedIndices.insert(idx);
            }
        }

        size_t currentInsetIndex = 2;
        while (true) {
            std::unordered_set<int> currentLevelIndices(firstLevelTouchingIndices.begin(), firstLevelTouchingIndices.end());
            std::vector<int> currentLevelTouchingIndices = findAllTouchingPerimeters(entities, currentLevelIndices, threshold_external, threshold_internal, currentInsetIndex);

            if (currentLevelTouchingIndices.empty()) {
                break;
            }

            currentLevelTouchingIndices.erase(
                std::remove_if(currentLevelTouchingIndices.begin(), currentLevelTouchingIndices.end(),
                    [&](int idx) { return includedIndices.count(idx) > 0; }),
                currentLevelTouchingIndices.end());

            if (!currentLevelTouchingIndices.empty()) {
                auto maxIt = std::max_element(currentLevelTouchingIndices.begin(), currentLevelTouchingIndices.end(), [&entities](int a, int b) {
                    return entities[a].extrusion->getLength() < entities[b].extrusion->getLength();
                });
                std::iter_swap(maxIt, currentLevelTouchingIndices.begin());
            }

            for (int idx : currentLevelTouchingIndices) {
                if (includedIndices.count(idx) == 0) {
                    reordered.push_back(entities[idx]);
                    includedIndices.insert(idx);
                }
            }

            firstLevelTouchingIndices = currentLevelTouchingIndices;
            currentInsetIndex++;
        }
    };

    for (size_t refIdx = 0; refIdx < entities.size(); ++refIdx) {
        if (entities[refIdx].extrusion->inset_idx == 0 && includedIndices.count(refIdx) == 0) {
            reorderFromReference(refIdx);
        }
    }

    for (size_t i = 0; i < entities.size(); ++i) {
        if (includedIndices.count(i) == 0) {
            reordered.push_back(entities[i]);
        }
    }

    return reordered;
}

void bringContoursToFront(std::vector<PerimeterGeneratorArachneExtrusion>& ordered_extrusions) {
    std::stable_partition(ordered_extrusions.begin(), ordered_extrusions.end(), [](const PerimeterGeneratorArachneExtrusion& extrusion) {
        return (extrusion.extrusion->is_contour() && extrusion.extrusion->inset_idx==0);
    });
}
void PerimeterGenerator::process_arachne()
{
    group_region_by_fuzzify(*this);

    m_mm3_per_mm = this->perimeter_flow.mm3_per_mm();
    coord_t perimeter_spacing = this->perimeter_flow.scaled_spacing();

    m_ext_mm3_per_mm = this->ext_perimeter_flow.mm3_per_mm();
    coord_t ext_perimeter_width = this->ext_perimeter_flow.scaled_width();
    coord_t ext_perimeter_spacing = this->ext_perimeter_flow.scaled_spacing();
    coord_t ext_perimeter_spacing2 = scaled<coord_t>(0.5f * (this->ext_perimeter_flow.spacing() + this->perimeter_flow.spacing()));
    m_mm3_per_mm_overhang = this->overhang_flow.mm3_per_mm();

    coord_t solid_infill_spacing = this->solid_infill_flow.scaled_spacing();

    if (this->lower_slices != nullptr && this->config->detect_overhang_wall) {
        double nozzle_diameter = this->print_config->nozzle_diameter.get_at(this->config->outer_wall_filament_id - 1);
        m_lower_slices_polygons = offset(*this->lower_slices, float(scale_(+nozzle_diameter / 2)));
    }

    Surfaces all_surfaces = this->slices->surfaces;

    process_no_bridge(all_surfaces, perimeter_spacing, ext_perimeter_width);
    double surface_simplify_resolution = (print_config->enable_arc_fitting && !this->has_fuzzy_skin) ? 0.2 * m_scaled_resolution : m_scaled_resolution;
    const bool only_one_wall_top         = this->config->only_one_wall_top && has_top_shell_layers(*this->config);
    const bool only_one_wall_first_layer = this->config->only_one_wall_first_layer && has_bottom_shell_layers(*this->config);
    for (const Surface& surface : all_surfaces) {
        coord_t bead_width_0 = ext_perimeter_spacing;
        m_island_loops_begin = this->loops->entities.size();
        int loop_number = this->config->wall_loops + short(surface.extra_perimeters) - 1;
        int sparse_infill_density = this->config->sparse_infill_density.value;
        if (this->config->alternate_extra_wall && this->layer_id % 2 == 1 && !m_spiral_vase && sparse_infill_density > 0)
            loop_number++;

        const bool is_bottom_layer = (this->layer_id == object_config->raft_layers) ? true : false;
        if (is_bottom_layer && only_one_wall_first_layer)
            loop_number = 0;

        const bool is_topmost_layer = (this->upper_slices == nullptr) ? true : false;
        if (is_topmost_layer && loop_number > 0 && only_one_wall_top)
            loop_number = 0;
        
        auto apply_precise_outer_wall = config->precise_outer_wall && config->wall_sequence == WallSequence::InnerOuter;
        ExPolygons last = offset_ex(surface.expolygon.simplify_p(surface_simplify_resolution),
                       apply_precise_outer_wall? -float(ext_perimeter_width - ext_perimeter_spacing )
                                                 : -float(ext_perimeter_width / 2. - ext_perimeter_spacing / 2.));
        
        Arachne::WallToolPathsParams input_params = Arachne::make_paths_params(this->layer_id, *object_config, *print_config);
        input_params.is_top_or_bottom_layer = (is_bottom_layer || is_topmost_layer) ? true : false;

        coord_t wall_0_inset = 0;
        if (apply_precise_outer_wall)
           wall_0_inset = -coord_t(ext_perimeter_width / 2 - ext_perimeter_spacing / 2);

        ExPolygons top_expolygons;
        const int inner_loop_number = (only_one_wall_top && upper_slices != nullptr) ? loop_number - 1 : -1;

        if (only_one_wall_top && loop_number > 0)
            loop_number = 0;

        Arachne::WallToolPathsParams input_params_tmp = input_params;
        
        Polygons   last_p = to_polygons(last);
        Arachne::WallToolPaths wallToolPaths(last_p, bead_width_0, perimeter_spacing, coord_t(loop_number + 1),
                                               wall_0_inset, layer_height, input_params_tmp);
        if (inner_loop_number >= 0)
            wallToolPaths.share_diagram();
        std::vector<Arachne::VariableWidthLines>   perimeters = wallToolPaths.getToolPaths();
        ExPolygons  infill_contour = union_ex(wallToolPaths.getInnerContour());

        if (inner_loop_number >= 0) {
            assert(upper_slices != nullptr);

            coord_t perimeter_width = this->perimeter_flow.scaled_width();

            const float top_surface_min_width = std::max<float>(float(ext_perimeter_spacing) / 4.f + scaled<float>(0.00001), float(top_width_scale * scale_(config->min_width_top_surface.get_abs_value(unscale_(perimeter_width)))) / 4.f);

            auto get_top_expolygons = [&](const ExPolygons &contour, bool &uncovered) {
                BoundingBox contour_bbox = get_extents(contour);
                contour_bbox.offset(SCALED_EPSILON);

                Polygons upper_slices_clipped;
                if (object_config->interface_shells) {
                    auto upper_slicer_same_region = to_expolygons(this->upper_slices_same_region->surfaces);
                    upper_slices_clipped = ClipperUtils::clip_clipper_polygons_with_subject_bbox(upper_slicer_same_region, contour_bbox);
                } else
                    upper_slices_clipped = ClipperUtils::clip_clipper_polygons_with_subject_bbox(*upper_slices, contour_bbox);

                ExPolygons top = diff_ex(contour, upper_slices_clipped);
                uncovered      = !top.empty();
                if (top.empty())
                    return top;

                if (lower_slices != nullptr) {
                    const float      bridge_offset          = float(std::max<coord_t>(ext_perimeter_spacing, perimeter_width));
                    const Polygons   lower_slices_clipped   = ClipperUtils::clip_clipper_polygons_with_subject_bbox(*lower_slices, contour_bbox);
                    const ExPolygons current_slices_bridges = offset_ex(diff_ex(top, lower_slices_clipped), bridge_offset);

                    top = diff_ex(top, current_slices_bridges);
                }

                top = offset2_ex(top, -top_surface_min_width, top_surface_min_width + float(perimeter_width * 0.85));

                return intersection_ex(top, contour);
            };

            std::vector<Arachne::VariableWidthLines> full_perimeters;
            Polygons                                 full_inner_contour;
            bool                                     full_perimeters_generated = false;
            auto generate_full_perimeters = [&]() {
                if (full_perimeters_generated)
                    return;
                Arachne::WallToolPaths full_tool_paths(wallToolPaths, inner_loop_number + 2);
                full_perimeters           = full_tool_paths.getToolPaths();
                full_inner_contour        = full_tool_paths.getInnerContour();
                full_perimeters_generated = true;
            };

            const coord_t outer_wall_tolerance = bead_width_0 / 10;
            if (widest_bead(perimeters) > bead_width_0 + 2 * outer_wall_tolerance) {
                const ExPolygons nominal_infill_contour = offset_ex(last, -float(bead_width_0 + wall_0_inset));
                bool             nominal_uncovered      = false;
                const ExPolygons top_zone = offset_ex(get_top_expolygons(nominal_infill_contour, nominal_uncovered), float(bead_width_0));
                if (nominal_uncovered) {
                    generate_full_perimeters();
                    if (! full_perimeters.empty() && ! full_perimeters.front().empty() &&
                        length_off_reference(perimeters, full_perimeters.front(), top_zone, outer_wall_tolerance) > double(perimeter_width)) {
                        perimeters     = { full_perimeters.front() };
                        infill_contour = diff_ex(nominal_infill_contour, walls_footprint(full_perimeters.front()), ApplySafetyOffset::Yes);
                    }
                }
            }

            bool uncovered = false;
            top_expolygons = get_top_expolygons(infill_contour, uncovered);

            if (uncovered) {
                const bool     clip_walls_over_top = top_fill_replaces_inner_walls(*this->config);
                if (!clip_walls_over_top && !top_expolygons.empty()) {
                    const float overlap = scaled<float>(config->top_bottom_infill_wall_overlap.get_abs_value(unscale<double>(perimeter_spacing)));
                    top_expolygons = intersection_ex(infill_contour, closing_ex(top_expolygons, 0.5f * perimeter_width + overlap));
                }
                const Polygons inner_region        = to_polygons(offset_ex(clip_walls_over_top ? infill_contour
                                                                                               : diff_ex(infill_contour, top_expolygons),
                                                                          wall_0_inset));
                Arachne::WallToolPaths inner_wall_tool_paths(inner_region, perimeter_spacing, perimeter_spacing, coord_t(inner_loop_number + 1), 0, layer_height, input_params_tmp);
                std::vector<Arachne::VariableWidthLines> inner_perimeters = inner_wall_tool_paths.getToolPaths();

                if (clip_walls_over_top) {
                    Polygons kept_over_top;
                    clip_inner_walls_over_top(inner_perimeters, top_expolygons, perimeter_width, kept_over_top);
                    if (! kept_over_top.empty())
                        top_expolygons = diff_ex(top_expolygons, kept_over_top);
                }

                if (!perimeters.empty())
                    for (Arachne::VariableWidthLines &inner_perimeter : inner_perimeters)
                        for (Arachne::ExtrusionLine &el : inner_perimeter)
                            ++el.inset_idx;

                if (!clip_walls_over_top && perimeters.size() == 1)
                    renumber_inner_walls_by_depth(perimeters.front(), inner_perimeters,
                                                  apply_precise_outer_wall ? ext_perimeter_spacing + perimeter_spacing / 2
                                                                           : (ext_perimeter_spacing + perimeter_spacing) / 2,
                                                  perimeter_spacing);

                perimeters.insert(perimeters.end(), inner_perimeters.begin(), inner_perimeters.end());
                infill_contour = union_ex(top_expolygons, inner_wall_tool_paths.getInnerContour());
            } else {
                generate_full_perimeters();
                perimeters     = std::move(full_perimeters);
                infill_contour = union_ex(full_inner_contour);
            }
        }

        loop_number = int(perimeters.size()) - 1;

        #ifdef ARACHNE_DEBUG
        {
            static int iRun = 0;
            export_perimeters_to_svg(debug_out_path("arachne-perimeters-%d-%d.svg", layer_id, iRun++), to_polygons(last), perimeters, union_ex(wallToolPaths.getInnerContour()));
        }
#endif

        assert([&perimeters = std::as_const(perimeters)]() -> bool {
            for (const Arachne::VariableWidthLines& perimeter : perimeters)
                for (const Arachne::ExtrusionLine& el : perimeter)
                    if (el.is_closed && el.junctions.front().p != el.junctions.back().p)
                        return false;
            return true;
        }());

        int start_perimeter = int(perimeters.size()) - 1;
        int end_perimeter = -1;
        int direction = -1;

		bool is_outer_wall_first =
            	this->config->wall_sequence == WallSequence::OuterInner ||
            	this->config->wall_sequence == WallSequence::InnerOuterInner;
        
        if (layer_id == 0){
        	is_outer_wall_first =
            this->config->wall_sequence == WallSequence::OuterInner || this->outer_walls_first_for_brim();
        }
        if (is_outer_wall_first) {
            start_perimeter = 0;
            end_perimeter = int(perimeters.size());
            direction = 1;
        }

        std::vector<Arachne::ExtrusionLine*> all_extrusions;
        for (int perimeter_idx = start_perimeter; perimeter_idx != end_perimeter; perimeter_idx += direction) {
            if (perimeters[perimeter_idx].empty())
                continue;
            for (Arachne::ExtrusionLine& wall : perimeters[perimeter_idx])
                all_extrusions.emplace_back(&wall);
        }

        std::vector<size_t>              blocked(all_extrusions.size(), 0);
        std::vector<std::vector<size_t>> blocking(all_extrusions.size());
        std::unordered_map<const Arachne::ExtrusionLine*, size_t> map_extrusion_to_idx;
        for (size_t idx = 0; idx < all_extrusions.size(); idx++)
            map_extrusion_to_idx.emplace(all_extrusions[idx], idx);

        auto extrusions_constrains = Arachne::WallToolPaths::getRegionOrder(all_extrusions, is_outer_wall_first);
        for (auto [before, after] : extrusions_constrains) {
            auto after_it = map_extrusion_to_idx.find(after);
            ++blocked[after_it->second];
            blocking[map_extrusion_to_idx.find(before)->second].emplace_back(after_it->second);
        }

        std::vector<bool> processed(all_extrusions.size(), false);
        Point             current_position = all_extrusions.empty() ? Point::Zero() : all_extrusions.front()->junctions.front().p;
        std::vector<PerimeterGeneratorArachneExtrusion> ordered_extrusions;
        ordered_extrusions.reserve(all_extrusions.size());

        while (ordered_extrusions.size() < all_extrusions.size()) {
            size_t best_candidate = 0;
            double best_distance_sqr = std::numeric_limits<double>::max();
            bool   is_best_closed = false;

            std::vector<size_t> available_candidates;
            for (size_t candidate = 0; candidate < all_extrusions.size(); ++candidate) {
                if (processed[candidate] || blocked[candidate])
                    continue;
                available_candidates.push_back(candidate);
            }

            std::sort(available_candidates.begin(), available_candidates.end(), [&all_extrusions](const size_t a_idx, const size_t b_idx) -> bool {
                return all_extrusions[a_idx]->is_closed < all_extrusions[b_idx]->is_closed;
                });

            for (const size_t candidate_path_idx : available_candidates) {
                auto& path = all_extrusions[candidate_path_idx];

                if (path->junctions.empty()) {
                    if (best_distance_sqr == std::numeric_limits<double>::max()) {
                        best_candidate = candidate_path_idx;
                        is_best_closed = path->is_closed;
                    }
                    continue;
                }

                const Point candidate_position = path->junctions.front().p;
                double      distance_sqr = (current_position - candidate_position).cast<double>().norm();
                if (distance_sqr < best_distance_sqr) {
                    if (path->is_closed || (!path->is_closed && best_distance_sqr != std::numeric_limits<double>::max()) || (!path->is_closed && !is_best_closed)) {
                        best_candidate = candidate_path_idx;
                        best_distance_sqr = distance_sqr;
                        is_best_closed = path->is_closed;
                    }
                }
            }

            auto& best_path = all_extrusions[best_candidate];
            ordered_extrusions.push_back({ best_path, best_path->is_contour() });
            processed[best_candidate] = true;
            for (size_t unlocked_idx : blocking[best_candidate])
                blocked[unlocked_idx]--;

            if (!best_path->junctions.empty()) {
                if (best_path->is_closed)
                    current_position = best_path->junctions[0].p;
                else
                    current_position = best_path->junctions.back().p;
            }
        }

        if (this->config->wall_sequence == WallSequence::InnerOuterInner && layer_id > 0) {
            if (ordered_extrusions.size() > 2) {
                int position = 0;
                int arr_i, arr_j = 0;
                int outer, first_internal, second_internal, max_internal, current_perimeter;
                bringContoursToFront(ordered_extrusions);
                std::vector<PerimeterGeneratorArachneExtrusion> reordered_extrusions;
                
                coord_t threshold_external = (apply_precise_outer_wall)
                    ? ( this->ext_perimeter_flow.scaled_spacing()
                        + this->perimeter_flow.scaled_spacing()/2.0 )
                    : ( this->ext_perimeter_flow.scaled_spacing()/2.0
                        + this->perimeter_flow.scaled_spacing()/2.0 );
                
                coord_t threshold_internal = this->perimeter_flow.scaled_spacing();
                
                ordered_extrusions = reorderPerimetersByProximity(ordered_extrusions,threshold_external,threshold_internal );
                reordered_extrusions = ordered_extrusions;
                while (position < reordered_extrusions.size()) {
                    outer = first_internal = second_internal = current_perimeter = -1;
                    max_internal = reordered_extrusions.size()-1;
                    for (arr_i = position; arr_i < reordered_extrusions.size(); ++arr_i) {
                        switch (reordered_extrusions[arr_i].extrusion->inset_idx) {
                            case 0:
                                if (outer == -1)
                                    outer = arr_i;
                                break;
                            case 1:
                                if (first_internal==-1 && arr_i>outer && outer!=-1){
                                    first_internal = arr_i;
                                }
                                break;
                            case 2:
                                if (second_internal == -1 && arr_i > first_internal && outer!=-1){
                                    second_internal = arr_i;
                                }
                                break;
                        }
                        if(outer >-1 && first_internal>-1 && reordered_extrusions[arr_i].extrusion->inset_idx == 0){
                            arr_i=arr_i-1;
                            max_internal = arr_i;
                            break;
                        }
                    }
                    
                    if (outer > -1 && first_internal > -1 && second_internal > -1) {
                        std::vector<PerimeterGeneratorArachneExtrusion> inner_outer_extrusions;
                        inner_outer_extrusions.resize(max_internal - position + 1);
                        
                        for (arr_j = max_internal; arr_j >=position; --arr_j){
                            if(arr_j >= second_internal){
                                inner_outer_extrusions[max_internal-arr_j] = reordered_extrusions[arr_j];
                                current_perimeter++; 
                            }
                        }
                        
                        for (arr_j = position; arr_j < second_internal; ++arr_j){
                            inner_outer_extrusions[++current_perimeter] = reordered_extrusions[arr_j];
                        }
                        
                        for(arr_j = position; arr_j <= max_internal; ++arr_j)
                            ordered_extrusions[arr_j] = inner_outer_extrusions[arr_j-position];
                    }
                    position = arr_i + 1;
                }
            }
        }
        
        bool steep_overhang_contour = false;
        bool steep_overhang_hole    = false;
        if (!config->overhang_reverse) {
            steep_overhang_contour = true;
            steep_overhang_hole    = true;
        }
        if (ExtrusionEntityCollection extrusion_coll = traverse_extrusions(*this, ordered_extrusions, steep_overhang_contour, steep_overhang_hole); !extrusion_coll.empty()) {
            if (config->overhang_reverse) {
                reorient_perimeters(extrusion_coll, steep_overhang_contour, steep_overhang_hole,
                                    this->config->overhang_reverse_internal_only);
            }
            defer_unsupported_loops(*this, extrusion_coll);
            this->loops->append(extrusion_coll);
        }

        const coord_t spacing = (perimeters.size() == 1) ? ext_perimeter_spacing2 : perimeter_spacing;

        if (offset_ex(infill_contour, -float(spacing / 2.)).empty())
            infill_contour.clear();
        coord_t inset =
            (loop_number < 0) ? 0 :
            (loop_number == 0) ?
            ext_perimeter_spacing :
            perimeter_spacing;
        coord_t top_inset = inset;
        
        top_inset = coord_t(scale_(this->top_bottom_overlap(unscale<double>(inset))));
        if(is_topmost_layer || is_bottom_layer)
            inset = coord_t(scale_(this->top_bottom_overlap(unscale<double>(inset))));
        else
            inset = coord_t(scale_(this->config->infill_wall_overlap.get_abs_value(unscale<double>(inset))));
        
        Polygons pp;
        for (ExPolygon& ex : infill_contour)
            ex.simplify_p(m_scaled_resolution, &pp);
        ExPolygons not_filled_exp = union_ex(pp);
        const auto    min_perimeter_infill_spacing = coord_t(solid_infill_spacing * (1. - INSET_OVERLAP_TOLERANCE));

        ExPolygons infill_exp = offset2_ex(
            not_filled_exp,
            float(-min_perimeter_infill_spacing / 2.),
            float(inset + min_perimeter_infill_spacing / 2.));
        if (!top_expolygons.empty()) {
            infill_exp = union_ex(infill_exp, offset_ex(top_expolygons, double(top_inset)));
        }
        const ExPolygons opened = this->open_walls_for_bridges(surface.expolygon);
        if (!opened.empty())
            infill_exp = union_ex(infill_exp, offset_ex(opened, double(inset)));
        this->fill_surfaces->append(infill_exp, stInternal);

        apply_extra_perimeters(infill_exp, surface.expolygon);

        {
            ExPolygons polyWithoutOverlap;
            polyWithoutOverlap = offset2_ex(
                not_filled_exp,
                float(-min_perimeter_infill_spacing / 2.),
                float(+min_perimeter_infill_spacing / 2.));
            if (!top_expolygons.empty())
                polyWithoutOverlap = union_ex(polyWithoutOverlap, top_expolygons);
            if (!opened.empty())
                polyWithoutOverlap = union_ex(polyWithoutOverlap, opened);
            this->fill_no_overlap->insert(this->fill_no_overlap->end(), polyWithoutOverlap.begin(), polyWithoutOverlap.end());
        }
    }
}

bool PerimeterGeneratorLoop::is_internal_contour() const
{
    if (! this->is_contour)
        return false;
    for (const PerimeterGeneratorLoop &loop : this->children)
        if (loop.is_contour)
            return false;
    return true;
}

ExPolygons PerimeterGenerator::printable_slices(const ExPolygons &slices) const
{
    double min_width = *std::min_element(print_config->nozzle_diameter.values.begin(),
                                         print_config->nozzle_diameter.values.end()) / 3.;
    if (object_config->wall_generator.value == PerimeterGeneratorType::Arachne) {
        const double min_feature_size = Arachne::make_paths_params(layer_id, *object_config, *print_config).min_feature_size;
        min_width = print_config->spiral_mode ? std::min(min_width, min_feature_size) : min_feature_size;
    }
    return min_width > EPSILON ? opening_ex(slices, float(scale_(min_width / 2.))) : slices;
}

bool PerimeterGenerator::outer_walls_first_for_brim() const
{
    return layer_id == 0 && brim_puts_outer_walls_first(object_config->brim_type.value, object_config->brim_width.value);
}

bool brim_puts_outer_walls_first(BrimType brim_type, double brim_width)
{
    return brim_width > 0 && (brim_type == btOuterOnly || brim_type == btOuterAndInner || brim_type == btLeadingEdgeOnly);
}

std::vector<Polygons> PerimeterGenerator::generate_lower_polygons_series(float width)
{
    float nozzle_diameter = print_config->nozzle_diameter.get_at(config->outer_wall_filament_id - 1);
    float start_offset = -0.5 * width;
    float end_offset = 0.5 * nozzle_diameter;

    assert(overhang_sampling_number >= 3);
    std::vector<float> offset_series;
    offset_series.reserve(2);

     offset_series.push_back(start_offset + 0.5 * (end_offset - start_offset) / (overhang_sampling_number - 1));
     offset_series.push_back(end_offset);
    std::vector<Polygons> lower_polygons_series;
    if (this->lower_slices == NULL) {
        return lower_polygons_series;
    }

    for (int i = 0; i < offset_series.size(); i++) {
        lower_polygons_series.emplace_back(offset(*this->lower_slices, float(scale_(offset_series[i]))));
    }
    return lower_polygons_series;
}

}
