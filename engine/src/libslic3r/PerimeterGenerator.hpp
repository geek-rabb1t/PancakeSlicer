#ifndef slic3r_PerimeterGenerator_hpp_
#define slic3r_PerimeterGenerator_hpp_

#include "Point.hpp"
#include "Surface.hpp"
#include "libslic3r.h"
#include <functional>
#include <cstddef>
#include <boost/container_hash/hash.hpp>
#include <optional>
#include <utility>
#include <vector>
#include "Layer.hpp"
#include "Flow.hpp"
#include "Polygon.hpp"
#include "PrintConfig.hpp"
#include "Config.hpp"
#include "ExPolygon.hpp"

namespace Slic3r { class ExtrusionEntityCollection; }
namespace Slic3r { class SurfaceCollection; }

namespace Slic3r {
struct FuzzySkinConfig
{
    FuzzySkinType type;
    coord_t       thickness;
    coord_t       point_distance;
    bool          fuzzy_first_layer;
    NoiseType     noise_type;
    double        noise_scale;
    int           noise_octaves;
    double        noise_persistence;
    FuzzySkinMode mode;
    int           ripples_per_layer;
    double        ripple_offset;
    int           layers_between_ripple_offset;
    int           layer_id;

    bool operator==(const FuzzySkinConfig& r) const
    {
        return type == r.type
            && thickness == r.thickness
            && point_distance == r.point_distance
            && fuzzy_first_layer == r.fuzzy_first_layer
            && noise_type == r.noise_type
            && noise_scale == r.noise_scale
            && noise_octaves == r.noise_octaves
            && noise_persistence == r.noise_persistence
            && mode == r.mode
            && ripples_per_layer == r.ripples_per_layer
            && ripple_offset == r.ripple_offset
            && layers_between_ripple_offset == r.layers_between_ripple_offset;
    }

    bool operator!=(const FuzzySkinConfig& r) const { return !(*this == r); }
};
}

namespace std {
template<> struct hash<Slic3r::FuzzySkinConfig>
{
    size_t operator()(const Slic3r::FuzzySkinConfig& c) const noexcept
    {
        std::size_t seed = std::hash<Slic3r::FuzzySkinType>{}(c.type);
        boost::hash_combine(seed, std::hash<coord_t>{}(c.thickness));
        boost::hash_combine(seed, std::hash<coord_t>{}(c.point_distance));
        boost::hash_combine(seed, std::hash<bool>{}(c.fuzzy_first_layer));
        boost::hash_combine(seed, std::hash<Slic3r::NoiseType>{}(c.noise_type));
        boost::hash_combine(seed, std::hash<double>{}(c.noise_scale));
        boost::hash_combine(seed, std::hash<int>{}(c.noise_octaves));
        boost::hash_combine(seed, std::hash<double>{}(c.noise_persistence));
        boost::hash_combine(seed, std::hash<Slic3r::FuzzySkinMode>{}(c.mode));
        boost::hash_combine(seed, std::hash<int>{}(c.ripples_per_layer));
        boost::hash_combine(seed, std::hash<double>{}(c.ripple_offset));
        boost::hash_combine(seed, std::hash<int>{}(c.layers_between_ripple_offset));
        return seed;
    }
};
}

namespace Slic3r {

class PerimeterGenerator {
public:
    const SurfaceCollection     *slices;
    const LayerRegionPtrs       *compatible_regions;
    const ExPolygons            *upper_slices;
    const SurfaceCollection     *upper_slices_same_region;
    const ExPolygons            *lower_slices;
    double                       layer_height;
    double                       top_width_scale = 1.;
    double                       max_top_overlap = 100.;
    int                          layer_id;
    coordf_t                     slice_z;
    Flow                         perimeter_flow;
    Flow                         ext_perimeter_flow;
    std::optional<Flow>          upper_ext_perimeter_flow;
    Flow                         overhang_flow;
    Flow                         solid_infill_flow;
    const PrintRegionConfig     *config;
    const PrintObjectConfig     *object_config;
    const PrintConfig           *print_config;
    ExtrusionEntityCollection   *loops;
    ExtrusionEntityCollection   *gap_fill;
    SurfaceCollection           *fill_surfaces;
    ExPolygons                  *fill_no_overlap;

    Flow                        smaller_ext_perimeter_flow;
    std::vector<Polygons>       m_lower_polygons_series;
    std::vector<Polygons>       m_external_lower_polygons_series;
    std::vector<Polygons>       m_smaller_external_lower_polygons_series;

    bool                                            has_fuzzy_skin = false;
    bool                                            has_fuzzy_hole = false;
    std::vector<std::pair<FuzzySkinConfig, ExPolygons>> regions_by_fuzzify;
    std::optional<ExPolygons>                       fuzzy_supported_area;

    Polygons                                        out_wave_overhang_floor_polygons;
    bool                                            wave_overhangs { false };

    Polygons                                        out_wave_overhang_covered_polygons;
    
    PerimeterGenerator(
        const SurfaceCollection*    slices,
        const LayerRegionPtrs       *compatible_regions,
        double                      layer_height,
        coordf_t                    slice_z,
        Flow                        flow,
        const PrintRegionConfig*    config,
        const PrintObjectConfig*    object_config,
        const PrintConfig*          print_config,
        const bool                  spiral_mode,
        const double                model_rotation_rad,
        ExtrusionEntityCollection*  loops,
        ExtrusionEntityCollection*  gap_fill,
        SurfaceCollection*          fill_surfaces,
        ExPolygons*                 fill_no_overlap)
        : slices(slices), compatible_regions(compatible_regions), upper_slices(nullptr), lower_slices(nullptr), layer_height(layer_height),
            slice_z(slice_z), layer_id(-1), perimeter_flow(flow), ext_perimeter_flow(flow),
            overhang_flow(flow), solid_infill_flow(flow),
            config(config), object_config(object_config), print_config(print_config),
            m_spiral_vase(spiral_mode),
            m_scaled_resolution(scaled<double>(print_config->resolution.value > EPSILON ? print_config->resolution.value : EPSILON)),
            m_model_rotation_rad(model_rotation_rad),
            loops(loops), gap_fill(gap_fill), fill_surfaces(fill_surfaces), fill_no_overlap(fill_no_overlap),
            m_ext_mm3_per_mm(-1), m_mm3_per_mm(-1), m_mm3_per_mm_overhang(-1), m_ext_mm3_per_mm_smaller_width(-1)
        {}

    void        process_classic();
    void        process_arachne();

    void        add_infill_contour_for_arachne( ExPolygons infill_contour, int loops, coord_t ext_perimeter_spacing, coord_t perimeter_spacing, coord_t min_perimeter_infill_spacing, coord_t spacing, bool is_inner_part );

    double      ext_mm3_per_mm()        const { return m_ext_mm3_per_mm; }
    double      mm3_per_mm()            const { return m_mm3_per_mm; }
    double      mm3_per_mm_overhang()   const { return m_mm3_per_mm_overhang; }
    double      smaller_width_ext_mm3_per_mm()   const { return m_ext_mm3_per_mm_smaller_width; }
    Polygons    lower_slices_polygons() const { return m_lower_slices_polygons; }
    ExPolygons  printable_slices(const ExPolygons &slices) const;
    bool        outer_walls_first_for_brim() const;
    double      top_bottom_overlap(double width) const
    {
        const double overlap = this->config->top_bottom_infill_wall_overlap.get_abs_value(width);
        return this->layer_id > 0 ? std::min(overlap, 0.01 * this->max_top_overlap * width) : overlap;
    }

private:
    std::vector<Polygons>     generate_lower_polygons_series(float width);
    void split_top_surfaces(const ExPolygons &orig_polygons, ExPolygons &top_fills, ExPolygons &non_top_polygons, ExPolygons &fill_clip) const;
    void apply_extra_perimeters(ExPolygons& infill_area, const ExPolygon& island_region);
    ExPolygons open_walls_for_bridges(const ExPolygon &island);
    void process_no_bridge(Surfaces& all_surfaces, coord_t perimeter_spacing, coord_t ext_perimeter_width);

private:
    bool        m_spiral_vase;
    double      m_scaled_resolution;
    double      m_model_rotation_rad;
    double      m_ext_mm3_per_mm;
    double      m_mm3_per_mm;
    double      m_mm3_per_mm_overhang;
    double      m_ext_mm3_per_mm_smaller_width;
    Polygons    m_lower_slices_polygons;
    size_t      m_island_loops_begin = 0;
    Polygons    m_bridged_gaps;
};

bool brim_puts_outer_walls_first(BrimType brim_type, double brim_width);

}

#endif
