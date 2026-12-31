#pragma once
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/Point.hpp"

#include <vector>

namespace Slic3r::Nonplanar {

struct PathRun
{
    Points3            pts;
    std::vector<float> heights, widths;
};
PathRun path_run(const ExtrusionPathConformal &path, double length, bool from_back);

bool order_rings_uphill(ExtrusionEntitiesPtr &entities, const Point &from, const ExtrusionEntitiesPtr *weave_beside = nullptr, bool tilted_layers = false);
void order_top_rings(ExtrusionEntitiesPtr &entities, const ExPolygons *islands);

}
