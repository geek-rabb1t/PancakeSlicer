#include "GCodeWriter.hpp"
#ifdef PANCAKE_X86_ASM
#include "asm/Dispatch.hpp"
#endif
#include "Config.hpp"
#include "Exception.hpp"
#include "Extruder.hpp"
#include "Geometry.hpp"
#include "I18N.hpp"
#include "Point.hpp"
#include "Polygon.hpp"
#include "PrintConfig.hpp"
#include "IMEXHelpers.hpp"
#include "ClipperUtils.hpp"
#include "Geometry/ArcWelder.hpp"
#include "GCode/ToolKinematics.hpp"
#include "Line.hpp"
#include "format.hpp"
#include "LocalesUtils.hpp"
#include "libslic3r.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <array>
#include <cstdint>
#include <charconv>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <assert.h>
#include <GCode/GCodeProcessor.hpp>
#include <string>
#include <vector>
#include <utility>
#include <sstream>
#include <stdexcept>
#include <math.h>
#include <memory>

#ifdef __APPLE__
    #include <boost/spirit/include/karma.hpp>
#endif

#define FLAVOR_IS(val) this->config.gcode_flavor == val
#define FLAVOR_IS_NOT(val) this->config.gcode_flavor != val

namespace Slic3r {

bool GCodeWriter::full_gcode_comment = true;

namespace {
double capped_xy_travel_speed(double speed, const Vec3d &limits)
{
    for (int axis = 0; axis < 2; ++axis)
        if (limits[axis] > 0.) speed = std::min(speed, limits[axis]);
    return speed;
}
}

bool GCodeWriter::must_skip_lift_now() const
{
    return m_kinematics->suppress_lift_at_unknown_position() && ! this->is_current_position_clear();
}

bool GCodeWriter::point_on_first_layer(const Vec3d &point_logical) const
{
    if (m_first_layer_point_test)
        return m_first_layer_point_test(point_logical);
    return m_is_first_layer;
}

void GCodeWriter::set_axis_remap(int rx, int ry, int rz)
{
    m_remap_x = rx;
    m_remap_y = ry;
    m_remap_z = rz;
    m_kinematics->set_axis_remap(rx, ry, rz);
    m_emits_all_axes = m_kinematics->must_emit_all_axes();
}

void GCodeWriter::set_build_volume_max(const Vec3d &max)
{
    m_build_vol_max = max;
    m_kinematics->set_build_volume_max(max);
}

void GCodeWriter::set_kinematics(std::unique_ptr<MachineKinematics> kinematics)
{
    assert(kinematics);
    m_kinematics = std::move(kinematics);
    m_kinematics->set_axis_remap(m_remap_x, m_remap_y, m_remap_z);
    m_kinematics->set_build_volume_max(m_build_vol_max);
    m_emits_all_axes = m_kinematics->must_emit_all_axes();
}

Vec3d GCodeWriter::apply_axis_remap(const Vec3d &pos) const
{
    return m_kinematics->to_machine(pos);
}

bool GCodeWriter::supports_separate_travel_acceleration(GCodeFlavor flavor)
{
    return (flavor == gcfRepetier || flavor == gcfMarlinFirmware ||  flavor == gcfRepRapFirmware);
}

void GCodeWriter::apply_print_config(const PrintConfig &print_config)
{
    this->config.apply(print_config, true);

    auto get_machine_limits = [](const std::string key, const ConfigOptionFloats& opt) -> std::vector<double> {
        unsigned int stride = 1;
        unsigned int offset = 0;
        if (printer_options_with_variant_2.count(key) > 0) {
            stride = 2;
        }

        std::vector<double> results;
        results.reserve(opt.values.size() / stride);

        for (unsigned int i = offset; i < opt.values.size(); i += stride) {
            results.emplace_back(opt.values[i]);
        }

        return results;
    };
    auto rounded = [](std::vector<double>&& vec) -> std::vector<double>&&{
        std::transform(vec.cbegin(), vec.cend(), vec.begin(), [](const double v) { return std::round(v); });
        return std::move(vec);
    };
    auto to_uint = [](const std::vector<double>& vec) {
        std::vector<unsigned int> r;
        std::transform(vec.begin(), vec.end(), std::back_inserter(r), [](const double v) { return static_cast<unsigned int>(v); });
        return r;
    };
#define LIMITS(OPT) get_machine_limits(#OPT, print_config.OPT)
#define LIMITS_UINT(OPT) to_uint(rounded(LIMITS(OPT)))

    m_single_extruder_multi_material = print_config.single_extruder_multi_material.value;
    bool use_mach_limits = print_config.gcode_flavor.value == gcfMarlinLegacy || print_config.gcode_flavor.value == gcfMarlinFirmware ||
                           print_config.gcode_flavor.value == gcfKlipper || print_config.gcode_flavor.value == gcfRepRapFirmware;
    if (use_mach_limits) {
        auto extruding_limit = LIMITS_UINT(machine_max_acceleration_extruding);
        if (print_config.gcode_flavor.value == gcfKlipper) {
            auto x_limit = LIMITS_UINT(machine_max_acceleration_x);
            auto y_limit = LIMITS_UINT(machine_max_acceleration_y);

            for (size_t i = 0; i < extruding_limit.size(); i++) {
                if (x_limit[i] > 0) extruding_limit[i] = std::min(extruding_limit[i], x_limit[i]);
                if (y_limit[i] > 0) extruding_limit[i] = std::min(extruding_limit[i], y_limit[i]);
            }
        }
        m_max_acceleration = std::move(extruding_limit);
    } else {
        m_max_acceleration.clear();
    }
    if (use_mach_limits && supports_separate_travel_acceleration(print_config.gcode_flavor.value)) {
        m_max_travel_acceleration = LIMITS_UINT(machine_max_acceleration_travel);
    } else {
        m_max_travel_acceleration.clear();
    }
    if (use_mach_limits) {
        m_max_jerk_x             = rounded(LIMITS(machine_max_jerk_x));
        m_max_jerk_y             = rounded(LIMITS(machine_max_jerk_y));
        m_max_junction_deviation = LIMITS(machine_max_junction_deviation);
    } else {
        m_max_jerk_x.clear();
        m_max_jerk_y.clear();
        m_max_junction_deviation.clear();
    }
    m_max_jerk_z = LIMITS(machine_max_jerk_z);
    m_max_jerk_e = LIMITS(machine_max_jerk_e);
    m_resolution = print_config.resolution.value;
    for (int i = 0; i < 3; ++i) {
        const std::vector<double> &v = i == 0 ? print_config.machine_max_speed_x.values :
                                         i == 1 ? print_config.machine_max_speed_y.values : print_config.machine_max_speed_z.values;
        m_max_joint_speed[i]        = v.empty() ? 0. : v.front();
    }
#undef LIMITS
#undef LIMITS_UINT
    auto to_scaled_polygon = [](const Pointfs &pts) {
        Polygon poly;
        poly.points.reserve(pts.size());
        for (const Vec2d &p : pts)
            poly.points.emplace_back(coord_t(scale_(p.x())), coord_t(scale_(p.y())));
        poly.make_counter_clockwise();
        return poly;
    };

    m_bed_printable_area.points.clear();
    m_extruder_printable_areas.clear();

    if (print_config.printable_area.values.size() >= 3)
        m_bed_printable_area = to_scaled_polygon(print_config.printable_area.values);

    const std::vector<Pointfs> &extruder_areas = print_config.extruder_printable_area.values;
    if (!extruder_areas.empty()) {
        m_extruder_printable_areas.resize(extruder_areas.size());
        for (size_t i = 0; i < extruder_areas.size(); ++i) {
            if (extruder_areas[i].size() < 3) {
                m_extruder_printable_areas[i] = m_bed_printable_area;
                continue;
            }
            Polygon extruder_poly = to_scaled_polygon(extruder_areas[i]);
            if (m_bed_printable_area.points.size() < 3) {
                m_extruder_printable_areas[i] = std::move(extruder_poly);
                continue;
            }
            Polygons clipped = intersection(extruder_poly, m_bed_printable_area);
            const Polygon *largest = nullptr;
            double          best_area = 0.;
            for (const Polygon &p : clipped) {
                double a = std::abs(p.area());
                if (a > best_area) { best_area = a; largest = &p; }
            }
            m_extruder_printable_areas[i] = largest ? *largest : std::move(extruder_poly);
        }
    }
}

const Polygon *GCodeWriter::active_printable_area() const
{
    if (const Extruder *e = this->filament()) {
        size_t id = e->extruder_id();
        if (id < m_extruder_printable_areas.size() && m_extruder_printable_areas[id].points.size() >= 3)
            return &m_extruder_printable_areas[id];
    }
    if (m_bed_printable_area.points.size() >= 3)
        return &m_bed_printable_area;
    return nullptr;
}

bool GCodeWriter::spiral_lift_fits_printable_area(const Vec2d &center, double radius) const
{
    const Polygon *area = this->active_printable_area();
    if (area == nullptr)
        return true;

    const Point  c        = Point::new_scale(center.x(), center.y());
    const double r_scaled = scale_(radius);
    const double r2       = r_scaled * r_scaled;

    if (!area->contains(c))
        return false;
    const Points &pts = area->points;
    for (size_t i = 0, n = pts.size(); i < n; ++i)
        if (Line::distance_to_squared(c, pts[i], pts[(i + 1) % n]) < r2)
            return false;
    return true;
}

void GCodeWriter::set_extruders(std::vector<unsigned int> extruder_ids)
{
    std::sort(extruder_ids.begin(), extruder_ids.end());
    m_filament_extruders.clear();
    m_curr_extruder_id = -1;
    m_cached_extruder_idx = 0;
    std::fill(m_curr_filament_extruder.begin(), m_curr_filament_extruder.end(), nullptr);
    m_filament_extruders.reserve(extruder_ids.size());
    for (unsigned int extruder_id : extruder_ids)
        m_filament_extruders.emplace_back(Extruder(extruder_id, &this->config, config.single_extruder_multi_material.value));

    this->multiple_extruders = !extruder_ids.empty() && (*std::max_element(extruder_ids.begin(), extruder_ids.end())) > 0;
}

std::string GCodeWriter::preamble()
{
    std::ostringstream gcode;

    if (FLAVOR_IS_NOT(gcfMakerWare)) {
        gcode << "G90\n";
        gcode << "G21\n";
    }
    if (FLAVOR_IS(gcfRepRapSprinter) ||
        FLAVOR_IS(gcfRepRapFirmware) ||
        FLAVOR_IS(gcfMarlinLegacy) ||
        FLAVOR_IS(gcfMarlinFirmware) ||
        FLAVOR_IS(gcfTeacup) ||
        FLAVOR_IS(gcfRepetier) ||
        FLAVOR_IS(gcfSmoothie) ||
        FLAVOR_IS(gcfKlipper))
    {
        if (this->config.use_relative_e_distances) {
            gcode << "M83 ; use relative distances for extrusion\n";
        } else {
            gcode << "M82 ; use absolute distances for extrusion\n";
        }
        gcode << this->reset_e(true);
    }

    return gcode.str();
}

std::string GCodeWriter::postamble() const
{
    std::ostringstream gcode;
    if (FLAVOR_IS(gcfMachinekit))
          gcode << "M2 ; end of program\n";
    return gcode.str();
}

std::string GCodeWriter::set_temperature(unsigned int temperature, GCodeFlavor flavor, bool wait, int tool, std::string comment){
    if (wait && (flavor == gcfMakerWare || flavor == gcfSailfish))
        return "";

    std::string code;
    if (wait && flavor != gcfTeacup && flavor != gcfRepRapFirmware) {
        code    = "M109";
        if(comment.empty())
            comment = "set nozzle temperature and wait for it to be reached";
    } else {
        if (flavor == gcfRepRapFirmware) {
            code = "G10";
        } else {
            code = "M104";
        }
        if(comment.empty())
            comment = "set nozzle temperature";
    }

    std::ostringstream gcode;
    gcode << code << " ";
    if (flavor == gcfMach3 || flavor == gcfMachinekit) {
        gcode << "P";
    } else {
        gcode << "S";
    }
    gcode << temperature;
    if (tool != -1) {
        if (flavor == gcfRepRapFirmware) {
            gcode << " P" << tool;
        } else {
            gcode << " T" << tool;
        }
    }
    gcode << " ; " << comment << "\n";

    if ((flavor == gcfTeacup || flavor == gcfRepRapFirmware) && wait)
        gcode << "M116 ; wait for temperature to be reached\n";

    return gcode.str();
}

std::string GCodeWriter::set_temperature(unsigned int temperature, bool wait, int tool) const
{
    if (!this->multiple_extruders || m_single_extruder_multi_material) {
        tool = -1;
    } else {
        tool = imex_physical_heater_for(this->config.is_imex.value, this->config.physical_extruder_map, tool);
    }
    return set_temperature(temperature, this->config.gcode_flavor, wait, tool);
}

std::string GCodeWriter::set_bed_temperature(int temperature, bool wait)
{
    if (temperature == m_last_bed_temperature && (! wait || m_last_bed_temperature_reached))
        return std::string();

    m_last_bed_temperature = temperature;
    m_last_bed_temperature_reached = wait;

    std::string code, comment;
    std::ostringstream gcode;

    if (wait) {
        code = "M190";
        comment = "set bed temperature and wait for it to be reached";
    }
    else {
        code = "M140";
        comment = "set bed temperature";
    }

    gcode << code << " S" << temperature << " ; " << comment << "\n";
    return gcode.str();
}

std::string GCodeWriter::set_chamber_temperature(int temperature, bool wait)
{
    std::string code, comment;
    std::ostringstream gcode;

    if (wait)
    {
        if (config.auxiliary_fan)
            gcode << "M106 P2 S255 \n";
        gcode << "M191 S" << std::to_string(temperature) << " ;"
              << "set chamber_temperature and wait for it to be reached\n";
        if (config.auxiliary_fan)
            gcode << "M106 P2 S0 \n";
    }
    else {
        code = "M141";
        comment = "set chamber_temperature";
        gcode << code << " S" << temperature << ";" << comment << "\n";
    }
    return gcode.str();
}

#define EXTRUDER_LIMIT(OPT) \
    (filament() ? ((OPT).size() <= filament()->extruder_id() ? 0 : (OPT)[filament()->extruder_id()]) : \
                  ((OPT).empty() ? 0 : *std::max_element((OPT).cbegin(), (OPT).cend())))

std::string GCodeWriter::set_acceleration_internal(Acceleration type, unsigned int acceleration)
{
    if (type == Acceleration::Print && EXTRUDER_LIMIT(m_max_acceleration) > 0 && acceleration > EXTRUDER_LIMIT(m_max_acceleration))
        acceleration = EXTRUDER_LIMIT(m_max_acceleration);
    if (type == Acceleration::Travel && EXTRUDER_LIMIT(m_max_travel_acceleration) > 0 && acceleration > EXTRUDER_LIMIT(m_max_travel_acceleration))
        acceleration = EXTRUDER_LIMIT(m_max_travel_acceleration);

    bool separate_travel = (type == Acceleration::Travel && supports_separate_travel_acceleration(this->config.gcode_flavor));

    auto& last_value = separate_travel ? m_last_travel_acceleration : m_last_acceleration ;
    if (acceleration == 0 || acceleration == last_value)
        return std::string();

    last_value = acceleration;

    const std::string value = std::to_string(acceleration);
    std::string       gcode;
    if (FLAVOR_IS(gcfRepetier)) {
        gcode += separate_travel ? "M202 X" : "M201 X";
        gcode += value;
        gcode += " Y";
        gcode += value;
    } else if (FLAVOR_IS(gcfRepRapFirmware) || FLAVOR_IS(gcfMarlinFirmware)) {
        gcode += separate_travel ? "M204 T" : "M204 P";
        gcode += value;
    } else if (FLAVOR_IS(gcfKlipper)) {
        gcode.reserve(96);
        gcode += "SET_VELOCITY_LIMIT ACCEL=";
        gcode += value;
        if (this->config.accel_to_decel_enable) {
            gcode += " ACCEL_TO_DECEL=";
            gcode += float_to_string_decimal_point(acceleration * this->config.accel_to_decel_factor / 100);
            if (GCodeWriter::full_gcode_comment)
                gcode += " ; adjust ACCEL_TO_DECEL";
        }
    } else {
        gcode += "M204 S";
        gcode += value;
    }

    if (GCodeWriter::full_gcode_comment) gcode += " ; adjust acceleration";
    gcode += "\n";

    return gcode;
}

std::string GCodeWriter::set_jerk_xy(double jerk)
{
    if (jerk < 0.01 || is_approx(jerk, m_last_jerk))
        return std::string();
    
    m_last_jerk = jerk;

    std::ostringstream gcode;
    if (FLAVOR_IS(gcfKlipper)) {
        if (EXTRUDER_LIMIT(m_max_jerk_x) > 0 && jerk > EXTRUDER_LIMIT(m_max_jerk_x))
            jerk = EXTRUDER_LIMIT(m_max_jerk_x);
        if (EXTRUDER_LIMIT(m_max_jerk_y) > 0 && jerk > EXTRUDER_LIMIT(m_max_jerk_y))
            jerk = EXTRUDER_LIMIT(m_max_jerk_y);
        
        gcode << "SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY=" << jerk;
        
    } else if (FLAVOR_IS(gcfRepetier)) {
        double jerk_xy = jerk;
        
        if (EXTRUDER_LIMIT(m_max_jerk_x) > 0 && jerk_xy > EXTRUDER_LIMIT(m_max_jerk_x))
            jerk_xy = EXTRUDER_LIMIT(m_max_jerk_x);
            
        if (EXTRUDER_LIMIT(m_max_jerk_y) > 0 && jerk_xy > EXTRUDER_LIMIT(m_max_jerk_y))
            jerk_xy = EXTRUDER_LIMIT(m_max_jerk_y);
            
        gcode << "M207 X" << jerk_xy;
    } else {
        double jerk_x = jerk;
        double jerk_y = jerk;
        if (EXTRUDER_LIMIT(m_max_jerk_x) > 0 && jerk > EXTRUDER_LIMIT(m_max_jerk_x))
            jerk_x = EXTRUDER_LIMIT(m_max_jerk_x);
        if (EXTRUDER_LIMIT(m_max_jerk_y) > 0 && jerk > EXTRUDER_LIMIT(m_max_jerk_y))
            jerk_y = EXTRUDER_LIMIT(m_max_jerk_y);
        
        gcode << "M205 X" << jerk_x << " Y" << jerk_y;
    }
    if (m_is_bbl_printers)
        gcode << std::setprecision(2) << " Z" << EXTRUDER_LIMIT(m_max_jerk_z) << " E" << EXTRUDER_LIMIT(m_max_jerk_e);

    if (GCodeWriter::full_gcode_comment) gcode << " ; adjust jerk";
    gcode << "\n";

    return gcode.str();

}

std::string GCodeWriter::set_accel_and_jerk(unsigned int acceleration, double jerk)
{
    if(FLAVOR_IS_NOT(gcfKlipper))
        throw std::runtime_error(_u8L("set_accel_and_jerk() is only supported by Klipper"));

    if (EXTRUDER_LIMIT(m_max_acceleration) > 0 && acceleration > EXTRUDER_LIMIT(m_max_acceleration))
        acceleration = EXTRUDER_LIMIT(m_max_acceleration);
    
    if (EXTRUDER_LIMIT(m_max_jerk_x) > 0 && jerk > EXTRUDER_LIMIT(m_max_jerk_x))
        jerk = EXTRUDER_LIMIT(m_max_jerk_x);
    if (EXTRUDER_LIMIT(m_max_jerk_y) > 0 && jerk > EXTRUDER_LIMIT(m_max_jerk_y))
        jerk = EXTRUDER_LIMIT(m_max_jerk_y);

    const bool set_acceleration = acceleration != 0 && acceleration != m_last_acceleration;
    const bool set_jerk         = jerk > 0.01 && !is_approx(jerk, m_last_jerk);
    if (!set_acceleration && !set_jerk)
        return std::string();

    std::string gcode;
    gcode.reserve(96);
    gcode += "SET_VELOCITY_LIMIT";
    if (set_acceleration) {
        gcode += " ACCEL=";
        gcode += std::to_string(acceleration);
        if (this->config.accel_to_decel_enable) {
            gcode += " ACCEL_TO_DECEL=";
            gcode += float_to_string_decimal_point(acceleration * this->config.accel_to_decel_factor / 100);
        }
        m_last_acceleration = acceleration;
    }
    if (set_jerk) {
        gcode += " SQUARE_CORNER_VELOCITY=";
        gcode += float_to_string_decimal_point(jerk);
        m_last_jerk = jerk;
    }

    if (GCodeWriter::full_gcode_comment)
        gcode += " ; adjust VELOCITY_LIMIT(accel/jerk)";
    gcode += "\n";

    return gcode;

}

std::string GCodeWriter::set_junction_deviation(double junction_deviation){
    std::ostringstream gcode;
    if (FLAVOR_IS(gcfMarlinFirmware) && EXTRUDER_LIMIT(m_max_junction_deviation) > 0 && junction_deviation > 0) {
        gcode << "M205 J";
        if (junction_deviation <= EXTRUDER_LIMIT(m_max_junction_deviation)) {
            gcode << std::fixed << std::setprecision(3) << junction_deviation;
        } else {
            gcode << std::fixed << std::setprecision(3) << EXTRUDER_LIMIT(m_max_junction_deviation);
        }
        if (GCodeWriter::full_gcode_comment) {
            gcode << " ; Junction Deviation";
        }
        gcode << "\n";
    }
    return gcode.str();
}

std::string GCodeWriter::set_pressure_advance(double pa, int tool) const
{
    std::ostringstream gcode;
    if (pa < 0)
        return gcode.str();
    if (m_is_bbl_printers) {
        gcode << "M900 K" << std::setprecision(4) << pa << " L1000 M10 ; Override pressure advance value\n";
    } else if (FLAVOR_IS(gcfKlipper)) {
        gcode << "SET_PRESSURE_ADVANCE ADVANCE=" << std::setprecision(4) << pa;
        if (tool > 0)
            gcode << " EXTRUDER=extruder" << tool;
        else if (tool == 0)
            gcode << " EXTRUDER=extruder";
        gcode << "; Override pressure advance value\n";
    } else if (FLAVOR_IS(gcfRepRapFirmware)) {
        gcode << "M572 D" << (tool >= 0 ? tool : 0)
              << " S" << std::setprecision(4) << pa << "; Override pressure advance value\n";
    } else if (FLAVOR_IS(gcfRepetier)) {
        gcode << "M233 X" << std::setprecision(4) << pa << " Y" << std::setprecision(4) << pa << " ; Override pressure advance value\n";
    } else if (FLAVOR_IS(gcfMarlinFirmware)) {
        gcode << "M900 K" << std::setprecision(4) << pa;
        if (tool >= 0)
            gcode << " T" << tool;
        gcode << "; Override pressure advance value\n";
    } else {
        gcode << "M900 K" << std::setprecision(4) << pa << "; Override pressure advance value\n";
    }
    return gcode.str();
}

std::string GCodeWriter::set_input_shaping(char axis, float damp, float freq, std::string type) const
{
    bool disable = type == "Disable";
    if (disable){
        freq = 0.0f;
        damp = 0.0f;
        axis = 'A';
        type = "Default";
    } else if (freq < 0.0f || damp < 0.f || damp > 1.0f || (axis != 'X' && axis != 'Y' && axis != 'Z' && axis != 'A')) {
        throw std::runtime_error("Invalid input shaping parameters: axis=" + std::string(1, axis) + ", freq=" + std::to_string(freq) + ", damp=" + std::to_string(damp));
    }
    std::ostringstream gcode;
    std::ostringstream params;
    switch (this->config.gcode_flavor) {
    case gcfKlipper: {
        if (!type.empty() && type != "Default") {
            params << " SHAPER_TYPE=" << type;
        }
        if (axis != 'A')
        {
            if (freq > 0.0f) {
                params << " SHAPER_FREQ_" << axis << "=" << std::fixed << std::setprecision(2) << freq;
            }
            if (damp > 0.0f) {
                params << " DAMPING_RATIO_" << axis << "=" << std::fixed << std::setprecision(3) << damp;
            }
        } else {
            if (freq > 0.0f || disable) {
                params << " SHAPER_FREQ_X=" << std::fixed << std::setprecision(2) << freq << " SHAPER_FREQ_Y=" << std::fixed << std::setprecision(2) << freq;
            }
            if (damp > 0.0f || disable) {
                params << " DAMPING_RATIO_X=" << std::fixed << std::setprecision(3) << damp << " DAMPING_RATIO_Y=" << std::fixed << std::setprecision(3) << damp;
            }
        }
        if (!params.str().empty()) {
            gcode << "SET_INPUT_SHAPER" << params.str();
        }
        break;
    }
    case gcfRepRapFirmware: {
        if (!type.empty() && type != "Default" && type != "DAA") {
            params << " P\"" << type << "\"";
        }
        if (freq > 0.0f || disable) {
            params << " F" << std::fixed << std::setprecision(2) << freq;
        }
        if (damp > 0.0f || disable) {
            params << " S" << std::fixed << std::setprecision(3) << damp;
        }
        if (!params.str().empty()) {
            gcode << "M593" << params.str();
        }
        break;
    }
    case gcfMarlinFirmware: {
        if (axis != 'A') {
            params << " " << axis;
        }
        if (freq > 0.0f || disable) {
            params << " F" << std::fixed << std::setprecision(2) << freq;
        }
        if (damp > 0.0f || disable) {
            params << " D" << std::fixed << std::setprecision(3) << damp;
        }
        if (!params.str().empty()) {
            gcode << "M593" << params.str();
        }
        break;
    }
    case gcfMarlinLegacy: {
        throw std::runtime_error(_u8L("Input shaping is not supported by Marlin < 2.1.2.\nCheck your firmware version and update your G-code flavor to ´Marlin 2´."));
    }
    default:
        throw std::runtime_error(_u8L("Input shaping is only supported by Klipper, RepRapFirmware and Marlin 2."));
    }
    if (!gcode.str().empty()) {
        if (GCodeWriter::full_gcode_comment) {
            gcode << " ; Override input shaping";
        }
        gcode << "\n";
    }
    return gcode.str();
}


std::string GCodeWriter::reset_e(bool force)
{
    if (FLAVOR_IS(gcfMach3)
        || FLAVOR_IS(gcfMakerWare)
        || FLAVOR_IS(gcfSailfish))
        return "";

    if (m_curr_extruder_id!=-1 && m_curr_filament_extruder[m_curr_extruder_id] != nullptr) {
        if (is_zero(m_curr_filament_extruder[m_curr_extruder_id]->E()) && ! force)
            return "";
        m_curr_filament_extruder[m_curr_extruder_id]->reset_E();
    }

    if (! this->config.use_relative_e_distances) {
        std::ostringstream gcode;
        gcode << "G92 E0";
        if (GCodeWriter::full_gcode_comment) gcode << " ; reset extrusion distance";
        gcode << "\n";
        return gcode.str();
    } else {
        return "";
    }
}

std::string GCodeWriter::enable_power_loss_recovery(PowerLossRecoveryMode mode)
{
    std::ostringstream gcode;

    if (mode == PowerLossRecoveryMode::PrinterConfiguration)
        return std::string();

    const bool enable = mode == PowerLossRecoveryMode::Enable;

    if (m_is_bbl_printers) {
        gcode << "M1003 S" << (enable ? "1" : "0");
    }
    else if (FLAVOR_IS(gcfMarlinFirmware)) {
        gcode << "M413 S" << (enable ? "1" : "0");
    } else {
        return std::string();
    }
    if (GCodeWriter::full_gcode_comment) gcode << " ; set Power-loss Recovery";
    gcode << "\n";
    return gcode.str();
}

std::string GCodeWriter::update_progress(unsigned int num, unsigned int tot, bool allow_100) const
{
    if (FLAVOR_IS_NOT(gcfMakerWare) && FLAVOR_IS_NOT(gcfSailfish))
        return "";

    if (config.disable_m73) {
        return "";
    }

    unsigned int percent = (unsigned int)floor(100.0 * num / tot + 0.5);
    if (!allow_100) percent = std::min(percent, (unsigned int)99);

    std::ostringstream gcode;
    gcode << "M73 P" << percent;
    if (GCodeWriter::full_gcode_comment) gcode << " ; update progress";
    gcode << "\n";
    return gcode.str();
}

std::string GCodeWriter::toolchange_prefix() const
{
    if (config.manual_filament_change)
        return ";" + GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Manual_Tool_Change) + "T";
    return FLAVOR_IS(gcfMakerWare) ? "M135 T" :
           FLAVOR_IS(gcfSailfish)  ? "M108 T" : "T";
}

bool GCodeWriter::select_filament(unsigned int filament_id)
{
    auto filament_extruder_iter = Slic3r::lower_bound_by_predicate(m_filament_extruders.begin(), m_filament_extruders.end(), [filament_id](const Extruder &e) { return e.id() < filament_id; });
    if (filament_extruder_iter == m_filament_extruders.end() || filament_extruder_iter->id() != filament_id)
        return false;
    m_curr_extruder_id = filament_extruder_iter->extruder_id();
    m_curr_filament_extruder[m_curr_extruder_id] = &*filament_extruder_iter;
    m_cached_extruder_idx = get_extruder_index(this->config, filament_id);
    return true;
}

std::string GCodeWriter::toolchange(unsigned int filament_id, int nozzle_id)
{
    [[maybe_unused]] const bool known = this->select_filament(filament_id);
    assert(known);

    std::ostringstream gcode;
    if (this->multiple_extruders || (this->config.filament_diameter.values.size() > 1 && !is_bbl_printers())) {
        if (m_is_bbl_printers && !config.manual_filament_change)
            gcode << "M1020 S" << filament_id << " H" << nozzle_id;
        else
            gcode << this->toolchange_prefix() << filament_id;
        if (GCodeWriter::full_gcode_comment)
            gcode << " ; change extruder";
        gcode << "\n";
        gcode << this->reset_e(true);
    }
    return gcode.str();
}

double GCodeWriter::get_extruder_retracted_length(const int filament_id)
{
    double res = 0.0;
    auto filament_extruder_iter = Slic3r::lower_bound_by_predicate(m_filament_extruders.begin(), m_filament_extruders.end(),
        [filament_id](const Extruder &e) { return (int) e.id() < filament_id; });
    if (filament_extruder_iter == m_filament_extruders.end() || (int) filament_extruder_iter->id() != filament_id)
        return res;

    if (filament_extruder_iter->is_share_extruder())
        res = filament_extruder_iter->get_share_retracted_length();
    else
        res = filament_extruder_iter->get_single_retracted_length();

    return res;
}

std::string GCodeWriter::set_speed(double F, const std::string &comment, const std::string &cooling_marker)
{
    std::string gcode;
    this->set_speed(gcode, F, comment, cooling_marker);
    return gcode;
}

void GCodeWriter::set_speed(std::string &out, double F, const std::string &comment, const std::string &cooling_marker)
{
    assert(F > 0.);
    assert(F < 100000.);
    
    m_current_speed = F;
    GCodeG1Formatter w;
    w.emit_f(F);
    w.emit_comment(GCodeWriter::full_gcode_comment, comment);
    w.emit_string(cooling_marker);
    w.append_to(out);
}

std::string GCodeWriter::travel_to_xy(const Vec2d &point, const std::string &comment)
{
    m_pos(0) = point(0);
    m_pos(1) = point(1);

    this->set_current_position_clear(true);
    Vec2d point_on_plate = { point(0) - m_x_offset, point(1) - m_y_offset };

    GCodeG1Formatter w;
    if (has_axis_remap()) {
        Vec3d machine = apply_axis_remap(Vec3d(point_on_plate.x(), point_on_plate.y(), m_pos.z()));
        w.emit_xyz(machine);
    } else {
        w.emit_xy(point_on_plate);
    }
    auto speed = this->point_on_first_layer(Vec3d(point_on_plate.x(), point_on_plate.y(), m_pos.z()))
        ? this->config.get_abs_value_at("initial_layer_travel_speed", m_cached_extruder_idx) : this->config.travel_speed.get_at(m_cached_extruder_idx);
    if (m_z_travel_cap > 0.)
        speed = capped_xy_travel_speed(speed, m_max_joint_speed);
    w.emit_f(speed * 60.0);
    w.emit_comment(GCodeWriter::full_gcode_comment, comment);
    return w.string();
}

std::string GCodeWriter::lazy_lift(LiftType lift_type, bool spiral_vase)
{
    if (m_force_normal_lift)
        lift_type = LiftType::NormalLift;
    double target_lift = 0;
    {
        const int config_index = filament()->config_index();
        double above = this->config.retract_lift_above.get_at(config_index);
        double below = this->config.retract_lift_below.get_at(config_index);
        if (m_pos.z() >= above && (m_pos.z() <= below || below == 0.))
            target_lift = this->config.z_hop.get_at(config_index);
    }
    if (m_lifted == 0 && m_to_lift == 0 && target_lift > 0) {
        if (spiral_vase) {
            if (this->must_skip_lift_now())
                return "";
            m_lifted = target_lift;
            return this->_travel_to_z(m_pos(2) + target_lift, "lift Z");
        }
        else {
            m_to_lift = target_lift;
            m_to_lift_type = lift_type;
        }
    }
    return "";
}

std::string GCodeWriter::eager_lift(const LiftType type) {
    const LiftType effective_type = m_force_normal_lift ? LiftType::NormalLift : type;
    std::string lift_move;
    double target_lift = 0;
    {
        const int config_index = filament()->config_index();
        double above = this->config.retract_lift_above.get_at(config_index);
        double below = this->config.retract_lift_below.get_at(config_index);
        if (m_pos.z() >= above && (m_pos.z() <= below || below == 0.))
            target_lift = this->config.z_hop.get_at(config_index);
    }

    if (effective_type == LiftType::SpiralLift && this->is_current_position_clear()) {
        double radius = target_lift / (2 * PI * atan(filament()->travel_slope()));
        Vec2d ij_offset = { radius, 0 };
        const Vec2d spiral_center = { m_pos.x() - m_x_offset + ij_offset.x(), m_pos.y() - m_y_offset + ij_offset.y() };
        if (target_lift > 0 && this->spiral_lift_fits_printable_area(spiral_center, radius)) {
            lift_move = this->_spiral_travel_to_z(m_pos(2) + target_lift, ij_offset, "spiral lift Z");
        } else if (target_lift > 0) {
            lift_move = _travel_to_z(m_pos(2) + target_lift, "normal lift Z");
        }
    }
    else if (target_lift > 0) {
        if (this->must_skip_lift_now())
            target_lift = 0.;
        else
            lift_move = _travel_to_z(m_pos(2) + target_lift, "normal lift Z");
    }
    m_lifted = target_lift;
    m_to_lift = 0;
    return lift_move;
}

std::string GCodeWriter::travel_to_xyz(const Vec3d &point, const std::string &comment, bool force_z, double max_speed_z, double max_speed)
{
    double event_speed_z = m_limit_next_travel_z ? this->max_speed_z() : 0.;
    if (m_limit_next_travel_z) {
        const double configured = this->config.travel_speed_z.get_at(m_cached_extruder_idx);
        if (configured > 0.)
            event_speed_z = event_speed_z > 0. ? std::min(event_speed_z, configured) : configured;
        if (event_speed_z > 0.)
            max_speed_z = max_speed_z > 0. ? std::min(max_speed_z, event_speed_z) : event_speed_z;
    }
    const auto event_travel_speed = [event_speed_z](double speed) {
        return event_speed_z > 0. ? std::min(speed, event_speed_z) : speed;
    };

    Vec3d dest_point = point;
    auto travel_speed =
        this->point_on_first_layer(Vec3d(point.x() - m_x_offset, point.y() - m_y_offset, point.z())) ? this->config.get_abs_value_at("initial_layer_travel_speed", m_cached_extruder_idx) : this->config.travel_speed.get_at(m_cached_extruder_idx);
    double final_travel_speed = this->uses_pointwise_travel_speed()
        ? travel_speed
        : this->config.travel_speed.get_at(m_cached_extruder_idx);
    if (m_z_travel_cap > 0.) {
        travel_speed = capped_xy_travel_speed(travel_speed, m_max_joint_speed);
        final_travel_speed = capped_xy_travel_speed(final_travel_speed, m_max_joint_speed);
    }
    if (const Vec3d delta = point - m_pos; max_speed_z > 0. && std::abs(delta.z()) > EPSILON)
        final_travel_speed = std::min(final_travel_speed, max_speed_z * delta.norm() / std::abs(delta.z()));
    if (max_speed > 0.)
        final_travel_speed = std::min(final_travel_speed, max_speed);
    if (const Vec3d delta = point - m_pos; m_z_travel_cap > 0. && std::abs(delta.z()) > EPSILON)
        final_travel_speed = std::min(final_travel_speed, m_z_travel_cap * delta.norm() / std::abs(delta.z()));
    final_travel_speed = event_travel_speed(final_travel_speed);
    if (std::abs(m_to_lift) > EPSILON) {
        assert(std::abs(m_lifted) < EPSILON);
        if ((!this->is_current_position_clear() || m_pos != dest_point) &&
            m_to_lift + m_pos(2) > point(2)) {
            m_lifted = m_to_lift + m_pos(2) - point(2);
            dest_point(2) = m_to_lift + m_pos(2);
        }
        m_to_lift = 0.;

        std::string slop_move;
        Vec3d source = { m_pos(0) - m_x_offset, m_pos(1) - m_y_offset, m_pos(2) };
        Vec3d target = { dest_point(0) - m_x_offset, dest_point(1) - m_y_offset, dest_point(2) };
        Vec3d delta = target - source;
        Vec2d delta_no_z = { delta(0), delta(1) };
        const double z_cap = (max_speed_z > 0. && m_z_travel_cap > 0.) ? std::min(max_speed_z, m_z_travel_cap) : std::max(max_speed_z, m_z_travel_cap);
        auto lift_travel_speed = [&](const Vec3d &move_delta) {
            double speed = event_travel_speed(travel_speed);
            if (z_cap > 0. && std::abs(move_delta.z()) > EPSILON)
                speed = std::min(speed, 0.99 * z_cap * move_delta.norm() / std::abs(move_delta.z()));
            return speed;
        };
        if (delta(2) > 0 && delta_no_z.norm() != 0.0f)    {
            if (m_to_lift_type == LiftType::SpiralLift && this->is_current_position_clear()) {
                double radius = delta(2) / (2 * PI * atan(this->filament()->travel_slope()));
                Vec2d ij_offset = radius * delta_no_z.normalized();
                ij_offset = { -ij_offset(1), ij_offset(0) };
                const Vec2d spiral_center = { source.x() + ij_offset.x(), source.y() + ij_offset.y() };
                if (this->spiral_lift_fits_printable_area(spiral_center, radius))
                    slop_move = this->_spiral_travel_to_z(target(2), ij_offset, "spiral lift Z");
                else
                    slop_move = _travel_to_z(target.z(), "normal lift Z");
            }
            else if (m_to_lift_type == LiftType::SlopeLift &&
                this->is_current_position_clear() &&
                atan2(delta(2), delta_no_z.norm()) < this->filament()->travel_slope()) {
                Vec2d temp = delta_no_z.normalized() * delta(2) / tan(this->filament()->travel_slope());
                Vec3d slope_top_point = Vec3d(temp(0), temp(1), delta(2)) + source;
                GCodeG1Formatter w0;
                w0.emit_xyz(has_axis_remap() ? apply_axis_remap(slope_top_point) : slope_top_point);
                w0.emit_f(lift_travel_speed(slope_top_point - source) * 60.0);
                w0.emit_comment(GCodeWriter::full_gcode_comment, comment);
                slop_move = w0.string();
            }
            else if (m_to_lift_type == LiftType::NormalLift && ! this->must_skip_lift_now()) {
                slop_move = _travel_to_z(target.z(), "normal lift Z");
            }
        }

        std::string xy_z_move;
        {
            const double xy_z_speed = slop_move.empty() ? lift_travel_speed(delta) : event_travel_speed(travel_speed);
            GCodeG1Formatter w0;
            if (has_axis_remap()) {
                w0.emit_xyz(apply_axis_remap(target));
                w0.emit_f(xy_z_speed * 60.0);
                w0.emit_comment(GCodeWriter::full_gcode_comment, comment);
                xy_z_move = w0.string();
            }
            else if (this->is_current_position_clear()) {
                w0.emit_xyz(target);
                w0.emit_f(xy_z_speed * 60.0);
                w0.emit_comment(GCodeWriter::full_gcode_comment, comment);
                xy_z_move = w0.string();
            }
            else {
                w0.emit_xy(Vec2d(target.x(), target.y()));
                w0.emit_f(travel_speed * 60.0);
                w0.emit_comment(GCodeWriter::full_gcode_comment, comment);
                xy_z_move = w0.string() + _travel_to_z(target.z(), comment);
            }
        }
        m_pos = dest_point;
        this->set_current_position_clear(true);
        return slop_move + xy_z_move;
    }
    else if (!force_z && !this->will_move_z(point(2))) {
        double nominal_z = m_pos(2) - m_lifted;
        m_lifted -= (point(2) - nominal_z);
        if (std::abs(m_lifted) < EPSILON)
            m_lifted = 0.;
        this->set_current_position_clear(true);
        return this->travel_to_xy(to_2d(point));
    }
    else {
        m_lifted = 0;
    }

    Vec3d point_on_plate = { dest_point(0) - m_x_offset, dest_point(1) - m_y_offset, dest_point(2) };
    std::string out_string;
    GCodeG1Formatter w;
    if (has_axis_remap()) {
        w.emit_xyz(apply_axis_remap(point_on_plate));
        w.emit_f(final_travel_speed * 60.0);
        w.emit_comment(GCodeWriter::full_gcode_comment, comment);
        out_string = w.string();
    } else if (!this->is_current_position_clear())
    {
        w.emit_xy(Vec2d(point_on_plate.x(), point_on_plate.y()));
        w.emit_f(final_travel_speed * 60.0);
        w.emit_comment(GCodeWriter::full_gcode_comment, comment);
        out_string = w.string() + _travel_to_z(point_on_plate.z(), comment);
    } else {
        GCodeG1Formatter w;
        w.emit_xyz(point_on_plate);
        w.emit_f(final_travel_speed * 60.0);
        w.emit_comment(GCodeWriter::full_gcode_comment, comment);
        out_string = w.string();
    }

    m_pos = dest_point;
    this->set_current_position_clear(true);
    return out_string;
}

std::string GCodeWriter::travel_to_z(double z, const std::string &comment, bool force, double max_speed)
{
    if (!force && !this->will_move_z(z)) {
        double nominal_z = m_pos(2) - m_lifted;
        m_lifted -= (z - nominal_z);
        if (std::abs(m_lifted) < EPSILON)
            m_lifted = 0.;
        return "";
    }

    m_lifted = 0;
    return this->_travel_to_z(z, comment, max_speed);
}

std::string GCodeWriter::_travel_to_z(double z, const std::string &comment, double max_speed)
{
    const double drop = m_pos(2) - z;
    m_pos(2) = z;

    double speed = this->config.travel_speed_z.get_at(m_cached_extruder_idx);
    if (speed == 0.) {
        speed = this->point_on_first_layer(Vec3d(m_pos.x() - m_x_offset, m_pos.y() - m_y_offset, z))
                    ? this->config.get_abs_value_at("initial_layer_travel_speed", m_cached_extruder_idx)
                    : this->config.travel_speed.get_at(m_cached_extruder_idx);
    }
    if (max_speed > 0.)
        speed = std::min(speed, max_speed);
    if (m_z_travel_cap > 0.)
        speed = std::min(speed, m_z_travel_cap);
    if (m_limit_next_travel_z && this->max_speed_z() > 0.)
        speed = std::min(speed, this->max_speed_z());
    if (this->tool_kinematics().rotary_count() > 0 && m_max_joint_speed[2] > 0.)
        speed = std::min(speed, m_max_joint_speed[2]);

    GCodeG1Formatter w;
    if (has_axis_remap()) {
        Vec3d machine = apply_axis_remap(Vec3d(m_pos.x() - m_x_offset, m_pos.y() - m_y_offset, z));
        w.emit_xyz(machine);
    } else {
        w.emit_z(z);
        if (m_prime_on_landing && drop > 0.05)
            if (const double dE = filament()->unretract(); dE > EPSILON) {
                speed = std::min(speed, filament()->deretract_speed() * drop / dE);
                w.emit_e(filament()->E());
            }
    }
    w.emit_f(speed * 60.0);
    w.emit_comment(GCodeWriter::full_gcode_comment, comment);
    return w.string();
}

std::string GCodeWriter::_spiral_travel_to_z(double z, const Vec2d &ij_offset, const std::string &comment)
{
    if (has_axis_remap())
        return _travel_to_z(z, comment);

    std::string output;
    double speed = this->config.travel_speed_z.get_at(m_cached_extruder_idx);

    if (speed == 0.) {
        speed = m_is_first_layer ? this->config.get_abs_value_at("initial_layer_travel_speed", m_cached_extruder_idx)
                                 : this->config.travel_speed.get_at(m_cached_extruder_idx);
    }
    if (m_limit_next_travel_z && this->max_speed_z() > 0.)
        speed = std::min(speed, this->max_speed_z());
    if (const double dz = std::abs(z - m_pos(2)); m_z_travel_cap > 0. && dz > EPSILON) {
        const double path_len = std::hypot(2. * M_PI * ij_offset.norm(), dz);
        speed = std::min(speed, 0.99 * m_z_travel_cap * path_len / dz);
    }

    if (!this->config.enable_arc_fitting) {
        const double z_start = m_pos(2);

        const double px = m_pos(0) - m_x_offset;
        const double py = m_pos(1) - m_y_offset;
        const double cx = px + ij_offset(0);
        const double cy = py + ij_offset(1);
        const double radius = ij_offset.norm();
        constexpr size_t min_segments = 8;
        constexpr size_t max_segments = 128;
        const int segments = int(m_resolution > 0. ?
            std::clamp(Geometry::ArcWelder::arc_discretization_steps(radius, 2. * M_PI, m_resolution), min_segments, max_segments) :
            max_segments);

        const double a0 = std::atan2(py - cy, px - cx);

        auto emit_point = [&output](const Vec3d &point) {
            GCodeG1Formatter w;
            w.emit_xyz(point);
            output += w.string();
        };

        output.reserve(size_t(segments) * 40);

        GCodeG1Formatter w;
        w.emit_f(speed * 60.0);
        w.emit_comment(GCodeWriter::full_gcode_comment, comment);
        output += w.string();

        for (int i = 1; i < segments; ++i) {
            const double t = double(i) / segments;
            const double a = a0 + 2. * M_PI * t;
            emit_point(Vec3d(cx + radius * std::cos(a),
                             cy + radius * std::sin(a),
                             z_start + (z - z_start) * t));
        }

        emit_point(Vec3d(px, py, z));
    } else {
        output = std::string("G17") + (full_gcode_comment ? " ; XY plane for arc\n" : "\n");

        GCodeG2G3Formatter w(true);
        w.emit_z(z);
        w.emit_ij(ij_offset);
        w.emit_string(" P1 ");
        w.emit_f(speed * 60.0);
        w.emit_comment(GCodeWriter::full_gcode_comment, comment);

        output += w.string();
    }

    m_pos(2) = z;
    return output;
}

bool GCodeWriter::will_move_z(double z) const
{
    if (m_lifted > 0) {
        double nominal_z = m_pos(2) - m_lifted;
        if (z >= nominal_z && z <= m_pos(2))
            return false;
    }
    else if (std::abs(m_pos(2) - z) < EPSILON) {
        return false;
    }
    return true;
}

std::string GCodeWriter::extrude_to_xy(const Vec2d &point, double dE, const std::string &comment, bool force_no_extrusion)
{
    std::string gcode;
    this->extrude_to_xy(gcode, point, dE, comment, force_no_extrusion);
    return gcode;
}

void GCodeWriter::extrude_to_xy(std::string &out, const Vec2d &point, double dE, const std::string &comment, bool force_no_extrusion)
{
    GCodeG1Formatter w;
    format_extrude_to_xy(w, point, dE, force_no_extrusion);
    w.emit_comment(GCodeWriter::full_gcode_comment, comment);
    w.append_to(out);
}

char *GCodeWriter::extrude_to_xy(char *out, const Vec2d &point, double dE, bool force_no_extrusion)
{
    GCodeG1Formatter w(out);
    format_extrude_to_xy(w, point, dE, force_no_extrusion);
    return w.finish();
}

#ifdef PANCAKE_X86_ASM
extern "C" char *pancake_emit_xye(char *, double, double, double);
static const bool use_xye = avx512_enabled("PANCAKE_DISABLE_XYE_ASM") &&
                            __builtin_cpu_supports("avx512ifma") && __builtin_cpu_supports("avx512vbmi2");
#endif

void GCodeG1Formatter::emit_xye(const Vec2d &point, double e)
{
#ifdef PANCAKE_X86_ASM
    if (use_xye) {
        if (char *end = pancake_emit_xye(ptr_err.ptr, point.x(), point.y(), e)) {
            ptr_err.ptr = end;
            return;
        }
    }
#endif
    emit_xy(point);
    emit_e(e);
}

void GCodeWriter::format_extrude_to_xy(GCodeG1Formatter &w, const Vec2d &point, double dE, bool force_no_extrusion)
{
    m_pos(0) = point(0);
    m_pos(1) = point(1);
    if(std::abs(dE) <= std::numeric_limits<double>::epsilon())
        force_no_extrusion = true;

    if (!force_no_extrusion)
        filament()->extrude(dE);

    Vec2d point_on_plate = { point(0) - m_x_offset, point(1) - m_y_offset };

    if (has_axis_remap()) {
        Vec3d machine = apply_axis_remap(Vec3d(point_on_plate.x(), point_on_plate.y(), m_pos.z()));
        w.emit_xyz(machine);
        if (!force_no_extrusion)
            w.emit_e(filament()->E());
    } else if (force_no_extrusion) {
        w.emit_xy(point_on_plate);
    } else {
        w.emit_xye(point_on_plate, filament()->E());
    }
}

void GCodeWriter::extrude_arc_as_polyline(std::string &out, const Vec2d &point, const Vec2d &center_offset,
                                          double dE, const bool is_ccw,
                                          const std::string &comment, bool force_no_extrusion)
{
    const Vec2d start  = Vec2d(m_pos.x(), m_pos.y());
    const Vec2d centre = start + center_offset;
    const double r     = (start - centre).norm();
    if (r < EPSILON) {
        this->extrude_to_xy(out, point, dE, comment, force_no_extrusion);
        return;
    }

    double a0 = std::atan2(start.y() - centre.y(), start.x() - centre.x());
    double a1 = std::atan2(point.y() - centre.y(), point.x() - centre.x());
    double sweep = a1 - a0;
    if (is_ccw) { while (sweep <= 0.) sweep += 2. * PI; }
    else        { while (sweep >= 0.) sweep -= 2. * PI; }

    const double tol  = 0.005;
    const double dmax = (tol >= r) ? PI : 2. * std::acos(1. - tol / r);
    const int    n    = std::max(2, int(std::ceil(std::abs(sweep) / std::max(dmax, EPSILON))));

    for (int i = 1; i <= n; ++ i) {
        const double a = a0 + sweep * (double(i) / double(n));
        const Vec2d  p = (i == n) ? point
                                  : Vec2d(centre.x() + r * std::cos(a), centre.y() + r * std::sin(a));
        this->extrude_to_xy(out, p, dE / double(n), i == n ? comment : std::string(), force_no_extrusion);
    }
}

std::string GCodeWriter::extrude_arc_to_xy(const Vec2d& point, const Vec2d& center_offset, double dE, const bool is_ccw, const std::string& comment, bool force_no_extrusion)
{
    std::string gcode;
    this->extrude_arc_to_xy(gcode, point, center_offset, dE, is_ccw, comment, force_no_extrusion);
    return gcode;
}

void GCodeWriter::extrude_arc_to_xy(std::string &out, const Vec2d& point, const Vec2d& center_offset, double dE, const bool is_ccw, const std::string& comment, bool force_no_extrusion)
{
    if (! m_kinematics->supports_arc_moves()) {
        this->extrude_arc_as_polyline(out, point, center_offset, dE, is_ccw, comment, force_no_extrusion);
        return;
    }

    m_pos(0) = point(0);
    m_pos(1) = point(1);
    if (!force_no_extrusion)
        filament()->extrude(dE);

    Vec2d point_on_plate = { point(0) - m_x_offset, point(1) - m_y_offset };

    GCodeG2G3Formatter w(is_ccw);
    w.emit_xy(point_on_plate);
    w.emit_ij(center_offset);
    if (!force_no_extrusion)
        w.emit_e(filament()->E());
    w.emit_comment(GCodeWriter::full_gcode_comment, comment);
    w.append_to(out);
}

std::string GCodeWriter::extrude_to_xyz(const Vec3d &point, double dE, const std::string &comment, bool force_no_extrusion, bool keep_tiny_e)
{
    std::string gcode;
    this->extrude_to_xyz(gcode, point, dE, comment, force_no_extrusion, keep_tiny_e);
    return gcode;
}

void GCodeWriter::extrude_to_xyz(std::string &out, const Vec3d &point, double dE, const std::string &comment, bool force_no_extrusion,
                                 bool keep_tiny_e)
{
    bool z_changed = (GCodeG1Formatter::quantize_xyzf(point(2)) != GCodeG1Formatter::quantize_xyzf(m_pos(2)));

    m_pos = point;
    m_lifted = 0;
    if (!force_no_extrusion)
        filament()->extrude(dE);

    Vec3d point_on_plate = { point(0) - m_x_offset, point(1) - m_y_offset, point(2) };

    GCodeG1Formatter w;
    if (has_axis_remap()) {
        point_on_plate = apply_axis_remap(point_on_plate);
        w.emit_xyz(point_on_plate);
    } else if (z_changed) {
        w.emit_xyz(point_on_plate);
    } else {
        w.emit_xy(Vec2d(point_on_plate.x(), point_on_plate.y()));
    }
    if (!force_no_extrusion) {
        const double e = filament()->E();
        if (keep_tiny_e && dE > 0. && e > 0. && GCodeFormatter::quantize_e(e) == 0.)
            w.emit_axis('E', e, 7);
        else
            w.emit_e(e);
    }
    w.emit_comment(GCodeWriter::full_gcode_comment, comment);
    w.append_to(out);
}

void GCodeWriter::extrude_helix_to_xyz(std::string &out, const Vec3d &point, const Vec2d &center, double dE, bool is_ccw,
                                       const std::string &comment)
{
    assert(m_kinematics->supports_arc_moves() && ! has_axis_remap());
    const auto  printed = [](const Vec2d &p) { return Vec2d(GCodeFormatter::quantize_xyzf(p.x()), GCodeFormatter::quantize_xyzf(p.y())); };
    const Vec2d offset(m_x_offset, m_y_offset);
    const Vec2d a = printed(m_pos.head<2>() - offset), b = printed(point.head<2>() - offset);
    const Vec2d mid = 0.5 * (a + b), normal = Vec2d(a.y() - b.y(), b.x() - a.x()).normalized();
    const Vec2d c   = mid + normal * normal.dot(center - offset - mid);
    const bool  z_changed = GCodeFormatter::quantize_xyzf(point.z()) != GCodeFormatter::quantize_xyzf(m_pos.z());
    m_pos    = point;
    m_lifted = 0;
    GCodeG2G3Formatter w(is_ccw);
    w.emit_xy(b);
    if (z_changed)
        w.emit_z(point.z());
    w.emit_ij(c - a);
    if (dE != 0.) {
        filament()->extrude(dE);
        w.emit_e(filament()->E());
    }
    w.emit_comment(GCodeWriter::full_gcode_comment, comment);
    w.append_to(out);
}

const ToolKinematics &GCodeWriter::tool_kinematics() const
{
    static const ThreeAxisKinematics planar;
    if (m_tool_kinematics)
        return *m_tool_kinematics;
    return planar;
}

void GCodeWriter::set_tool_kinematics(std::unique_ptr<ToolKinematics> kinematics)
{
    assert(kinematics);
    m_tool_kinematics = std::move(kinematics);
    m_joints_valid    = false;
    m_rotary_written  = false;
}

JointPose GCodeWriter::get_joints() const
{
    const ToolPose pose { m_pos - Vec3d(m_x_offset, m_y_offset, 0.), m_tool_axis };
    if (m_joints_valid && (this->tool_kinematics().forward(m_joints).tip - pose.tip).norm() < EPSILON)
        return m_joints;
    if (m_joints_valid && this->tool_kinematics().rotary_count() > 0) {
        JointPose joints = m_joints;
        joints.xyz       = this->apply_axis_remap(pose.tip);
        return joints;
    }
    JointPose joints;
    if (! this->tool_kinematics().inverse(pose, m_joints_valid ? &m_joints : nullptr, joints))
        this->tool_kinematics().inverse({ pose.tip, Vec3d::UnitZ() }, nullptr, joints);
    return joints;
}

void GCodeWriter::set_joint_position(const JointPose &joints)
{
    const ToolPose pose = this->tool_kinematics().forward(joints);
    m_joints = joints;
    m_joints_valid = true;
    m_rotary_written = false;
    m_pos = pose.tip + Vec3d(m_x_offset, m_y_offset, 0.);
    m_tool_axis = pose.axis;
    m_lifted = m_to_lift = 0.;
    this->set_current_position_clear(true);
}

std::string GCodeWriter::end_inverse_time()
{
    std::string out;
    if (m_inverse_time) {
        m_inverse_time = false;
        out += "G94\n";
    }
    if (m_joint_feed_written) {
        m_joint_feed_written = false;
        GCodeG1Formatter w;
        w.emit_f(m_current_speed);
        w.append_to(out);
    }
    return out;
}

void GCodeWriter::extrude_to_pose(std::string &out, const ToolPose &pose, double dE, const std::string &comment)
{
    this->pose_move(out, pose, dE, comment, false);
}

std::string GCodeWriter::travel_to_pose(const ToolPose &pose, const std::string &comment, double speed)
{
    std::string out;
    this->pose_move(out, pose, 0., comment, true, speed);
    return out;
}

void GCodeWriter::pose_move(std::string &out, const ToolPose &pose, double dE, const std::string &comment, bool travel, double speed)
{
    const ToolKinematics &kin = this->tool_kinematics();
    if (kin.rotary_count() == 0) {
        assert(pose.axis.z() > 1. - 1e-6);
        double feed = travel ? (speed > 0. ? speed : this->config.travel_speed.get_at(m_cached_extruder_idx)) : m_current_speed / 60.;
        if (travel || dE == 0.) {
            if (m_is_bbl_printers)
                for (int i = 0; i < 2; ++i)
                    if (m_max_joint_speed[i] > 0.)
                        feed = std::min(feed, m_max_joint_speed[i]);
            Vec3d delta;
            for (int i = 0; i < 3; ++i)
                delta[i] = GCodeG1Formatter::quantize_xyzf(pose.tip[i]) - GCodeG1Formatter::quantize_xyzf(m_pos[i]);
            const double length = delta.norm();
            for (int i = 0; i < 3; ++i)
                if (m_max_joint_speed[i] > 0. && std::abs(delta[i]) > EPSILON)
                    feed = std::min(feed, m_max_joint_speed[i] * length / std::abs(delta[i]));
        }
        if (travel) {
            GCodeG1Formatter w;
            w.emit_xyz(apply_axis_remap(Vec3d(pose.tip.x() - m_x_offset, pose.tip.y() - m_y_offset, pose.tip.z())));
            w.emit_f(feed * 60.);
            w.emit_comment(GCodeWriter::full_gcode_comment, comment);
            w.append_to(out);
            m_pos    = pose.tip;
            m_lifted = 0.;
            this->set_current_position_clear(true);
        } else {
            if (dE == 0. && feed * 60. < m_current_speed)
                this->set_speed(out, feed * 60.);
            this->extrude_to_xyz(out, pose.tip, dE, comment);
        }
        return;
    }

    const Vec3d    offset(m_x_offset, m_y_offset, 0.);
    m_joints       = this->get_joints();
    m_joints_valid = true;
    ToolPose       from { m_pos - offset, m_tool_axis };
    if (const ToolPose held = kin.forward(m_joints); (held.tip - from.tip).norm() >= EPSILON)
        from = held;
    const ToolPose to { pose.tip - offset, pose.axis.normalized() };
    std::vector<JointPose> joints;
    kin.linearize(m_joints, from, to, max_tip_deviation, joints);

    const double tip_speed = travel ? (speed > 0. ? speed : this->config.travel_speed.get_at(m_cached_extruder_idx)) : m_current_speed / 60.;
    const double total     = (to.tip - from.tip).norm();
    Vec3d        prev_tip  = from.tip;
    for (const JointPose &j : joints) {
        const Vec3d  tip = &j == &joints.back() ? to.tip : kin.forward(j).tip;
        const double len = (tip - prev_tip).norm();
        const double part = total > 0. ? dE * len / total : dE / double(joints.size());
        this->write_joint_move(out, j, len, tip_speed, travel ? 0. : part, comment);
        prev_tip = tip;
    }
    m_pos       = pose.tip;
    m_tool_axis = to.axis;
    m_lifted    = 0.;
    this->set_current_position_clear(true);
}

void GCodeWriter::move_to_joints(std::string &out, const JointPose &joints, const std::string &comment)
{
    const ToolKinematics &kin = this->tool_kinematics();
    assert(kin.rotary_count() > 0);
    m_joints       = this->get_joints();
    m_joints_valid = true;
    const ToolPose from = kin.forward(m_joints);
    const ToolPose to   = kin.forward(joints);
    this->write_joint_move(out, joints, (to.tip - from.tip).norm(), this->config.travel_speed.get_at(m_cached_extruder_idx), 0., comment);
    m_pos       = to.tip + Vec3d(m_x_offset, m_y_offset, 0.);
    m_tool_axis = to.axis;
    m_lifted    = 0.;
    this->set_current_position_clear(true);
}

std::vector<std::array<double, 7>> *GCodeWriter::planned_moves = nullptr;

void GCodeWriter::write_joint_move(std::string &out, const JointPose &joints, double tip_length, double tip_speed,
                                   double dE, const std::string &comment)
{
    const ToolKinematics            &kin  = this->tool_kinematics();
    const std::array<RotaryAxis, 2> &axes = kin.rotary_axes();
    JointPose printed_from = m_joints, printed_to = joints;
    for (int axis = 0; axis < 3; ++axis) {
        printed_from.xyz[axis] = GCodeG1Formatter::quantize_xyzf(m_joints.xyz[axis]);
        printed_to.xyz[axis] = GCodeG1Formatter::quantize_xyzf(joints.xyz[axis]);
    }
    for (int axis = 0; axis < 2; ++axis) {
        printed_from.rot[axis] = GCodeFormatter::quantize(m_joints.rot[axis], 4);
        printed_to.rot[axis] = GCodeFormatter::quantize(joints.rot[axis], 4);
    }
    if (tip_length > EPSILON) {
        tip_length = 0.;
        Vec3d previous = kin.forward(printed_from).tip;
        for (int sample = 1; sample <= 16; ++sample) {
            const Vec3d tip = kin.forward(lerp(printed_from, printed_to, sample / 16.)).tip;
            tip_length += (tip - previous).norm();
            previous = tip;
        }
    }
    double       t      = tip_speed > 0. ? tip_length / tip_speed : 0.;
    const Vec3d  dq     = printed_to.xyz - printed_from.xyz;
    for (int i = 0; i < 3; ++i)
        if (m_max_joint_speed[i] > 0.)
            t = std::max(t, std::abs(dq[i]) / m_max_joint_speed[i]);
    double rotary_travel = 0.;
    for (int i = 0; i < 2; ++i) {
        const double d = std::abs(printed_to.rot[i] - printed_from.rot[i]);
        rotary_travel += d * d;
        if (axes[i].max_speed_deg_s > 0.)
            t = std::max(t, d / axes[i].max_speed_deg_s);
    }
    if (t <= 0. && dE != 0. && m_current_speed > 0.)
        t = std::abs(dE) / (m_current_speed / 60.);
    if (t > 0.)
        t = std::max(t, m_min_joint_move_time);
    if (t <= 0.) {
        if (rotary_travel > 0.)
            throw RuntimeError("Non-planar: an angular-only move needs a positive rotary axis speed limit.");
        m_joints = joints;
        return;
    }
    if (kin.inverse_time_feed() && ! m_inverse_time) {
        out += "G93\n";
        m_inverse_time = true;
    }

    GCodeG1Formatter w;
    w.emit_xyz(joints.xyz);
    static constexpr int ROTARY_DIGITS = 4;
    for (int i = 0; i < 2; ++i)
        if (! m_rotary_written || GCodeFormatter::quantize(joints.rot[i], ROTARY_DIGITS) != GCodeFormatter::quantize(m_joints.rot[i], ROTARY_DIGITS))
            w.emit_axis(axes[i].letter, joints.rot[i], ROTARY_DIGITS);
    m_rotary_written = true;
    if (dE != 0.) {
        this->filament()->extrude(dE);
        w.emit_e(this->filament()->E());
    }
    double F;
    if (kin.inverse_time_feed())
        F = 60. / std::max(t, 1e-4);
    else if (kin.firmware_rtcp() && tip_length > EPSILON)
        F = 60. * tip_length / t;
    else
        F = 60. * (dq.norm() > EPSILON ? dq.norm() : std::sqrt(rotary_travel)) / t;
    w.emit_f(F);
    w.emit_comment(GCodeWriter::full_gcode_comment, comment);
    w.append_to(out);
    if (planned_moves != nullptr)
        planned_moves->push_back({ printed_to.xyz.x(), printed_to.xyz.y(), printed_to.xyz.z(), printed_to.rot[0], printed_to.rot[1],
                                   dE != 0. ? tip_speed : 0., t });
    m_joints             = joints;
    m_joint_feed_written = true;
}

std::string GCodeWriter::retract(bool before_wipe, double retract_length)
{
    double factor = before_wipe ? filament()->retract_before_wipe() : 1.;
    assert(factor >= 0. && factor <= 1. + EPSILON);
    return this->_retract(
        retract_length > EPSILON ? retract_length : factor * filament()->retraction_length(),
        factor * filament()->retract_restart_extra(),
        "retract"
    );
}

std::string GCodeWriter::retract_for_toolchange(bool before_wipe, double retract_length)
{
    double factor = before_wipe ? filament()->retract_before_wipe() : 1.;
    assert(factor >= 0. && factor <= 1. + EPSILON);
    return this->_retract(
        retract_length > EPSILON ? retract_length : factor * filament()->retract_length_toolchange(),
        factor * filament()->retract_restart_extra_toolchange(),
        "retract for toolchange"
    );
}

std::string GCodeWriter::_retract(double length, double restart_extra, const std::string &comment)
{
    if (this->config.use_firmware_retraction)
        length = 1;

    std::string gcode = (m_inverse_time_retractions || this->tool_kinematics().rotary_count() > 0) ?
                            this->end_inverse_time() : std::string();
    if (double dE = filament()->retract(length, restart_extra);  !is_zero(dE)) {
        if (this->config.use_firmware_retraction) {
            gcode += FLAVOR_IS(gcfMachinekit) ? "G22 ; retract\n" : "G10 ; retract\n";
        }
        else {
            GCodeG1Formatter w;
            w.emit_e(filament()->E());
            w.emit_f(filament()->retract_speed() * 60.);
            w.emit_comment(GCodeWriter::full_gcode_comment, comment);
            gcode += w.string();
        }
    }

    if (FLAVOR_IS(gcfMakerWare))
        gcode += "M103 ; extruder off\n";

    return gcode;
}

std::string GCodeWriter::unretract(float extra_retract)
{
    std::string gcode = (m_inverse_time_retractions || this->tool_kinematics().rotary_count() > 0) ?
                            this->end_inverse_time() : std::string();

    if (FLAVOR_IS(gcfMakerWare))
        gcode += "M101 ; extruder on\n";

    if (double dE = filament()->unretract(); !is_zero(dE)) {
        if (this->config.use_firmware_retraction) {
            gcode += FLAVOR_IS(gcfMachinekit) ? "G23 ; unretract\n" : "G11 ; unretract\n";
            gcode += this->reset_e();
        }
        else {
            GCodeG1Formatter w;
            w.emit_e(filament()->E() + extra_retract);
            w.emit_f(filament()->deretract_speed() * 60.);
            w.emit_comment(GCodeWriter::full_gcode_comment, " ; unretract");
            gcode += w.string();
        }
    }

    return gcode;
}


std::string GCodeWriter::unlift()
{
    std::string gcode;
    if (m_lifted > 0) {
        gcode += this->_travel_to_z(m_pos(2) - m_lifted, "restore layer Z");
        m_lifted = 0;
    }
    m_to_lift = 0.;
    return gcode;
}

std::string GCodeWriter::set_fan(const GCodeFlavor gcode_flavor, unsigned int speed, unsigned int part_cooling_fan_min_pwm)
{
    std::ostringstream gcode;
    if (speed > 0 && part_cooling_fan_min_pwm > 0 && speed < part_cooling_fan_min_pwm)
        speed = part_cooling_fan_min_pwm;
    if (speed == 0) {
        switch (gcode_flavor) {
        case gcfTeacup:
            gcode << "M106 S0"; break;
        case gcfMakerWare:
        case gcfSailfish:
            gcode << "M127";    break;
        default:
            gcode << "M106 S0";    break;
        }
        if (GCodeWriter::full_gcode_comment)
            gcode << " ; disable fan";
        gcode << "\n";
    } else {
        switch (gcode_flavor) {
        case gcfMakerWare:
        case gcfSailfish:
            gcode << "M126";    break;
        case gcfMach3:
        case gcfMachinekit:
            gcode << "M106 P" << static_cast<unsigned int>(255.5 * speed / 100.0); break;
        default:
            gcode << "M106 S" << static_cast<unsigned int>(255.5 * speed / 100.0); break;
        }
        if (GCodeWriter::full_gcode_comment)
            gcode << " ; enable fan";
        gcode << "\n";
    }
    return gcode.str();
}

std::string GCodeWriter::set_fan(unsigned int speed) const
{
    return GCodeWriter::set_fan(this->config.gcode_flavor, speed,
                                static_cast<unsigned int>(std::max(0, this->config.part_cooling_fan_min_pwm.value)));
}

std::string GCodeWriter::set_additional_fan(unsigned int speed)
{
    std::ostringstream gcode;

    gcode << "M106 " << "P2 " << "S" << (int)(255.0 * speed / 100.0);
    if (GCodeWriter::full_gcode_comment) {
        if (speed == 0)
            gcode << " ; disable additional fan ";
        else
            gcode << " ; enable additional fan ";
    }
    gcode << "\n";
    return gcode.str();
}

std::string GCodeWriter::set_exhaust_fan(int speed)
{
    std::ostringstream gcode;
    gcode << "M106" << " P3" << " S" << (int)(speed / 100.0 * 255);

    if (GCodeWriter::full_gcode_comment) {
        if (speed == 0)
            gcode << " ; disable exhaust fan ";
        else
            gcode << " ; enable exhaust fan ";
    }

    gcode << "\n";
    return gcode.str();
}

void GCodeWriter::add_object_start_labels(std::string& gcode)
{
    if (!m_gcode_label_objects_start.empty()) {
        gcode += m_gcode_label_objects_start;
        m_gcode_label_objects_start = "";
    }
}

void GCodeWriter::add_object_end_labels(std::string& gcode)
{
    if (!m_gcode_label_objects_end.empty()) {
        gcode += m_gcode_label_objects_end;
        m_gcode_label_objects_end = "";

        if (!this->config.use_relative_e_distances)
            gcode += reset_e(true);
    }
}

void GCodeWriter::add_object_change_labels(std::string& gcode)
{
    add_object_end_labels(gcode);
    add_object_start_labels(gcode);
}

std::string GCodeWriter::set_extruder(unsigned int filament_id)
{
    auto filament_ext_it = Slic3r::lower_bound_by_predicate(m_filament_extruders.begin(), m_filament_extruders.end(), [filament_id](const Extruder &e) { return e.id() < filament_id; });
    unsigned int extruder_id = filament_ext_it->extruder_id();
    assert(filament_ext_it != m_filament_extruders.end() && filament_ext_it->id() == filament_id);
    return this->need_toolchange(filament_id) ? this->toolchange(filament_id, (int) extruder_id) : "";
}

GCodeWriter::Motion GCodeWriter::motion() const
{
    const Extruder *extruder = this->filament();
    return { m_pos, m_lifted, m_to_lift, m_to_lift_type, m_is_current_pos_clear, m_limit_next_travel_z, m_current_speed, m_last_jerk,
             m_last_acceleration, m_last_travel_acceleration, m_curr_extruder_id, extruder != nullptr ? extruder->id() : (unsigned int)(-1),
             extruder != nullptr ? extruder->motion() : Extruder::Motion{ 0., 0., 0. }, m_gcode_label_objects_start, m_gcode_label_objects_end };
}

void GCodeWriter::set_motion(const Motion &motion)
{
    assert(motion.extruder == m_curr_extruder_id && this->filament() != nullptr && this->filament()->id() == motion.filament);
    m_pos                       = motion.pos;
    m_lifted                    = motion.lifted;
    m_to_lift                   = motion.to_lift;
    m_to_lift_type              = motion.to_lift_type;
    m_is_current_pos_clear      = motion.position_clear;
    m_limit_next_travel_z       = motion.limit_next_travel_z;
    m_current_speed             = motion.speed;
    m_last_jerk                 = motion.jerk;
    m_last_acceleration         = motion.acceleration;
    m_last_travel_acceleration  = motion.travel_acceleration;
    m_gcode_label_objects_start = motion.object_start;
    m_gcode_label_objects_end   = motion.object_end;
    this->filament()->set_motion(motion.extrusion);
}

void GCodeWriter::copy_from(const GCodeWriter &other)
{
    *this        = other;
    m_own_shared = std::make_shared<Extruder::SharedMotion>();
    for (Extruder &extruder : m_filament_extruders) {
        extruder.move_to(&this->config, m_own_shared.get());
        extruder.log_extrusion(nullptr);
    }
    for (Extruder *&extruder : m_curr_filament_extruder)
        if (extruder != nullptr)
            extruder = m_filament_extruders.data() + (extruder - other.m_filament_extruders.data());
}

void GCodeWriter::init_extruder(unsigned int filament_id)
{
    if (m_curr_extruder_id == -1 && filament_id != -1) {
        auto filament_extruder_iter = Slic3r::lower_bound_by_predicate(m_filament_extruders.begin(), m_filament_extruders.end(), [filament_id](const Extruder &e) { return e.id() < filament_id; });
        assert(filament_extruder_iter != m_filament_extruders.end() && filament_extruder_iter->id() == filament_id);
        m_curr_extruder_id = filament_extruder_iter->extruder_id();
        m_curr_filament_extruder[m_curr_extruder_id] = &*filament_extruder_iter;
        m_cached_extruder_idx = get_extruder_index(this->config, filament_id);
    }
}

bool GCodeWriter::need_toolchange(unsigned int filament_id)const
{
    return filament()==nullptr || filament()->id()!=filament_id;
}

char *GCodeFormatter::write_large(char *p, uint64_t value) {
    char  text[24];
    char *const end = text + sizeof(text);
    char *first = end;
    for (; value >= 100; value /= 100) {
        first -= 2;
        write_pair(first, uint32_t(value % 100));
    }
    p = write_whole(p, value);
    std::memcpy(p, first, size_t(end - first));
    return p + (end - first);
}

void GCodeFormatter::throw_unwritable(char axis, double v)
{
    throw SlicingError(Slic3r::format("Slicing stopped because a move came out with an impossible value (%1% = %2%). "
                                      "Check the speed, flow and filament settings.", axis, v), "settings_invalid");
}

void GCodeFormatter::emit_axis(const char axis, const double v, size_t digits) {
    assert(digits <= 9);
    if (digits == XYZF_EXPORT_DIGITS)
        return this->emit_fixed<1000>(axis, v);
    if (digits == E_EXPORT_DIGITS)
        return this->emit_fixed<100000>(axis, v);
    if (!(std::abs(v) < max_number)) [[unlikely]]
        throw_unwritable(axis, v);
    static constexpr const std::array<uint64_t, 10> scales{1, 10, 100, 1000, 10000, 100000, 1000000, 10000000, 100000000, 1000000000};
    char *p = this->ptr_err.ptr;
    *p++ = ' ';
    *p++ = axis;
    const int64_t rounded = int64_t(std::round(v * double(scales[digits])));
    if (rounded < 0)
        *p++ = '-';
    const uint64_t scaled = rounded < 0 ? uint64_t(0) - uint64_t(rounded) : uint64_t(rounded);
    const uint64_t whole = scaled / scales[digits];
    uint32_t       rest  = uint32_t(scaled - whole * scales[digits]);
    if (whole > 0 || rest == 0)
        p = write_whole(p, whole);
    if (rest > 0) {
        *p++ = '.';
        for (size_t i = digits; i > 0; --i, rest /= 10)
            p[i - 1] = char('0' + rest % 10);
        p += digits;
        while (p[-1] == '0')
            --p;
    }
    this->ptr_err.ptr = p;
}

}
