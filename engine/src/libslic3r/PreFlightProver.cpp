#include "PreFlightProver.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <unordered_map>
#include <utility>

#include <boost/nowide/cstdio.hpp>
#include <nlohmann/json.hpp>
#include <tbb/enumerable_thread_specific.h>
#include <tbb/parallel_pipeline.h>
#include <tbb/task_arena.h>

namespace Slic3r {
namespace {

using File = std::unique_ptr<std::FILE, int (*)(std::FILE *)>;

constexpr size_t   ChunkBytes  = size_t(1) << 20;
constexpr size_t   ConfigBytes = size_t(4) << 20;
constexpr double   Pi          = 3.14159265358979323846;
constexpr double   Tiny        = 1e-9;
constexpr double   SameHeight  = 0.035;
constexpr double   SupportReach = 1.2;
constexpr double   LeastPile    = 3.;
constexpr size_t   ListedPerCode = 20;

struct Point { double x{ 0. }, y{ 0. }; };
using Outline = std::vector<Point>;

enum class Role : uint8_t { None, Custom, Tower, Skirt, Brim, Iron, Support, Outer, Wall, Overhang, Solid, Bridge, Sparse, Gap, Other };

bool is_wall(Role role) { return role >= Role::Outer && role <= Role::Overhang; }
bool is_fill(Role role) { return role >= Role::Solid && role <= Role::Sparse; }
bool is_part(Role role) { return role >= Role::Outer; }

struct Settings
{
    Outline             bed, blocked, offsets;
    double              height{ 0. }, nozzle{ 0.4 }, filament{ 1.75 }, layer{ 0.2 }, first_layer{ 0.2 }, z_offset{ 0. }, max_speed{ 0. };
    double              support_gap{ 0.2 };
    std::vector<double> flow, hot, first_hot, hot_low, hot_high, retract, restart, min_travel;
    int                 filaments{ 1 }, nozzles{ 1 };
    bool                klipper{ false }, marlin2{ false }, reprap{ false }, bambu{ false }, relative_known{ false }, relative_e{ true };
    bool                by_object{ false }, vase{ false }, scarf{ false }, tilted{ false }, shared_heater{ true }, numbered{ false }, contoured{ false }, raised{ false };
    uint64_t            body_end{ 0 };

    double area() const { return Pi * filament * filament / 4.; }
    std::array<Point, 2> bounds(Point low, Point high) const
    {
        if (!bed.empty())
            low = high = bed.front();
        for (const Point &p : bed)
            low = { std::min(low.x, p.x), std::min(low.y, p.y) }, high = { std::max(high.x, p.x), std::max(high.y, p.y) };
        return { low, high };
    }
    Point  shift(int tool) const { return offsets.empty() ? Point{} : offsets[std::min<size_t>(size_t(std::max(tool, 0)), offsets.size() - 1)]; }
    static double pick(const std::vector<double> &values, int tool, double fallback)
    {
        return values.empty() ? fallback : values[std::min<size_t>(size_t(std::max(tool, 0)), values.size() - 1)];
    }
    double flow_limit(int tool) const
    {
        const double limit = pick(flow, tool, 0.), scale = nozzle / 0.4;
        return limit > 0.5 ? limit : 60. * std::max(1., scale * scale);
    }
};

std::string number(double value, const char *format = "%.3g")
{
    char text[40];
    std::snprintf(text, sizeof(text), format, value);
    return text;
}

std::string lower(std::string_view text)
{
    std::string out(text);
    for (char &c : out)
        if (c >= 'A' && c <= 'Z')
            c = char(c + 32);
    return out;
}

std::string upper(std::string_view text)
{
    std::string out(text);
    for (char &c : out)
        if (c >= 'a' && c <= 'z')
            c = char(c - 32);
    return out;
}

bool starts(std::string_view text, std::string_view with) { return text.substr(0, with.size()) == with; }
bool has(std::string_view text, std::string_view part) { return text.find(part) != std::string_view::npos; }

std::string_view trim(std::string_view text)
{
    while (!text.empty() && (unsigned char)text.front() <= ' ') text.remove_prefix(1);
    while (!text.empty() && (unsigned char)text.back() <= ' ') text.remove_suffix(1);
    return text;
}

std::vector<double> numbers(const std::string &text)
{
    std::vector<double> out;
    for (size_t at = 0; at < text.size();) {
        const size_t end   = std::min(text.find_first_of(",;", at), text.size());
        const std::string item(trim(std::string_view(text).substr(at, end - at)));
        char        *stop  = nullptr;
        const double value = std::strtod(item.c_str(), &stop);
        if (stop != item.c_str())
            out.push_back(value);
        at = end + 1;
    }
    return out;
}

Outline points(const std::string &text)
{
    Outline out;
    for (size_t at = 0; at < text.size();) {
        const size_t end   = std::min(text.find_first_of(",;", at), text.size());
        const std::string item(trim(std::string_view(text).substr(at, end - at)));
        const size_t split = item.find('x', 1);
        if (split != std::string::npos)
            out.push_back({ std::strtod(item.substr(0, split).c_str(), nullptr), std::strtod(item.c_str() + split + 1, nullptr) });
        at = end + 1;
    }
    return out;
}

double outside(const Outline &outline, double x, double y)
{
    bool   inside = false;
    double best   = std::numeric_limits<double>::max();
    for (size_t i = 0, j = outline.size() - 1; i < outline.size(); j = i++) {
        const Point &a = outline[j], &b = outline[i];
        if ((a.y > y) != (b.y > y) && x < (a.x - b.x) * (y - b.y) / (a.y - b.y) + b.x)
            inside = !inside;
        const double dx = b.x - a.x, dy = b.y - a.y, length = dx * dx + dy * dy;
        const double t  = length > 0. ? std::clamp(((x - a.x) * dx + (y - a.y) * dy) / length, 0., 1.) : 0.;
        best            = std::min(best, std::hypot(x - a.x - t * dx, y - a.y - t * dy));
    }
    return inside ? -best : best;
}

uint64_t file_size(std::FILE *file)
{
#ifdef _WIN32
    _fseeki64(file, 0, SEEK_END);
    return uint64_t(_ftelli64(file));
#else
    fseeko(file, 0, SEEK_END);
    return uint64_t(ftello(file));
#endif
}

void seek(std::FILE *file, uint64_t to)
{
#ifdef _WIN32
    _fseeki64(file, int64_t(to), SEEK_SET);
#else
    fseeko(file, off_t(to), SEEK_SET);
#endif
}

std::string piece(std::FILE *file, uint64_t from, size_t bytes)
{
    std::string text(bytes, '\0');
    seek(file, from);
    text.resize(std::fread(text.data(), 1, bytes, file));
    return text;
}

uint64_t find_body_end(std::FILE *file, uint64_t size)
{
    for (uint64_t bytes = ChunkBytes;; bytes *= 8) {
        const uint64_t    from = size > bytes ? size - bytes : 0;
        const std::string tail = piece(file, from, size_t(size - from));
        size_t            last = std::string::npos;
        for (const char *key : { "\n;TYPE:", "\n; FEATURE: ", "\n;LAYER:" })
            for (size_t at = tail.rfind(key); at != std::string::npos; at = at == 0 ? std::string::npos : tail.rfind(key, at - 1))
                if (std::string_view(tail).substr(at + std::strlen(key), 6) != "Custom") {
                    last = last == std::string::npos ? at : std::max(last, at);
                    break;
                }
        if (last == std::string::npos) {
            if (from == 0)
                return size;
            continue;
        }
        size_t end = tail.size();
        for (const char *key : { "\n;TYPE:Custom", "\n; FEATURE: Custom", "\n; filament end gcode", "\n; EXECUTABLE_BLOCK_END", "\n; MACHINE_END_GCODE_START",
                                 "\n;TIME_ELAPSED:", "\n; Filament-specific end gcode", "\n; filament used [mm]" })
            end = std::min(end, tail.find(key, last));
        return from + end + (end < tail.size() ? 1 : 0);
    }
}

Settings read_settings(std::FILE *file, uint64_t size)
{
    std::map<std::string, std::string, std::less<>> values;
    const auto scan = [&values](std::string_view text) {
        for (size_t at = 0; at < text.size();) {
            const size_t           end  = std::min(text.find('\n', at), text.size());
            const std::string_view line = text.substr(at, end - at);
            at                          = end + 1;
            const size_t split = line.size() > 4 && line[0] == ';' ? line.find(" = ") : std::string_view::npos;
            if (split != std::string_view::npos && split > 1)
                values.emplace(std::string(trim(line.substr(1, split - 1))), std::string(trim(line.substr(split + 3))));
        }
    };
    const auto block = [&scan](const std::string &text) {
        const size_t from = text.find("; CONFIG_BLOCK_START");
        if (from == std::string::npos)
            return false;
        scan(std::string_view(text).substr(from, std::min(text.find("; CONFIG_BLOCK_END", from), text.size()) - from));
        return true;
    };
    const uint64_t    from = size > ConfigBytes / 8 ? size - ConfigBytes / 8 : 0;
    const std::string tail = piece(file, from, size_t(size - from));
    if (!block(tail) && !block(piece(file, 0, size_t(std::min<uint64_t>(size, ConfigBytes)))))
        scan(tail);

    const auto text = [&values](std::initializer_list<const char *> keys) -> std::string {
        for (const char *key : keys)
            if (const auto it = values.find(key); it != values.end() && !it->second.empty() && it->second != "nil")
                return it->second;
        return {};
    };
    const auto list = [&text](std::initializer_list<const char *> keys) { return numbers(text(keys)); };
    const auto one  = [&list](std::initializer_list<const char *> keys, double fallback) {
        const std::vector<double> found = list(keys);
        return found.empty() ? fallback : found.front();
    };
    const auto on = [&text](std::initializer_list<const char *> keys) { return starts(text(keys), "1"); };

    Settings out;
    if (Outline bed = points(text({ "printable_area", "bed_shape" })); bed.size() > 2)
        out.bed = std::move(bed);
    if (Outline blocked = points(text({ "bed_exclude_area" })); blocked.size() > 2)
        out.blocked = std::move(blocked);
    out.offsets                        = points(text({ "extruder_offset" }));
    out.height                         = one({ "printable_height", "max_print_height" }, 0.);
    const std::vector<double> nozzles  = list({ "nozzle_diameter" });
    out.nozzle                         = nozzles.empty() ? 0.4 : *std::max_element(nozzles.begin(), nozzles.end());
    out.nozzles                        = std::max(1, int(nozzles.size()));
    out.filament                       = one({ "filament_diameter" }, 1.75);
    if (out.filament < 1.)
        out.filament = 1.75;
    out.layer       = one({ "layer_height" }, 0.2);
    out.first_layer = one({ "initial_layer_print_height", "first_layer_height" }, out.layer);
    if (out.first_layer <= 0. || out.first_layer > 3.)
        out.first_layer = out.layer;
    out.z_offset    = one({ "z_offset" }, 0.);
    out.max_speed   = std::max(one({ "machine_max_speed_x", "machine_max_feedrate_x" }, 0.), one({ "machine_max_speed_y", "machine_max_feedrate_y" }, 0.));
    out.support_gap = std::clamp(std::max(one({ "support_top_z_distance" }, 0.2), one({ "support_bottom_z_distance" }, 0.2)), 0., 2.);
    out.flow        = list({ "filament_max_volumetric_speed" });
    out.hot         = list({ "nozzle_temperature", "temperature" });
    out.first_hot   = list({ "nozzle_temperature_initial_layer", "first_layer_temperature" });
    out.hot_low     = list({ "nozzle_temperature_range_low" });
    out.hot_high    = list({ "nozzle_temperature_range_high" });
    out.retract     = list({ "retraction_length", "retract_length" });
    out.restart     = list({ "retract_restart_extra" });
    out.min_travel  = list({ "retraction_minimum_travel", "retract_before_travel" });
    out.filaments   = std::max(int(out.hot.size()), 1);
    const std::string flavor  = lower(text({ "gcode_flavor" }));
    const std::string printer = text({ "printer_model", "printer_settings_id" });
    out.klipper               = flavor == "klipper";
    out.marlin2               = flavor == "marlin2" || flavor == "marlinfirmware";
    out.reprap                = starts(flavor, "reprapfirmware") || flavor == "rrf";
    out.bambu                 = has(printer, "Bambu Lab");
    const std::string relative = text({ "use_relative_e_distances" });
    out.relative_known         = !relative.empty();
    out.relative_e             = starts(relative, "1");
    out.by_object              = text({ "print_sequence" }) == "by object" || on({ "complete_objects" });
    out.vase                   = on({ "spiral_mode", "spiral_vase" });
    const std::string scarf    = text({ "seam_slope_type", "scarf_seam_placement" });
    out.scarf                  = !scarf.empty() && scarf != "none" && scarf != "nowhere";
    out.contoured              = on({ "zaa_enabled" });
    const std::string bricks   = text({ "brick_walls" });
    out.raised                 = !bricks.empty() && bricks != "none" && bricks != "off" && bricks != "0";
    const std::string joints   = text({ "nonplanar_kinematics" });
    out.tilted                 = (!joints.empty() && joints != "none") || on({ "belt_printer" });
    out.shared_heater          = on({ "single_extruder_multi_material" }) || out.nozzles < 2;
    if (out.bambu && out.offsets.size() > 1)
        out.shared_heater = false;
    out.numbered = values.empty();
    out.body_end = find_body_end(file, size);
    return out;
}

enum class Op : uint8_t {
    Move, ArcRight, ArcLeft, Garbage, Command, Layer, LayerZ, Task, CurvedStart, CurvedEnd, Height, Width, Role, WipeStart, WipeEnd, TowerStart, TowerEnd, SkipStart, SkipEnd
};

enum Given : uint16_t { GivenX = 1, GivenY = 2, GivenZ = 4, GivenE = 8, GivenF = 16, GivenI = 32, GivenJ = 64, GivenR = 128, GivenP = 256 };

struct Token
{
    double   e{ 0. };
    float    x{ 0.f }, y{ 0.f }, z{ 0.f }, f{ 0.f }, i{ 0.f }, j{ 0.f };
    uint32_t line{ 0 }, at{ 0 };
    uint16_t given{ 0 };
    Op       op{ Op::Move };
    Role     role{ Role::None };
};

struct Chunk
{
    std::string        text;
    std::vector<Token> tokens;
    uint64_t           from{ 0 };
    uint32_t           lines{ 0 };
    bool               last{ false };

    std::string_view line_at(uint32_t at) const
    {
        const size_t end = std::min(text.find_first_of(";\n", at), text.size());
        return trim(std::string_view(text).substr(at, end - at));
    }
};

Role role_of(std::string_view name)
{
    const std::string text = lower(name);
    const auto        is   = [&text](std::string_view part) { return has(text, part); };
    if (is("custom")) return Role::Custom;
    if (is("tower") || is("flush") || is("purge") || is("ooze")) return Role::Tower;
    if (is("skirt") || is("draft")) return Role::Skirt;
    if (is("brim") || is("raft")) return Role::Brim;
    if (is("iron")) return Role::Iron;
    if (is("support")) return Role::Support;
    if (is("bridge")) return Role::Bridge;
    if (is("overhang")) return Role::Overhang;
    if (is("outer") || is("external")) return Role::Outer;
    if (is("wall") || is("perimeter")) return Role::Wall;
    if (is("gap")) return Role::Gap;
    if (is("solid") || is("surface") || is("skin") || is("top") || is("bottom")) return Role::Solid;
    if (is("fill")) return Role::Sparse;
    return Role::Other;
}

bool digit(char c) { return c >= '0' && c <= '9'; }
bool letter(char c) { return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z'); }
bool blank(char c) { return c == ' ' || c == '\t'; }

bool read_number(const char *&at, const char *end, double &value)
{
    static constexpr double Scale[] = { 1., 1e1, 1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9, 1e10, 1e11, 1e12, 1e13, 1e14, 1e15, 1e16, 1e17, 1e18 };
    bool negative = false;
    if (at < end && (*at == '-' || *at == '+'))
        negative = *at++ == '-';
    uint64_t whole = 0;
    int      count = 0, after = 0;
    for (; at < end && digit(*at); ++at, ++count)
        whole = whole * 10 + uint64_t(*at - '0');
    if (at < end && *at == '.')
        for (++at; at < end && digit(*at); ++at, ++count, ++after)
            whole = whole * 10 + uint64_t(*at - '0');
    if (count == 0 || count > 18)
        return false;
    value = double(whole) / Scale[after];
    if (negative)
        value = -value;
    return true;
}

bool read_words(const char *at, const char *end, Token &token)
{
    for (;;) {
        while (at < end && blank(*at))
            ++at;
        if (at >= end || *at == ';')
            return true;
        const char key = *at++;
        double     value;
        while (at < end && *at == ' ')
            ++at;
        if (!letter(key) || !read_number(at, end, value) || (at < end && !blank(*at) && *at != ';' && (*at < 'A' || *at > 'Z')))
            return false;
        uint16_t given = 0;
        switch (key & ~32) {
        case 'X': given = GivenX; token.x = float(value); break;
        case 'Y': given = GivenY; token.y = float(value); break;
        case 'Z': given = GivenZ; token.z = float(value); break;
        case 'E': given = GivenE; token.e = value; break;
        case 'F': given = GivenF; token.f = float(value); break;
        case 'I': given = GivenI; token.i = float(value); break;
        case 'J': given = GivenJ; token.j = float(value); break;
        case 'R': given = GivenR; token.i = float(value); break;
        case 'P': given = GivenP; break;
        case 'D': case 'M': case 'O': case 'T': return false;
        default: break;
        }
        if (token.given & given)
            return false;
        token.given |= given;
    }
}

bool holds_bad_value(std::string_view code)
{
    for (size_t i = 1; i + 2 < code.size(); ++i) {
        const char a = char(code[i] | 32), b = char(code[i + 1] | 32), c = char(code[i + 2] | 32);
        if (!((a == 'n' && b == 'a' && c == 'n') || (a == 'i' && b == 'n' && c == 'f')) || (i + 3 < code.size() && letter(code[i + 3])))
            continue;
        const char *before = code.data() + i - 1;
        if ((*before == '-' || *before == '+') && before > code.data())
            --before;
        if (*before == '=' || (*before >= 'A' && *before <= 'Z' && (before == code.data() || !letter(before[-1]))))
            return true;
    }
    return false;
}

class Reader
{
public:
    explicit Reader(const Settings &settings) : m_reprap(settings.reprap), m_numbered(settings.numbered) {}

    void read(Chunk &chunk) const
    {
        chunk.tokens.clear();
        chunk.tokens.reserve(chunk.text.size() / 28);
        const char *const begin = chunk.text.data(), *const end = begin + chunk.text.size();
        uint32_t          line = 0;
        for (const char *at = begin; at < end;) {
            const char *stop = static_cast<const char *>(std::memchr(at, '\n', size_t(end - at)));
            if (!stop)
                stop = end;
            const char *from = at, *to = stop;
            while (from < to && blank(*from)) ++from;
            while (from < to && (unsigned char)to[-1] <= ' ') --to;
            ++line;
            if (from < to) {
                Token token;
                token.line = line;
                token.at   = uint32_t(from - begin);
                if (*from == ';' ? this->comment(from + 1, to, token) : this->code(from, to, token))
                    chunk.tokens.push_back(token);
            }
            at = stop + 1;
        }
        chunk.lines = line;
    }

private:
    bool comment(const char *from, const char *to, Token &token) const
    {
        while (from < to && blank(*from)) ++from;
        const std::string_view text(from, size_t(to - from));
        const auto             tag = [&token](Op op) { token.op = op; return true; };
        const auto             value = [&](size_t skip, Op op) {
            const char *at = from + skip;
            while (at < to && blank(*at)) ++at;
            double read = 0.;
            if (!read_number(at, to, read))
                return false;
            token.x = float(read);
            return tag(op);
        };
        const auto role = [&](size_t skip) {
            token.role = role_of(text.substr(skip));
            return tag(Op::Role);
        };
        if (text.size() < 2)
            return false;
        switch (text[0]) {
        case 'T': return starts(text, "TYPE:") && role(5);
        case 'F': return starts(text, "FEATURE:") && role(8);
        case 'Z': 
            if (starts(text, "Z_RIVET_PLUG")) return tag(starts(text, "Z_RIVET_PLUG_END") ? Op::SkipEnd : Op::SkipStart);
            return starts(text, "Z:") ? value(2, Op::LayerZ) : starts(text, "Z_HEIGHT:") && value(9, Op::LayerZ);
        case 'H': return starts(text, "HEIGHT:") && value(7, Op::Height);
        case 'L':
            if (starts(text, "LAYER_CHANGE") || (m_numbered && starts(text, "LAYER:")))
                return tag(Op::Layer);
            return starts(text, "LAYER_HEIGHT:") ? value(13, Op::Height) : starts(text, "LINE_WIDTH:") && value(11, Op::Width);
        case 'C':
            if (starts(text, "CHANGE_LAYER")) return tag(Op::Layer);
            if (starts(text, "CP TOOLCHANGE START")) return tag(Op::TowerStart);
            return starts(text, "CP TOOLCHANGE END") && tag(Op::TowerEnd);
        case 'W':
            if (starts(text, "WIDTH:")) return value(6, Op::Width);
            if (starts(text, "WIPE_START")) return tag(Op::WipeStart);
            if (starts(text, "WIPE_END")) return tag(Op::WipeEnd);
            if (starts(text, "WIPE_TOWER_START")) return tag(Op::TowerStart);
            return starts(text, "WIPE_TOWER_END") && tag(Op::TowerEnd);
        case 'P': return starts(text, "PATH_TASK") && tag(Op::Task);
        case 'S':
            if (starts(text, "SKIPPABLE_START")) return tag(Op::SkipStart);
            return starts(text, "SKIPPABLE_END") && tag(Op::SkipEnd);
        case '_':
            if (starts(text, "_NONPLANAR_BEGIN")) return tag(Op::CurvedStart);
            return starts(text, "_NONPLANAR_END") && tag(Op::CurvedEnd);
        default: return false;
        }
    }

    bool code(const char *from, const char *to, Token &token) const
    {
        if (*from == 'N' && to - from > 2 && digit(from[1])) {
            while (from < to && !blank(*from)) ++from;
            while (from < to && blank(*from)) ++from;
            if (from >= to)
                return false;
        }
        const char *at = from + 1;
        int         id = 0;
        const bool  numbered = at < to && digit(*at);
        while (at < to && digit(*at) && id < 100000)
            id = id * 10 + (*at++ - '0');
        const bool whole = numbered && (at == to || *at != '.');
        if (*from == 'G' && whole && id < 4) {
            token.op = id == 2 ? Op::ArcRight : id == 3 ? Op::ArcLeft : Op::Move;
            if (!read_words(at, to, token))
                token.op = Op::Garbage;
            return true;
        }
        const char            *semicolon = static_cast<const char *>(std::memchr(from, ';', size_t(to - from)));
        const std::string_view text(from, size_t((semicolon ? semicolon : to) - from));
        token.op                = Op::Command;
        const bool words_follow = *from == 'M' && whole && (id == 117 || id == 118 || id == 486 || id == 291 || id == 555 || id == 1002 || (id >= 23 && id <= 39));
        if (!words_follow && !m_reprap &&
            ((text.find_first_of("{[") != std::string_view::npos && !has(text, "POLYGON=") && !has(text, "CENTER=") && !has(text, "NAME=")) || holds_bad_value(text))) {
            token.op = Op::Garbage;
            return true;
        }
        if (whole && *from == 'G')
            return id == 10 || id == 11 || id == 20 || id == 21 || id == 28 || id == 32 || id == 90 || id == 91 || id == 92 || id == 9111;
        if (whole && *from == 'M')
            switch (id) {
            case 6: case 17: case 18: case 82: case 83: case 84: case 104: case 109: case 116: case 140: case 190: case 220: case 221: case 600: case 620:
            case 621: case 701: case 702: return true;
            case 98: return true;
            default: return false;
            }
        if (numbered && *from != 'T')
            return false;
        return !starts(text, "SET_VEL") && !starts(text, "SET_PR") && !starts(text, "EXCLUDE_") && !starts(text, "SYNC");
    }

    bool m_reprap, m_numbered;
};

struct Bits
{
    int                   nx{ 0 }, ny{ 0 }, stride{ 0 };
    std::vector<uint64_t> words;

    void reset(int columns, int rows)
    {
        nx = columns, ny = rows, stride = (columns + 63) / 64;
        words.assign(size_t(stride) * ny, 0);
    }
    bool inside(int i, int j) const { return i >= 0 && j >= 0 && i < nx && j < ny; }
    void set(int i, int j) { words[size_t(j) * stride + (i >> 6)] |= uint64_t(1) << (i & 63); }
    bool get(int i, int j) const { return words[size_t(j) * stride + (i >> 6)] >> (i & 63) & 1; }
    void add(const Bits &other)
    {
        for (size_t k = 0; k < words.size(); ++k)
            words[k] |= other.words[k];
    }
};

struct Bead
{
    float    x0, y0, x1, y1;
    float    section, height, width;
    uint32_t line, path;
    Role     role;
    bool     level;

    float length() const { return std::hypot(x1 - x0, y1 - y0); }
};

struct Hop
{
    float    x0, y0, x1, y1, z;
    uint32_t line;
};

struct Layer
{
    int               number{ 0 };
    double            z{ -1. }, height{ 0. };
    bool              declared{ false }, curved{ false }, planned{ false };
    std::vector<Bead> beads;
    std::vector<Hop>  open_travel;

    mutable std::once_flag rastered;
    mutable Bits           cells;
};

using LayerPtr = std::shared_ptr<const Layer>;

struct Batch
{
    std::vector<LayerPtr> before, layers;
};

class Findings
{
public:
    template<class Message>
    void add(bool error, const char *code, double score, int layer, double x, double y, double z, size_t line, Message &&message)
    {
        State &state = m_states[code];
        if (state.last != nullptr && state.last->error == error && state.last->layer == layer && line < state.line + 400 && state.line < line + 400) {
            state.line = line;
            ++state.last->count;
            if (score <= state.last->score)
                return;
        } else {
            if (state.listed >= ListedPerCode) {
                PreFlightFinding *least = nullptr;
                for (PreFlightFinding &finding : m_list)
                    if (finding.code == code && (!least || finding.score < least->score))
                        least = &finding;
                ++least->count;
                state.last = nullptr;
                if (least->score >= score)
                    return;
                state.last = least;
            } else {
                ++state.listed;
                m_list.emplace_back();
                state.last = &m_list.back();
            }
            state.line = line;
        }
        PreFlightFinding &to = *state.last;
        to.error   = error;
        to.code    = code;
        to.message = message();
        to.layer   = layer;
        to.x       = x;
        to.y       = y;
        to.z       = z;
        to.line    = line;
        to.score   = score;
    }

    void take(std::vector<PreFlightFinding> &to)
    {
        to.insert(to.end(), std::make_move_iterator(m_list.begin()), std::make_move_iterator(m_list.end()));
        m_list.clear();
        m_states.clear();
    }

private:
    struct State { PreFlightFinding *last{ nullptr }; size_t line{ 0 }, listed{ 0 }; };
    std::deque<PreFlightFinding>                m_list;
    std::unordered_map<std::string_view, State> m_states;
};

int cell_of(double x) { return int(x + 65536.) - 65536; }

template<class Visit>
void walk_cells(double x0, double y0, double x1, double y1, Visit &&visit)
{
    int       i = cell_of(x0), j = cell_of(y0);
    const int i1 = cell_of(x1), j1 = cell_of(y1);
    visit(i, j);
    int left = std::abs(i1 - i) + std::abs(j1 - j);
    if (left == 0)
        return;
    const double dx = x1 - x0, dy = y1 - y0;
    const int    si = dx > 0. ? 1 : -1, sj = dy > 0. ? 1 : -1;
    const double ti = std::abs(dx) > Tiny ? 1. / std::abs(dx) : 1e30, tj = std::abs(dy) > Tiny ? 1. / std::abs(dy) : 1e30;
    double       next_i = std::abs(dx) > Tiny ? (dx > 0. ? i + 1 - x0 : x0 - i) * ti : 1e30;
    double       next_j = std::abs(dy) > Tiny ? (dy > 0. ? j + 1 - y0 : y0 - j) * tj : 1e30;
    for (; left > 0; --left) {
        if ((next_i < next_j && i != i1) || j == j1)
            i += si, next_i += ti;
        else
            j += sj, next_j += tj;
        visit(i, j);
    }
}

class Collider
{
public:
    explicit Collider(const Settings &settings)
    {
        const auto [low, high] = settings.bounds({ -50., -50. }, { 500., 500. });
        m_x  = low.x - 20.;
        m_y  = low.y - 20.;
        m_nx = std::clamp(int((high.x - low.x + 40.) / Tile) + 1, 1, 4000);
        m_ny = std::clamp(int((high.y - low.y + 40.) / Tile) + 1, 1, 4000);
        m_top.assign(size_t(m_nx) * m_ny, Empty);
        m_slot.assign(m_top.size(), -1);
    }

    bool any_hot() const { return m_hot > 0; }
    void refine()
    {
        m_fine = true;
        m_peak = Empty;
        m_cells.assign(size_t(m_hot) * Side * Side, Cell{});
    }

    struct Contact { double depth{ 0. }, length{ 0. }, x{ 0. }, y{ 0. }, z{ 0. }; uint32_t line{ 0 }; };

    void lay(double x0, double y0, double z0, double x1, double y1, double z1, double width, uint32_t line, uint32_t path)
    {
        const double top = std::max(z0, z1);
        m_peak           = std::max(m_peak, top);
        if (!m_fine) {
            walk_cells((x0 - m_x) / Tile, (y0 - m_y) / Tile, (x1 - m_x) / Tile, (y1 - m_y) / Tile, [&](int i, int j) {
                float &cell = m_top[this->tile(i, j)];
                cell        = std::max(cell, float(top));
            });
            return;
        }
        const double r = std::max(width / 2. * 0.92, Fine * 0.6), dx = x1 - x0, dy = y1 - y0, length = dx * dx + dy * dy;
        const int    i0 = int(std::floor((std::min(x0, x1) - r - m_x) / Tile)), i1 = int(std::floor((std::max(x0, x1) + r - m_x) / Tile));
        const int    j0 = int(std::floor((std::min(y0, y1) - r - m_y) / Tile)), j1 = int(std::floor((std::max(y0, y1) + r - m_y) / Tile));
        for (int j = std::max(j0, 0); j <= std::min(j1, m_ny - 1); ++j)
            for (int i = std::max(i0, 0); i <= std::min(i1, m_nx - 1); ++i) {
                const int slot = m_slot[size_t(j) * m_nx + i];
                if (slot < 0)
                    continue;
                Cell *cells = m_cells.data() + size_t(slot) * Side * Side;
                for (int b = 0; b < Side; ++b)
                    for (int a = 0; a < Side; ++a) {
                        const double px = m_x + i * Tile + (a + 0.5) * Fine - x0, py = m_y + j * Tile + (b + 0.5) * Fine - y0;
                        const double t = length > 0. ? std::clamp((px * dx + py * dy) / length, 0., 1.) : 0.;
                        const double ex = px - t * dx, ey = py - t * dy;
                        const float  z = float(z0 + t * (z1 - z0));
                        Cell        &cell = cells[b * Side + a];
                        if (ex * ex + ey * ey <= r * r && z >= cell.z)
                            cell = { z, line, path };
                    }
            }
    }

    std::optional<Contact> move(double x0, double y0, double z0, double x1, double y1, double z1, bool bead, uint32_t path)
    {
        const double low = std::min(z0, z1);
        if (low + 0.04 >= m_peak)
            return {};
        if (!m_fine) {
            walk_cells((x0 - m_x) / Tile, (y0 - m_y) / Tile, (x1 - m_x) / Tile, (y1 - m_y) / Tile, [&](int i, int j) {
                for (int b = j - 1; b <= j + 1; ++b)
                    for (int a = i - 1; a <= i + 1; ++a)
                        if (const size_t at = this->tile(a, b); m_top[at] > low + 0.04 && m_slot[at] < 0)
                            m_slot[at] = m_hot++;
            });
            return {};
        }
        static constexpr double Around[5][2] = { { 0., 0. }, { 0.15, 0. }, { -0.15, 0. }, { 0., 0.15 }, { 0., -0.15 } };
        const double length = std::sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
        const int    steps  = std::clamp(int(std::ceil(length / Fine)), 1, 6000);
        const bool   flat   = std::abs(z1 - z0) < Tiny;
        Contact      out;
        for (int s = 0; s <= steps; ++s) {
            const double t = double(s) / steps, x = x0 + (x1 - x0) * t, y = y0 + (y1 - y0) * t, z = z0 + (z1 - z0) * t;
            const Cell  *worst = nullptr;
            double       deep  = 0.04;
            for (int k = 0; k < (bead ? 1 : 5); ++k) {
                const Cell *cell = this->cell(x + Around[k][0], y + Around[k][1]);
                if (cell == nullptr || cell->z - z <= deep || (!flat && cell->path == path))
                    continue;
                deep  = cell->z - z;
                worst = cell;
            }
            if (worst == nullptr)
                continue;
            out.length += length / steps;
            if (deep > out.depth)
                out.depth = deep, out.x = x, out.y = y, out.z = z, out.line = worst->line;
        }
        return out.depth > 0. ? std::make_optional(out) : std::nullopt;
    }

private:
    static constexpr double Tile = 2., Fine = 0.2;
    static constexpr int    Side = 10;
    static constexpr float  Empty = -1e9f;
    struct Cell { float z{ Empty }; uint32_t line{ 0 }, path{ 0 }; };

    size_t tile(int i, int j) const { return size_t(std::clamp(j, 0, m_ny - 1)) * m_nx + std::clamp(i, 0, m_nx - 1); }
    const Cell *cell(double x, double y) const
    {
        const int a = int(std::floor((x - m_x) / Fine)), b = int(std::floor((y - m_y) / Fine));
        if (a < 0 || b < 0 || a >= m_nx * Side || b >= m_ny * Side)
            return nullptr;
        const int slot = m_slot[size_t(b / Side) * m_nx + a / Side];
        return slot < 0 ? nullptr : &m_cells[(size_t(slot) * Side + b % Side) * Side + a % Side];
    }

    double             m_x, m_y, m_peak{ Empty };
    int                m_nx, m_ny, m_hot{ 0 };
    bool               m_fine{ false };
    std::vector<float> m_top;
    std::vector<int>   m_slot;
    std::vector<Cell>  m_cells;
};

class Machine
{
public:
    Machine(const Settings &settings, Collider *collider, bool main) : m_settings(settings), m_collider(collider), m_main(main), m_area(settings.area())
    {
        m_absolute_e = !settings.reprap;
        m_heaters.fill(-1.);
        if (!settings.bed.empty()) {
            const auto [low, high] = settings.bounds({}, {});
            for (double part = 1.; part > 0.1; part *= 0.84) {
                const double cx = (low.x + high.x) / 2., cy = (low.y + high.y) / 2., rx = (high.x - low.x) / 2. * part, ry = (high.y - low.y) / 2. * part;
                m_safe[0] = { cx - rx, cy - ry };
                m_safe[1] = { cx + rx, cy + ry };
                if (part == 1. && settings.bed.size() == 4 && std::abs(this->bed_area() - 4. * rx * ry) < 1e-3)
                    break;
                if (part < 1. && outside(settings.bed, cx - rx, cy - ry) < 0. && outside(settings.bed, cx + rx, cy - ry) < 0. &&
                    outside(settings.bed, cx - rx, cy + ry) < 0. && outside(settings.bed, cx + rx, cy + ry) < 0.)
                    break;
            }
            m_span = std::hypot(high.x - low.x, high.y - low.y);
        }
        m_shift = settings.shift(0);
        m_limit = settings.flow_limit(0);
    }

    std::unique_ptr<Batch> run(const Chunk &chunk)
    {
        m_chunk = &chunk;
        std::vector<LayerPtr> done, before(m_recent.begin(), m_recent.end());
        m_done = &done;
        for (const Token &token : chunk.tokens) {
            m_line = m_lines + token.line;
            if (m_phase == 1 && chunk.from + token.at >= m_settings.body_end) {
                this->end_path();
                m_phase = 2;
            }
            switch (token.op) {
            case Op::Move: this->line_move(token); break;
            case Op::ArcRight:
            case Op::ArcLeft: this->arc_move(token); break;
            case Op::Garbage: this->garbage(token); break;
            case Op::Command: this->command(chunk.line_at(token.at)); break;
            case Op::Layer: this->new_layer(); break;
            case Op::LayerZ:
                if (m_layer)
                    m_layer->z = token.x + m_settings.z_offset, m_layer->declared = true;
                break;
            case Op::Task:
                if (m_layer)
                    m_layer->planned = true;
                break;
            case Op::CurvedStart: m_curving = m_curved = true; break;
            case Op::CurvedEnd: m_curving = false; break;
            case Op::Height:
                m_height = token.x;
                if (m_layer && m_layer->height <= 0.)
                    m_layer->height = token.x;
                break;
            case Op::Width: m_width = token.x; break;
            case Op::Role: m_role = token.role; this->mode_changed(); break;
            case Op::WipeStart: m_wipe = m_wipes = true; break;
            case Op::WipeEnd: m_wipe = false; break;
            case Op::TowerStart: m_tower = true; break;
            case Op::TowerEnd: m_tower = false; this->fresh_all(); break;
            case Op::SkipStart: m_skip = true; break;
            case Op::SkipEnd: m_skip = false; this->fresh_all(); break;
            }
        }
        m_lines += chunk.lines;
        if (chunk.last) {
            this->end_path();
            this->close_layer();
        }
        m_done = nullptr;
        if (done.empty())
            return {};
        auto            batch = std::make_unique<Batch>();
        const LayerPtr &first = done.front();
        const double    floor = first->z - first->height - m_settings.support_gap - m_settings.layer - SupportReach;
        std::copy_if(before.begin(), before.end(), std::back_inserter(batch->before),
                     [&](const LayerPtr &layer) { return layer->z > floor && layer->z < first->z + 0.5; });
        batch->layers = std::move(done);
        return batch;
    }

    void finish()
    {
        this->finish_retraction();
        this->finish_heights();
    }

    bool     low_moves() const { return m_low_moves; }
    bool     curved() const { return m_curved; }
    size_t   moves() const { return m_moves; }
    int      layers() const { return m_layers; }
    Findings findings;

private:
    struct Place { double x{ 0. }, y{ 0. }, z{ 0. }; size_t line{ 0 }; int layer{ 0 }; };
    struct Balance { double left{ 0. }, pulled{ 0. }; Place at; };
    struct Offset { double length{ 0. }, z{ 0. }, wanted{ 0. }, height{ 0. }; Place at; uint32_t path{ 0 }; };
    struct Frame { double base[3], position[3], feed; bool absolute, absolute_e; };
    struct Tool { double pulled{ 0. }, pushed{ 0. }; bool fresh{ true }, firmware{ false }, firmware_used{ false }; };

    double bed_area() const
    {
        double sum = 0.;
        for (size_t i = 0, j = m_settings.bed.size() - 1; i < m_settings.bed.size(); j = i++)
            sum += m_settings.bed[j].x * m_settings.bed[i].y - m_settings.bed[i].x * m_settings.bed[j].y;
        return std::abs(sum) / 2.;
    }

    Place here() const { return { m_at[0] + m_shift.x, m_at[1] + m_shift.y, m_at[2], m_line, m_layers }; }

    template<class Message> void report(bool error, const char *code, double score, const Place &at, Message &&message)
    {
        if (m_main)
            findings.add(error, code, score, at.layer, at.x, at.y, at.z, at.line, message);
    }
    template<class Message> void report(bool error, const char *code, double score, Message &&message)
    {
        if (m_main)
            findings.add(error, code, score, m_layers, m_at[0] + m_shift.x, m_at[1] + m_shift.y, m_at[2], m_line, message);
    }

    bool custom() const { return m_role == Role::Custom || m_role == Role::None || m_skip; }
    bool printing() const { return m_phase == 1 && !this->custom() && !m_tower && !m_change; }
    bool e_absolute() const { return m_absolute_e && (!m_settings.klipper || m_absolute); }
    Tool &tool() { return m_tools[size_t(m_tool)]; }
    double &heater(int tool) { return m_heaters[m_settings.shared_heater && !m_settings.reprap ? 0 : size_t(std::clamp(tool, 0, 63))]; }
    void  mode_changed() { m_modes_checked = m_heat_checked = false; }
    void  fresh_all()
    {
        m_in_bead = false;
        for (Tool &tool : m_tools)
            tool.fresh = true;
        m_pulled_moving = 0;
        this->mode_changed();
    }

    void garbage(const Token &token)
    {
        this->report(true, "malformed_move", 1., [&] { return std::string(m_chunk->line_at(token.at).substr(0, 80)); });
    }

    void new_layer()
    {
        this->end_path();
        this->close_layer();
        if (m_phase == 0) {
            m_phase = 1;
            m_flow_base = m_flow, m_speed_base = m_speed;
            for (Tool &tool : m_tools)
                tool.fresh = true;
        }
        ++m_layers;
        m_layer         = std::make_shared<Layer>();
        m_layer->number = m_layers;
        m_layer->beads.reserve(m_last_size + m_last_size / 8);
        m_height = 0.;
        m_travel.clear();
    }

    void close_layer()
    {
        if (!m_layer)
            return;
        Layer &layer = *m_layer;
        if (!layer.beads.empty()) {
            if (layer.z < 0.)
                layer.z = m_level;
            if (layer.height <= 0.)
                layer.height = m_settings.layer;
            layer.curved = m_curved;
            m_last_size  = layer.beads.size();
            if (!m_recent.empty() && layer.z < m_recent.back()->z - 0.5)
                m_recent.clear();
            if (m_main && !m_settings.tilted) {
                m_recent.push_back(m_layer);
                m_done->push_back(m_layer);
                while (m_recent.front()->z < layer.z - layer.height - m_settings.support_gap - m_settings.layer - SupportReach - 0.5)
                    m_recent.pop_front();
            }
        }
        m_layer.reset();
    }

    void bad_feed(double feed)
    {
        if (feed <= 0.)
            this->report(true, "bad_speed", 1., [] { return std::string("Speed is zero"); });
        else if (feed / 60. > 3000. && m_phase == 1)
            this->report(true, "bad_speed", feed, [&] { return number(feed / 60., "%.0f") + " mm/s"; });
    }

    void line_move(const Token &token)
    {
        double       to[3]    = { m_at[0], m_at[1], m_at[2] };
        const float  given[3] = { token.x, token.y, token.z };
        for (int axis = 0; axis < 3; ++axis)
            if (token.given & (1 << axis))
                to[axis] = (m_absolute ? m_base[axis] : m_at[axis]) + given[axis] * m_unit;
        double push = 0.;
        if (token.given & GivenE)
            push = this->push_of(token.e);
        if (token.given & GivenF) {
            m_feed = token.f * m_unit;
            if (m_feed <= 0. || m_feed > 180000.)
                this->bad_feed(m_feed);
        }
        if (!(token.given & (GivenX | GivenY | GivenZ | GivenE)))
            return;
        const double dx = to[0] - m_at[0], dy = to[1] - m_at[1], dz = to[2] - m_at[2];
        const double flat = std::sqrt(dx * dx + dy * dy), length = dz == 0. ? flat : std::sqrt(flat * flat + dz * dz);
        this->before_move(length, flat, push);
        if (m_phase == 1 && flat > Tiny)
            this->check_place(to[0], to[1], push > Tiny, flat);
        if (m_phase == 1)
            this->check_height(to[2], push > Tiny && flat > Tiny);
        const double net = this->extrude(length, flat, push);
        this->segment(to[0], to[1], to[2], flat, length, push, net);
    }

    double push_of(double e)
    {
        double push;
        if (this->e_absolute()) {
            const double to = e * m_unit + m_base_e;
            push            = to - m_e;
            m_e             = to;
        } else {
            push = e * m_unit;
            m_e += push;
        }
        return push;
    }

    void before_move(double length, double flat, double push)
    {
        ++m_moves;
        if (m_phase == 1 && !m_modes_checked && push > 0. && flat > Tiny && this->printing())
            this->check_modes();
        if (m_phase == 1 && length > 1. && m_feed < 15.)
            this->report(m_feed <= 0., "bad_speed", length, [&] { return m_feed <= 0. ? std::string("No speed was set") : number(m_feed / 60.) + " mm/s for " + number(length) + " mm"; });
    }

    void check_modes()
    {
        m_modes_checked = true;
        if (!m_motors)
            this->report(true, "lost_position", 1., [] { return std::string("Motors were switched off"); });
        if (!m_absolute)
            this->report(true, "wrong_mode", 1., [] { return std::string("Relative XYZ moves were left on"); });
        if (m_unit != 1.)
            this->report(true, "wrong_mode", 1., [] { return std::string("Prints in inches"); });
        if (m_settings.relative_known && this->e_absolute() == m_settings.relative_e)
            this->report(true, "wrong_mode", 1., [&] { return std::string("Extruder is in ") + (m_settings.relative_e ? "absolute" : "relative") + " mode, the file is written for the other"; });
        if (std::abs(m_flow - m_flow_base) > 0.5 || m_flow < 60. || m_flow > 160.)
            this->report(true, "wrong_mode", 1., [&] { return "Flow override left at " + number(m_flow) + "%"; });
        if (std::abs(m_speed - m_speed_base) > 0.5 || m_speed < 40. || m_speed > 250.)
            this->report(false, "wrong_mode", 1., [&] { return "Speed override left at " + number(m_speed) + "%"; });
    }

    double off_bed(double x, double y) const
    {
        x += m_shift.x, y += m_shift.y;
        if (x >= m_safe[0].x && x <= m_safe[1].x && y >= m_safe[0].y && y <= m_safe[1].y)
            return -1.;
        return outside(m_settings.bed, x, y);
    }

    void check_place(double x, double y, bool prints, double flat)
    {
        if (m_settings.tilted)
            return;
        if (m_settings.bed.empty()) {
            if (std::abs(x) > 1500. || std::abs(y) > 1500.)
                this->report(true, "travel_off_bed", 1., [&] { return "Moves to X" + number(x, "%.0f") + " Y" + number(y, "%.0f"); });
            return;
        }
        double off = this->off_bed(x, y);
        if (prints) {
            if (!m_in_bead)
                off = std::max(off, this->off_bed(m_at[0], m_at[1]));
            if (off > 0.2 && (!this->custom() || off > 60.))
                this->report(true, "off_bed", off, [&] { return number(off) + " mm outside the bed"; });
            if (!m_settings.blocked.empty() && !this->custom())
                if (const double in = -outside(m_settings.blocked, x + m_shift.x, y + m_shift.y); in > 0.5)
                    this->report(false, "off_bed", in, [&] { return number(in) + " mm into the blocked corner of the bed"; });
        } else if (off > 0.05 && !this->custom() && !m_change && !m_settings.bambu)
            this->report(m_settings.klipper || off > 60., "travel_off_bed", off, [&] { return number(off) + " mm outside the bed"; });
        else if (flat > m_span * 1.1 + 40.)
            this->report(true, "travel_off_bed", flat, [&] { return "One move of " + number(flat, "%.0f") + " mm"; });
    }

    void check_height(double z, bool prints)
    {
        if (m_settings.tilted)
            return;
        if (m_settings.height > 0. && z > m_settings.height + m_settings.z_offset + (prints ? 0.05 : 1.01))
            this->report(prints, "too_tall", z - m_settings.height, [&] { return "Z " + number(z, "%.2f") + ", the printer stops at " + number(m_settings.height, "%.4g"); });
        if (z < (prints ? 0.02 : -1e-6) && !this->custom())
            this->report(true, "below_bed", 1. - z, [&] { return "Z " + number(z, "%.2f"); });
    }

    void arc_move(const Token &token)
    {
        double      to[3]    = { m_at[0], m_at[1], m_at[2] };
        const float given[3] = { token.x, token.y, token.z };
        for (int axis = 0; axis < 3; ++axis)
            if (token.given & (1 << axis))
                to[axis] = (m_absolute ? m_base[axis] : m_at[axis]) + given[axis] * m_unit;
        const double push = token.given & GivenE ? this->push_of(token.e) : 0.;
        if (token.given & GivenF) {
            m_feed = token.f * m_unit;
            if (m_feed <= 0. || m_feed > 180000.)
                this->bad_feed(m_feed);
        }
        const bool   right = token.op == Op::ArcRight, by_centre = token.given & (GivenI | GivenJ), by_radius = token.given & GivenR;
        const double dx = to[0] - m_at[0], dy = to[1] - m_at[1], dz = to[2] - m_at[2], chord = std::hypot(dx, dy);
        const auto   broken = [&](const char *why) { this->report(true, "bad_arc", 1., [&] { return std::string(why); }); };
        double       cx, cy;
        if (by_centre) {
            cx = m_at[0] + (token.given & GivenI ? token.i * m_unit : 0.);
            cy = m_at[1] + (token.given & GivenJ ? token.j * m_unit : 0.);
            const double r0 = std::hypot(m_at[0] - cx, m_at[1] - cy), r1 = std::hypot(to[0] - cx, to[1] - cy);
            if (r0 < 1e-3)
                return broken("Arc with no radius");
            if (m_phase == 1 && std::abs(r0 - r1) > 0.03)
                broken("Arc ends off its own circle");
        } else if (by_radius && chord > 1e-6) {
            const double r = token.i * m_unit, h2 = r * r - chord * chord / 4.;
            if (h2 < -1e-3)
                broken("Arc radius is too small for its ends");
            const double h = std::sqrt(std::max(0., h2)) * (right != (r < 0.) ? -1. : 1.);
            cx = m_at[0] + dx / 2. - h * dy / chord;
            cy = m_at[1] + dy / 2. + h * dx / chord;
        } else
            return broken("Arc without a centre");
        const double r = std::hypot(m_at[0] - cx, m_at[1] - cy), from = std::atan2(m_at[1] - cy, m_at[0] - cx);
        double       sweep = std::atan2(to[1] - cy, to[0] - cx) - from;
        if (right)
            while (sweep >= -1e-9) sweep -= 2. * Pi;
        else
            while (sweep <= 1e-9) sweep += 2. * Pi;
        if (chord < 1e-6)
            sweep = right ? -2. * Pi : 2. * Pi;
        const double flat = std::abs(sweep) * r, length = std::sqrt(flat * flat + dz * dz);
        const int    n = std::clamp(int(std::ceil(std::abs(sweep) / std::max(0.05, 2. * std::acos(std::max(-1., 1. - 0.01 / std::max(r, 0.011)))))), 1, 360);
        this->before_move(length, flat, push);
        const double net = this->extrude(length, flat, push);
        const double z0  = m_at[2];
        for (int i = 1; i <= n; ++i) {
            const double angle = from + sweep * i / n, x = i == n ? to[0] : cx + r * std::cos(angle), y = i == n ? to[1] : cy + r * std::sin(angle);
            if (m_phase == 1 && (push > Tiny || i == n))
                this->check_place(x, y, push > Tiny, flat / n);
            this->segment(x, y, z0 + dz * i / n, flat / n, length / n, push / n, net / n);
        }
        if (m_phase == 1)
            this->check_height(to[2], push > Tiny);
    }

    void check_heat()
    {
        m_heat_checked = true;
        double target = this->heater(m_tool);
        if (m_settings.bambu)
            target = std::max(target, *std::max_element(m_heaters.begin(), m_heaters.end()));
        if (m_phase != 1 || target < 0.)
            return;
        if (target < 160.) {
            this->report(true, "cold_nozzle", 200. - target, [&] { return target > 0. ? "Extrudes at " + number(target) + " °C" : std::string("Extrudes with the heater off"); });
            return;
        }
        if (!this->printing())
            return;
        double low = 1e9, high = 0.;
        for (const std::vector<double> *values : { &m_settings.hot, &m_settings.first_hot })
            if (const double wanted = Settings::pick(*values, m_tool, 0.); wanted > 0.)
                low = std::min(low, wanted), high = std::max(high, wanted);
        if (const double range = Settings::pick(m_settings.hot_low, m_tool, 0.); range > 0.)
            low = std::min(low, range);
        if (const double range = Settings::pick(m_settings.hot_high, m_tool, 0.); range > 0.)
            high = std::max(high, range);
        if (high > 0. && (target < low - 12. || target > high + 12.))
            this->report(false, "wrong_temperature", std::max(low - target, target - high),
                         [&] { return number(target) + " °C, the filament takes " + number(low) + " to " + number(high) + " °C"; });
    }

    double extrude(double length, double flat, double push)
    {
        if (push == 0.) {
            if (length > Tiny)
                m_in_bead = false;
            if (m_owed > 0.)
                this->settle();
            return 0.;
        }
        Tool      &tool = this->tool();
        const bool bead = push > Tiny && flat > Tiny;
        double     net  = push;
        if (push > Tiny && !m_heat_checked)
            this->check_heat();
        if (bead) {
            if (!m_in_bead) {
                const double before = tool.pulled - tool.pushed;
                if (!tool.fresh && before > 0. && push > before * 0.8)
                    net = std::max(0., push - before);
                this->start_bead(tool);
            }
            if (m_owed > 0.) {
                m_owed_push += push, m_owed_length += length;
                m_owed_wanted += this->wanted_section() * length / m_area;
            }
            const double section = push * m_area / length, limit = 4. * m_settings.nozzle * m_settings.nozzle;
            if (section > limit && (m_settings.klipper || (m_owed <= 0. && !m_curving && section > 1.5 * this->wanted_section())) && push * m_area > limit * m_settings.nozzle && this->printing())
                this->report(true, "extruder_runaway", section / limit, [&] {
                    return "Lays " + number(section) + " mm³ per mm, a " + number(m_settings.nozzle) + " mm nozzle can place " + number(limit);
                });
        } else if (push < 0.) {
            if (m_phase == 2 && m_settings.relative_known && !m_settings.relative_e && this->e_absolute() &&
                length <= Tiny && m_e < m_base_e && m_e - push > m_base_e) {
                const double retract = Settings::pick(m_settings.retract, m_tool, 0.);
                if (retract > 0. && -push > retract + 0.05 && tool.pulled > tool.pushed)
                    this->report(false, "extruder_backward", -push, [&] { return "Pulls back another " + number(-push) + " mm across E0 after the print"; });
            }
            tool.pulled -= push;
            if (flat > Tiny) {
                if (this->printing() && !m_wipe) {
                    if (m_pulled_moving == 0)
                        m_pulled_moving = m_line;
                    if (m_wipes && push < -0.002)
                        this->report(true, "extruder_backward", -push, [&] { return "Pulls back " + number(-push) + " mm while printing"; });
                }
            } else
                m_pulled_moving = 0;
            const double out = tool.pulled - tool.pushed;
            if (this->printing() && out > 40. && out + push <= 40.)
                this->report(true, "extruder_backward", out, [&] { return "Filament pulled back " + number(out) + " mm in total"; });
        } else if (push > 0.) {
            tool.pushed += push;
            m_pulled_moving = 0;
            if (m_settings.klipper && push > 50. && push > Settings::pick(m_settings.retract, m_tool, 0.) + Settings::pick(m_settings.restart, m_tool, 0.) + 1. && m_phase == 1)
                this->report(true, "extruder_runaway", push, [&] { return "Pushes " + number(push) + " mm in one go, Klipper stops at 50"; });
        }
        m_in_bead = bead;
        m_primed  = m_owed > 0.;
        if (m_owed > 0. && (!m_in_bead || m_owed_length >= 2.))
            this->settle();
        return net;
    }

    double wanted_section() const
    {
        const double w = m_width, h = m_height > 0. ? m_height : m_layer ? m_layer->height : 0.;
        if (w <= 0. || h <= 0.)
            return 0.;
        return w > h ? h * (w - h * (1. - Pi / 4.)) : w > 0.95 * h ? Pi * w * w / 4. : w * h;
    }

    void start_bead(Tool &tool)
    {
        const double left = tool.pulled - tool.pushed;
        const bool   plain = !m_tower && !this->custom(), unsure = tool.fresh || !plain;
        if (m_phase == 1) {
            if (tool.firmware)
                this->report(true, "starts_retracted", 1., [] { return std::string("Starts a line after G10 without G11"); });
            if (m_pulled_moving && !unsure && left > 0.002)
                this->report(true, "extruder_backward", left, [&] { return "A line runs with the extruder going backward"; });
            else if (!unsure && m_main && !tool.firmware_used && !m_curving) {
                m_balances.push_back({ left, tool.pulled, this->here() });
                if (left > 0.05)
                    m_owed = left, m_owed_push = m_owed_length = m_owed_wanted = 0.;
            }
            if (!unsure && !tool.firmware_used && m_layer && !m_travel.empty() && Settings::pick(m_settings.retract, m_tool, 0.) > 0.05) {
                const Hop   &first = m_travel.front(), &last = m_travel.back();
                const double distance = std::hypot(last.x1 - first.x0, last.y1 - first.y0);
                const double least = std::max(8., 2. * Settings::pick(m_settings.min_travel, m_tool, 2.));
                if (!m_curved && !m_settings.tilted && !m_settings.vase && m_layer->beads.empty() && m_layer->declared &&
                    distance >= least && std::abs(m_at[2] - m_layer->z) < SameHeight &&
                    std::any_of(m_travel.begin(), m_travel.end(), [&](const Hop &hop) { return hop.z > m_layer->z + SameHeight; }))
                    this->report(false, "missing_retract", distance, { first.x0, first.y0, first.z, first.line, m_layers },
                                 [&] { return "Travels " + number(distance, "%.0f") + " mm lifted to the next layer without pulling the filament back"; });
                else if (distance > 0.001)
                    for (const Hop &hop : m_travel)
                        if (std::hypot(hop.x1 - hop.x0, hop.y1 - hop.y0) >= least)
                            m_layer->open_travel.push_back(hop);
            }
        }
        m_travel.clear();
        tool.pulled = tool.pushed = 0.;
        tool.fresh  = !plain;
        tool.firmware_used = false;
        m_pulled_moving = 0;
    }

    void settle()
    {
        const double extra = m_owed_push - m_owed_wanted;
        if (m_owed_wanted > 0. && extra > 0.6 * m_owed && !m_balances.empty())
            m_balances.back().left -= extra;
        m_owed = 0.;
    }

    void segment(double x, double y, double z, double flat, double length, double push, double net)
    {
        const bool     bead = push > Tiny && flat > Tiny;
        const double   x0 = m_at[0] + m_shift.x, y0 = m_at[1] + m_shift.y, z0 = m_at[2], x1 = x + m_shift.x, y1 = y + m_shift.y;
        const Role     role = m_tower ? Role::Tower : this->custom() ? Role::Custom : m_role;
        if (!bead)
            this->end_path();
        if (m_phase > 0 && !m_settings.tilted) {
            if (std::min(z0, z) + 0.04 < m_peak)
                m_low_moves = true;
            if (m_collider && length > Tiny)
                this->collide(x0, y0, z0, x1, y1, z, bead, push < 0., role);
        }
        if (bead && m_phase == 1 && net > 0.) {
            const double section = net * m_area / length;
            m_peak               = std::max({ m_peak, z0, z });
            if (role != Role::Custom && m_layer) {
                const double h = m_height > 0. ? m_height : m_layer->height > 0. ? m_layer->height : m_settings.layer;
                this->bead(x0, y0, z0, x1, y1, z, flat, length, section, h, role);
                if (m_collider)
                    m_collider->lay(x0, y0, z0, x1, y1, z, std::clamp(section / h + h * (1. - Pi / 4.), 0.1, 5.), uint32_t(m_line), m_path);
            } else if (m_collider)
                m_collider->lay(x0, y0, z0, x1, y1, z, 0.4, uint32_t(m_line), m_path);
        } else if (!bead && m_phase == 1 && flat > Tiny && m_layer && push == 0. && m_main && this->tool().pulled - this->tool().pushed <= 0.002)
            m_travel.push_back({ float(x0), float(y0), float(x1), float(y1), float(z), uint32_t(m_line) });
        m_at[0] = x, m_at[1] = y, m_at[2] = z;
    }

    void bead(double x0, double y0, double z0, double x1, double y1, double z1, double flat, double length, double section, double h, Role role)
    {
        if (role != Role::Tower) {
            const double speed = std::min(m_feed / 60. * m_speed / 100., m_settings.max_speed > 0. ? m_settings.max_speed : 1e9), flow = section * speed;
            if (flow > m_limit * 1.25 + 0.6) {
                m_over += section * length;
                if (flow > m_over_peak && length > 0.05)
                    m_over_peak = flow, m_over_at = { x1, y1, z1, m_line, m_layers };
            }
            const double round  = role == Role::Bridge || role == Role::Overhang ? 0.3 * Pi * m_settings.nozzle * m_settings.nozzle : 0.;
            const double declared = this->wanted_section(), wanted = std::max(declared, round);
            if (declared > 0. && section > 2.2 * wanted && section * length > 0.05 && !m_primed && !m_curving) {
                m_fat += (section - wanted) * length;
                if (section / wanted > m_fat_peak && length > 0.03)
                    m_fat_peak = section / wanted, m_fat_at = { x1, y1, z1, m_line, m_layers };
            }
        }
        if (!m_main)
            return;
        const bool level = std::abs(z1 - z0) < 1e-6;
        if (level)
            m_level = z1;
        Layer &layer = *m_layer;
        if (!level && !m_settings.vase && layer.declared && (std::max(z0, z1) > layer.z + 0.02 || std::min(z0, z1) < layer.z - 1.05 * std::max(h, layer.height) - 0.02)) {
            m_curved_length += flat;
            m_curved = m_curved || m_curved_length > 2.;
        }
        if (!level && (m_slopes.empty() || m_slopes.back() != m_path))
            m_slopes.push_back(m_path);
        if (!m_curved && !m_settings.vase && !m_settings.tilted && role != Role::Tower && level && layer.declared)
            this->check_level(x1, y1, z1, flat, h, role);
        const double width = role == Role::Bridge ? std::sqrt(4. * section / Pi) : section / h + h * (1. - Pi / 4.);
        layer.beads.push_back({ float(x0), float(y0), float(x1), float(y1), float(section), float(h), float(std::clamp(width, 0.1, 2.4 * m_settings.nozzle)),
                                uint32_t(m_line), m_path, role, level && (!layer.declared || std::abs(z1 - layer.z) < SameHeight) });
    }

    bool meant(const Layer &layer, double z, double h, Role role) const
    {
        const double off = z - layer.z;
        if (m_height > 0. && std::abs(m_height - layer.height) > 0.01)
            return true;
        return (layer.planned && std::abs(off) < 0.6 * h) || (m_settings.contoured && off < 0.) || (m_settings.raised && off > 0. && off < 0.6 * h) ||
               (role == Role::Sparse && off > 0. && off < h);
    }

    void check_level(double x, double y, double z, double flat, double h, Role role)
    {
        m_level_length += flat;
        const double wanted = m_layer->z;
        if (std::abs(z - wanted) < SameHeight || this->meant(*m_layer, z, h, role)) {
            this->end_offset();
            return;
        }
        m_off_length += flat;
        if (m_offset.length > 0. && std::abs(m_offset.z - z) > 1e-6)
            this->end_offset();
        if (m_offset.length == 0.)
            m_offset = { 0., z, wanted, h, { x, y, z, m_line, m_layers }, m_path };
        m_offset.length += flat;
    }

    void end_offset()
    {
        if (m_offset.length > 0.25 && m_offsets.size() < 100000)
            m_offsets.push_back(m_offset);
        m_offset.length = 0.;
    }

    void end_path()
    {
        ++m_path;
        if (m_offset.length > 0.)
            this->end_offset();
        if (m_over > 0.5)
            this->report(m_over_peak > 1.6 * m_limit || m_over > 2., "flow_spike", m_over_peak / m_limit, m_over_at,
                         [&] { return number(m_over_peak) + " mm³/s, the filament limit is " + number(m_limit); });
        if (m_fat > 0.3)
            this->report(true, "flow_spike", m_fat_peak, m_fat_at, [&] { return "Line holds " + number(m_fat_peak) + " times its plastic"; });
        m_over = m_over_peak = m_fat = m_fat_peak = 0.;
    }

    void collide(double x0, double y0, double z0, double x1, double y1, double z1, bool bead, bool pull, Role role)
    {
        const std::optional<Collider::Contact> hit = m_collider->move(x0, y0, z0, x1, y1, z1, bead, m_path);
        if (!hit || hit->depth < 0.15 || hit->length < 0.25 || (hit->depth < 0.25 && hit->length < 0.6))
            return;
        const double h = m_height > 0. ? m_height : m_settings.layer;
        if ((bead || pull) && (role == Role::Custom || hit->depth <= 0.6 * h || (std::abs(z1 - z0) > 1e-6 && hit->depth <= 1.05 * h)))
            return;
        if (!bead && ((m_settings.scarf && hit->depth <= 1.05 * h) || (role == Role::Custom && hit->depth < 0.3)))
            return;
        findings.add(m_phase == 1, "nozzle_hits_print", hit->depth, m_layers, hit->x, hit->y, hit->z, m_line, [&] {
            return number(hit->depth, "%.2f") + " mm into printed plastic for " + number(std::max(hit->length, 0.1), "%.1f") + " mm" + (m_phase == 2 ? ", after the print" : "");
        });
    }

    void finish_retraction()
    {
        std::vector<double> usual, pulls;
        for (const Balance &balance : m_balances)
            if (balance.pulled > 0.01) {
                usual.push_back(balance.left);
                pulls.push_back(balance.pulled);
            }
        const auto middle = [](std::vector<double> &values) {
            std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
            return values[values.size() / 2];
        };
        double       typical   = usual.size() >= 8 ? middle(usual) : -Settings::pick(m_settings.restart, 0, 0.);
        const double pull      = pulls.empty() ? Settings::pick(m_settings.retract, 0, 0.8) : middle(pulls);
        const double tolerance = std::max(0.05, 0.12 * pull);
        if (std::abs(typical) < 0.005)
            typical = 0.;
        for (const Balance &balance : m_balances) {
            const double left = balance.left - (balance.pulled > 0.01 ? typical : 0.);
            if (left > tolerance)
                this->report(true, "starts_retracted", left, balance.at, [&] { return number(left) + " mm of filament still pulled back"; });
            else if (left < -tolerance) {
                const double blob = -left * m_area;
                this->report(blob > 0.35 || -left > 0.5 * pull, "blob", blob, balance.at, [&] { return number(blob) + " mm³ pushed out before the line starts"; });
            }
        }
    }

    void finish_heights()
    {
        if (m_curved || m_level_length <= 0. || m_off_length > 0.3 * m_level_length)
            return;
        for (const Offset &offset : m_offsets) {
            const double off  = offset.z - offset.wanted;
            const auto   from = std::lower_bound(m_slopes.begin(), m_slopes.end(), offset.path > 2 ? offset.path - 2 : 0);
            const bool   nearby = from != m_slopes.end() && *from <= offset.path + 2;
            const bool   same = std::binary_search(m_slopes.begin(), m_slopes.end(), offset.path);
            if ((same || (offset.length < 1. && nearby)) && off < 0. && -off < 1.05 * std::max(offset.height, m_settings.layer))
                continue;
            this->report(true, "wrong_height", std::abs(off), offset.at, [&] {
                return "Prints " + number(std::abs(off), "%.2f") + " mm " + (off > 0. ? "above" : "below") + " its layer for " + number(offset.length, "%.1f") + " mm";
            });
        }
    }

    void set_heater(int tool, double target)
    {
        this->heater(tool) = target;
        m_heat_checked     = false;
    }

    void select_tool(int tool)
    {
        if (tool < 0 || tool > 63 || (m_settings.bambu && tool >= 100))
            return;
        if (tool != m_tool) {
            m_tools[size_t(tool)].fresh  = true;
            m_tools[size_t(tool)].pulled = m_tools[size_t(tool)].pushed = 0.;
            if (m_settings.shared_heater)
                m_tools[size_t(m_tool)].fresh = true;
            m_pulled_moving = 0;
        }
        this->end_path();
        m_tool  = tool;
        m_shift = m_settings.shift(tool);
        m_limit = m_settings.flow_limit(tool);
        this->mode_changed();
    }

    Frame frame() const { return { { m_base[0], m_base[1], m_base[2] }, { m_at[0], m_at[1], m_at[2] }, m_feed, m_absolute, m_absolute_e }; }

    void macro(std::string_view text)
    {
        const size_t      split = std::min(text.find_first_of(" \t"), text.size());
        const std::string name = upper(text.substr(0, split)), rest = upper(text.substr(split));
        const auto        value = [&rest](std::string_view key, double fallback) {
            const size_t at = rest.find(std::string(key) + "=");
            return at == std::string::npos ? fallback : std::strtod(rest.c_str() + at + key.size() + 1, nullptr);
        };
        if (name == "SAVE_GCODE_STATE")
            m_saved[rest] = this->frame();
        else if (name == "RESTORE_GCODE_STATE") {
            for (const auto &[key, saved] : m_saved)
                if (starts(rest, key)) {
                    for (int axis = 0; axis < 3; ++axis) {
                        m_base[axis] = saved.base[axis];
                        if (value("MOVE", 0.) == 1.)
                            m_at[axis] = saved.position[axis];
                    }
                    m_absolute = saved.absolute, m_absolute_e = saved.absolute_e, m_feed = saved.feed;
                }
            this->mode_changed();
        } else if (name == "SET_GCODE_OFFSET") {
            if (m_phase == 1 && !this->custom())
                for (const char *key : { " Z", " Z_ADJUST", " X", " Y" })
                    if (std::abs(value(key, 0.)) > 1e-6)
                        this->report(true, "lost_position", 1., [&] { return "Shifts the print while printing:" + rest.substr(0, 60); });
        } else if (name == "SET_HEATER_TEMPERATURE") {
            if (const size_t at = rest.find("HEATER=EXTRUDER"); at != std::string::npos)
                this->set_heater(std::atoi(rest.c_str() + at + 15), value("TARGET", 0.));
        } else if (name == "ACTIVATE_EXTRUDER") {
            if (const size_t at = rest.find("EXTRUDER=EXTRUDER"); at != std::string::npos)
                this->select_tool(std::atoi(rest.c_str() + at + 17));
        } else if (m_phase == 0) {
            m_heaters.fill(-1.);
        } else if (!has(name, "LAYER"))
            this->fresh_all();
    }

    void command(std::string_view text)
    {
        if (text.empty())
            return;
        const char kind = text[0];
        if ((kind != 'G' && kind != 'M' && kind != 'T') || text.size() < 2 || (!digit(text[1]) && !(kind == 'T' && text[1] == '-'))) {
            this->macro(text);
            return;
        }
        const int id = std::atoi(std::string(text.substr(1, 8)).c_str());
        if (kind == 'T') {
            this->select_tool(id);
            return;
        }
        const auto word = [&text](char key, double &value) {
            for (size_t at = text.find(' '); at != std::string_view::npos && at + 1 < text.size(); at = text.find(' ', at + 1))
                if ((text[at + 1] & ~32) == key) {
                    const char *from = text.data() + at + 2;
                    return read_number(from, text.data() + text.size(), value);
                }
            return false;
        };
        double value = 0.;
        if (kind == 'G')
            switch (id) {
            case 10:
            case 11:
                if (m_settings.reprap && (word('P', value) || word('L', value))) {
                    double target = 0.;
                    if (word('S', target))
                        this->set_heater(int(value), target);
                    return;
                }
                this->tool().firmware      = id == 10;
                this->tool().firmware_used = true;
                m_in_bead             = false;
                m_travel.clear();
                return;
            case 20: m_unit = 25.4; this->mode_changed(); return;
            case 21: m_unit = 1.; this->mode_changed(); return;
            case 28: {
                if (this->printing())
                    this->report(true, "lost_position", 1., [] { return std::string("Homes in the middle of the print"); });
                const bool x = has(text, "X"), y = has(text, "Y"), z = has(text, "Z"), all = !x && !y && !z;
                for (int axis = 0; axis < 3; ++axis)
                    if (all || (axis == 0 ? x : axis == 1 ? y : z)) {
                        m_base[axis] = 0.;
                        m_at[axis]   = axis == 2 || m_settings.bed.empty() ? 0. : axis == 0 ? m_safe[0].x : m_safe[0].y;
                    }
                return;
            }
            case 90:
            case 91:
                m_absolute = id == 90;
                if (m_settings.marlin2)
                    m_absolute_e = m_absolute;
                this->mode_changed();
                return;
            case 92: {
                bool any = false;
                if (word('E', value))
                    m_base_e = m_e - value * m_unit, any = true;
                for (int axis = 0; axis < 3; ++axis)
                    if (word("XYZ"[axis], value)) {
                        const double base = m_at[axis] - value * m_unit;
                        if (m_phase == 1 && std::abs(base - m_base[axis]) > 1e-6 && !this->custom())
                            this->report(true, "lost_position", std::abs(base - m_base[axis]),
                                         [&] { return std::string(1, "XYZ"[axis]) + " shifts by " + number(base - m_base[axis]) + " mm"; });
                        m_base[axis] = base, any = true;
                    }
                if (!any) {
                    m_base_e = m_e;
                    std::copy(m_at, m_at + 3, m_base);
                }
                return;
            }
            case 9111: m_heaters.fill(-1.); return;
            default: return;
            }
        switch (id) {
        case 17: m_motors = true; this->mode_changed(); return;
        case 18:
        case 84:
            if ((word('S', value) && value > 0.) || ((has(text, "E") || has(text, "Z")) && !has(text, "X") && !has(text, "Y")))
                return;
            if (m_phase == 1 && !this->custom() && !m_change)
                m_motors = false, this->mode_changed();
            return;
        case 82:
        case 83: m_absolute_e = id == 82; this->mode_changed(); return;
        case 104:
        case 109: {
            double tool = m_tool;
            if (!word('S', value) && !word('R', value))
                return;
            word('T', tool);
            if (value > 350.)
                this->report(true, "wrong_temperature", value, [&] { return "Nozzle set to " + number(value, "%.0f") + " °C"; });
            if (tool >= 0. && tool < 64. && !(m_phase == 0 && m_settings.shared_heater && int(tool) >= m_settings.filaments))
                this->set_heater(int(tool), value);
            return;
        }
        case 140:
        case 190:
            if ((word('S', value) || word('R', value)) && value > 150.)
                this->report(true, "wrong_temperature", value, [&] { return "Bed set to " + number(value, "%.0f") + " °C"; });
            return;
        case 220:
            if (word('S', value))
                m_speed = value, this->mode_changed();
            return;
        case 221:
            if (word('S', value))
                m_flow = value, this->mode_changed();
            return;
        case 620:
        case 621:
            if (m_settings.bambu && has(text, "A") && word('S', value) && value < 64.) {
                m_change = id == 620;
                if (id == 621)
                    this->fresh_all();
            }
            return;
        case 98:
            if (m_phase == 0)
                m_heaters.fill(-1.);
            return;
        case 600:
        case 701:
        case 702: this->fresh_all(); return;
        default: return;
        }
    }

    const Settings          &m_settings;
    Collider                *m_collider;
    const bool               m_main;
    const double             m_area;
    const Chunk             *m_chunk{ nullptr };
    std::vector<LayerPtr>   *m_done{ nullptr };
    std::array<Point, 2>     m_safe{};
    double                   m_span{ 1e9 };
    Point                    m_shift;
    double                   m_limit{ 0. };

    double m_at[3]{ 0., 0., 0. }, m_base[3]{ 0., 0., 0. }, m_e{ 0. }, m_base_e{ 0. }, m_unit{ 1. }, m_feed{ 0. }, m_flow{ 100. }, m_speed{ 100. };
    double m_flow_base{ 100. }, m_speed_base{ 100. }, m_width{ 0. }, m_height{ 0. },  m_peak{ -1e9 }, m_level{ 0. };
    bool   m_absolute{ true }, m_absolute_e{ true }, m_motors{ true };
    bool   m_wipe{ false }, m_wipes{ false }, m_tower{ false }, m_skip{ false }, m_change{ false }, m_in_bead{ false }, m_primed{ false };
    bool   m_modes_checked{ false }, m_heat_checked{ false }, m_low_moves{ false }, m_curved{ false }, m_curving{ false };
    Role   m_role{ Role::None };
    int    m_tool{ 0 }, m_phase{ 0 }, m_layers{ 0 };
    size_t m_lines{ 0 }, m_line{ 0 }, m_moves{ 0 }, m_last_size{ 0 }, m_pulled_moving{ 0 };
    uint32_t m_path{ 0 };

    std::array<Tool, 64>         m_tools;
    std::array<double, 64>       m_heaters;
    std::map<std::string, Frame> m_saved;

    double               m_owed{ 0. }, m_owed_push{ 0. }, m_owed_length{ 0. }, m_owed_wanted{ 0. };
    double               m_over{ 0. }, m_over_peak{ 0. }, m_fat{ 0. }, m_fat_peak{ 0. }, m_curved_length{ 0. }, m_level_length{ 0. }, m_off_length{ 0. };
    Place                m_over_at, m_fat_at;
    Offset               m_offset;
    std::vector<Offset>  m_offsets;
    std::vector<Balance> m_balances;
    std::vector<uint32_t> m_slopes;
    std::vector<Hop>     m_travel;

    std::shared_ptr<Layer> m_layer;
    std::deque<LayerPtr>   m_recent;
};

void grow(const Bits &from, Bits &to)
{
    to.reset(from.nx, from.ny);
    for (int j = 0; j < from.ny; ++j) {
        const uint64_t *row = from.words.data() + size_t(j) * from.stride;
        for (int k = 0; k < from.stride; ++k) {
            const uint64_t wide = row[k] | row[k] << 1 | row[k] >> 1 | (k > 0 ? row[k - 1] >> 63 : 0) | (k + 1 < from.stride ? row[k + 1] << 63 : 0);
            if (wide == 0)
                continue;
            for (int r = std::max(j - 1, 0); r <= std::min(j + 1, from.ny - 1); ++r)
                to.words[size_t(r) * to.stride + k] |= wide;
        }
    }
}

class Footprint
{
public:
    static constexpr double Cell = 2.;

    explicit Footprint(const Settings &settings)
    {
        const auto [low, high] = settings.bounds({ 0., 0. }, { 500., 500. });
        m_x = low.x, m_y = low.y;
        m_nx = std::clamp(int((high.x - low.x) / Cell) + 1, 1, 2000);
        m_ny = std::clamp(int((high.y - low.y) / Cell) + 1, 1, 2000);
        m_cells.resize(size_t(m_nx) * m_ny);
    }

    void add(const Bead &bead, double z, bool on_bed)
    {
        const double length = bead.length();
        const int    steps  = std::max(1, int(length / (on_bed ? 1. : 2. * Cell)));
        for (int s = 0; s < steps; ++s) {
            const double t = (s + 0.5) / steps, x = bead.x0 + (bead.x1 - bead.x0) * t, y = bead.y0 + (bead.y1 - bead.y0) * t;
            float       &top = m_cells[this->at(x, y)];
            top              = std::max(top, float(z));
            if (on_bed)
                m_base.push_back({ x, y, bead.width * length / steps });
        }
    }

    void merge(const Footprint &other)
    {
        for (size_t k = 0; k < m_cells.size(); ++k)
            m_cells[k] = std::max(m_cells[k], other.m_cells[k]);
        m_base.insert(m_base.end(), other.m_base.begin(), other.m_base.end());
    }

    void check(Findings &findings) const
    {
        std::vector<int> part(m_cells.size(), -1), stack;
        struct Part { double top{ 0. }; std::vector<Foot> base; };
        std::vector<Part> parts;
        for (size_t seed = 0; seed < m_cells.size(); ++seed) {
            if (m_cells[seed] <= 0.f || part[seed] >= 0)
                continue;
            const int id = int(parts.size());
            parts.emplace_back();
            stack.assign(1, int(seed));
            part[seed] = id;
            while (!stack.empty()) {
                const int k = stack.back(), i = k % m_nx, j = k / m_nx;
                stack.pop_back();
                Part &to = parts.back();
                to.top = std::max(to.top, double(m_cells[size_t(k)]));
                for (int b = std::max(j - 1, 0); b <= std::min(j + 1, m_ny - 1); ++b)
                    for (int a = std::max(i - 1, 0); a <= std::min(i + 1, m_nx - 1); ++a)
                        if (const size_t next = size_t(b) * m_nx + a; part[next] < 0 && m_cells[next] > 0.f)
                            part[next] = id, stack.push_back(int(next));
            }
        }
        for (const Foot &foot : m_base)
            if (const int id = part[this->at(foot.x, foot.y)]; id >= 0)
                parts[size_t(id)].base.push_back(foot);
        for (const Part &item : parts) {
            if (item.top < 30. || item.base.empty())
                continue;
            double area = 0., x = 0., y = 0., xx = 0., yy = 0., xy = 0.;
            for (const Foot &foot : item.base)
                area += foot.area, x += foot.area * foot.x, y += foot.area * foot.y;
            x /= area, y /= area;
            for (const Foot &foot : item.base)
                xx += foot.area * (foot.x - x) * (foot.x - x), yy += foot.area * (foot.y - y) * (foot.y - y), xy += foot.area * (foot.x - x) * (foot.y - y);
            const double least = (xx + yy) / 2. - std::hypot((xx - yy) / 2., xy), angle = 0.5 * std::atan2(2. * xy, xx - yy) + Pi / 2.;
            double       reach = 0.2;
            for (const Foot &foot : item.base)
                reach = std::max(reach, std::abs((foot.x - x) * std::cos(angle) + (foot.y - y) * std::sin(angle)) + 0.2);
            const double peel = item.top * SideForce / ((least + area * 0.013) / reach);
            if (peel < PeelStrength)
                continue;
            findings.add(false, "may_tip_over", peel, 1, x, y, 0., 0, [&] {
                return number(item.top, "%.0f") + " mm tall on " + number(area, "%.0f") + " mm² of bed contact, " + number(2. * reach, "%.1f") + " mm wide";
            });
        }
    }

private:
    struct Foot { double x, y, area; };
    static constexpr double SideForce = 1., PeelStrength = 1.;

    size_t at(double x, double y) const
    {
        return size_t(std::clamp(int((y - m_y) / Cell), 0, m_ny - 1)) * m_nx + std::clamp(int((x - m_x) / Cell), 0, m_nx - 1);
    }

    double             m_x, m_y;
    int                m_nx, m_ny;
    std::vector<float> m_cells;
    std::vector<Foot>  m_base;
};

class LayerProver
{
public:
    LayerProver(const Settings &settings, Footprint &footprint, Findings &findings)
        : m_settings(settings), m_footprint(footprint), m_findings(findings), m_cell(std::clamp(settings.nozzle, 0.4, 1.2)), m_gap(std::max(0.35, settings.support_gap + settings.layer + 0.05))
    {
        const auto [low, high] = settings.bounds({ -300., -300. }, { 600., 600. });
        m_x  = low.x - 3. * m_cell;
        m_y  = low.y - 3. * m_cell;
        m_nx = std::clamp(int((high.x - low.x) / m_cell) + 7, 1, 8000);
        m_ny = std::clamp(int((high.y - low.y) / m_cell) + 7, 1, 8000);
    }

    void run(const Batch &batch)
    {
        std::deque<LayerPtr> &below = m_below;
        below.assign(batch.before.begin(), batch.before.end());
        for (const LayerPtr &layer : batch.layers) {
            const double bottom = layer->z - layer->height;
            const bool   on_bed = bottom <= 0.05 + m_settings.z_offset;
            for (const Bead &bead : layer->beads)
                if (bead.role != Role::Skirt && bead.role != Role::Iron)
                    m_footprint.add(bead, layer->z, on_bed);
            const Bits &now = this->raster(*layer);
            if (!layer->curved) {
                if (!on_bed && !m_settings.vase) {
                    m_under.reset(m_nx, m_ny);
                    for (const LayerPtr &under : below)
                        if (under->z > bottom - m_gap && under->z < bottom + 0.05)
                            m_under.add(this->raster(*under));
                    grow(m_under, m_reach);
                    this->floating(*layer, now);
                }
                this->doubled(*layer);
                if (!layer->open_travel.empty())
                    this->stringing(*layer, now, on_bed);
            }
            while (!below.empty() && (below.front()->z < bottom - m_gap - SupportReach || below.front()->z > layer->z + 0.5))
                below.pop_front();
            below.push_back(layer);
        }
    }

private:
    double across(double x) const { return std::clamp((x - m_x) / m_cell, 0., m_nx - 0.01); }
    double along(double y) const { return std::clamp((y - m_y) / m_cell, 0., m_ny - 0.01); }

    template<class Visit> void cells(double x0, double y0, double x1, double y1, Visit &&visit) const
    {
        walk_cells(this->across(x0), this->along(y0), this->across(x1), this->along(y1), visit);
    }

    const Bits &raster(const Layer &layer) const
    {
        const auto draw = [&] {
            layer.cells.reset(m_nx, m_ny);
            for (const Bead &bead : layer.beads)
                this->cells(bead.x0, bead.y0, bead.x1, bead.y1, [&layer](int i, int j) { layer.cells.set(i, j); });
        };
        std::call_once(layer.rastered, draw);
        return layer.cells;
    }

    static bool tested(const Bead &bead) { return bead.level && (is_part(bead.role) || bead.role == Role::Support); }

    void floating(const Layer &layer, const Bits &now)
    {
        m_seen.nx = 0;
        const std::vector<Bead> &beads = layer.beads;
        for (size_t from = 0; from < beads.size();) {
            size_t to   = from;
            bool   held = false;
            for (; to < beads.size() && beads[to].path == beads[from].path; ++to)
                if (!held)
                    held = !tested(beads[to]) || this->touches(beads[to]);
            if (!held)
                this->island(layer, now, from);
            from = to;
        }
    }

    bool touches(const Bead &bead) const
    {
        bool found = false;
        this->cells(bead.x0, bead.y0, bead.x1, bead.y1, [&](int i, int j) { found = found || m_reach.get(i, j); });
        return found;
    }

    void island(const Layer &layer, const Bits &now, size_t first)
    {
        const Bead &start = layer.beads[first];
        const int   i0 = int(this->across(start.x0)), j0 = int(this->along(start.y0));
        if (m_seen.nx == 0)
            m_seen.reset(m_nx, m_ny), m_held.reset(m_nx, m_ny);
        if (m_seen.get(i0, j0))
            return;
        std::vector<std::pair<int, int>> found{ { i0, j0 } };
        m_seen.set(i0, j0);
        bool held = false;
        for (size_t at = 0; at < found.size() && !held; ++at) {
            const auto [i, j] = found[at];
            held              = m_reach.get(i, j);
            for (int b = j - 2; b <= j + 2; ++b)
                for (int a = i - 2; a <= i + 2; ++a)
                    if (now.inside(a, b) && now.get(a, b)) {
                        held = held || m_held.get(a, b);
                        if (!m_seen.get(a, b))
                            m_seen.set(a, b), found.emplace_back(a, b);
                    }
        }
        if (held)
            for (const auto &[i, j] : found)
                m_held.set(i, j);
        const bool support = start.role == Role::Support;
        if (held || (support && this->near_part(found, layer.z - layer.height)))
            return;
        std::sort(found.begin(), found.end());
        double length = 0., x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
        for (size_t k = first; k < layer.beads.size(); ++k) {
            const Bead &bead = layer.beads[k];
            if (!tested(bead) || !std::binary_search(found.begin(), found.end(), std::make_pair(int(this->across(bead.x0)), int(this->along(bead.y0)))))
                continue;
            length += bead.length();
            x0 = std::min<double>({ x0, bead.x0, bead.x1 }), x1 = std::max<double>({ x1, bead.x0, bead.x1 });
            y0 = std::min<double>({ y0, bead.y0, bead.y1 }), y1 = std::max<double>({ y1, bead.y0, bead.y1 });
        }
        if (length < (support ? 20. : 5.))
            return;
        m_findings.add(!support, "floating", length, layer.number, (x0 + x1) / 2., (y0 + y1) / 2., layer.z, start.line, [&] {
            return number(length, "%.0f") + " mm of " + (support ? "support" : "lines") + " with nothing under them, " + number(x1 - x0, "%.1f") + " × " + number(y1 - y0, "%.1f") + " mm";
        });
    }

    bool near_part(const std::vector<std::pair<int, int>> &found, double bottom) const
    {
        for (const LayerPtr &under : m_below)
            if (under->z > bottom - SupportReach && under->z < bottom + 0.05) {
                const Bits &cells = this->raster(*under);
                for (const auto &[i, j] : found)
                    for (int b = j - 3; b <= j + 3; ++b)
                        for (int a = i - 3; a <= i + 3; ++a)
                            if (cells.inside(a, b) && cells.get(a, b))
                                return true;
            }
        return false;
    }

    struct Seg
    {
        float    x, y, ux, uy, length, width, section, height;
        uint32_t bead;
    };

    struct Spot { double x, y, extra, length, ratio; uint32_t line, other; };

    void doubled(const Layer &layer)
    {
        m_segs.clear();
        for (size_t k = 0; k < layer.beads.size(); ++k) {
            const Bead &bead = layer.beads[k];
            if (!is_part(bead.role) || !bead.level)
                continue;
            const float dx = bead.x1 - bead.x0, dy = bead.y1 - bead.y0, length = dx * dx + dy * dy;
            if (length < 0.55f * 0.55f)
                continue;
            const float l = std::sqrt(length);
            m_segs.push_back({ bead.x0, bead.y0, dx / l, dy / l, l, bead.width, bead.section, bead.height, uint32_t(k) });
        }
        if (m_segs.size() < 2)
            return;
        constexpr double Pitch = 2.;
        const int        nx = int(m_nx * m_cell / Pitch) + 2, ny = int(m_ny * m_cell / Pitch) + 2;
        const auto       visit = [&](const Seg &seg, auto &&to) {
            walk_cells((seg.x - m_x) / Pitch, (seg.y - m_y) / Pitch, (seg.x + seg.ux * seg.length - m_x) / Pitch, (seg.y + seg.uy * seg.length - m_y) / Pitch,
                       [&](int i, int j) { to(size_t(std::clamp(j, 0, ny - 1)) * nx + std::clamp(i, 0, nx - 1)); });
        };
        m_first.assign(size_t(nx) * ny + 1, 0);
        for (const Seg &seg : m_segs)
            visit(seg, [&](size_t cell) { ++m_first[cell + 1]; });
        std::partial_sum(m_first.begin(), m_first.end(), m_first.begin());
        m_index.resize(m_first.back());
        m_fill.assign(m_first.begin(), m_first.end() - 1);
        for (size_t k = 0; k < m_segs.size(); ++k)
            visit(m_segs[k], [&](size_t cell) { m_index[m_fill[cell]++] = uint32_t(k); });
        m_stamp.assign(m_segs.size(), uint32_t(-1));
        for (size_t k = 0; k < m_segs.size(); ++k)
            visit(m_segs[k], [&](size_t cell) {
                for (uint32_t at = m_first[cell]; at < m_first[cell + 1] && m_index[at] < k; ++at) {
                    const uint32_t other = m_index[at];
                    if (m_stamp[other] == k)
                        continue;
                    m_stamp[other] = uint32_t(k);
                    const float sine = m_segs[other].ux * m_segs[k].uy - m_segs[other].uy * m_segs[k].ux;
                    if (std::abs(sine) <= 0.12f)
                        this->pair(layer, m_segs[k], m_segs[other], sine);
                }
            });
        this->report_doubled(layer);
    }

    void pair(const Layer &layer, const Seg &s, const Seg &t, double sine)
    {
        const double limit = std::min(0.18, 0.43 * std::min(s.width, t.width));
        const double dx = s.x - t.x, dy = s.y - t.y, off = t.ux * dy - t.uy * dx;
        if (std::abs(off) > limit + std::abs(sine) * s.length)
            return;
        const double along = dx * t.ux + dy * t.uy, cosine = s.ux * t.ux + s.uy * t.uy;
        double       a = 0., b = s.length;
        const auto   clip = [&](double at, double slope, double low, double high) {
            if (std::abs(slope) < 1e-9)
                return at >= low && at <= high;
            double from = (low - at) / slope, to = (high - at) / slope;
            if (from > to)
                std::swap(from, to);
            a = std::max(a, from), b = std::min(b, to);
            return b > a;
        };
        if (!clip(off, sine, -limit, limit) || !clip(along, cosine, 0., t.length) || b - a < 0.55)
            return;
        const Bead  &sb = layer.beads[s.bead], &tb = layer.beads[t.bead];
        const double middle = (a + b) / 2., apart = std::abs(off + sine * middle), length = b - a, h = std::max(s.height, t.height);
        const double width = std::max(s.width, t.width) + std::max(0., apart - std::abs(s.width - t.width) / 2.);
        const double ratio = (s.section + t.section) / std::max(0.001, (width - (1. - Pi / 4.) * std::min(s.height, t.height)) * h);
        const auto   share = [this](const Seg &seg) { return seg.section / (seg.height * std::max(0.08, m_settings.nozzle - 0.2146 * seg.height)); };
        if (ratio < 1.28 || share(s) + share(t) < 1.5)
            return;
        const bool mixed = (is_wall(sb.role) && is_fill(tb.role)) || (is_fill(sb.role) && is_wall(tb.role));
        const bool bridge = sb.role == Role::Bridge || tb.role == Role::Bridge;
        bool       strong = length >= 5. || (mixed && length > 3. && ratio >= 1.32 && apart < 0.1);
        if (mixed && bridge && apart > 0.125)
            strong = false;
        if (sb.path == tb.path && is_wall(sb.role) && is_wall(tb.role) && length >= 1.6 && ratio >= 1.65)
            strong = true;
        if (!strong)
            return;
        const double extra = std::min(s.section, t.section) * length * std::min(1., ratio - 1.);
        m_spots.push_back({ s.x + s.ux * middle, s.y + s.uy * middle, extra, length, ratio, sb.line, tb.line });
    }

    void report_doubled(const Layer &layer)
    {
        std::vector<size_t> open(m_spots.size());
        std::iota(open.begin(), open.end(), size_t(0));
        while (!open.empty()) {
            std::vector<size_t> pile{ open.back() };
            open.pop_back();
            for (size_t at = 0; at < pile.size(); ++at)
                for (size_t k = open.size(); k-- > 0;)
                    if (std::hypot(m_spots[open[k]].x - m_spots[pile[at]].x, m_spots[open[k]].y - m_spots[pile[at]].y) < 4.) {
                        pile.push_back(open[k]);
                        open[k] = open.back();
                        open.pop_back();
                    }
            double      extra = 0., length = 0.;
            const Spot *worst = nullptr;
            for (size_t k : pile) {
                extra += m_spots[k].extra, length += m_spots[k].length;
                if (worst == nullptr || m_spots[k].extra > worst->extra)
                    worst = &m_spots[k];
            }
            if (extra < LeastPile)
                continue;
            m_findings.add(extra > 2. * LeastPile, "printed_twice", extra, layer.number, worst->x, worst->y, layer.z, worst->line, [&] {
                return number(length, "%.0f") + " mm laid on top of earlier lines, " + number(extra, "%.1f") + " mm³ too much plastic";
            });
        }
        m_spots.clear();
    }

    void stringing(const Layer &layer, const Bits &now, bool on_bed)
    {
        const double least = std::max(8., 2. * Settings::pick(m_settings.min_travel, 0, 2.));
        Bits         nearby;
        grow(now, nearby);
        for (const Hop &hop : layer.open_travel) {
            const double dx = hop.x1 - hop.x0, dy = hop.y1 - hop.y0, length = std::hypot(dx, dy);
            if (length < least)
                continue;
            std::vector<double> crossings;
            for (const Bead &bead : layer.beads) {
                if (bead.role != Role::Outer && bead.role != Role::Overhang)
                    continue;
                const double ex = bead.x1 - bead.x0, ey = bead.y1 - bead.y0, det = dx * ey - dy * ex;
                if (std::abs(det) < 1e-12)
                    continue;
                const double fx = bead.x0 - hop.x0, fy = bead.y0 - hop.y0, t = (fx * ey - fy * ex) / det, u = (fx * dy - fy * dx) / det;
                if (t >= 0. && t <= 1. && u >= 0. && u <= 1.)
                    crossings.push_back(t);
            }
            std::sort(crossings.begin(), crossings.end());
            for (size_t k = 1; k < crossings.size(); ++k) {
                const double from = crossings[k - 1] + 1.5 / length, to = crossings[k] - 1.5 / length;
                if ((to - from) * length < least - 3.)
                    continue;
                bool open = true;
                this->cells(hop.x0 + dx * from, hop.y0 + dy * from, hop.x0 + dx * to, hop.y0 + dy * to, [&](int i, int j) {
                    open = open && nearby.inside(i, j) && !nearby.get(i, j) && (on_bed || !m_reach.get(i, j));
                });
                if (!open)
                    continue;
                const double middle = (from + to) / 2.;
                m_findings.add(false, "missing_retract", (to - from) * length, layer.number, hop.x0 + dx * middle, hop.y0 + dy * middle, layer.z, hop.line,
                               [&] { return "Crosses " + number((to - from) * length + 3., "%.0f") + " mm of open air without pulling the filament back"; });
            }
        }
    }

    const Settings &m_settings;
    Footprint      &m_footprint;
    Findings       &m_findings;
    const double    m_cell, m_gap;
    double          m_x{ 0. }, m_y{ 0. };
    int             m_nx{ 0 }, m_ny{ 0 };
    Bits            m_under, m_reach, m_seen, m_held;
    std::deque<LayerPtr> m_below;

    std::vector<Seg>      m_segs;
    std::vector<Spot>     m_spots;
    std::vector<uint32_t> m_first, m_fill, m_index, m_stamp;
};

using Footprints = tbb::enumerable_thread_specific<std::unique_ptr<Footprint>>;

void stream(std::FILE *file, const Settings &settings, Machine &machine, Footprints *footprints, std::vector<PreFlightFinding> *found)
{
    seek(file, 0);
    const Reader reader(settings);
    std::string  carry;
    uint64_t     from = 0;
    bool         done = false;
    std::mutex   guard;
    std::vector<std::unique_ptr<Chunk>> spare;
    const size_t tokens = size_t(std::clamp(2 * tbb::this_task_arena::max_concurrency(), 2, 24));
    tbb::parallel_pipeline(
        tokens,
        tbb::make_filter<void, Chunk *>(tbb::filter_mode::serial_in_order,
                                        [&](tbb::flow_control &control) -> Chunk * {
                                            if (done) {
                                                control.stop();
                                                return nullptr;
                                            }
                                            std::unique_ptr<Chunk> chunk;
                                            {
                                                std::lock_guard<std::mutex> lock(guard);
                                                if (!spare.empty())
                                                    chunk = std::move(spare.back()), spare.pop_back();
                                            }
                                            if (!chunk)
                                                chunk = std::make_unique<Chunk>();
                                            chunk->from = from;
                                            chunk->text.resize(carry.size() + ChunkBytes);
                                            std::memcpy(chunk->text.data(), carry.data(), carry.size());
                                            const size_t read = std::fread(chunk->text.data() + carry.size(), 1, ChunkBytes, file);
                                            chunk->text.resize(carry.size() + read);
                                            carry.clear();
                                            done = read < ChunkBytes;
                                            if (!done) {
                                                const size_t end = chunk->text.rfind('\n');
                                                if (end != std::string::npos) {
                                                    carry.assign(chunk->text, end + 1, std::string::npos);
                                                    chunk->text.resize(end + 1);
                                                }
                                            }
                                            chunk->last = done;
                                            from += chunk->text.size();
                                            return chunk.release();
                                        }) &
            tbb::make_filter<Chunk *, Chunk *>(tbb::filter_mode::parallel,
                                               [&](Chunk *chunk) {
                                                   reader.read(*chunk);
                                                   return chunk;
                                               }) &
            tbb::make_filter<Chunk *, Batch *>(tbb::filter_mode::serial_in_order,
                                               [&](Chunk *chunk) {
                                                   std::unique_ptr<Batch>      batch = machine.run(*chunk);
                                                   std::lock_guard<std::mutex> lock(guard);
                                                   spare.emplace_back(chunk);
                                                   return batch.release();
                                               }) &
            tbb::make_filter<Batch *, void>(tbb::filter_mode::parallel, [&](Batch *raw) {
                const std::unique_ptr<Batch> batch(raw);
                if (!batch || !footprints)
                    return;
                std::unique_ptr<Footprint> &footprint = footprints->local();
                if (!footprint)
                    footprint = std::make_unique<Footprint>(settings);
                Findings findings;
                LayerProver(settings, *footprint, findings).run(*batch);
                std::lock_guard<std::mutex> lock(guard);
                findings.take(*found);
            }));
}

}

PreFlightReport prove_gcode(const std::string &path)
{
    const auto start = std::chrono::steady_clock::now();
    File       file(boost::nowide::fopen(path.c_str(), "rb"), &std::fclose);
    if (!file)
        throw std::runtime_error("cannot read " + path);
    std::setvbuf(file.get(), nullptr, _IONBF, 0);
    const Settings  settings = read_settings(file.get(), file_size(file.get()));
    PreFlightReport out;
    Footprints      footprints;
    std::unique_ptr<Collider> collider;
    if (settings.by_object)
        collider = std::make_unique<Collider>(settings);
    Machine machine(settings, collider.get(), true);
    stream(file.get(), settings, machine, &footprints, &out.findings);
    out.passes = 1;
    machine.finish();
    machine.findings.take(out.findings);
    if (machine.low_moves() && !machine.curved()) {
        if (!collider) {
            collider = std::make_unique<Collider>(settings);
            Machine coarse(settings, collider.get(), false);
            stream(file.get(), settings, coarse, nullptr, nullptr);
            ++out.passes;
        }
        if (collider->any_hot()) {
            collider->refine();
            Machine fine(settings, collider.get(), false);
            stream(file.get(), settings, fine, nullptr, nullptr);
            fine.findings.take(out.findings);
            ++out.passes;
        }
    }
    if (!settings.tilted) {
        Footprint footprint(settings);
        for (const std::unique_ptr<Footprint> &part : footprints)
            if (part)
                footprint.merge(*part);
        Findings findings;
        footprint.check(findings);
        findings.take(out.findings);
    }
    std::sort(out.findings.begin(), out.findings.end(), [](const PreFlightFinding &a, const PreFlightFinding &b) {
        return a.error != b.error ? a.error : a.code != b.code ? a.code < b.code : a.line != b.line ? a.line < b.line : a.score > b.score;
    });
    std::map<std::string, size_t> listed;
    std::vector<PreFlightFinding> kept;
    for (PreFlightFinding &finding : out.findings) {
        ++(finding.error ? out.errors : out.warnings);
        if (++listed[finding.code] <= ListedPerCode)
            kept.push_back(std::move(finding));
    }
    out.findings     = std::move(kept);
    out.moves        = machine.moves();
    out.layers       = machine.layers();
    out.curved       = machine.curved();
    out.milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    return out;
}

std::string PreFlightReport::to_json() const
{
    const auto     rounded = [](double value) { return std::round(value * 1000.) / 1000.; };
    nlohmann::json list    = nlohmann::json::array();
    for (const PreFlightFinding &finding : findings)
        list.push_back({ { "severity", finding.error ? "error" : "warning" }, { "code", finding.code }, { "message", finding.message }, { "layer", finding.layer },
                         { "x", rounded(finding.x) }, { "y", rounded(finding.y) }, { "z", rounded(finding.z) }, { "line", finding.line }, { "count", finding.count } });
    return nlohmann::json{ { "schema", "pancake.preflight.v1" }, { "clean", findings.empty() }, { "errors", errors }, { "warnings", warnings },
                           { "moves", moves }, { "layers", layers }, { "curved", curved }, { "time_ms", rounded(milliseconds) }, { "findings", std::move(list) } }
        .dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

}
