#ifndef slic3r_DynamicPrintConfig_hpp_
#define slic3r_DynamicPrintConfig_hpp_

#include "Point.hpp"
#include "libslic3r.h"
#include "CommonDefs.hpp"
#include "Config.hpp"
#include "Polygon.hpp"
#include <boost/container_hash/hash.hpp>
#include <algorithm>
#include <boost/preprocessor/stringize.hpp>
#include <set>
#include <unordered_map>
#include <string>
#include <vector>
#include <map>
#include <utility>
#include <cstddef>
#include <cassert>
#include <cstdint>
#include <cereal/access.hpp>
#include <cmath>
#include <cereal/specialize.hpp>
#include <stdexcept>

namespace Slic3r {

class DynamicPrintConfig;
class StaticPrintConfig;
class PrintConfig;
class PrintObjectConfig;
class PrintRegionConfig;
class GCodeConfig;
class FullPrintConfig;
class SLAPrinterConfig;

enum GCodeFlavor : unsigned char {
    gcfMarlinLegacy, 
    gcfKlipper, 
    gcfRepRapFirmware, 
    gcfRepetier, 
    gcfMarlinFirmware, 
    gcfRepRapSprinter, 
    gcfTeacup, 
    gcfMakerWare, 
    gcfSailfish, 
    gcfMach3, 
    gcfMachinekit,
    gcfSmoothie, 
    gcfNoExtrusion
};

enum FilamentUsageType {
    SupportOnly,
    ModelOnly,
    Hybrid
};


enum class FuzzySkinType {
    None,
    External,
    Hole,
    All,
    AllWalls,
    Disabled_fuzzy,
};

enum class FuzzySkinMode {
    Displacement,
    Extrusion,
    Combined,
};

enum class TopSurfaceExpansionDirection {
    InwardAndOutward,
    Inward,
    Outward,
};

enum class CenterOfSurfacePattern {
    Each_Surface,
    Each_Model,
    Each_Assembly,
};

enum class NoiseType {
    Classic,
    Perlin,
    Billow,
    RidgedMulti,
    Voronoi,
    Ripple,
};

enum class WipeTowerType {
    Type1,
    Type2,
};

enum PrintHostType {
    htPrusaLink, htPrusaConnect, htOctoPrint, htDuet, htUltiMaker, htFlashAir, htAstroBox, htRepetier, htMKS, htESP3D, htCrealityPrint, htObico, htFlashforge, htSimplyPrint, htElegooLink, ht3DPrinterOS, htMoonraker
};

enum WaveOverhangSpacingMode {
    wosmUniform,
    wosmProgressive
};

enum WaveOverhangSeamMode {
    woseAlternating,
    woseAligned,
    woseRandom
};

enum class WaveOverhangPattern : int {
    Monotonic,
    ZigZag,
    Smart
};

enum AuthorizationType {
    atKeyPassword, atUserPassword
};

enum InfillPattern : int {
    ipMonotonic, ipMonotonicLine,
    ipRectilinear, ipAlignedRectilinear, ipZigZag, ipCrossZag, ipLockedZag,
    ipLine, ipGrid,
    ipTriangles, ipStars,
    ipCubic, ipAdaptiveCubic, ipQuarterCubic, ipSupportCubic, ipLightning,
    ipHoneycomb, ip3DHoneycomb, ipLateralHoneycomb, ipLateralLattice,
    ipCrossHatch, ipTpmsD, ipTpmsFK, ipGyroid,
    ipConcentric, ipSpiralInset, ipHilbertCurve, ipArchimedeanChords, ipOctagramSpiral, ipFastGrid,
    ipAdaptiveTriangles,
    ipOneStroke,
    ipOpenFlow,
    ipStaggeredTriangles,
    ipSupportBase, ipConcentricInternal,
    ipCount,
};

inline bool is_separable_infill_pattern(InfillPattern pattern)
{
    switch (pattern) {
    case ipMonotonic:
    case ipMonotonicLine:
    case ipRectilinear:
    case ipAlignedRectilinear:
    case ipZigZag:
    case ipCrossZag:
    case ipLockedZag:
    case ipLine:
    case ipGrid:
    case ipTriangles:
    case ipStars:
    case ipCubic:
    case ipQuarterCubic:
    case ipHoneycomb:
    case ip3DHoneycomb:
    case ipLateralHoneycomb:
    case ipLateralLattice:
    case ipCrossHatch:
    case ipTpmsD:
    case ipTpmsFK:
    case ipGyroid:
    case ipHilbertCurve:
    case ipArchimedeanChords:
    case ipOctagramSpiral:
    case ipFastGrid:
    case ipOneStroke:
    case ipOpenFlow:
    case ipStaggeredTriangles:
        return true;
    default:
        return false;
    }
}

inline bool is_octree_infill_pattern(InfillPattern pattern) { return pattern == ipAdaptiveCubic || pattern == ipSupportCubic; }
inline bool is_tpms_adaptive_pattern(InfillPattern pattern) { return pattern == ipGyroid || pattern == ipTpmsD || pattern == ipTpmsFK; }

inline bool is_smoothable_infill_pattern(InfillPattern pattern, int multiline = 1)
{
    switch (pattern) {
    case ipHilbertCurve:
    case ipOctagramSpiral:
    case ipLightning:
    case ipHoneycomb:
    case ip3DHoneycomb:
    case ipConcentric:
    case ipCrossHatch:
    case ipFastGrid:
        return true;
    case ipGrid:
    case ipTriangles:
    case ipStars:
    case ipCubic:
        return multiline > 1;
    default:
        return false;
    }
}

enum class IroningType {
    NoIroning,
    TopSurfaces,
    TopmostOnly,
    AllSolid,
    Count,
};

constexpr double IRONING_SPACING_MIN = 0.05;

enum class WallInfillOrder {
    InnerOuterInfill,
    OuterInnerInfill,
    InfillInnerOuter,
    InfillOuterInner,
    InnerOuterInnerInfill,
    Count,
};

enum class BedTempFormula {
    btfFirstFilament,
    btfHighestTemp,
    count,
};

enum class PowerLossRecoveryMode {
    PrinterConfiguration,
    Enable,
    Disable,
};

enum class WallSequence {
    InnerOuter,
    OuterInner,
    InnerOuterInner,
    Count,
};

enum class WallDirection
{
    CounterClockwise,
    Clockwise,
    Count,
};

enum class ImexToolLayout {
    FrontLeft,
    FrontRight,
    RearLeft,
    RearRight,
    Count,
};

enum class ImexVizTheme {
    Standard,
    Deuteranopia,
    Tritanopia,
    HighContrast,
    Count,
};

enum class RotaryLayout : unsigned char { None, TableBC, TableAC, HeadAB, HeadBC };
enum class NonplanarTopPattern : unsigned char { Contour, Rectilinear, Concentric };
enum class NonplanarTopOrder : unsigned char { Continuous, Concentric, Monotonic, Follow };
enum class NonplanarFallback : unsigned char { ZAA, Planar, None };
enum class TopTexture : unsigned char { None, Ribs, Knurl };
enum class BrickWalls : unsigned char { None, HalfLayer, DoubleHeight };
enum class NonplanarCollisionCheck : unsigned char { Off, Warn, Block };
enum class NonplanarWave : unsigned char { Off, Top, Whole, Infill };
enum class NonplanarWavePattern : unsigned char { Waves, Ripple, Crosshatch };
enum class NonplanarGrain : unsigned char { Off, Wood, Strata };
enum class NonplanarMode : unsigned char { Off, Auto, Manual, Multiplanar, Field, OneShot, CurvedTops, SmoothMorph, NonplanarTop, Slant, ConformalLayers, Stress };
inline bool curved_tops_mode(NonplanarMode mode) { return mode == NonplanarMode::NonplanarTop; }
inline bool morph_mode(NonplanarMode mode) { return mode == NonplanarMode::SmoothMorph || mode == NonplanarMode::Stress; }
enum class NonplanarRegionSource : unsigned char { Auto, PaintOnly };
enum class NonplanarDeform : unsigned char { Off, Auto, On, QuickCurve, Conical, Optimized };

enum class SurfaceFillOrder {
    Default,
    Outward,
    Inward,
    Count,
};

enum class TpmsAdaptiveMode {
    Disabled,
    DistanceWarp,
    SmoothBlend,
    SteppedShells,
    Lobes,
    NormalZ,
    NormalY,
    NormalX,
    Count,
};

enum class TpmsAdaptiveGradient {
    Linear,
    Quadratic,
    Exponential,
};

enum class AdaptiveStressSource {
    Auto,
    Loads,
    File,
};

enum class PrintSequence {
    ByLayer,
    ByObject,
    ByDefault,
    Count,
};

enum class PrintOrder
{
    Default,
    AsObjectList,
    BestOfStrategies,
    Snake,
    Count,
};

enum class SlicingMode
{
    Regular,
    EvenOdd,
    CloseHoles,
};

enum class BeltRotationAxis
{
    None = 0,
    X    = 1,
    Y    = 2,
    Z    = 3,
};

enum class RemapAxis
{
    PosX = 0, PosY = 1, PosZ = 2,
    NegX = 3, NegY = 4, NegZ = 5,
    RevX = 6, RevY = 7, RevZ = 8,
};

enum SupportMaterialPattern {
    smpDefault,
    smpRectilinear, smpRectilinearGrid, smpHoneycomb,
    smpLightning,
    smpNone,
};

enum SupportMaterialStyle {
    smsDefault, smsGrid, smsSnug, smsTreeOrganic, smsTreeSlim, smsTreeStrong, smsTreeHybrid,
    smsNative,
};

enum LongRectrationLevel
{
    Disabled=0,
    EnableMachine,
    EnableFilament
};

enum SupportMaterialInterfacePattern {
    smipAuto, smipRectilinear, smipConcentric, smipSpiralInset, smipRectilinearInterlaced, smipGrid
};

enum SupportType {
    stNormalAuto, stTreeAuto, stNormal, stTree
};
inline bool is_tree(SupportType stype)
{
    return std::set<SupportType>{stTreeAuto, stTree}.count(stype) != 0;
};
inline bool is_tree_slim(SupportType type, SupportMaterialStyle style)
{
    return is_tree(type) && style==smsTreeSlim;
};
inline bool is_auto(SupportType stype)
{
    return std::set<SupportType>{stNormalAuto, stTreeAuto}.count(stype) != 0;
};

enum SeamPosition {
    spNearest, spAligned, spAlignedBack, spRear, spRandom, spStrongest
};

enum class SeamScarfType {
    None,
    External,
    All,
};

enum EnsureVerticalShellThickness {
    evstNone,
    evstCriticalOnly,
    evstModerate,
    evstAll,
};

enum InternalBridgeFilter {
    ibfDisabled, ibfLimited, ibfNofilter
};

enum EnableExtraBridgeLayer {
    eblDisabled, eblExternalBridgeOnly, eblInternalBridgeOnly, eblApplyToAll
};

enum GapFillTarget {
     gftEverywhere, gftTopBottom, gftNowhere
 };


enum LiftType {
    NormalLift,
    SpiralLift,
    SlopeLift
};

enum SLAMaterial {
    slamTough,
    slamFlex,
    slamCasting,
    slamDental,
    slamHeatResistant,
};

enum SLADisplayOrientation {
    sladoLandscape,
    sladoPortrait
};

enum SLAPillarConnectionMode {
    slapcmZigZag,
    slapcmCross,
    slapcmDynamic
};

enum BrimType {
    btAutoBrim,
    btEar,
    btPainted,
    btOuterOnly,
    btInnerOnly,
    btOuterAndInner,
    btNoBrim,
    btLeadingEdgeOnly,
    btLiftingEdges,
};

enum TimelapseType : int {
    tlTraditional = 0,
    tlSmooth
};

enum SkirtType {
    stCombined, stPerObject
};

enum DraftShield {
    dsDisabled, dsEnabled
};

enum class PerimeterGeneratorType
{
    Classic,
    Arachne
};

enum class ToolChangeOrderingType
{
    Default,
    Cyclic,
};

enum OverhangFanThreshold {
    Overhang_threshold_none = 0,
    Overhang_threshold_1_4,
    Overhang_threshold_2_4,
    Overhang_threshold_3_4,
    Overhang_threshold_4_4,
    Overhang_threshold_bridge
};

enum BedType {
    btDefault = 0,
    btPC,
    btEP,
    btPEI,
    btPTE,
    btPCT,
    btSuperTack,
    btCount
};

enum class ExtruderOnlyAreaType:unsigned char {
    btNoArea= 0,
    Engilish,
    Chinese,
    btAreaCount
};

enum LayerSeq {
    flsAuto,
    flsCustomize
};

enum FanDirection {
    fdUndefine = 0,
    fdLeft,
    fdRight,
    fdBoth
};

static std::unordered_map<NozzleType, std::string>NozzleTypeEumnToStr = {
    {NozzleType::ntUndefine,        "undefine"},
    {NozzleType::ntHardenedSteel,   "hardened_steel"},
    {NozzleType::ntStainlessSteel,  "stainless_steel"},
    {NozzleType::ntTungstenCarbide, "tungsten_carbide"},
    {NozzleType::ntBrass,           "brass"},
    {NozzleType::ntE3D,             "E3D"}
};

static std::unordered_map<std::string, NozzleType>NozzleTypeStrToEumn = {
    {"undefine", NozzleType::ntUndefine},
    {"hardened_steel", NozzleType::ntHardenedSteel},
    {"stainless_steel", NozzleType::ntStainlessSteel},
    {"tungsten_carbide", NozzleType::ntTungstenCarbide},
    {"brass", NozzleType::ntBrass},
    {"E3D", NozzleType::ntE3D}
};

enum PrinterStructure {
    psUndefine=0,
    psCoreXY,
    psI3,
    psHbot,
    psDelta
};

enum class InputShaperType : unsigned char {
    Default = 0,
    MZV,
    ZV,
    ZVD,
    ZVDD,
    ZVDDD,
    EI,
    EI2,
    TwoHumpEI,
    EI3,
    ThreeHumpEI,
    DAA,
    Disable
};

enum ZHopType {
    zhtAuto = 0,
    zhtNormal,
    zhtSlope,
    zhtSpiral,
    zhtCount
};

enum RetractLiftEnforceType {
    rletAllSurfaces = 0,
    rletTopOnly,
    rletBottomOnly,
    rletTopAndBottom
};

enum class GCodeThumbnailsFormat {
    PNG, JPG, QOI, BTT_TFT, ColPic
};

enum CounterboreHoleBridgingOption {
    chbNone, chbBridges, chbFilled, chbStepped
};

 enum WipeTowerWallType {
     wtwRectangle = 0,
     wtwCone,
     wtwRib
 };

enum ExtruderType {
    etDirectDrive = 0,
    etBowden,
    etMaxExtruderType = etBowden
};

enum NozzleVolumeType {
    nvtStandard = 0,
    nvtHighFlow,
    nvtHybrid,
    nvtTPUHighFlow,
    nvtE3DHighFlow = 5,
    nvtExtraHighFlow = 6,
    nvtMaxNozzleVolumeType = nvtExtraHighFlow
};

enum FilamentMapMode {
    fmmAutoForFlush,
    fmmAutoForMatch,
    fmmManual,
    fmmNozzleManual,
    fmmDefault
};

inline bool is_auto_filament_map_mode(FilamentMapMode mode) {
    return mode < fmmManual;
}

enum PrimeVolumeMode {
    pvmDefault = 0,
    pvmSaving,
    pvmFast
};

extern std::string get_extruder_variant_string(ExtruderType extruder_type, NozzleVolumeType nozzle_volume_type);

extern int find_variant_index(const std::string& variant, int variant_id_1based, const std::vector<std::string>& variant_list, const std::vector<int>& variant_ids_1based);
extern std::vector<int> map_variant_indices(const std::vector<std::string>& variants, const std::vector<int>& ids,
                                            const std::vector<std::string>& from_variants, const std::vector<int>& from_ids);

extern int get_config_index_base(NozzleVolumeType volume_type, ExtruderType extruder_type, int variant_id_1based, const std::vector<std::string>& variant_list, const std::vector<int>& variant_ids_1based);

static std::set<NozzleVolumeType> get_valid_nozzle_volume_type() {
    std::set<NozzleVolumeType> type;
    for (int i = 0; i <= nvtMaxNozzleVolumeType; ++i) {
        auto t = static_cast<NozzleVolumeType>(i);
        if (t == nvtHybrid) continue;
        if (i > nvtTPUHighFlow && i < nvtE3DHighFlow) continue;
        type.insert(t);
    }
    return type;
}

extern std::set<NozzleVolumeType> get_extruder_supported_nozzle_volume_types(const DynamicPrintConfig &printer_config, int extruder_id);

std::string get_nozzle_volume_type_string(NozzleVolumeType nozzle_volume_type);

static std::string bed_type_to_gcode_string(const BedType type)
{
    std::string type_str;

    switch (type) {
    case btSuperTack:
        type_str = "supertack_plate";
        break;
    case btPC:
        type_str = "cool_plate";
        break;
    case btPCT:
        type_str = "textured_cool_plate";
        break;
    case btEP:
        type_str = "eng_plate";
        break;
    case btPEI:
        type_str = "hot_plate";
        break;
    case btPTE:
        type_str = "textured_plate";
        break;
    default:
        type_str = "unknown";
        break;
    }

    return type_str;
}

static std::string get_bed_temp_key(const BedType type)
{
    if (type == btSuperTack)
        return "supertack_plate_temp";

    if (type == btPC)
        return "cool_plate_temp";

    if (type == btPCT)
        return "textured_cool_plate_temp";

    if (type == btEP)
        return "eng_plate_temp";

    if (type == btPEI)
        return "hot_plate_temp";

    if (type == btPTE)
        return "textured_plate_temp";

    return "";
}

static std::string get_bed_temp_1st_layer_key(const BedType type)
{
    if (type == btSuperTack)
        return "supertack_plate_temp_initial_layer";

    if (type == btPC)
        return "cool_plate_temp_initial_layer";

    if (type == btPCT)
        return "textured_cool_plate_temp_initial_layer";

    if (type == btEP)
        return "eng_plate_temp_initial_layer";

    if (type == btPEI)
        return "hot_plate_temp_initial_layer";

    if (type == btPTE)
        return "textured_plate_temp_initial_layer";

    return "";
}

extern const std::vector<std::string> filament_extruder_override_keys;
extern bool is_filament_extruder_override_key(const std::string &opt_key);

extern std::vector<std::map<int, int>> get_extruder_ams_count(const std::vector<std::string> &strs);
extern std::vector<std::string> save_extruder_ams_count_to_string(const std::vector<std::map<int, int>> &extruder_ams_count);

extern NozzleVolumeType convert_to_nvt_type(const std::string& variant_str);

extern std::vector<std::map<NozzleVolumeType, int>> get_extruder_nozzle_stats(const std::vector<std::string> &strs);
extern std::vector<std::string> save_extruder_nozzle_stats_to_string(const std::vector<std::map<NozzleVolumeType, int>> &extruder_nozzle_stats);

#define CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(NAME) \
    template<> const t_config_enum_names& ConfigOptionEnum<NAME>::get_enum_names(); \
    template<> const t_config_enum_values& ConfigOptionEnum<NAME>::get_enum_values();

CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(PrinterTechnology)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(GCodeFlavor)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(FuzzySkinType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(FuzzySkinMode)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(TopSurfaceExpansionDirection)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(WipeTowerType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(NoiseType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(InfillPattern)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(IroningType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SlicingMode)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(BeltRotationAxis)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(RemapAxis)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SupportMaterialPattern)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SupportMaterialStyle)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SupportMaterialInterfacePattern)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SupportType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SeamPosition)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SeamScarfType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SLADisplayOrientation)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SLAPillarConnectionMode)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(BrimType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(TimelapseType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(BedType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SkirtType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(InputShaperType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(DraftShield)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(ForwardCompatibilitySubstitutionRule)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(GCodeThumbnailsFormat)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(CounterboreHoleBridgingOption)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(PrintHostType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(AuthorizationType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(WipeTowerWallType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(PerimeterGeneratorType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(ToolChangeOrderingType)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(PowerLossRecoveryMode)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SurfaceFillOrder)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(TpmsAdaptiveMode)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(TpmsAdaptiveGradient)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(AdaptiveStressSource)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(RotaryLayout)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(NonplanarTopPattern)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(NonplanarTopOrder)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(NonplanarFallback)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(TopTexture)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(BrickWalls)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(NonplanarCollisionCheck)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(NonplanarMode)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(NonplanarGrain)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(NonplanarWave)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(NonplanarWavePattern)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(NonplanarRegionSource)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(NonplanarDeform)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(WaveOverhangSpacingMode)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(WaveOverhangSeamMode)
CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(WaveOverhangPattern)

#undef CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS

class PrintConfigDef : public ConfigDef
{
public:
    PrintConfigDef();

    static void handle_legacy(t_config_option_key &opt_key, std::string &value);
    static void handle_legacy_composite(DynamicPrintConfig &config);

    const std::vector<std::string>& extruder_option_keys() const { return m_extruder_option_keys; }
    const std::vector<std::string>& extruder_retract_keys() const { return m_extruder_retract_keys; }

    const std::vector<std::string>& filament_option_keys() const { return m_filament_option_keys; }
    const std::vector<std::string>& filament_retract_keys() const { return m_filament_retract_keys; }

private:
    void init_common_params();
    void init_fff_params();
    void init_extruder_option_keys();
    void init_sla_params();

    std::vector<std::string>    m_extruder_option_keys;
    std::vector<std::string>    m_extruder_retract_keys;

    void init_filament_option_keys();

    std::vector<std::string>    m_filament_option_keys;
    std::vector<std::string>    m_filament_retract_keys;
};

extern const PrintConfigDef print_config_def;

double min_object_distance(const ConfigBase &cfg);

template<bool NULLABLE> bool any_enabled(const ConfigOptionBoolsTempl<NULLABLE> &option)
{
    return std::any_of(option.values.begin(), option.values.end(), [](unsigned char enabled) { return enabled != 0; });
}

struct FilamentVariantUse
{
    ExtruderType     extruder_type{etDirectDrive};
    NozzleVolumeType nozzle_volume_type{nvtStandard};
    int              extruder_id{0};

    bool operator<(const FilamentVariantUse &other) const
    {
        if (extruder_type != other.extruder_type)
            return extruder_type < other.extruder_type;
        return nozzle_volume_type < other.nozzle_volume_type;
    }
};

class DynamicPrintConfig : public DynamicConfig
{
public:
    DynamicPrintConfig() {}
    DynamicPrintConfig(const DynamicPrintConfig &rhs) : DynamicConfig(rhs) {}
    DynamicPrintConfig(DynamicPrintConfig &&rhs) noexcept : DynamicConfig(std::move(rhs)) {}
    explicit DynamicPrintConfig(const StaticPrintConfig &rhs);
    explicit DynamicPrintConfig(const ConfigBase &rhs) : DynamicConfig(rhs) {}

    DynamicPrintConfig& operator=(const DynamicPrintConfig &rhs) { DynamicConfig::operator=(rhs); return *this; }
    DynamicPrintConfig& operator=(DynamicPrintConfig &&rhs) noexcept { DynamicConfig::operator=(std::move(rhs)); return *this; }

    static DynamicPrintConfig  full_print_config();
    static DynamicPrintConfig* new_from_defaults_keys(const std::vector<std::string> &keys);

    const ConfigDef*    def() const override { return &print_config_def; }

    void                normalize_fdm(int used_filaments = 0);
    void                normalize_fdm_1();
    void                fill_nil(const ConfigBase *profile = nullptr);
    t_config_option_keys normalize_fdm_2(int num_objects, int used_filaments = 0);

    size_t              get_parameter_size(const std::string& param_name, size_t extruder_nums);
    void                set_num_extruders(unsigned int num_extruders);

    void                set_num_filaments(unsigned int num_filaments);

    std::map<std::string, std::string>         validate(bool under_cli = false);

    void                handle_legacy(t_config_option_key &opt_key, std::string &value) const override
        { PrintConfigDef::handle_legacy(opt_key, value); }

    void                handle_legacy_composite() override
        { PrintConfigDef::handle_legacy_composite(*this); }

    std::string get_filament_type(std::string &displayed_filament_type, int id = 0);

    bool is_using_different_extruders();
    bool support_different_extruders(int& extruder_count) const;
    bool has_multi_variant_filament() const;
    int get_extruder_nozzle_volume_count(int extruder_count, std::vector<std::vector<NozzleVolumeType>>& nozzle_volume_types) const;
    int get_index_for_extruder(int extruder_or_filament_id, std::string id_name, ExtruderType extruder_type, NozzleVolumeType nozzle_volume_type, std::string variant_name, unsigned int stride = 1) const;
    std::vector<int> update_values_to_printer_extruders(DynamicPrintConfig& printer_config, int extruder_count, int extruder_nozzle_volume_count, std::vector<std::vector<NozzleVolumeType>>& nv_types,
        std::set<std::string>& key_set, std::string id_name, std::string variant_name, unsigned int stride = 1, unsigned int extruder_id = 0, NozzleVolumeType filament_nvt = nvtStandard);
    void update_values_to_printer_extruders_for_multiple_filaments(DynamicPrintConfig& printer_config, int extruder_count, int extruder_nozzle_volume_count, std::set<std::string>& key_set, std::string id_name, std::string variant_name);
    void update_filament_config_values_for_multiple_extruders(DynamicPrintConfig& printer_config,
        const std::unordered_map<int, std::vector<FilamentVariantUse>>& filament_variant_uses,
        int extruder_count, int extruder_nozzle_volume_count,
        std::set<std::string>& key_set, std::string id_name, std::string variant_name,
        std::vector<int>* slot_machine_indices = nullptr);

    void update_non_diff_values_to_base_config(DynamicPrintConfig& new_config, const t_config_option_keys& keys, const std::set<std::string>& different_keys, std::string extruder_id_name, std::string extruder_variant_name,
        std::set<std::string>& key_set1, std::set<std::string>& key_set2);
    void update_diff_values_to_child_config(DynamicPrintConfig& new_config, std::string extruder_id_name, std::string extruder_variant_name, std::set<std::string>& key_set1, std::set<std::string>& key_set2);

    int update_values_from_single_to_multi(DynamicPrintConfig& multi_config, std::set<std::string>& key_set, std::string id_name, std::string variant_name);
    int update_values_from_multi_to_multi(DynamicPrintConfig& new_config, std::set<std::string>& key_set, std::string id_name, std::string variant_name, std::vector<std::string>& extruder_variants);

    int update_values_from_multi_to_multi_2(const std::vector<std::string>& src_extruder_variants, const std::vector<std::string>& dst_extruder_variants, const DynamicPrintConfig& dst_config, const std::set<std::string>& key_sets);

public:
    std::string get_filament_vendor() const;
    std::string get_filament_type() const;
};
extern std::set<std::string> printer_extruder_options;
extern std::set<std::string> print_options_with_variant;
extern std::set<std::string> filament_options_with_variant;
extern std::set<std::string> printer_options_with_variant_1;
extern std::set<std::string> printer_options_with_variant_2;
extern std::set<std::string> empty_options;

void set_variant_override(ConfigOptionVectorBase &target, const ConfigOptionVectorBase &source,
                          const std::vector<int> &variant_index, int stride = 1);

void normalize_filament_values_to_variants(DynamicPrintConfig &config);

extern std::set<std::string> filament_dev_options;

void set_filament_dev_options(DynamicPrintConfig &config, const std::vector<const DynamicPrintConfig *> &filament_configs);

void resize_mixed_filament_metadata(DynamicPrintConfig &config, size_t old_slot_count, size_t new_slot_count);

extern void update_static_print_config_from_dynamic(ConfigBase& config, const DynamicPrintConfig& dest_config, std::vector<int> variant_index, std::set<std::string>& key_set1, int stride = 1);
extern void compute_filament_override_value(const std::string& opt_key, const ConfigOption *opt_old_machine, const ConfigOption *opt_new_machine, const ConfigOption *opt_new_filament, const DynamicPrintConfig& new_full_config,
    t_config_option_keys& diff_keys, DynamicPrintConfig& filament_overrides, std::vector<int>& f_map_indices);

void handle_legacy_sla(DynamicPrintConfig &config);

bool is_XL_printer(const DynamicPrintConfig &cfg);
bool is_XL_printer(const PrintConfig &cfg);

Polygon get_shared_poly(const std::vector<Pointfs>& extruder_polys);
Points get_bed_shape(const DynamicPrintConfig &cfg, bool use_share = true);
Points get_bed_shape(const PrintConfig &cfg, bool use_share = false);
Points get_bed_shape(const SLAPrinterConfig &cfg);
Slic3r::Polygons get_bed_excluded_area(const PrintConfig& cfg);
Slic3r::Polygon get_bed_shape_with_excluded_area(const PrintConfig& cfg, bool use_share = false);
bool has_skirt(const DynamicPrintConfig& cfg);
float get_real_skirt_dist(const DynamicPrintConfig& cfg);

class ModelConfig
{
public:
    void         reset() { m_data.clear(); touch(); }

    void         assign_config(const ModelConfig &rhs) {
        if (m_timestamp != rhs.m_timestamp) {
            m_data      = rhs.m_data;
            m_timestamp = rhs.m_timestamp;
        }
    }
    void         assign_config(ModelConfig &&rhs) {
        if (m_timestamp != rhs.m_timestamp) {
            m_data      = std::move(rhs.m_data);
            m_timestamp = rhs.m_timestamp;
            rhs.reset();
        }
    }

    void         assign_config(const DynamicPrintConfig &rhs)  { if (m_data != rhs) { m_data = rhs; this->touch(); } }
    void         assign_config(DynamicPrintConfig &&rhs)       { if (m_data != rhs) { m_data = std::move(rhs); this->touch(); } }
    void         apply(const ModelConfig &other, bool ignore_nonexistent = false) { this->apply(other.get(), ignore_nonexistent); }
    void         apply(const ConfigBase &other, bool ignore_nonexistent = false) { m_data.apply_only(other, other.keys(), ignore_nonexistent); this->touch(); }
    void         apply_only(const ModelConfig &other, const t_config_option_keys &keys, bool ignore_nonexistent = false) { this->apply_only(other.get(), keys, ignore_nonexistent); }
    void         apply_only(const ConfigBase &other, const t_config_option_keys &keys, bool ignore_nonexistent = false) { m_data.apply_only(other, keys, ignore_nonexistent); this->touch(); }
    bool         set_key_value(const std::string &opt_key, ConfigOption *opt) { bool out = m_data.set_key_value(opt_key, opt); this->touch(); return out; }
    template<typename T>
    void         set(const std::string &opt_key, T value) { m_data.set(opt_key, value, true); this->touch(); }
    void         set_deserialize(const t_config_option_key &opt_key, const std::string &str, ConfigSubstitutionContext &substitution_context, bool append = false)
        { m_data.set_deserialize(opt_key, str, substitution_context, append); this->touch(); }
    bool         erase(const t_config_option_key &opt_key) { bool out = m_data.erase(opt_key); if (out) this->touch(); return out; }

    const DynamicPrintConfig&   get() const throw() { return m_data; }
    bool                        empty() const throw() { return m_data.empty(); }
    size_t                      size() const throw() { return m_data.size(); }
    auto                        cbegin() const { return m_data.cbegin(); }
    auto                        cend() const { return m_data.cend(); }
    t_config_option_keys        keys() const { return m_data.keys(); }
    bool                        has(const t_config_option_key &opt_key) const { return m_data.has(opt_key); }
    const ConfigOption*         option(const t_config_option_key &opt_key) const { return m_data.option(opt_key); }
    int                         opt_int(const t_config_option_key &opt_key) const { return m_data.opt_int(opt_key); }
    int                         extruder() const { return opt_int("extruder"); }
    double opt_float(const t_config_option_key &opt_key) const {
      return m_data.opt_float(opt_key);
    }
    double get_abs_value(const t_config_option_key &opt_key) const {
      return m_data.get_abs_value(opt_key);
    }
    std::string                 opt_serialize(const t_config_option_key &opt_key) const { return m_data.opt_serialize(opt_key); }

    virtual uint64_t    timestamp() const throw() { return m_timestamp; }
    bool                timestamp_matches(const ModelConfig &rhs) const throw() { return m_timestamp == rhs.m_timestamp; }
    void                touch() { m_timestamp = ++ s_last_timestamp; }

private:
    friend class cereal::access;
    template<class Archive> void serialize(Archive& ar) { ar(m_timestamp); ar(m_data); }

    uint64_t                    m_timestamp { 1 };
    DynamicPrintConfig          m_data;

    static uint64_t             s_last_timestamp;
};

template<class T>
static std::vector<T> get_flush_volumes_matrix(const std::vector<T> &fv_matrix, size_t extruder_id = -1, size_t nozzle_nums = 1, size_t filament_nums = 0)
{
    if (extruder_id == size_t(-1) || nozzle_nums <= 1)
        return fv_matrix;
    const auto square = [](size_t size) {
        const size_t side = size_t(std::llround(std::sqrt(double(size))));
        return side * side == size;
    };
    const size_t size = fv_matrix.size();
    if (filament_nums > 0 && size == filament_nums * filament_nums)
        return fv_matrix;
    if (square(size) && (size % nozzle_nums != 0 || !square(size / nozzle_nums)))
        return fv_matrix;
    const size_t step = size / nozzle_nums;
    const size_t id   = std::min(extruder_id, nozzle_nums - 1);
    return std::vector<T>(fv_matrix.begin() + step * id, fv_matrix.begin() + step * (id + 1));
}

template<class T>
static void set_flush_volumes_matrix(std::vector<T> &out_matrix, const std::vector<T> &fv_matrix, size_t extruder_id = -1, size_t nozzle_nums = 1)
{
    bool is_multi_extruder = false;
    if (extruder_id != -1 && nozzle_nums != 1) {
        std::copy(fv_matrix.begin(), fv_matrix.end(), out_matrix.begin() + size_t(out_matrix.size() / nozzle_nums * extruder_id + EPSILON));
    }
    else {
        out_matrix = std::vector<T>(fv_matrix.begin(), fv_matrix.end());
    }
}

template<class T>
static bool has_zero_flush_volume_for_used_filaments(const std::vector<T> &fv_matrix,
                                                      const std::vector<T> &flush_multipliers,
                                                      const std::vector<int> &used_filaments)
{
    if (used_filaments.size() < 2 || flush_multipliers.empty())
        return false;

    if (fv_matrix.size() % flush_multipliers.size() != 0)
        return false;

    const size_t matrix_len = fv_matrix.size() / flush_multipliers.size();
    const size_t row_len    = size_t(std::sqrt(double(matrix_len)));
    if (row_len < 2 || row_len * row_len != matrix_len)
        return false;

    std::vector<int> filtered_filaments;
    filtered_filaments.reserve(used_filaments.size());
    for (int filament_id : used_filaments) {
        if (filament_id <= 0 || filament_id > int(row_len))
            continue;
        if (std::find(filtered_filaments.begin(), filtered_filaments.end(), filament_id) == filtered_filaments.end())
            filtered_filaments.push_back(filament_id);
    }
    if (filtered_filaments.size() < 2)
        return false;

    for (T multiplier : flush_multipliers) {
        if (multiplier == 0)
            return true;
    }

    for (size_t nozzle_idx = 0; nozzle_idx < flush_multipliers.size(); nozzle_idx++) {
        const size_t block_offset = nozzle_idx * matrix_len;
        for (int from_id : filtered_filaments) {
            for (int to_id : filtered_filaments) {
                if (from_id == to_id)
                    continue;

                const size_t matrix_idx = block_offset + size_t(from_id - 1) * row_len + size_t(to_id - 1);
                if (matrix_idx < fv_matrix.size() && fv_matrix[matrix_idx] == 0)
                    return true;
            }
        }
    }

    return false;
}

size_t get_extruder_index(const GCodeConfig& config, unsigned int filament_id);

double nozzle_diameter_for_filament(const PrintConfig& config, int filament_id, bool is_bbl_printer);
}
namespace cereal {
    template <class Archive> struct specialize<Archive, Slic3r::DynamicPrintConfig, cereal::specialization::non_member_load_save> {};

    template<class Archive> void load(Archive& archive, Slic3r::DynamicPrintConfig &config)
    {
        size_t cnt;
        archive(cnt);
        config.clear();
        for (size_t i = 0; i < cnt; ++ i) {
            size_t serialization_key_ordinal;
            archive(serialization_key_ordinal);
            assert(serialization_key_ordinal > 0);
            auto it = Slic3r::print_config_def.by_serialization_key_ordinal.find(serialization_key_ordinal);
            if (it == Slic3r::print_config_def.by_serialization_key_ordinal.end())
                throw std::runtime_error("VendorCache: unknown serialization_key_ordinal " + std::to_string(serialization_key_ordinal) + " - cache is stale");
            config.set_key_value(it->second->opt_key, it->second->load_option_from_archive(archive));
        }
    }

    template<class Archive> void save(Archive& archive, const Slic3r::DynamicPrintConfig &config)
    {
        size_t cnt = config.size();
        archive(cnt);
        for (auto it = config.cbegin(); it != config.cend(); ++it) {
            const Slic3r::ConfigOptionDef* optdef = Slic3r::print_config_def.get(it->first);
            assert(optdef != nullptr);
            assert(optdef->serialization_key_ordinal > 0);
            archive(optdef->serialization_key_ordinal);
            optdef->save_option_to_archive(archive, it->second.get());
        }
    }
}

#endif
