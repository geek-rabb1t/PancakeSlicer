cmake_minimum_required(VERSION 3.13)
project(libslic3r)

if(NOT DEFINED ORCA_CHECK_GCODE_PLACEHOLDERS)
    set(ORCA_CHECK_GCODE_PLACEHOLDERS "0")
endif()

configure_file(${CMAKE_CURRENT_SOURCE_DIR}/libslic3r_version.h.in ${CMAKE_CURRENT_BINARY_DIR}/libslic3r_version.h @ONLY)

if (MINGW)
    add_compile_options(-Wa,-mbig-obj)
endif ()

option(BUILD_SHARED_LIBS "Build shared libs" OFF)
option(USE_SLIC3R_CONSOLE_LOG "Enable console logging in RelWithDebInfo builds" OFF)

set(core_sources
    AABBMesh.cpp
    AABBMesh.hpp
    AABBTreeIndirect.hpp
    AABBTreeLines.hpp
    PackedOutline.hpp
    PackedOutline.cpp
    Algorithm/LineSplit.cpp
    Algorithm/LineSplit.hpp
    Algorithm/RegionExpansion.cpp
    Algorithm/RegionExpansion.hpp
    AnyPtr.hpp
    AppConfig.cpp
    AppConfig.hpp
    Arachne/BeadingStrategy/BeadingStrategy.cpp
    Arachne/BeadingStrategy/BeadingStrategy.hpp
    Arachne/BeadingStrategy/BeadingStrategyFactory.cpp
    Arachne/BeadingStrategy/BeadingStrategyFactory.hpp
    Arachne/BeadingStrategy/DistributedBeadingStrategy.cpp
    Arachne/BeadingStrategy/DistributedBeadingStrategy.hpp
    Arachne/BeadingStrategy/LimitedBeadingStrategy.cpp
    Arachne/BeadingStrategy/LimitedBeadingStrategy.hpp
    Arachne/BeadingStrategy/OuterWallInsetBeadingStrategy.cpp
    Arachne/BeadingStrategy/OuterWallInsetBeadingStrategy.hpp
    Arachne/BeadingStrategy/RedistributeBeadingStrategy.cpp
    Arachne/BeadingStrategy/RedistributeBeadingStrategy.hpp
    Arachne/BeadingStrategy/WideningBeadingStrategy.cpp
    Arachne/BeadingStrategy/WideningBeadingStrategy.hpp
    Arachne/SkeletalTrapezoidation.cpp
    Arachne/SkeletalTrapezoidation.hpp
    Arachne/SkeletalTrapezoidationEdge.hpp
    Arachne/SkeletalTrapezoidationGraph.cpp
    Arachne/SkeletalTrapezoidationGraph.hpp
    Arachne/SkeletalTrapezoidationJoint.hpp
    Arachne/utils/ExtrusionJunction.hpp
    Arachne/utils/ExtrusionLine.cpp
    Arachne/utils/ExtrusionLine.hpp
    Arachne/utils/HalfEdge.hpp
    Arachne/utils/HalfEdgeGraph.hpp
    Arachne/utils/HalfEdgeNode.hpp
    Arachne/utils/PolygonsPointIndex.hpp
    Arachne/utils/PolygonsSegmentIndex.hpp
    Arachne/utils/PolylineStitcher.cpp
    Arachne/utils/PolylineStitcher.hpp
    Arachne/utils/SparseGrid.hpp
    Arachne/utils/SparseLineGrid.hpp
    Arachne/utils/SparsePointGrid.hpp
    Arachne/utils/SquareGrid.cpp
    Arachne/utils/SquareGrid.hpp
    Arachne/WallToolPaths.cpp
    Arachne/WallToolPaths.hpp
    ArcFitter.cpp
    ArcFitter.hpp
    BeltSliceStrategy.cpp
    BeltSliceStrategy.hpp
    BeltTransform.cpp
    BeltTransform.hpp
    BoundingBox.cpp
    BoundingBox.hpp
    BridgeDetector.cpp
    BridgeDetector.hpp
    BrimEarsPoint.hpp
    BuildLabel.cpp
    BuildLabel.hpp
    BuildVolume.cpp
    BuildVolume.hpp
    ChunkedVector.hpp
    Circle.cpp
    Circle.hpp
    ClipperPrepared.hpp
    ClipperUtils.cpp
    ClipperUtils.hpp
    ClipperZUtils.cpp
    ClipperZUtils.hpp
    Color.cpp
    Color.hpp
    ColorDecomposeRecipe.cpp
    ColorDecomposeRecipe.hpp
    CommonDefs.hpp
    Config.cpp
    Config.hpp
    ConnectedBodies.cpp
    ConnectedBodies.hpp
    CustomGCode.cpp
    CustomGCode.hpp
    DynamicPrintConfig.hpp
    EdgeGrid.cpp
    EdgeGrid.hpp
    ElephantFootCompensation.cpp
    ElephantFootCompensation.hpp
    Emboss.cpp
    Emboss.hpp
    EmbossShape.hpp
    enum_bitmask.hpp
    Execution/Execution.hpp
    Execution/ExecutionSeq.hpp
    Execution/ExecutionTBB.hpp
    ExPolygon.cpp
    ExPolygon.hpp
    ExPolygonSerialize.hpp
    ExPolygonsIndex.cpp
    ExPolygonsIndex.hpp
    Extruder.cpp
    Extruder.hpp
    ExtrusionEntity.cpp
    ExtrusionEntity.hpp
    ExtrusionEntityCollection.cpp
    ExtrusionEntityCollection.hpp
    FaceDetector.cpp
    FaceDetector.hpp
    Feature/FuzzySkin/FuzzySkin.cpp
    Feature/FuzzySkin/FuzzySkin.hpp
    FilamentGroup.cpp
    FilamentGroup.hpp
    FilamentGroupUtils.cpp
    FilamentGroupUtils.hpp
    FilamentMixer.cpp
    FilamentMixer.hpp
    FilamentMixerModel.hpp
    Fill/FillData.hpp
    FloatLanes.hpp
    Flow.cpp
    Flow.hpp
    FlushVolCalc.cpp
    FlushVolCalc.hpp
    FlushVolPredictor.cpp
    FlushVolPredictor.hpp
    format.hpp
    Format/MeshCodecs.hpp
    Format/AssimpImport.hpp
    Format/objparser.cpp
    Format/objparser.hpp
    GCode/AdaptivePAInterpolator.cpp
    GCode/AdaptivePAInterpolator.hpp
    GCode/BeltBackTransform.cpp
    GCode/BeltBackTransform.hpp
    GCode/GentleMoves.cpp
    GCode/GentleMoves.hpp
    GCode/MachineFrameTransform.cpp
    GCode/MachineFrameTransform.hpp
    GCode/MachineKinematics.cpp
    GCode/MachineKinematics.hpp
    GCode/OrderingStrategies.cpp
    GCode/OrderingStrategies.hpp
    GCode/PchipInterpolatorHelper.cpp
    GCode/PchipInterpolatorHelper.hpp
    GCode/PlainDecimal.hpp
    GCode/PreciseSeam.cpp
    GCode/PreciseSeam.hpp
    GCode/RetractWhenCrossingPerimeters.cpp
    GCode/RetractWhenCrossingPerimeters.hpp
    GCode/SmallAreaInfillFlowCompensator.cpp
    GCode/SmallAreaInfillFlowCompensator.hpp
    GCode/ThumbnailData.cpp
    GCode/ThumbnailData.hpp
    GCode/Thumbnails.cpp
    GCode/Thumbnails.hpp
    GCode/ToolKinematics.cpp
    GCode/ToolKinematics.hpp
    GCode/ToolOrderUtils.cpp
    GCode/ToolOrderUtils.hpp
    GCode/WipePathHelpers.cpp
    GCode/WipePathHelpers.hpp
    GCodeReader.cpp
    GCodeReader.hpp
    Geometry.cpp
    Geometry.hpp
    Geometry/ArcWelder.hpp
    Geometry/Bicubic.hpp
    Geometry/Circle.cpp
    Geometry/Circle.hpp
    Geometry/ConvexHull.cpp
    Geometry/ConvexHull.hpp
    Geometry/Curves.hpp
    Geometry/MedialAxis.cpp
    Geometry/MedialAxis.hpp
    Geometry/Voronoi.cpp
    Geometry/Voronoi.hpp
    Geometry/VoronoiCircles.hpp
    Geometry/VoronoiOffset.cpp
    Geometry/VoronoiOffset.hpp
    Geometry/VoronoiSweep.hpp
    Geometry/VoronoiTraits.hpp
    Geometry/VoronoiUtils.cpp
    Geometry/VoronoiUtils.hpp
    Geometry/VoronoiUtilsCgal.cpp
    Geometry/VoronoiUtilsCgal.hpp
    Geometry/VoronoiVisualUtils.hpp
    IMEXHelpers.cpp
    IMEXHelpers.hpp
    IMEXZones.cpp
    IMEXZones.hpp
    InstanceLock.cpp
    InstanceLock.hpp
    Int128.hpp
    JoinWalls.cpp
    JoinWalls.hpp
    KDTreeIndirect.hpp
    libslic3r.cpp
    libslic3r.h
    Line.cpp
    Line.hpp
    LocalesUtils.cpp
    LocalesUtils.hpp
    MarchingSquares.hpp
    MaterialType.cpp
    MaterialType.hpp
    MeshEdges.hpp
    MeshSplitImpl.hpp
    MinAreaBoundingBox.cpp
    MinAreaBoundingBox.hpp
    MinimumSpanningTree.cpp
    MinimumSpanningTree.hpp
    miniz_extension.cpp
    miniz_extension.hpp
    MTUtils.hpp
    MultiNozzleUtils.cpp
    MultiNozzleUtils.hpp
    MultiPoint.cpp
    MultiPoint.hpp
    MutablePolygon.cpp
    MutablePolygon.hpp
    MutablePriorityQueue.hpp
    NormalUtils.cpp
    NormalUtils.hpp
    NSVGUtils.cpp
    NSVGUtils.hpp
    ObjectID.cpp
    ObjectID.hpp
    OutlineDistancer.hpp
    PackedBytes.hpp
    ParallelResolve.hpp
    ParameterUtils.cpp
    ParameterUtils.hpp
    pchheader.hpp
    PerimeterGenerator.cpp
    PerimeterGenerator.hpp
    PlaceholderParser.cpp
    PlaceholderParser.hpp
    Platform.cpp
    Platform.hpp
    PNGReadWrite.cpp
    PNGReadWrite.hpp
    Point.cpp
    Point.hpp
    Polygon.cpp
    Polygon.hpp
    Polyline.cpp
    Polyline.hpp
    Preset.cpp
    Preset.hpp
    PreFlightProver.cpp
    PreFlightProver.hpp
    PresetBundle.cpp
    PresetBundle.hpp
    PresetCacheFormat.cpp
    PresetCacheFormat.hpp
    PrincipalComponents2D.cpp
    PrincipalComponents2D.hpp
    PrintConfig.cpp
    PrintConfig.hpp
    ProjectTask.hpp
    PublishSettings.cpp
    PublishSettings.hpp
    QuadricEdgeCollapse.cpp
    QuadricEdgeCollapse.hpp
    RoundCurves.cpp
    RoundCurves.hpp
    ShortEdgeCollapse.cpp
    ShortEdgeCollapse.hpp
    ShortestPath.cpp
    ShortestPath.hpp
    SLA/Concurrency.hpp
    SLA/IndexedMesh.cpp
    SLA/IndexedMesh.hpp
    SLA/SupportPoint.hpp
    Support/BeltFloorContext.cpp
    Support/BeltFloorContext.hpp
    Surface.cpp
    Surface.hpp
    SurfaceCollection.cpp
    SurfaceCollection.hpp
    SVG.cpp
    SVG.hpp
    Technologies.hpp
    Tesselate.cpp
    Tesselate.hpp
    TextConfiguration.hpp
    TexturePainting.hpp
    Thread.cpp
    Thread.hpp
    Time.cpp
    Time.hpp
    TriangleMesh.cpp
    TriangleMesh.hpp
    TriangleMeshSlicer.cpp
    TriangleMeshSlicer.hpp
    TriangleSelector.cpp
    TriangleSelector.hpp
    TriangleSetSampling.cpp
    TriangleSetSampling.hpp
    utils.cpp
    Utils.hpp
    VariableWidth.cpp
    VariableWidth.hpp
    VerticalScan.hpp
    WarningCode.hpp
    WaveOverhangs/WaveOverhangs.cpp
    WaveOverhangs/WaveOverhangs.hpp
)

set(fill_sources
    BandLines.cpp
    BandLines.hpp
    Fill/Fill3DHoneycomb.cpp
    Fill/Fill3DHoneycomb.hpp
    Fill/FillAdaptive.cpp
    Fill/FillAdaptive.hpp
    Fill/FillAdaptiveTriangles.cpp
    Fill/FillAdaptiveTriangles.hpp
    Fill/FillBase.cpp
    Fill/FillBase.hpp
    Fill/FillConcentric.cpp
    Fill/FillConcentric.hpp
    Fill/FillConcentricInternal.cpp
    Fill/FillConcentricInternal.hpp
    Fill/FillCornerSmoothing.cpp
    Fill/FillCornerSmoothing.hpp
    Fill/FillCrossHatch.cpp
    Fill/FillCrossHatch.hpp
    Fill/FillGyroid.cpp
    Fill/FillGyroid.hpp
    Fill/FillHoneycomb.cpp
    Fill/FillHoneycomb.hpp
    Fill/FillLightning.cpp
    Fill/FillLightning.hpp
    Fill/FillLine.cpp
    Fill/FillLine.hpp
    Fill/FillOneStroke.cpp
    Fill/FillOneStroke.hpp
    Fill/FillOpenFlow.cpp
    Fill/FillOpenFlow.hpp
    Fill/FillPlanePath.cpp
    Fill/FillPlanePath.hpp
    Fill/FillRectilinear.cpp
    Fill/FillRectilinear.hpp
    Fill/FillSpiralInset.cpp
    Fill/FillSpiralInset.hpp
    Fill/FillStaggered.cpp
    Fill/FillStaggered.hpp
    Fill/FillTpmsAdaptive.cpp
    Fill/FillTpmsAdaptive.hpp
    Fill/FillTpmsD.cpp
    Fill/FillTpmsD.hpp
    Fill/FillTpmsFK.cpp
    Fill/FillTpmsFK.hpp
    Fill/Lightning/DistanceField.cpp
    Fill/Lightning/DistanceField.hpp
    Fill/Lightning/Generator.cpp
    Fill/Lightning/Generator.hpp
    Fill/Lightning/Layer.cpp
    Fill/Lightning/Layer.hpp
    Fill/Lightning/TreeNode.cpp
    Fill/Lightning/TreeNode.hpp
)

set(libslic3r_sources
    Arrange.cpp
    Arrange.hpp
    ArrangeGrid.cpp
    ArrangeGrid.hpp
    BedSway.cpp
    BedSway.hpp
    BeltBrim.cpp
    BeltBrim.hpp
    BeltGCode.cpp
    BeltGCode.hpp
    BeltPurge.cpp
    BrickWalls.cpp
    BrickWalls.hpp
    BridgeEnds.cpp
    BridgeEnds.hpp
    Brim.cpp
    Brim.hpp
    calib.cpp
    calib.hpp
    ColourBands.cpp
    ColourBands.hpp
    ContourZ.cpp
    CutUtils.cpp
    CutUtils.hpp
    Feature/Interlocking/InterlockingGenerator.cpp
    Feature/Interlocking/InterlockingGenerator.hpp
    Feature/Interlocking/VoxelUtils.cpp
    Feature/Interlocking/VoxelUtils.hpp
    Fill/Fill.cpp
    Fill/Fill.hpp
    FlatFaces.cpp
    FlatFaces.hpp
    FloorEdges.cpp
    FloorEdges.hpp
    Format/3mf.cpp
    Format/3mf.hpp
    Format/AMF.cpp
    Format/AMF.hpp
    Format/bbs_3mf.cpp
    Format/bbs_3mf.hpp
    Format/DRC.cpp
    Format/DRC.hpp
    Format/OBJ.cpp
    Format/OBJ.hpp
    Format/ResourcePathUtils.hpp
    Format/STEP.cpp
    Format/NativeStep.cpp
    Format/NativeStep.hpp
    Format/STEP.hpp
    Format/STL.cpp
    Format/STL.hpp
    Format/svg.cpp
    Format/svg.hpp
    GCode.cpp
    GCode.hpp
    GCode/AdaptivePAProcessor.cpp
    GCode/AdaptivePAProcessor.hpp
    GCode/AvoidCrossingPerimeters.cpp
    GCode/AvoidCrossingPerimeters.hpp
    GCode/BeltKinematics.cpp
    GCode/BeltKinematics.hpp
    GCode/ClearanceRepair.cpp
    GCode/ClearanceRepair.hpp
    GCode/ClearanceVerifier.cpp
    GCode/ClearanceVerifier.hpp
    GCode/ConflictChecker.cpp
    GCode/ConflictChecker.hpp
    GCode/ConflictResult.hpp
    GCode/ConformalCooling.cpp
    GCode/ConformalCooling.hpp
    GCode/ConformalEmit.cpp
    GCode/ConformalEmit.hpp
    GCode/ConformalTravel.cpp
    GCode/ConformalTravel.hpp
    GCode/CoolingBuffer.cpp
    GCode/CoolingBuffer.hpp
    GCode/CoolingShare.cpp
    GCode/CoolingShare.hpp
    GCode/ElegooGCodeProcessorHelper.cpp
    GCode/ExtrusionProcessor.hpp
    GCode/FanMover.cpp
    GCode/FanMover.hpp
    GCode/GCodeProcessor.cpp
    GCode/GCodeProcessor.hpp
    GCode/MoveArchive.cpp
    GCode/MoveArchive.hpp
    GCode/OverhangFade.hpp
    GCode/PreciseSeamInternal.hpp
    GCode/PressureEqualizer.cpp
    GCode/PressureEqualizer.hpp
    GCode/PrintExtents.cpp
    GCode/PrintExtents.hpp
    GCode/SeamOcclusion.hpp
    GCode/SeamOutline.hpp
    GCode/SeamPlacer.cpp
    GCode/SeamPlacer.hpp
    GCode/SpiralVase.cpp
    GCode/SpiralVase.hpp
    GCode/ThreadSeams.cpp
    GCode/ThreadSeams.hpp
    GCode/TimeEstimate.cpp
    GCode/TimeEstimate.hpp
    GCode/TimelapsePosPicker.cpp
    GCode/TimelapsePosPicker.hpp
    GCode/ToolOrdering.cpp
    GCode/ToolOrdering.hpp
    GCode/WallContinuity.hpp
    GCode/WipeTower.cpp
    GCode/WipeTower.hpp
    GCode/WipeTower2.cpp
    GCode/WipeTower2.hpp
    GCode/WipeTowerEstimate.cpp
    GCode/WipeTowerEstimate.hpp
    GCodeWriter.cpp
    GCodeWriter.hpp
    GripRibs.cpp
    GripRibs.hpp
    HangingHoles.cpp
    HangingHoles.hpp
    HiddenColours.cpp
    HiddenColours.hpp
    HiddenPurge.cpp
    HiddenPurge.hpp
    HoleWashers.cpp
    HoleWashers.hpp
    FlexFill.cpp
    FlexFill.hpp
    FlexSolver.cpp
    FlexSolver.hpp
    StrengthOrient.cpp
    StrengthOrient.hpp
    WallStrips.cpp
    WallStrips.hpp
    HoveringFeet.cpp
    HoveringFeet.hpp
    InsertPauses.cpp
    InsertPauses.hpp
    InterfaceSwaps.cpp
    InterfaceSwaps.hpp
    JointGaps.cpp
    JointGaps.hpp
    Layer.cpp
    LiveLayer.cpp
    LiveLayer.hpp
    Layer.hpp
    AllowedWorkers.hpp
    LayerWorkQueue.hpp
    LayerGaps.cpp
    LayerGaps.hpp
    LayerRegion.cpp
    LiftingEdges.cpp
    LiftingEdges.hpp
    LineDirections.cpp
    LineDirections.hpp
    Model.cpp
    Model.hpp
    ModelArrange.cpp
    ModelArrange.hpp
    MultiMaterialSegmentation.cpp
    MultiMaterialSegmentation.hpp
    Orient.cpp
    Orient.hpp
    PackedLayer.cpp
    PackedLayer.hpp
    Print.cpp
    Print.hpp
    PrintApply.cpp
    PrintBase.cpp
    PrintBase.hpp
    PrintObject.cpp
    PrintObjectSlice.cpp
    PrintRegion.cpp
    RoundHoles.cpp
    RoundHoles.hpp
    RepeatedLayers.cpp
    RepeatedLayers.hpp
    SharedWalls.cpp
    SharedWalls.hpp
    SidewaysHoles.cpp
    SidewaysHoles.hpp
    SLA/Hollowing.hpp
    Slicing.cpp
    Slicing.hpp
    SlicingAdaptive.cpp
    SlicingAdaptive.hpp
    SolidFeet.cpp
    SolidFeet.hpp
    SolidTeeth.cpp
    SolidTeeth.hpp
    SteadyBase.cpp
    SteadyBase.hpp
    Stiffness.cpp
    Stiffness.hpp
    Support/SupportCommon.cpp
    Support/SupportCommon.hpp
    Support/SupportLayer.hpp
    Support/SupportMaterial.cpp
    Support/SupportMaterial.hpp
    Support/SupportParameters.hpp
    Support/SupportSpotsGenerator.cpp
    Support/SupportSpotsGenerator.hpp
    Support/SupportStrips.cpp
    Support/SupportStrips.hpp
    Support/TreeModelVolumes.cpp
    Support/TreeModelVolumes.hpp
    Support/TreeSupport.cpp
    Support/TreeSupport.hpp
    Support/TreeSupport3D.cpp
    Support/TreeSupport3D.hpp
    Support/TreeSupportCommon.hpp
    TearOffBraces.cpp
    TearOffBraces.hpp
    TextureDisplacement.hpp
    VaseRibs.cpp
    VaseRibs.hpp
    VaseSlopes.cpp
    VaseSlopes.hpp
    ZRivets.cpp
    ZRivets.hpp
)

include(Nonplanar/sources.cmake)
list(APPEND libslic3r_sources ${nonplanar_sources})

if (APPLE)
    list(APPEND libslic3r_sources
            Format/ModelIO.hpp
            Format/ModelIO.mm
        )
    list(APPEND core_sources MacUtils.mm)
endif ()

set(asm_dispatch_sources
    Arachne/WallToolPaths.cpp Fill/FillGyroid.cpp Fill/FillRectilinear.cpp Geometry/Voronoi.cpp ShortestPath.cpp
    FlatFaces.cpp LayerGaps.cpp MultiPoint.cpp PackedOutline.cpp Polygon.cpp PrintApply.cpp TriangleMesh.cpp
    TriangleMeshSlicer.cpp asm/MeshAsm.cpp GCodeWriter.cpp GCode/SeamPlacer.cpp GCode/ThreadSeams.cpp GCode/MoveArchive.cpp)
if (PANCAKE_X86_ASM)
    list(APPEND core_sources Fill/asmfill.S asm/DouglasPeucker.S asm/DouglasPeucker3.S asm/OutlineClear.S asm/PointInPolygon.S asm/VoronoiCentres.S asm/VoronoiQueue.S asm/WallOrder.S asm/MeshAsm.cpp asm/MeshAsm.hpp asm/asmmesh.S asm/asmseams.S asm/asmvoronoi.S asm/asmvoronoi.h)
    list(APPEND libslic3r_sources asm/EmitXYE.S)
    set_property(SOURCE ${asm_dispatch_sources} APPEND PROPERTY COMPILE_DEFINITIONS PANCAKE_X86_ASM)
    set_property(SOURCE GCode/MoveArchive.cpp APPEND PROPERTY COMPILE_OPTIONS -ffp-contract=off)
endif ()

add_library(libslic3r_deps INTERFACE)
add_library(libslic3r_core STATIC ${core_sources} "${CMAKE_CURRENT_BINARY_DIR}/libslic3r_version.h")
add_library(libslic3r_fill STATIC ${fill_sources})
add_library(libslic3r_nonplanar STATIC ${nonplanar_core_sources})
add_library(libslic3r STATIC ${libslic3r_sources})
set(libslic3r_modules libslic3r_core libslic3r_fill libslic3r_nonplanar libslic3r)
if (NOT MSVC AND (CMAKE_OSX_ARCHITECTURES MATCHES "arm64" OR (CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$" AND NOT CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")))
    foreach(_m IN LISTS libslic3r_modules)
        target_compile_options(${_m} PRIVATE -ffp-contract=off)
    endforeach()
endif ()
if (SLIC3R_UNITY_BUILD)
    set_target_properties(${libslic3r_modules} PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 8)
    set_source_files_properties(
        ${asm_dispatch_sources}
        AABBMesh.cpp AppConfig.cpp Arachne/SkeletalTrapezoidation.cpp ClipperUtils.cpp ClipperZUtils.cpp
        Config.cpp Emboss.cpp Feature/FuzzySkin/FuzzySkin.cpp FilamentGroup.cpp Format/AssimpImport.cpp
        Format/objparser.cpp Geometry.cpp Geometry/VoronoiOffset.cpp Geometry/VoronoiUtilsCgal.cpp IMEXHelpers.cpp MinAreaBoundingBox.cpp
        miniz_extension.cpp PerimeterGenerator.cpp PlaceholderParser.cpp
        Preset.cpp PresetBundle.cpp PrintConfig.cpp SLA/IndexedMesh.cpp
        TriangleSelector.cpp utils.cpp WaveOverhangs/WaveOverhangs.cpp
        Fill/FillAdaptive.cpp Fill/FillBase.cpp Fill/FillStaggered.cpp Fill/FillTpmsAdaptive.cpp
        Arrange.cpp ArrangeGrid.cpp Brim.cpp calib.cpp CutUtils.cpp Fill/Fill.cpp
        Format/3mf.cpp Format/AMF.cpp Format/bbs_3mf.cpp Format/DRC.cpp Format/OBJ.cpp Format/STEP.cpp Format/STL.cpp
        GCode.cpp GCode/AvoidCrossingPerimeters.cpp GCode/ClearanceRepair.cpp GCode/ClearanceVerifier.cpp
        GCode/ConformalEmit.cpp GCode/CoolingBuffer.cpp GCode/GCodeProcessor.cpp
        GCode/ToolOrdering.cpp GCode/WipeTower.cpp GCode/WipeTower2.cpp
        FlexFill.cpp FlexSolver.cpp LayerRegion.cpp SharedWalls.cpp Model.cpp MultiMaterialSegmentation.cpp Orient.cpp
        Print.cpp PrintObject.cpp PrintObjectSlice.cpp Support/SupportCommon.cpp
        Support/SupportMaterial.cpp Support/TreeModelVolumes.cpp Support/TreeSupport.cpp Support/TreeSupport3D.cpp
        Nonplanar/FieldOrder.cpp Nonplanar/LayerFieldOpt.cpp Nonplanar/NpField.cpp Nonplanar/AutoMode.cpp
        Nonplanar/Calibration.cpp Nonplanar/ConformalBottom.cpp Nonplanar/ConformalVolume.cpp
        Nonplanar/RotarySkin.cpp Nonplanar/StrengthRoads.cpp Nonplanar/WaveVase.cpp
        Nonplanar/ConformalLayers.cpp Nonplanar/ConformalShells.cpp Nonplanar/CurvedOverhang.cpp
        Nonplanar/CurvedTopsSchedule.cpp Nonplanar/DeformSlice.cpp Nonplanar/LayerSources.cpp
        Nonplanar/Multiplanar.cpp Nonplanar/MultiplanarConfirm.cpp Nonplanar/NativePrint.cpp
        Nonplanar/OrientationField.cpp Nonplanar/PatchTools.cpp Nonplanar/RingOrder.cpp Nonplanar/ShellPaths.cpp
        Nonplanar/StressField.cpp
        ${nonplanar_research_sources} ${nonplanar_research_core_sources} MacUtils.mm Format/ModelIO.mm
        PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)
endif ()
source_group(TREE ${CMAKE_CURRENT_SOURCE_DIR} FILES ${core_sources} ${fill_sources} ${nonplanar_core_sources}
    ${libslic3r_sources})

if (SLIC3R_STATIC)
    set(CGAL_Boost_USE_STATIC_LIBS ON CACHE BOOL "" FORCE)
endif ()
set(CGAL_DO_NOT_WARN_ABOUT_CMAKE_BUILD_TYPE ON CACHE BOOL "" FORCE)

cmake_policy(PUSH)
cmake_policy(SET CMP0011 NEW)
set(CMAKE_POLICY_DEFAULT_CMP0167 NEW)
find_package(CGAL 6.2 REQUIRED)
find_package(assimp REQUIRED)
unset(CMAKE_POLICY_DEFAULT_CMP0167)
cmake_policy(POP)

add_library(libslic3r_cgal OBJECT
    CutSurface.hpp CutSurface.cpp
    IntersectionPoints.hpp IntersectionPoints.cpp
    MeshBoolean.hpp
    MeshBoolean_cgal.hpp MeshBoolean_cgal.cpp
    MeshBoolean_igl.cpp
    MeshBoolean_mcut.cpp
    MeshBoolean_remesh.cpp
    MeshBoolean_repair.cpp
    TryCatchSignal.hpp TryCatchSignal.cpp
    Triangulation.hpp Triangulation.cpp
)
target_include_directories(libslic3r_cgal PRIVATE ${CMAKE_CURRENT_BINARY_DIR})

get_target_property(_cgal_tgt CGAL::CGAL ALIASED_TARGET)
if (NOT TARGET ${_cgal_tgt})
    set (_cgal_tgt CGAL::CGAL)
endif ()
get_target_property(_opts ${_cgal_tgt} INTERFACE_COMPILE_OPTIONS)
if (_opts)
    set(_opts_bad "${_opts}")
    set(_opts_good "${_opts}")
    list(FILTER _opts_bad INCLUDE REGEX frounding-math)
    list(FILTER _opts_good EXCLUDE REGEX frounding-math)
    set_target_properties(${_cgal_tgt} PROPERTIES INTERFACE_COMPILE_OPTIONS "${_opts_good}")
    target_compile_options(libslic3r_cgal PRIVATE "${_opts_bad}")
endif()

if (IS_CLANG_CL)
    target_compile_options(libslic3r_cgal PRIVATE -Wno-overriding-option)
endif ()

target_link_libraries(libslic3r_cgal PRIVATE ${_cgal_tgt} admesh libigl mcut boost_libs)

if (MSVC AND "${CMAKE_SIZEOF_VOID_P}" STREQUAL "4")
    target_compile_definitions(libslic3r_cgal PRIVATE CGAL_DO_NOT_USE_MPZF)
endif ()

if (PANCAKE_ENABLE_RESEARCH_OPTIMIZERS)
    target_compile_definitions(libslic3r_core PUBLIC PANCAKE_ENABLE_RESEARCH_OPTIMIZERS)
endif ()
target_compile_definitions(libslic3r_core PUBLIC -DUSE_TBB -DTBB_USE_CAPTURED_EXCEPTION=0)
if (USE_SLIC3R_CONSOLE_LOG)
    target_compile_definitions(libslic3r_deps INTERFACE $<$<CONFIG:RelWithDebInfo>:SLIC3R_CONSOLE_LOG>)
endif()
target_include_directories(libslic3r_deps INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
target_include_directories(libslic3r_core PUBLIC ${CMAKE_CURRENT_BINARY_DIR})
target_include_directories(libslic3r_core SYSTEM PUBLIC ${EXPAT_INCLUDE_DIRS})

set(_git_commit_hash_header "${CMAKE_CURRENT_BINARY_DIR}/git_commit_hash.h")
add_custom_target(git_commit_hash_header
    BYPRODUCTS "${_git_commit_hash_header}"
    COMMAND ${CMAKE_COMMAND}
        "-DSOURCE_DIR=${CMAKE_SOURCE_DIR}"
        "-DOUT_FILE=${_git_commit_hash_header}"
        -P "${CMAKE_CURRENT_LIST_DIR}/GitCommitHash.cmake"
    COMMENT "Resolving the git commit hash")
add_dependencies(libslic3r_core git_commit_hash_header)

set(OpenCASCADE_DIR "${CMAKE_PREFIX_PATH}/lib/cmake/occt")
find_package(OpenCASCADE REQUIRED)
target_include_directories(libslic3r_core SYSTEM PUBLIC ${OpenCASCADE_INCLUDE_DIR})

if (CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set_property(GLOBAL PROPERTY FIND_LIBRARY_USE_LIB64_PATHS TRUE)
endif ()
find_package(JPEG REQUIRED)
find_package(Draco REQUIRED)

option(PANCAKE_MESH_FORMAT_PLUGIN "Load Assimp and Draco from a sibling Linux plugin" OFF)
set(mesh_codec_sources Format/AssimpImport.cpp Format/DracoCodec.cpp)
if (PANCAKE_MESH_FORMAT_PLUGIN)
    if (NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
        message(FATAL_ERROR "PANCAKE_MESH_FORMAT_PLUGIN requires Linux")
    endif ()
    add_library(pancake_assimp MODULE Format/MeshCodecPlugin.cpp ${mesh_codec_sources})
    target_link_libraries(pancake_assimp PRIVATE assimp::assimp draco::draco admesh boost_libs ZLIB::ZLIB)
    target_link_options(pancake_assimp PRIVATE -Wl,--exclude-libs,ALL -Wl,-z,defs)
    set_target_properties(pancake_assimp PROPERTIES
        CXX_VISIBILITY_PRESET hidden
        VISIBILITY_INLINES_HIDDEN ON
        LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests/fff_print")
    target_sources(libslic3r_core PRIVATE Format/MeshCodecLoader.cpp)
    add_dependencies(libslic3r_core pancake_assimp)
else ()
    target_sources(libslic3r_core PRIVATE ${mesh_codec_sources})
endif ()

set(OCCT_LIBS
    TKDESTEP
    TKDE
    TKXCAF
    TKXSBase
    TKVCAF
    TKCAF
    TKLCAF
    TKCDF
    TKV3d
    TKService
    TKMesh
    TKBO
    TKPrim
    TKHLR
    TKShHealing
    TKTopAlgo
    TKGeomAlgo
    TKBRep
    TKGeomBase
    TKG3d
    TKG2d
    TKMath
    TKernel
)
set(OCCT_LIBS "${OCCT_LIBS}" CACHE INTERNAL "OCCT toolkits linked by libslic3r")
if (WIN32)
    get_target_property(_occt_configs TKernel IMPORTED_CONFIGURATIONS)
    list(GET _occt_configs 0 _occt_fallback)
    foreach (_build_config IN ITEMS DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
        set(_occt_config ${_occt_fallback})
        if (_build_config IN_LIST _occt_configs)
            set(_occt_config ${_build_config})
        endif ()
        get_target_property(_occt_dll TKernel IMPORTED_LOCATION_${_occt_config})
        get_filename_component(_occt_bin "${_occt_dll}" DIRECTORY)
        set(OCCT_BIN_DIR_${_build_config} "${_occt_bin}" CACHE INTERNAL "OCCT DLL directory for ${_build_config} builds")
    endforeach ()
endif ()

target_link_libraries(libslic3r_core
    PUBLIC
        Eigen3::Eigen
        admesh
        libigl
        libnest2d
        miniz
    PRIVATE
        libslic3r_cgal
    )
if (NOT PANCAKE_MESH_FORMAT_PLUGIN)
    target_link_libraries(libslic3r_core PRIVATE assimp::assimp draco::draco)
endif ()
target_link_libraries(libslic3r_fill PUBLIC libslic3r_core)
target_link_libraries(libslic3r_nonplanar PUBLIC libslic3r_core)
target_link_libraries(libslic3r PUBLIC libslic3r_core PRIVATE libslic3r_fill libslic3r_nonplanar)
target_link_libraries(libslic3r_deps
    INTERFACE
        ${CMAKE_DL_LIBS}
        ${EXPAT_LIBRARIES}
        ${OCCT_LIBS}
        boost_libs
        cereal::cereal
        Clipper2
        glu-libtess
        JPEG::JPEG
        mcut
        noise::noise
        PNG::PNG
        qhull
        qoi
        semver
        TBB::tbb
        TBB::tbbmalloc
        ZLIB::ZLIB
    )

if(NOT WIN32)
    if (NOT TARGET freetype)
        add_library(freetype INTERFACE IMPORTED GLOBAL)
        target_link_libraries(freetype INTERFACE ${FREETYPE_LIBRARIES})
    endif ()
    target_link_libraries(libslic3r_deps INTERFACE ${FREETYPE_LIBRARIES} ${ZLIB_LIBRARIES})
endif()

if (APPLE)
    find_library(FOUNDATION Foundation REQUIRED)
    find_library(MODELIO ModelIO REQUIRED)
    target_link_libraries(libslic3r_deps INTERFACE ${FOUNDATION} ${MODELIO})
endif ()

if(WIN32)
    target_link_libraries(libslic3r_deps INTERFACE Psapi.lib bcrypt.lib)
endif()

if(SLIC3R_PROFILE)
    target_link_libraries(libslic3r_deps INTERFACE Shiny)
endif()

if (WIN32)
    target_compile_definitions(libslic3r_core PUBLIC "WIN32_LEAN_AND_MEAN=" "NOMINMAX")
endif ()

set_source_files_properties(ClipperZUtils.cpp PROPERTIES SKIP_PRECOMPILE_HEADERS ON)
foreach (_module IN LISTS libslic3r_modules)
    target_link_libraries(${_module} PRIVATE libslic3r_deps)
    encoding_check(${_module})
    if (SLIC3R_PCH AND NOT SLIC3R_SYNTAXONLY)
        if (_module STREQUAL "libslic3r_core")
            target_precompile_headers(${_module} PRIVATE pchheader.hpp <clipper2/clipper.h> Point.hpp Polygon.hpp PrintConfig.hpp)
        else ()
            target_precompile_headers(${_module} REUSE_FROM libslic3r_core)
        endif ()
        target_compile_options(${_module} PRIVATE "$<$<CXX_COMPILER_ID:Clang,AppleClang>:SHELL:-Xclang -fno-pch-timestamp>")
    endif ()
endforeach ()
if (APPLE)
    set_source_files_properties(MacUtils.mm Format/ModelIO.mm PROPERTIES SKIP_PRECOMPILE_HEADERS ON)
endif ()
