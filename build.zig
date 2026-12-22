const std = @import("std");

/// The translation units of the vendored Jolt library that zjolt compiles.
///
/// Taken from upstream's own `Jolt/Jolt.cmake` unconditional source list and
/// written out explicitly rather than globbed, for two reasons: a glob would
/// silently start compiling whatever a future re-vendor drops in, and several
/// of Jolt's directories need SDKs that have no place in a physics package.
///
/// Not compiled, deliberately (see UPSTREAM.md):
///
///   * `Compute/{DX12,VK,MTL}` — GPU compute backends, which need the
///     Direct3D 12, Vulkan or Metal SDKs. A host that has one supplies it
///     through `ZJoltComputeInterface` instead; see `ffi/zjolt_hair.h`.
///
/// `ObjectStream/*.cpp` is compiled separately, under `-Dobject_stream`
/// (`object_stream_sources`, below) — see the option's own comment for why
/// it is not unconditional the way the list above is.
///
/// Vehicles, ragdolls and soft bodies ARE compiled. They are part of the
/// library and `RegisterTypes.cpp` refers to them; they are out of scope for
/// the C ABI, not for the build.
const jolt_sources = [_][]const u8{
    "libs/JoltPhysics/Jolt/AABBTree/AABBTreeBuilder.cpp",
    "libs/JoltPhysics/Jolt/Compute/ComputeSystem.cpp",
    "libs/JoltPhysics/Jolt/Core/Color.cpp",
    "libs/JoltPhysics/Jolt/Core/Factory.cpp",
    "libs/JoltPhysics/Jolt/Core/IssueReporting.cpp",
    "libs/JoltPhysics/Jolt/Core/JobSystemSingleThreaded.cpp",
    "libs/JoltPhysics/Jolt/Core/JobSystemThreadPool.cpp",
    "libs/JoltPhysics/Jolt/Core/JobSystemWithBarrier.cpp",
    "libs/JoltPhysics/Jolt/Core/LinearCurve.cpp",
    "libs/JoltPhysics/Jolt/Core/Memory.cpp",
    "libs/JoltPhysics/Jolt/Core/Profiler.cpp",
    "libs/JoltPhysics/Jolt/Core/RTTI.cpp",
    "libs/JoltPhysics/Jolt/Core/Semaphore.cpp",
    "libs/JoltPhysics/Jolt/Core/StringTools.cpp",
    "libs/JoltPhysics/Jolt/Core/TickCounter.cpp",
    "libs/JoltPhysics/Jolt/Geometry/ConvexHullBuilder.cpp",
    "libs/JoltPhysics/Jolt/Geometry/ConvexHullBuilder2D.cpp",
    "libs/JoltPhysics/Jolt/Geometry/Indexify.cpp",
    "libs/JoltPhysics/Jolt/Geometry/OrientedBox.cpp",
    "libs/JoltPhysics/Jolt/Math/Vec3.cpp",
    "libs/JoltPhysics/Jolt/ObjectStream/SerializableObject.cpp",
    "libs/JoltPhysics/Jolt/Physics/Body/Body.cpp",
    "libs/JoltPhysics/Jolt/Physics/Body/BodyCreationSettings.cpp",
    "libs/JoltPhysics/Jolt/Physics/Body/BodyInterface.cpp",
    "libs/JoltPhysics/Jolt/Physics/Body/BodyManager.cpp",
    "libs/JoltPhysics/Jolt/Physics/Body/MassProperties.cpp",
    "libs/JoltPhysics/Jolt/Physics/Body/MotionProperties.cpp",
    "libs/JoltPhysics/Jolt/Physics/Character/Character.cpp",
    "libs/JoltPhysics/Jolt/Physics/Character/CharacterBase.cpp",
    "libs/JoltPhysics/Jolt/Physics/Character/CharacterVirtual.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/BroadPhase/BroadPhase.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/BroadPhase/BroadPhaseBruteForce.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/BroadPhase/BroadPhaseQuadTree.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/BroadPhase/QuadTree.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/CastConvexVsTriangles.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/CastSphereVsTriangles.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/CollideConvexVsTriangles.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/CollideSphereVsTriangles.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/CollisionDispatch.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/CollisionGroup.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/EstimateCollisionResponse.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/GroupFilter.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/GroupFilterTable.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/ManifoldBetweenTwoFaces.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/NarrowPhaseQuery.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/NarrowPhaseStats.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/PhysicsMaterial.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/PhysicsMaterialSimple.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/BoxShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/CapsuleShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/CompoundShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/ConvexHullShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/ConvexShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/CylinderShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/DecoratedShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/EmptyShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/HeightFieldShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/MeshShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/MutableCompoundShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/PlaneShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/RotatedTranslatedShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/ScaledShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/Shape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/SphereShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/StaticCompoundShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/TaperedCapsuleShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/TaperedCylinderShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/Shape/TriangleShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Collision/TransformedShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/ConeConstraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/Constraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/ConstraintManager.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/ContactConstraintManager.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/DistanceConstraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/FixedConstraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/GearConstraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/HingeConstraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/MotorSettings.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/PathConstraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/PathConstraintPath.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/PathConstraintPathHermite.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/PointConstraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/PulleyConstraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/RackAndPinionConstraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/SixDOFConstraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/SliderConstraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/SpringSettings.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/SwingTwistConstraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/Constraints/TwoBodyConstraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/DeterminismLog.cpp",
    "libs/JoltPhysics/Jolt/Physics/Hair/Hair.cpp",
    "libs/JoltPhysics/Jolt/Physics/Hair/HairSettings.cpp",
    "libs/JoltPhysics/Jolt/Physics/Hair/HairShaders.cpp",
    "libs/JoltPhysics/Jolt/Physics/Hair/RegisterHair.cpp",
    "libs/JoltPhysics/Jolt/Physics/IslandBuilder.cpp",
    "libs/JoltPhysics/Jolt/Physics/LargeIslandSplitter.cpp",
    "libs/JoltPhysics/Jolt/Physics/PhysicsScene.cpp",
    "libs/JoltPhysics/Jolt/Physics/PhysicsSystem.cpp",
    "libs/JoltPhysics/Jolt/Physics/PhysicsUpdateContext.cpp",
    "libs/JoltPhysics/Jolt/Physics/Ragdoll/Ragdoll.cpp",
    "libs/JoltPhysics/Jolt/Physics/SoftBody/SoftBodyCreationSettings.cpp",
    "libs/JoltPhysics/Jolt/Physics/SoftBody/SoftBodyMotionProperties.cpp",
    "libs/JoltPhysics/Jolt/Physics/SoftBody/SoftBodyShape.cpp",
    "libs/JoltPhysics/Jolt/Physics/SoftBody/SoftBodySharedSettings.cpp",
    "libs/JoltPhysics/Jolt/Physics/StateRecorderImpl.cpp",
    "libs/JoltPhysics/Jolt/Physics/Vehicle/MotorcycleController.cpp",
    "libs/JoltPhysics/Jolt/Physics/Vehicle/TrackedVehicleController.cpp",
    "libs/JoltPhysics/Jolt/Physics/Vehicle/VehicleAntiRollBar.cpp",
    "libs/JoltPhysics/Jolt/Physics/Vehicle/VehicleCollisionTester.cpp",
    "libs/JoltPhysics/Jolt/Physics/Vehicle/VehicleConstraint.cpp",
    "libs/JoltPhysics/Jolt/Physics/Vehicle/VehicleController.cpp",
    "libs/JoltPhysics/Jolt/Physics/Vehicle/VehicleDifferential.cpp",
    "libs/JoltPhysics/Jolt/Physics/Vehicle/VehicleEngine.cpp",
    "libs/JoltPhysics/Jolt/Physics/Vehicle/VehicleTrack.cpp",
    "libs/JoltPhysics/Jolt/Physics/Vehicle/VehicleTransmission.cpp",
    "libs/JoltPhysics/Jolt/Physics/Vehicle/Wheel.cpp",
    "libs/JoltPhysics/Jolt/Physics/Vehicle/WheeledVehicleController.cpp",
    "libs/JoltPhysics/Jolt/RegisterTypes.cpp",
    "libs/JoltPhysics/Jolt/Renderer/DebugRenderer.cpp",
    "libs/JoltPhysics/Jolt/Renderer/DebugRendererPlayback.cpp",
    "libs/JoltPhysics/Jolt/Renderer/DebugRendererRecorder.cpp",
    "libs/JoltPhysics/Jolt/Renderer/DebugRendererSimple.cpp",
    "libs/JoltPhysics/Jolt/Skeleton/SkeletalAnimation.cpp",
    "libs/JoltPhysics/Jolt/Skeleton/Skeleton.cpp",
    "libs/JoltPhysics/Jolt/Skeleton/SkeletonMapper.cpp",
    "libs/JoltPhysics/Jolt/Skeleton/SkeletonPose.cpp",
    "libs/JoltPhysics/Jolt/TriangleSplitter/TriangleSplitter.cpp",
    "libs/JoltPhysics/Jolt/TriangleSplitter/TriangleSplitterBinning.cpp",
    "libs/JoltPhysics/Jolt/TriangleSplitter/TriangleSplitterMean.cpp",
};

/// Jolt's CPU implementation of the compute interface, plus the shader
/// translation units that only exist under it. Upstream gates exactly this set
/// on `JPH_USE_CPU_COMPUTE` (`Jolt/Jolt.cmake`), and every file below is itself
/// wrapped in that macro, so compiling them without it would produce five empty
/// objects rather than an error.
///
/// This is what makes hair usable, and testable, with no graphics SDK anywhere
/// in the build — the hair solver runs entirely through `JPH::ComputeSystem`,
/// and without a backend there is nothing to run it on. It is on by default and
/// it is not fast; upstream calls it a debugging aid. A host that owns a device
/// supplies a real one through `ZJoltComputeInterface`.
const cpu_compute_sources = [_][]const u8{
    "libs/JoltPhysics/Jolt/Compute/CPU/ComputeBufferCPU.cpp",
    "libs/JoltPhysics/Jolt/Compute/CPU/ComputeQueueCPU.cpp",
    "libs/JoltPhysics/Jolt/Compute/CPU/ComputeSystemCPU.cpp",
    "libs/JoltPhysics/Jolt/Shaders/HairWrapper.cpp",
    "libs/JoltPhysics/Jolt/Shaders/TestComputeWrapper.cpp",
};

/// Jolt's reflective object stream — the human-readable, diffable scene
/// format `Jolt/Jolt.cmake` gates on `ENABLE_OBJECT_STREAM`. Eight of the
/// directory's nine translation units; the ninth, `SerializableObject.cpp`,
/// is already unconditional in `jolt_sources` above, the same way the
/// `cpu_compute_sources` translation units compile to nothing without
/// `JPH_USE_CPU_COMPUTE` rather than needing to be listed twice.
const object_stream_sources = [_][]const u8{
    "libs/JoltPhysics/Jolt/ObjectStream/ObjectStream.cpp",
    "libs/JoltPhysics/Jolt/ObjectStream/ObjectStreamBinaryIn.cpp",
    "libs/JoltPhysics/Jolt/ObjectStream/ObjectStreamBinaryOut.cpp",
    "libs/JoltPhysics/Jolt/ObjectStream/ObjectStreamIn.cpp",
    "libs/JoltPhysics/Jolt/ObjectStream/ObjectStreamOut.cpp",
    "libs/JoltPhysics/Jolt/ObjectStream/ObjectStreamTextIn.cpp",
    "libs/JoltPhysics/Jolt/ObjectStream/ObjectStreamTextOut.cpp",
    "libs/JoltPhysics/Jolt/ObjectStream/TypeDeclarations.cpp",
};

/// The public headers, installed for consumers. `ffi/zjolt.h` is the umbrella
/// that includes the rest; `ffi/zjolt_internal.h` is deliberately absent,
/// being implementation-private.
const public_headers = [_][]const u8{
    "ffi/zjolt.h",
    "ffi/zjolt_core.h",
    "ffi/zjolt_shape.h",
    "ffi/zjolt_geometry.h",
    "ffi/zjolt_material.h",
    "ffi/zjolt_system.h",
    "ffi/zjolt_body.h",
    "ffi/zjolt_constraint.h",
    "ffi/zjolt_query.h",
    "ffi/zjolt_character.h",
    "ffi/zjolt_broadphase.h",
    "ffi/zjolt_batch.h",
    "ffi/zjolt_debug.h",
    "ffi/zjolt_group.h",
    "ffi/zjolt_state.h",
    "ffi/zjolt_softbody.h",
    "ffi/zjolt_vehicle.h",
    "ffi/zjolt_ragdoll.h",
    "ffi/zjolt_hair.h",
    "ffi/zjolt_transformed.h",
    "ffi/zjolt_scene.h",
    "ffi/zjolt_math.h",
    "ffi/zjolt_reflect.h",
    "ffi/zjolt_collision.h",
    "ffi/zjolt_customshape.h",
    "ffi/zjolt_tree.h",
};

/// The zjolt C boundary. One translation unit per concern — deliberately not a
/// single monolithic binding file.
const zjolt_ffi_sources = [_][]const u8{
    "ffi/zjolt_core.cpp",
    "ffi/zjolt_shape.cpp",
    "ffi/zjolt_geometry.cpp",
    "ffi/zjolt_material.cpp",
    "ffi/zjolt_system.cpp",
    "ffi/zjolt_body.cpp",
    "ffi/zjolt_collision.cpp",
    "ffi/zjolt_constraint.cpp",
    "ffi/zjolt_customshape.cpp",
    "ffi/zjolt_query.cpp",
    "ffi/zjolt_character.cpp",
    "ffi/zjolt_broadphase.cpp",
    "ffi/zjolt_batch.cpp",
    "ffi/zjolt_debug.cpp",
    "ffi/zjolt_group.cpp",
    "ffi/zjolt_state.cpp",
    "ffi/zjolt_softbody.cpp",
    "ffi/zjolt_hair.cpp",
    "ffi/zjolt_abi.cpp",
    "ffi/zjolt_vehicle.cpp",
    "ffi/zjolt_ragdoll.cpp",
    "ffi/zjolt_transformed.cpp",
    "ffi/zjolt_scene.cpp",
    "ffi/zjolt_math.cpp",
    "ffi/zjolt_reflect.cpp",
    "ffi/zjolt_tree.cpp",
};

/// How the C++ was built. Every ABI- or behaviour-affecting option is mirrored
/// into the `zjolt_options` module, so the wrapper can never disagree with the
/// library it links; `zjoltInitWithConfig` checks the two at run time as well.
const Options = struct {
    shared: bool = false,
    enable_asserts: bool,
    sanitize_c: bool = false,
    double_precision: bool = false,
    object_layer_bits: u8 = 16,
    cross_platform_deterministic: bool = false,
    debug_renderer: bool = false,
    profile: bool = false,
    cpu_compute: bool = true,
    object_stream: bool = true,
    track_simulation_stats: bool = false,
    track_broadphase_stats: bool = false,
    external_profile: bool = false,
    track_narrowphase_stats: bool = false,
};

/// What a project that depends on zjolt builds: the `zjolt` C library (Jolt
/// plus the C boundary in ffi/) and the `zjolt` module over it.
///
/// No -Dsimd: Jolt reads the compiler's own __AVX2__ and friends, so `-Dcpu=`
/// already is the lever, and zjoltCpuFeatures reports what a build resolved to.
pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});
    const options = readOptions(b, optimize);

    const lib = b.addLibrary(.{
        .name = "zjolt",
        .linkage = if (options.shared) .dynamic else .static,
        .root_module = b.createModule(.{ .target = target, .optimize = optimize, .link_libc = true }),
    });
    if (target.result.abi != .msvc) lib.root_module.link_libcpp = true;
    // Jolt includes itself as <Jolt/...>, so its repository root is the include
    // path, not the Jolt/ directory itself.
    lib.root_module.addIncludePath(b.path("libs/JoltPhysics"));
    lib.root_module.addIncludePath(b.path("ffi"));
    applyBuildMacros(lib.root_module, options);
    if (options.shared and target.result.abi == .msvc) {
        lib.root_module.addCMacro("ZJOLT_SHARED", "");
        lib.root_module.addCMacro("ZJOLT_BUILD", "");
    }
    addSources(b, lib.root_module, options);
    lib.root_module.sanitize_c = if (options.sanitize_c) .full else .off;

    // Consumers get the public headers without reaching into the source tree.
    // zjolt.h is the umbrella; the rest are its parts, one per concern.
    for (public_headers) |header| {
        lib.installHeader(b.path(header), std.Io.Dir.path.basename(header));
    }
    const config_header = configHeader(b, options);
    lib.installHeader(config_header, "zjolt_config.h");
    // On the library's own include path too, so the in-repo build reads the
    // same file a consumer does rather than a second description of it.
    lib.root_module.addIncludePath(config_header.dirname());
    // Registered unconditionally: `std.Build.Dependency.artifact` scans the
    // dependency's install step, so an artifact not installed here is one
    // `dep.artifact("zjolt")` cannot find.
    b.installArtifact(lib);

    // No include path on the module: the wrapper hand-writes its externs rather
    // than translating the header, so nothing Zig-side compiles C.
    const module = b.addModule("zjolt", .{
        .root_source_file = b.path("src/zjolt.zig"),
        .target = target,
        .optimize = optimize,
        .imports = &.{
            .{ .name = "zjolt_options", .module = optionsModule(b, options) },
            .{ .name = "aegis", .module = b.dependency("aegis", .{ .target = target, .optimize = optimize }).module("aegis") },
        },
    });
    module.linkLibrary(lib);
}

/// The package's `-D` options. The declared C surface moves with none of them:
/// an entry point whose support is compiled out returns ZJOLT_RESULT_UNSUPPORTED.
/// Only `double_precision` and `object_layer_bits` change a type that crosses
/// the ABI, and they are the two ZJOLT_CONFIG_ID carries.
fn readOptions(b: *std.Build, optimize: std.lang.Optimize) Options {
    const options: Options = .{
        .shared = b.option(bool, "shared", "Build the C library as a shared object") orelse false,
        .enable_asserts = b.option(bool, "enable_asserts", "Keep Jolt's internal asserts (defaults to on in Debug)") orelse (optimize == .debug),
        // Off by default, and deliberately NOT tied to `optimize`: Zig's C
        // sanitizer emits calls into a runtime linked only into a compilation
        // that is itself sanitized, so defaulting it on in Debug hands a
        // consumer who forgot to forward `optimize` a link failure naming a
        // __ubsan symbol.
        .sanitize_c = b.option(bool, "sanitize_c", "Compile the C and C++ with Zig's undefined-behaviour sanitizer") orelse false,
        .double_precision = b.option(bool, "double_precision", "Store world positions as doubles (JPH_DOUBLE_PRECISION), for large worlds") orelse false,
        .object_layer_bits = b.option(u8, "object_layer_bits", "Width of an object layer, 16 or 32 (JPH_OBJECT_LAYER_BITS)") orelse 16,
        .cross_platform_deterministic = b.option(bool, "cross_platform_deterministic", "Trade speed for bit-identical results across platforms (JPH_CROSS_PLATFORM_DETERMINISTIC)") orelse false,
        .debug_renderer = b.option(bool, "debug_renderer", "Build Jolt's debug-draw geometry collection (JPH_DEBUG_RENDERER)") orelse false,
        .profile = b.option(bool, "profile", "Build Jolt's profiler (JPH_PROFILE_ENABLED)") orelse false,
        // Costs no graphics SDK: Jolt's own CPU implementation of its compute
        // interface, which hair runs on when the host has no device to lend.
        .cpu_compute = b.option(bool, "cpu_compute", "Compile Jolt's CPU compute backend, which is what runs hair without a GPU") orelse true,
        .object_stream = b.option(bool, "object_stream", "Compile Jolt's reflective object stream (JPH_OBJECT_STREAM), for its text and binary editor format") orelse true,
        .track_simulation_stats = b.option(bool, "track_simulation_stats", "Track Jolt's own per-body simulation stats (JPH_TRACK_SIMULATION_STATS)") orelse false,
        .track_broadphase_stats = b.option(bool, "track_broadphase_stats", "Track Jolt's own broad-phase query stats (JPH_TRACK_BROADPHASE_STATS)") orelse false,
        .external_profile = b.option(bool, "external_profile", "Bridge Jolt's profiling scopes to a host-supplied profiler (JPH_EXTERNAL_PROFILE)") orelse false,
        .track_narrowphase_stats = b.option(bool, "track_narrowphase_stats", "Track Jolt's own per-shape-pair narrow-phase timing stats (JPH_TRACK_NARROWPHASE_STATS)") orelse false,
    };
    if (options.object_layer_bits != 16 and options.object_layer_bits != 32) {
        std.debug.panic("-Dobject_layer_bits must be 16 or 32, got {d}", .{options.object_layer_bits});
    }
    return options;
}

/// How the C++ was built, plus the package version, as the `zjolt_options`
/// module. The version's one home is build.zig.zon; ffi/zjolt_core.h restates
/// it for C consumers, and a test compares the two.
fn optionsModule(b: *std.Build, options: Options) *std.Build.Module {
    const step = b.addOptions();
    const info = @typeInfo(Options).@"struct";
    inline for (info.field_names, info.field_types) |name, T| step.addOption(T, name, @field(options, name));
    step.addOption([]const u8, "package_version", @import("build.zig.zon").version);
    return step.createModule();
}

/// Jolt's and the boundary's translation units, for the module's own target.
fn addSources(b: *std.Build, module: *std.Build.Module, options: Options) void {
    const flags = cxxFlags(module.resolved_target.?);
    // Upstream defect (docs/design.md): under JPH_TRACK_BROADPHASE_STATS,
    // QuadTree.h names UnorderedMap<String, Stat> without including its
    // definition. Forced in, Jolt.h first, since every Jolt header assumes it.
    const jolt_flags: []const []const u8 = if (options.track_broadphase_stats)
        std.mem.concat(b.allocator, []const u8, &.{ flags, &.{ "-include", "Jolt/Jolt.h", "-include", "Jolt/Core/UnorderedMap.h" } }) catch @panic("OOM")
    else
        flags;
    module.addCSourceFiles(.{ .files = &jolt_sources, .flags = jolt_flags });
    if (options.cpu_compute) module.addCSourceFiles(.{ .files = &cpu_compute_sources, .flags = flags });
    if (options.object_stream) module.addCSourceFiles(.{ .files = &object_stream_sources, .flags = flags });
    module.addCSourceFiles(.{ .files = &zjolt_ffi_sources, .flags = flags });
}

/// Jolt throws nothing and brings its own RTTI, so both are off where doing so
/// is reliable. The MSVC standard library headers are written assuming
/// exceptions, so that ABI keeps the defaults. No -fno-access-control (the
/// boundary uses only Jolt's public API) and no blanket -fno-sanitize=undefined
/// (the `sanitize_c` option decides).
fn cxxFlags(target: std.Build.ResolvedTarget) []const []const u8 {
    if (target.result.abi == .msvc) return &.{"-std=c++17"};
    return &.{ "-std=c++17", "-fno-exceptions", "-fno-rtti" };
}

/// The one public header not in the tree: what a consumer's compiler has to
/// agree about, written from the options this library was compiled with.
/// `linkLibrary` propagates include paths and libraries, never -D flags, so a C
/// host has no other way to learn them.
fn configHeader(b: *std.Build, options: Options) std.Build.LazyPath {
    return b.addWriteFiles().add("zjolt_config.h", b.fmt(
        \\/* Generated by zjolt's build.zig. Do not edit; edit the options.
        \\   Installed beside the public headers and included by zjolt_core.h,
        \\   so a consumer that has these headers needs no -D of its own. */
        \\#ifndef ZJOLT_CONFIG_H_
        \\#define ZJOLT_CONFIG_H_
        \\
        \\{s}#ifndef ZJOLT_OBJECT_LAYER_BITS
        \\#define ZJOLT_OBJECT_LAYER_BITS {d}
        \\#endif
        \\{s}
        \\#endif /* ZJOLT_CONFIG_H_ */
        \\
    , .{
        if (options.double_precision)
            "#ifndef ZJOLT_DOUBLE_PRECISION\n#define ZJOLT_DOUBLE_PRECISION\n#endif\n\n"
        else
            "",
        options.object_layer_bits,
        if (options.shared)
            "\n#ifndef ZJOLT_SHARED\n#define ZJOLT_SHARED\n#endif\n"
        else
            "",
    }));
}

/// Applies every macro that changes what Jolt, or the zjolt header, compiles
/// to.
///
/// Two independent mismatches are prevented here. Jolt bakes its own
/// configuration into `JPH_VERSION_ID` and `RegisterTypes` calls `std::abort()`
/// when a client disagrees with the library. And `ffi/zjolt.h` changes the
/// width of `ZJoltReal` and `ZJoltObjectLayer`, so a consumer compiled against
/// different settings would misread every position it is handed.
///
/// Defining the set once, in one function applied to every module that sees
/// either header, is what makes both mismatches unreachable rather than merely
/// unlikely. The same struct is mirrored into the Zig `zjolt_options` module,
/// which is how the Zig side stays in step without a second copy.
fn applyBuildMacros(module: *std.Build.Module, options: Options) void {
    if (!options.enable_asserts) {
        module.addCMacro("NDEBUG", "");
    } else {
        module.addCMacro("JPH_ENABLE_ASSERTS", "");
    }
    if (options.double_precision) {
        module.addCMacro("JPH_DOUBLE_PRECISION", "");
        module.addCMacro("ZJOLT_DOUBLE_PRECISION", "");
    }
    if (options.cross_platform_deterministic) {
        module.addCMacro("JPH_CROSS_PLATFORM_DETERMINISTIC", "");
    }
    if (options.object_layer_bits == 32) {
        module.addCMacro("JPH_OBJECT_LAYER_BITS", "32");
        module.addCMacro("ZJOLT_OBJECT_LAYER_BITS", "32");
    }
    if (options.debug_renderer) {
        module.addCMacro("JPH_DEBUG_RENDERER", "");
    }
    // Guarded against track_broadphase_stats and external_profile, which each
    // already put Jolt/Core/Profiler.h into one of its two other mutually
    // exclusive states (see external_profile's own comment above) — so no
    // combination of the three options ever passes -DJPH_PROFILE_ENABLED
    // alongside -DJPH_EXTERNAL_PROFILE.
    if (options.profile and !options.track_broadphase_stats and !options.external_profile) {
        module.addCMacro("JPH_PROFILE_ENABLED", "");
    }
    // Unlike the four above, this one changes no layout and is not folded into
    // ZJOLT_CONFIG_ID — `ffi/zjolt.h` never reads it, because the declared
    // surface does not move with the build. It gates whether Jolt's CPU compute
    // translation units have any contents, and `zjoltComputeIsCpuSupported` is
    // how a consumer asks. It is applied through the same function anyway, so
    // that there stays exactly one place where zjolt's macros are decided.
    if (options.cpu_compute) {
        module.addCMacro("JPH_USE_CPU_COMPUTE", "");
    }
    // Also unlike the four ABI-affecting ones above: see the option's own
    // comment for why this is safe to leave out of ZJOLT_CONFIG_ID. Gates
    // whether the object_stream_sources translation units have any contents,
    // the same way JPH_USE_CPU_COMPUTE gates cpu_compute_sources.
    if (options.object_stream) {
        module.addCMacro("JPH_OBJECT_STREAM", "");
    }
    // Neither of these is folded into ZJOLT_CONFIG_ID -- see the options'
    // own comments in the struct literal above for why.
    if (options.track_simulation_stats) {
        module.addCMacro("JPH_TRACK_SIMULATION_STATS", "");
    }
    if (options.track_broadphase_stats) {
        module.addCMacro("JPH_TRACK_BROADPHASE_STATS", "");
        // Second upstream defect this option works around:
        // QuadTree::ReportStats (QuadTree.cpp) reads mName unconditionally,
        // but QuadTree.h only declares that field under
        // JPH_EXTERNAL_PROFILE/JPH_PROFILE_ENABLED -- an unrelated macro
        // JPH_TRACK_BROADPHASE_STATS's own code never checks for. Applied
        // module-wide, like the macro above, so every translation unit
        // (Jolt's and this ABI's) agrees -- Jolt's own RegisterTypesInternal
        // aborts on a caller/library mismatch otherwise. Never observable
        // across the C ABI: no Jolt profiler type crosses it.
        //
        // Skipped when external_profile already defines JPH_EXTERNAL_PROFILE,
        // which satisfies the same QuadTree.h field guard on its own and
        // must stay the only Profiler.h-selecting macro in that combination.
        if (!options.external_profile) {
            module.addCMacro("JPH_PROFILE_ENABLED", "");
        }
    }
    if (options.external_profile) {
        module.addCMacro("JPH_EXTERNAL_PROFILE", "");
    }
    if (options.track_narrowphase_stats) {
        module.addCMacro("JPH_TRACK_NARROWPHASE_STATS", "");
    }
}

/// zjolt's development: its tests, examples and checks, under preflight's gate.
/// Run through bay. The package is reached as a dependency here, the way a
/// consumer reaches it, so the artifact, its installed headers and the module
/// are the ones a consumer gets.
pub fn dev(b: *std.Build, tools: type) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});
    const preflight = tools.preflight;
    const p = b.dependency("zjolt", .{ .target = target, .optimize = optimize }).builder;
    const filters: []const []const u8 = if (b.option([]const u8, "test-filter", "Select tests by name")) |filter| b.allocator.dupe([]const u8, &.{filter}) catch @panic("OOM") else &.{};
    const suite: Suite = .{ .b = b, .p = p, .target = target, .optimize = optimize, .filters = filters };

    const test_step = b.step("test", "Run the zjolt tests");
    const check_step = b.step("check", "Compile the zjolt tests and examples without running them");
    const configurations_step = b.step("test-configurations", "Run the zjolt tests in each build configuration that changes the ABI or what is compiled in");

    // The suite against the C++ under Zig's undefined-behaviour sanitizer, and
    // as a consumer builds it by default.
    const asserts = optimize == .debug;
    for ([_]Arm{
        .{ .name = "ubsan", .options = .{ .enable_asserts = asserts, .sanitize_c = true } },
        .{ .name = "default", .options = .{ .enable_asserts = asserts } },
    }) |arm| suite.add(arm, test_step, check_step);

    // The options that change the width of a type in the ABI have to be run,
    // not merely built: a compile proves the macros agree, only a run proves
    // the layouts do. The rest compile in code the arms above leave out.
    for ([_]Arm{
        .{ .name = "double", .options = .{ .enable_asserts = asserts, .double_precision = true } },
        .{ .name = "wide-layers", .options = .{ .enable_asserts = asserts, .object_layer_bits = 32 } },
        .{ .name = "double-wide", .options = .{ .enable_asserts = asserts, .double_precision = true, .object_layer_bits = 32 } },
        .{ .name = "deterministic", .options = .{ .enable_asserts = asserts, .cross_platform_deterministic = true } },
        .{ .name = "asserts-flipped", .options = .{ .enable_asserts = !asserts } },
        .{ .name = "instrumented", .options = .{ .enable_asserts = asserts, .debug_renderer = true, .profile = true, .track_simulation_stats = true, .track_broadphase_stats = true, .track_narrowphase_stats = true } },
        .{ .name = "minimal", .options = .{ .enable_asserts = asserts, .cpu_compute = false, .object_stream = false, .external_profile = true } },
    }) |arm| suite.add(arm, configurations_step, null);
    configurations_step.dependOn(&suite.package(.{ .enable_asserts = asserts, .shared = true }).artifact("zjolt").step);

    // The README's example, compiled and run.
    const usage = b.addExecutable(.{
        .name = "zjolt-usage",
        .root_module = b.createModule(.{
            .root_source_file = p.path("examples/usage.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{.{ .name = "zjolt", .module = p.modules.get("zjolt").? }},
        }),
    });
    test_step.dependOn(&b.addRunArtifact(usage).step);
    check_step.dependOn(&usage.step);

    for (checks) |check| {
        const program = preflight.addCheck(b, p, check.name, check.source);
        program.root_module.addImport("aegis", p.dependency("aegis", .{ .target = b.graph.host, .optimize = .debug }).module("aegis"));
    }
    preflight.addCi(b, p, .{ .tests = test_step, .hardened = .{} });
    preflight.addConsumerCheck(b, p, .{ .package = "zjolt", .program = p.path("ci/consumer.zig") });
}

/// The repository checks: each is built, its tests run, then it runs over the
/// tree from the repository root. ci/preflight.json runs each as an extra check.
const checks = [_]struct { name: []const u8, source: []const u8 }{
    .{ .name = "check-comments", .source = "ci/comments.zig" },
    .{ .name = "check-ignored", .source = "ci/ignored.zig" },
    .{ .name = "check-refcounts", .source = "ci/refcounts.zig" },
};

/// One build configuration the suite runs in.
const Arm = struct { name: []const u8, options: Options };

/// The suite, built against the package's library in one configuration at a time.
const Suite = struct {
    b: *std.Build,
    p: *std.Build,
    target: std.Build.ResolvedTarget,
    optimize: std.lang.Optimize,
    filters: []const []const u8,

    /// The package built with `options`, as a consumer that sets them gets it.
    fn package(suite: Suite, options: Options) *std.Build.Dependency {
        return suite.b.dependency("zjolt", .{
            .target = suite.target,
            .optimize = suite.optimize,
            .shared = options.shared,
            .enable_asserts = options.enable_asserts,
            .sanitize_c = options.sanitize_c,
            .double_precision = options.double_precision,
            .object_layer_bits = options.object_layer_bits,
            .cross_platform_deterministic = options.cross_platform_deterministic,
            .debug_renderer = options.debug_renderer,
            .profile = options.profile,
            .cpu_compute = options.cpu_compute,
            .object_stream = options.object_stream,
            .track_simulation_stats = options.track_simulation_stats,
            .track_broadphase_stats = options.track_broadphase_stats,
            .external_profile = options.external_profile,
            .track_narrowphase_stats = options.track_narrowphase_stats,
        });
    }

    /// Runs the Zig suite and the C smoke test in `arm` under `step`.
    fn add(suite: Suite, arm: Arm, step: *std.Build.Step, check: ?*std.Build.Step) void {
        const b = suite.b;
        const library = suite.package(arm.options).artifact("zjolt");
        const tests = suite.zigTests(arm, library);
        const smoke = suite.cSmoke(arm, library);
        step.dependOn(&b.addRunArtifact(tests).step);
        step.dependOn(&b.addRunArtifact(smoke).step);
        if (check) |into| {
            into.dependOn(&tests.step);
            into.dependOn(&smoke.step);
        }
    }

    fn zigTests(suite: Suite, arm: Arm, library: *std.Build.Step.Compile) *std.Build.Step.Compile {
        const b = suite.b;
        const p = suite.p;
        const tests = b.addTest(.{
            .name = b.fmt("zjolt-tests-{s}", .{arm.name}),
            .filters = suite.filters,
            .root_module = b.createModule(.{
                .root_source_file = p.path("src/zjolt.zig"),
                .target = suite.target,
                .optimize = suite.optimize,
                .imports = &.{
                    .{ .name = "zjolt_options", .module = optionsModule(b, arm.options) },
                    .{ .name = "aegis", .module = p.dependency("aegis", .{ .target = suite.target, .optimize = suite.optimize }).module("aegis") },
                    .{ .name = "shakedown", .module = b.dependency("shakedown", .{ .target = suite.target, .optimize = suite.optimize }).module("shakedown") },
                },
            }),
        });
        tests.root_module.linkLibrary(library);
        // The sanitized C++ calls into the sanitizer's runtime, which Zig
        // bundles by itself only into a Debug compilation.
        tests.bundle_ubsan_rt = arm.options.sanitize_c;
        tests.root_module.sanitize_c = if (arm.options.sanitize_c) .full else .off;
        // The ABI check reads the installed umbrella header translated as
        // `zjolt_h`, on the test module alone, never on the shipped one.
        // ZJoltReal and ZJoltObjectLayer change width with the build: the
        // installed zjolt_config.h beside it carries both.
        const header = b.addTranslateC(.{ .root_source_file = p.path("ffi/zjolt.h"), .target = suite.target, .optimize = suite.optimize, .link_libc = true });
        header.addIncludePath(p.path("ffi"));
        header.addIncludePath(configHeader(b, arm.options).dirname());
        tests.root_module.addImport("zjolt_h", header.createModule());
        // tests/hook_probe.cpp reads Jolt's own trace and assert-failure
        // globals, which no entry point reports. C++, because only a C++
        // compiler knows how a C++ global's name is spelled on the target.
        tests.root_module.addIncludePath(p.path("libs/JoltPhysics"));
        applyBuildMacros(tests.root_module, arm.options);
        if (suite.target.result.abi != .msvc) tests.root_module.link_libcpp = true;
        tests.root_module.addCSourceFile(.{ .file = p.path("tests/hook_probe.cpp"), .flags = cxxFlags(suite.target) });
        return tests;
    }

    /// The C boundary on its own, with no Zig in the picture: plain C11 through
    /// the installed <zjolt.h>, which is all a C host has, checking that every
    /// allocation came back.
    fn cSmoke(suite: Suite, arm: Arm, library: *std.Build.Step.Compile) *std.Build.Step.Compile {
        const b = suite.b;
        const smoke = b.addExecutable(.{
            .name = b.fmt("zjolt-c-smoke-{s}", .{arm.name}),
            .root_module = b.createModule(.{ .target = suite.target, .optimize = suite.optimize, .link_libc = true }),
        });
        smoke.root_module.addCSourceFile(.{ .file = suite.p.path("tests/c_smoke.c"), .flags = &.{"-std=c11"} });
        smoke.root_module.linkLibrary(library);
        smoke.root_module.sanitize_c = if (arm.options.sanitize_c) .full else .off;
        smoke.bundle_ubsan_rt = arm.options.sanitize_c;
        return smoke;
    }
};
