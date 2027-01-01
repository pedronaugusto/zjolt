const std = @import("std");
const retrofit = @import("retrofit");

/// Upstream Jolt, hash-pinned in build.zig.zon, with the series in
/// patches/jolt applied: what each one fixes is in its own message.
fn joltTree(b: *std.Build) std.Build.LazyPath {
    return retrofit.patched(b, b.dependency("jolt", .{}).path(""), b.path("patches/jolt"));
}

/// The files of Jolt that zjolt compiles: `Jolt/Jolt.cmake`'s
/// unconditional list, written out so that a new pin cannot change what is
/// compiled without a line here. Its GPU compute backends are left out, since
/// each needs an SDK; a host that has one supplies it through
/// `ZJoltComputeInterface`.
const jolt_sources = [_][]const u8{
    "Jolt/AABBTree/AABBTreeBuilder.cpp",
    "Jolt/Compute/ComputeSystem.cpp",
    "Jolt/Core/Color.cpp",
    "Jolt/Core/Factory.cpp",
    "Jolt/Core/IssueReporting.cpp",
    "Jolt/Core/JobSystemSingleThreaded.cpp",
    "Jolt/Core/JobSystemThreadPool.cpp",
    "Jolt/Core/JobSystemWithBarrier.cpp",
    "Jolt/Core/LinearCurve.cpp",
    "Jolt/Core/Memory.cpp",
    "Jolt/Core/Profiler.cpp",
    "Jolt/Core/RTTI.cpp",
    "Jolt/Core/Semaphore.cpp",
    "Jolt/Core/StringTools.cpp",
    "Jolt/Core/TickCounter.cpp",
    "Jolt/Geometry/ConvexHullBuilder.cpp",
    "Jolt/Geometry/ConvexHullBuilder2D.cpp",
    "Jolt/Geometry/Indexify.cpp",
    "Jolt/Geometry/OrientedBox.cpp",
    "Jolt/Math/Vec3.cpp",
    "Jolt/ObjectStream/SerializableObject.cpp",
    "Jolt/Physics/Body/Body.cpp",
    "Jolt/Physics/Body/BodyCreationSettings.cpp",
    "Jolt/Physics/Body/BodyInterface.cpp",
    "Jolt/Physics/Body/BodyManager.cpp",
    "Jolt/Physics/Body/MassProperties.cpp",
    "Jolt/Physics/Body/MotionProperties.cpp",
    "Jolt/Physics/Character/Character.cpp",
    "Jolt/Physics/Character/CharacterBase.cpp",
    "Jolt/Physics/Character/CharacterVirtual.cpp",
    "Jolt/Physics/Collision/BroadPhase/BroadPhase.cpp",
    "Jolt/Physics/Collision/BroadPhase/BroadPhaseBruteForce.cpp",
    "Jolt/Physics/Collision/BroadPhase/BroadPhaseQuadTree.cpp",
    "Jolt/Physics/Collision/BroadPhase/QuadTree.cpp",
    "Jolt/Physics/Collision/CastConvexVsTriangles.cpp",
    "Jolt/Physics/Collision/CastSphereVsTriangles.cpp",
    "Jolt/Physics/Collision/CollideConvexVsTriangles.cpp",
    "Jolt/Physics/Collision/CollideSphereVsTriangles.cpp",
    "Jolt/Physics/Collision/CollisionDispatch.cpp",
    "Jolt/Physics/Collision/CollisionGroup.cpp",
    "Jolt/Physics/Collision/EstimateCollisionResponse.cpp",
    "Jolt/Physics/Collision/GroupFilter.cpp",
    "Jolt/Physics/Collision/GroupFilterTable.cpp",
    "Jolt/Physics/Collision/ManifoldBetweenTwoFaces.cpp",
    "Jolt/Physics/Collision/NarrowPhaseQuery.cpp",
    "Jolt/Physics/Collision/NarrowPhaseStats.cpp",
    "Jolt/Physics/Collision/PhysicsMaterial.cpp",
    "Jolt/Physics/Collision/PhysicsMaterialSimple.cpp",
    "Jolt/Physics/Collision/Shape/BoxShape.cpp",
    "Jolt/Physics/Collision/Shape/CapsuleShape.cpp",
    "Jolt/Physics/Collision/Shape/CompoundShape.cpp",
    "Jolt/Physics/Collision/Shape/ConvexHullShape.cpp",
    "Jolt/Physics/Collision/Shape/ConvexShape.cpp",
    "Jolt/Physics/Collision/Shape/CylinderShape.cpp",
    "Jolt/Physics/Collision/Shape/DecoratedShape.cpp",
    "Jolt/Physics/Collision/Shape/EmptyShape.cpp",
    "Jolt/Physics/Collision/Shape/HeightFieldShape.cpp",
    "Jolt/Physics/Collision/Shape/MeshShape.cpp",
    "Jolt/Physics/Collision/Shape/MutableCompoundShape.cpp",
    "Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.cpp",
    "Jolt/Physics/Collision/Shape/PlaneShape.cpp",
    "Jolt/Physics/Collision/Shape/RotatedTranslatedShape.cpp",
    "Jolt/Physics/Collision/Shape/ScaledShape.cpp",
    "Jolt/Physics/Collision/Shape/Shape.cpp",
    "Jolt/Physics/Collision/Shape/SphereShape.cpp",
    "Jolt/Physics/Collision/Shape/StaticCompoundShape.cpp",
    "Jolt/Physics/Collision/Shape/TaperedCapsuleShape.cpp",
    "Jolt/Physics/Collision/Shape/TaperedCylinderShape.cpp",
    "Jolt/Physics/Collision/Shape/TriangleShape.cpp",
    "Jolt/Physics/Collision/TransformedShape.cpp",
    "Jolt/Physics/Constraints/ConeConstraint.cpp",
    "Jolt/Physics/Constraints/Constraint.cpp",
    "Jolt/Physics/Constraints/ConstraintManager.cpp",
    "Jolt/Physics/Constraints/ContactConstraintManager.cpp",
    "Jolt/Physics/Constraints/DistanceConstraint.cpp",
    "Jolt/Physics/Constraints/FixedConstraint.cpp",
    "Jolt/Physics/Constraints/GearConstraint.cpp",
    "Jolt/Physics/Constraints/HingeConstraint.cpp",
    "Jolt/Physics/Constraints/MotorSettings.cpp",
    "Jolt/Physics/Constraints/PathConstraint.cpp",
    "Jolt/Physics/Constraints/PathConstraintPath.cpp",
    "Jolt/Physics/Constraints/PathConstraintPathHermite.cpp",
    "Jolt/Physics/Constraints/PointConstraint.cpp",
    "Jolt/Physics/Constraints/PulleyConstraint.cpp",
    "Jolt/Physics/Constraints/RackAndPinionConstraint.cpp",
    "Jolt/Physics/Constraints/SixDOFConstraint.cpp",
    "Jolt/Physics/Constraints/SliderConstraint.cpp",
    "Jolt/Physics/Constraints/SpringSettings.cpp",
    "Jolt/Physics/Constraints/SwingTwistConstraint.cpp",
    "Jolt/Physics/Constraints/TwoBodyConstraint.cpp",
    "Jolt/Physics/DeterminismLog.cpp",
    "Jolt/Physics/Hair/Hair.cpp",
    "Jolt/Physics/Hair/HairSettings.cpp",
    "Jolt/Physics/Hair/HairShaders.cpp",
    "Jolt/Physics/Hair/RegisterHair.cpp",
    "Jolt/Physics/IslandBuilder.cpp",
    "Jolt/Physics/LargeIslandSplitter.cpp",
    "Jolt/Physics/PhysicsScene.cpp",
    "Jolt/Physics/PhysicsSystem.cpp",
    "Jolt/Physics/PhysicsUpdateContext.cpp",
    "Jolt/Physics/Ragdoll/Ragdoll.cpp",
    "Jolt/Physics/SoftBody/SoftBodyCreationSettings.cpp",
    "Jolt/Physics/SoftBody/SoftBodyMotionProperties.cpp",
    "Jolt/Physics/SoftBody/SoftBodyShape.cpp",
    "Jolt/Physics/SoftBody/SoftBodySharedSettings.cpp",
    "Jolt/Physics/StateRecorderImpl.cpp",
    "Jolt/Physics/Vehicle/MotorcycleController.cpp",
    "Jolt/Physics/Vehicle/TrackedVehicleController.cpp",
    "Jolt/Physics/Vehicle/VehicleAntiRollBar.cpp",
    "Jolt/Physics/Vehicle/VehicleCollisionTester.cpp",
    "Jolt/Physics/Vehicle/VehicleConstraint.cpp",
    "Jolt/Physics/Vehicle/VehicleController.cpp",
    "Jolt/Physics/Vehicle/VehicleDifferential.cpp",
    "Jolt/Physics/Vehicle/VehicleEngine.cpp",
    "Jolt/Physics/Vehicle/VehicleTrack.cpp",
    "Jolt/Physics/Vehicle/VehicleTransmission.cpp",
    "Jolt/Physics/Vehicle/Wheel.cpp",
    "Jolt/Physics/Vehicle/WheeledVehicleController.cpp",
    "Jolt/RegisterTypes.cpp",
    "Jolt/Renderer/DebugRenderer.cpp",
    "Jolt/Renderer/DebugRendererPlayback.cpp",
    "Jolt/Renderer/DebugRendererRecorder.cpp",
    "Jolt/Renderer/DebugRendererSimple.cpp",
    "Jolt/Skeleton/SkeletalAnimation.cpp",
    "Jolt/Skeleton/Skeleton.cpp",
    "Jolt/Skeleton/SkeletonMapper.cpp",
    "Jolt/Skeleton/SkeletonPose.cpp",
    "Jolt/TriangleSplitter/TriangleSplitter.cpp",
    "Jolt/TriangleSplitter/TriangleSplitterBinning.cpp",
    "Jolt/TriangleSplitter/TriangleSplitterMean.cpp",
};

/// Jolt's CPU implementation of the compute interface, and the shader
/// translation units that only exist under it: the set upstream gates on
/// `JPH_USE_CPU_COMPUTE` (`Jolt/Jolt.cmake`). It makes hair usable with no
/// graphics SDK. On by default and not fast, a debugging aid in upstream's
/// words; a host that owns a device supplies `ZJoltComputeInterface`.
const cpu_compute_sources = [_][]const u8{
    "Jolt/Compute/CPU/ComputeBufferCPU.cpp",
    "Jolt/Compute/CPU/ComputeQueueCPU.cpp",
    "Jolt/Compute/CPU/ComputeSystemCPU.cpp",
    "Jolt/Shaders/HairWrapper.cpp",
    "Jolt/Shaders/TestComputeWrapper.cpp",
};

/// Jolt's reflective object stream — the human-readable, diffable scene
/// format `Jolt/Jolt.cmake` gates on `ENABLE_OBJECT_STREAM`. Eight of the
/// directory's nine translation units; the ninth, `SerializableObject.cpp`,
/// is already unconditional in `jolt_sources` above, the same way the
/// `cpu_compute_sources` translation units compile to nothing without
/// `JPH_USE_CPU_COMPUTE` rather than needing to be listed twice.
const object_stream_sources = [_][]const u8{
    "Jolt/ObjectStream/ObjectStream.cpp",
    "Jolt/ObjectStream/ObjectStreamBinaryIn.cpp",
    "Jolt/ObjectStream/ObjectStreamBinaryOut.cpp",
    "Jolt/ObjectStream/ObjectStreamIn.cpp",
    "Jolt/ObjectStream/ObjectStreamOut.cpp",
    "Jolt/ObjectStream/ObjectStreamTextIn.cpp",
    "Jolt/ObjectStream/ObjectStreamTextOut.cpp",
    "Jolt/ObjectStream/TypeDeclarations.cpp",
};

/// The parts of Jolt that are compiled as one source each, which includes the
/// part's files: every file starts with the same headers, and they are most of
/// its compile. A source belongs to the first part whose directory it is in.
const jolt_parts = [_]struct { name: []const u8, directory: []const u8 }{
    .{ .name = "shape.cpp", .directory = "Jolt/Physics/Collision/Shape/" },
    .{ .name = "collision.cpp", .directory = "Jolt/Physics/Collision/" },
    .{ .name = "constraints.cpp", .directory = "Jolt/Physics/Constraints/" },
    .{ .name = "vehicle.cpp", .directory = "Jolt/Physics/Vehicle/" },
    .{ .name = "body.cpp", .directory = "Jolt/Physics/Body/" },
    .{ .name = "character.cpp", .directory = "Jolt/Physics/Character/" },
    .{ .name = "softbody.cpp", .directory = "Jolt/Physics/SoftBody/" },
    .{ .name = "hair.cpp", .directory = "Jolt/Physics/Hair/" },
    .{ .name = "physics.cpp", .directory = "Jolt/Physics/" },
    .{ .name = "objectstream.cpp", .directory = "Jolt/ObjectStream/" },
    .{ .name = "jolt.cpp", .directory = "Jolt/" },
};

/// The part of `jolt_parts` that `source` belongs to.
fn partOfSource(comptime source: []const u8) usize {
    for (jolt_parts, 0..) |part, i| {
        if (std.mem.startsWith(u8, source, part.directory)) return i;
    }
    @compileError("build.zig lists `" ++ source ++ "`, which is in no directory of `jolt_parts`.");
}

/// One source for each part of Jolt that `sources` are in.
fn fused(b: *std.Build, comptime sources: []const []const u8) struct { root: std.Build.LazyPath, files: []const []const u8 } {
    const texts = comptime texts: {
        @setEvalBranchQuota(100_000);
        var texts: [jolt_parts.len][]const u8 = @splat("");
        for (sources) |source| {
            const part = partOfSource(source);
            texts[part] = texts[part] ++ "#include <" ++ source ++ ">\n";
        }
        break :texts texts;
    };
    const written = b.addWriteFiles();
    var files: std.ArrayList([]const u8) = .empty;
    inline for (jolt_parts, texts) |part, text| if (text.len != 0) {
        _ = written.add(part.name, text);
        files.append(b.allocator, part.name) catch @panic("OOM");
    };
    return .{ .root = written.getDirectory(), .files = files.items };
}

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
    "ffi/zjolt_access.cpp",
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
    sanitize_thread: bool = false,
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
    // A program links the functions it calls, and not the whole of each source.
    lib.link_function_sections = true;
    lib.link_data_sections = true;
    const jolt = joltTree(b);
    lib.root_module.addIncludePath(jolt); // Jolt includes itself as <Jolt/...>.
    lib.root_module.addIncludePath(b.path("ffi"));
    applyBuildMacros(lib.root_module, options);
    if (options.shared and target.result.abi == .msvc) {
        lib.root_module.addCMacro("ZJOLT_SHARED", "");
        lib.root_module.addCMacro("ZJOLT_BUILD", "");
    }
    addSources(lib.root_module, jolt, options);
    lib.root_module.sanitize_c = if (options.sanitize_c) .full else .off;
    if (options.sanitize_thread) lib.root_module.sanitize_thread = true;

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
        // The program that links the library has to be sanitized too: its
        // compilation is what brings the runtime.
        .sanitize_thread = b.option(bool, "sanitize_thread", "Compile the C and C++ with ThreadSanitizer, for a program that is built with it") orelse false,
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
    // Named for the package: Zig names the file by its bytes, and two packages at one version would share it.
    step.addOption([]const u8, "zjolt_version", @import("build.zig.zon").version);
    return step.createModule();
}

/// Jolt's and the boundary's translation units, for the module's own target.
fn addSources(module: *std.Build.Module, jolt: std.Build.LazyPath, options: Options) void {
    const flags = cxxFlags(module.resolved_target.?);
    const parts = if (options.object_stream)
        fused(module.owner, &(jolt_sources ++ object_stream_sources))
    else
        fused(module.owner, &jolt_sources);
    module.addCSourceFiles(.{ .root = parts.root, .files = parts.files, .flags = flags });
    // The shaders and what runs them on the CPU stay sources of their own.
    if (options.cpu_compute) module.addCSourceFiles(.{ .root = jolt, .files = &cpu_compute_sources, .flags = flags });
    module.addCSourceFiles(.{ .files = &zjolt_ffi_sources, .flags = flags });
}

/// Jolt throws nothing and brings its own RTTI, so both are off where doing so
/// is reliable. The MSVC standard library headers are written assuming
/// exceptions, so that ABI keeps the defaults. No -fno-access-control (the
/// boundary uses only Jolt's public API) and no blanket -fno-sanitize=undefined
/// (the `sanitize_c` option decides).
fn cxxFlags(target: std.Build.ResolvedTarget) []const []const u8 {
    if (target.result.abi == .msvc) return &.{ "-std=c++17", no_fusing };
    return &.{ "-std=c++17", no_fusing, "-fno-exceptions", "-fno-rtti" };
}

/// Clang fuses a multiplication with the addition after it where the processor
/// can, which rounds once in place of twice. Jolt's Build/CMakeLists.txt turns
/// that off for its deterministic builds on line 262; here it is off in all. The
/// precise mode of lines 155 and 205, and no -ffast-math (259), are what Clang
/// does unasked.
const no_fusing = "-ffp-contract=off";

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

/// Every macro that changes what Jolt, or the zjolt header, compiles to,
/// applied to every module that sees either: Jolt aborts at `RegisterTypes`
/// when a client's `JPH_VERSION_ID` disagrees with the library's, and
/// `ffi/zjolt.h` changes the width of `ZJoltReal` and `ZJoltObjectLayer`. The
/// Zig `zjolt_options` module mirrors the same struct.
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
    // Jolt/Core/Profiler.h is one or the other, never both.
    if (options.profile and !options.external_profile) {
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
    // The first is its own step because the fuzzer drives one binary at a time.
    const asserts = optimize == .debug;
    const ubsan_step = b.step("test-ubsan", "Run the zjolt tests against the C++ under the undefined-behaviour sanitizer");
    test_step.dependOn(ubsan_step);
    suite.add(.{ .name = "ubsan", .options = .{ .enable_asserts = asserts, .sanitize_c = true } }, ubsan_step, check_step);
    suite.add(.{ .name = "default", .options = .{ .enable_asserts = asserts } }, test_step, check_step);
    // ThreadSanitizer sees the atomics Jolt orders its jobs by only where the
    // C++ is compiled for it: with the Zig alone sanitized, every copy Jolt makes
    // in one job and reads in the next is reported as a race.
    const tsan_step = b.step("test-tsan", "Run the zjolt tests with them and the C++ under ThreadSanitizer (Linux and macOS)");
    // The C smoke test and the example have one thread, and stay out.
    const tsan_arm: Arm = .{ .name = "tsan", .options = .{ .enable_asserts = asserts, .sanitize_thread = true } };
    tsan_step.dependOn(&b.addRunArtifact(suite.zigTests(tsan_arm, suite.package(tsan_arm.options).artifact("zjolt"))).step);

    if (target.result.cpu.arch == .x86_64) test_step.dependOn(&b.addRunArtifact(suite.twoProcessors()).step);

    // The options that change the width of a type in the ABI have to be run,
    // not merely built: a compile proves the macros agree, only a run proves
    // the layouts do. The rest compile in code the arms above leave out.
    const configurations = [_]Arm{
        .{ .name = "double", .options = .{ .enable_asserts = asserts, .double_precision = true } },
        .{ .name = "wide-layers", .options = .{ .enable_asserts = asserts, .object_layer_bits = 32 } },
        .{ .name = "double-wide", .options = .{ .enable_asserts = asserts, .double_precision = true, .object_layer_bits = 32 } },
        .{ .name = "deterministic", .options = .{ .enable_asserts = asserts, .cross_platform_deterministic = true, .profile = true } },
        .{ .name = "asserts-flipped", .options = .{ .enable_asserts = !asserts } },
        .{ .name = "instrumented", .options = .{ .enable_asserts = asserts, .debug_renderer = true, .track_simulation_stats = true, .track_broadphase_stats = true, .track_narrowphase_stats = true } },
        .{ .name = "minimal", .options = .{ .enable_asserts = asserts, .cpu_compute = false, .object_stream = false, .external_profile = true } },
    };
    const chosen = b.option([]const []const u8, "configuration", "Run only this configuration in test-configurations (repeatable)");
    for (configurations) |arm| if (isChosen(chosen, arm.name)) suite.add(arm, configurations_step, null);
    if (isChosen(chosen, "shared")) configurations_step.dependOn(&suite.package(.{ .enable_asserts = asserts, .shared = true }).artifact("zjolt").step);
    for (chosen orelse &.{}) |name| {
        for (configurations) |arm| {
            if (std.mem.eql(u8, arm.name, name)) break;
        } else if (!std.mem.eql(u8, name, "shared")) configurations_step.dependOn(&b.addFail(b.fmt("-Dconfiguration={s} names no configuration", .{name})).step);
    }

    for (checks) |check| {
        const program = preflight.addCheck(b, p, check.name, check.source);
        program.root_module.addImport("aegis", p.dependency("aegis", .{ .target = preflight.toolTarget(b), .optimize = .debug }).module("aegis"));
    }
    // What of Jolt's public API has an entry point, against the tree compiled.
    const coverage = tool(b, p, preflight, test_step, "check-coverage", "ci/coverage.zig", "Hold every public name of Jolt to an entry point or a recorded verdict");
    coverage.addDirectoryArg2(joltTree(p), .{});
    coverage.addPassthruArgs();
    // Outside the gate: a rebuild per mutation.
    const probe = tool(b, p, preflight, test_step, "probe", "ci/probes.zig", "Break each invariant in ci/probes/ and require the named failure (`bay dev probe [filter]`)");
    probe.addPassthruArgs();

    preflight.addConsumerCheck(b, p, .{ .package = "zjolt", .program = p.path("ci/consumer.zig") });
    preflight.addCi(b, p, .{
        // A build that names configurations has those for its tests, so a job of
        // them has the gate's runner.
        .tests = if (chosen == null) test_step else configurations_step,
        .hardened = .{ .fuzz_step = "test-ubsan", .tsan_step = "test-tsan" },
        .bench = .{
            .programs = &.{.{ .name = "zjolt-bench", .source = "bench/binding.zig" }},
            .imports = preflight.Bench.importsFrom(benchImports),
            .target = target,
            .optimize = optimize,
        },
    });
}

/// Whether `name` is in `chosen`, or nothing was chosen.
fn isChosen(chosen: ?[]const []const u8, name: []const u8) bool {
    for (chosen orelse return true) |one| if (std.mem.eql(u8, one, name)) return true;
    return false;
}

/// A host program under ci/, run from the repository root by a step of its
/// name; its own tests run with the suite.
fn tool(b: *std.Build, p: *std.Build, preflight: type, test_step: *std.Build.Step, name: []const u8, source: []const u8, description: []const u8) *std.Build.Step.Run {
    const exe = b.addExecutable(.{
        .name = b.fmt("zjolt-{s}", .{name}),
        .root_module = b.createModule(.{ .root_source_file = p.path(source), .target = preflight.toolTarget(b), .optimize = .debug }),
    });
    exe.root_module.addImport("aegis", p.dependency("aegis", .{ .target = preflight.toolTarget(b), .optimize = .debug }).module("aegis"));
    const run = b.addRunArtifact(exe);
    run.setCwd(p.path("."));
    b.step(name, description).dependOn(&run.step);
    test_step.dependOn(&b.addRunArtifact(b.addTest(.{ .root_module = exe.root_module })).step);
    return run;
}

/// What the bench imports, in the mode it builds in: an imported module keeps
/// its own mode. `baseline` is the same work written in C++ against Jolt
/// directly, compiled as the library is and linked to it.
fn benchImports(b: *std.Build, target: std.Build.ResolvedTarget, optimize: std.lang.Optimize) []const std.Build.Module.Import {
    const package = b.dependency("zjolt", .{ .target = target, .optimize = optimize });
    const p = package.builder;
    const baseline = b.createModule(.{
        .root_source_file = p.path("bench/baseline.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
    });
    if (target.result.abi != .msvc) baseline.link_libcpp = true;
    baseline.addIncludePath(joltTree(p));
    applyBuildMacros(baseline, .{ .enable_asserts = optimize == .debug });
    baseline.addCSourceFile(.{ .file = p.path("bench/baseline.cpp"), .flags = cxxFlags(target) });
    baseline.sanitize_c = .off;
    baseline.linkLibrary(package.artifact("zjolt"));
    return b.allocator.dupe(std.Build.Module.Import, &.{
        .{ .name = "zjolt", .module = package.module("zjolt") },
        .{ .name = "baseline", .module = baseline },
    }) catch @panic("OOM");
}

/// The repository checks: each is built, its tests run, then it runs over the
/// tree from the repository root. ci/preflight.json names each under `checks`.
const checks = [_]struct { name: []const u8, source: []const u8 }{
    .{ .name = "check-comments", .source = "ci/comments.zig" },
    .{ .name = "check-ignored", .source = "ci/ignored.zig" },
    .{ .name = "check-refcounts", .source = "ci/refcounts.zig" },
    .{ .name = "check-access", .source = "ci/access.zig" },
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
    /// The defaults are left unsaid, so that build is the one the consumer
    /// check and the example link, compiled once.
    fn package(suite: Suite, options: Options) *std.Build.Dependency {
        const defaults: Options = .{ .enable_asserts = suite.optimize == .debug };
        if (std.meta.eql(options, defaults)) return suite.b.dependency("zjolt", .{ .target = suite.target, .optimize = suite.optimize });
        return suite.b.dependency("zjolt", .{
            .target = suite.target,
            .optimize = suite.optimize,
            .shared = options.shared,
            .enable_asserts = options.enable_asserts,
            .sanitize_c = options.sanitize_c,
            .sanitize_thread = options.sanitize_thread,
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

    /// Runs the Zig suite, the C smoke test and the README's example in `arm`
    /// under `step`.
    fn add(suite: Suite, arm: Arm, step: *std.Build.Step, check: ?*std.Build.Step) void {
        const b = suite.b;
        const package_in_arm = suite.package(arm.options);
        const library = package_in_arm.artifact("zjolt");
        const example = suite.usage(arm, package_in_arm);
        for ([_]*std.Build.Step.Compile{ suite.zigTests(arm, library), suite.cSmoke(arm, library), example }) |program| {
            const run = b.addRunArtifact(program);
            if (program == example) run.expectStdOutEqual("a second later the ball is at y 5.1\n");
            step.dependOn(&run.step);
            if (check) |into| into.dependOn(&program.step);
        }
    }

    /// The README's example against the module a Zig consumer imports, which
    /// carries the width of the ABI in its own options.
    fn usage(suite: Suite, arm: Arm, package_in_arm: *std.Build.Dependency) *std.Build.Step.Compile {
        const b = suite.b;
        const example = b.addExecutable(.{
            .name = b.fmt("zjolt-usage-{s}", .{arm.name}),
            .root_module = b.createModule(.{
                .root_source_file = suite.p.path("examples/usage.zig"),
                .target = suite.target,
                .optimize = suite.optimize,
                .imports = &.{.{ .name = "zjolt", .module = package_in_arm.module("zjolt") }},
            }),
        });
        example.root_module.sanitize_c = if (arm.options.sanitize_c) .full else .off;
        example.bundle_ubsan_rt = arm.options.sanitize_c;
        return example;
    }

    /// The same simulation built for two processors, and the test that runs both
    /// and compares what they print.
    fn twoProcessors(suite: Suite) *std.Build.Step.Compile {
        const b = suite.b;
        const programs = b.addOptions();
        for ([_]*const std.Target.Cpu.Model{ &std.Target.x86.cpu.x86_64, &std.Target.x86.cpu.x86_64_v3 }) |model| {
            var query = suite.target.query;
            query.cpu_arch = .x86_64;
            query.cpu_model = .{ .explicit = model };
            query.cpu_features_add = .empty;
            query.cpu_features_sub = .empty;
            var arm = suite;
            arm.target = b.resolveTargetQuery(query);
            const program = b.addExecutable(.{
                .name = b.fmt("zjolt-pile-{s}", .{model.name}),
                .root_module = b.createModule(.{
                    .root_source_file = suite.p.path("tests/pile.zig"),
                    .target = arm.target,
                    .optimize = suite.optimize,
                    .imports = &.{.{ .name = "zjolt", .module = arm.package(.{
                        .enable_asserts = suite.optimize == .debug,
                        .cross_platform_deterministic = true,
                    }).module("zjolt") }},
                }),
            });
            programs.addOptionPath(model.name, program.getEmittedBin());
        }
        const tests = b.addTest(.{
            .name = "zjolt-tests-two-processors",
            .filters = suite.filters,
            .root_module = b.createModule(.{
                .root_source_file = suite.p.path("tests/two_processors.zig"),
                .target = suite.target,
                .optimize = suite.optimize,
            }),
        });
        tests.root_module.addOptions("programs", programs);
        return tests;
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
        if (arm.options.sanitize_thread) tests.root_module.sanitize_thread = true;
        // The ABI check reads the installed umbrella header translated as
        // `zjolt_h`, on the test module alone, never on the shipped one.
        // ZJoltReal and ZJoltObjectLayer change width with the build: the
        // installed zjolt_config.h beside it carries both.
        const header = b.addTranslateC(.{ .root_source_file = p.path("ffi/zjolt.h"), .target = suite.target, .optimize = suite.optimize, .link_libc = true });
        header.addIncludePath(p.path("ffi"));
        header.addIncludePath(configHeader(b, arm.options).dirname());
        tests.root_module.addImport("zjolt_h", header.createModule());
        tests.root_module.linkLibrary(suite.hookProbe(arm));
        return tests;
    }

    /// tests/hook_probe.cpp, which reads Jolt's own trace and assert-failure
    /// globals: no entry point reports them. C++, because only a C++ compiler
    /// knows how a C++ global's name is spelled on the target. A library, not a
    /// source of the tests: the fuzzer instruments the tests' module, and refuses
    /// a program whose C++ is counted, as Clang lists no address that it reads.
    fn hookProbe(suite: Suite, arm: Arm) *std.Build.Step.Compile {
        const b = suite.b;
        const probe = b.addLibrary(.{
            .name = b.fmt("zjolt-hook-probe-{s}", .{arm.name}),
            .root_module = b.createModule(.{ .target = suite.target, .optimize = suite.optimize, .link_libc = true }),
        });
        if (suite.target.result.abi != .msvc) probe.root_module.link_libcpp = true;
        probe.root_module.addIncludePath(joltTree(suite.p));
        applyBuildMacros(probe.root_module, arm.options);
        probe.root_module.addCSourceFile(.{ .file = suite.p.path("tests/hook_probe.cpp"), .flags = cxxFlags(suite.target) });
        probe.root_module.sanitize_c = if (arm.options.sanitize_c) .full else .off;
        if (arm.options.sanitize_thread) probe.root_module.sanitize_thread = true;
        return probe;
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
