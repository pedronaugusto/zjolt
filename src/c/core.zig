//! ZJolt C declarations for the primitives every other module here is built
//! from: the scalar widths this build chose, results, vectors and matrices, the
//! opaque handles, and library setup.
//!
//! Mirrors `ffi/zjolt_core.h` exactly: a declaration belongs to the module
//! named after the header that declares it, so there is nothing to decide and
//! nothing to drift. `src/c.zig` lists every one of these and is what the ABI
//! cross-check and the misuse sweep walk.
//!
//! The value types (`Vec3`, `Quat`, `RVec3`, `Mat44`, `RMat44`, `AABox`,
//! `MassProperties`) are the header's too, and are declared in `math.zig`
//! beside the entry points their methods call.

const options = @import("zjolt_options");
const c_math = @import("math.zig");
const c_result = @import("result.zig");

// Re-exported so a caller of this module sees one namespace rather than
// having to know which header a shared primitive came from.
pub const Result = c_result.Result;
pub const zjoltResultName = c_result.zjoltResultName;
pub const zjoltLastError = c_result.zjoltLastError;
pub const Real = c_math.Real;
pub const Vec3 = c_math.Vec3;
pub const Quat = c_math.Quat;
pub const RVec3 = c_math.RVec3;
pub const Mat44 = c_math.Mat44;
pub const RMat44 = c_math.RMat44;
pub const AABox = c_math.AABox;
pub const MassProperties = c_math.MassProperties;

/// A body's collision group. The host numbers its layers and decides which
/// pairs collide. 16 bits, or 32 with `-Dobject_layer_bits=32`.
pub const ObjectLayer = if (options.object_layer_bits == 32) u32 else u16;

/// A tree of the broad phase, which holds one or more object layers.
pub const BroadPhaseLayer = u8;

/// Names a body within one system until it is destroyed. An id is reused with
/// another sequence number, so a stale one is refused rather than naming the
/// new body.
pub const BodyId = u32;

/// Names one leaf of a compound, or one triangle of a mesh or height field,
/// within a shape: what a hit reports. `empty` for a shape with no parts.
pub const SubShapeId = enum(u32) {
    empty = 0xffff_ffff,
    _,

    pub fn init(bits: u32) SubShapeId {
        return @fromBackingInt(@intCast(bits));
    }
};

/// The id of no body.
pub const body_id_invalid: BodyId = 0xffff_ffff;

pub const version_major: u32 = 0;

pub const version_minor: u32 = 3;

pub const version_patch: u32 = 0;

/// The Zig side's view of ZJOLT_CONFIG_ID. Must be computed the same way the
/// header computes it.
pub const config_id: u32 = (version_major << 16) | (version_minor << 8) |
    version_patch |
    (@as(u32, if (options.double_precision) 1 else 0) << 24) |
    (@as(u32, if (options.object_layer_bits == 32) 1 else 0) << 25);

pub const max_physics_jobs: u32 = 2048;

pub const max_physics_barriers: u32 = 8;

pub const build_flag_double_precision: u32 = 1 << 0;

pub const build_flag_object_layer_32: u32 = 1 << 1;

pub const build_flag_asserts_enabled: u32 = 1 << 2;

pub const build_flag_cross_platform_deterministic: u32 = 1 << 3;

/// A host-supplied byte stream. @see ffi/zjolt_core.h's ZJoltStream for what
/// each field means and which may be null.
pub const Stream = extern struct {
    read: ?*const fn (user: ?*anyopaque, data: ?*anyopaque, size: usize) callconv(.c) void = null,
    write: ?*const fn (user: ?*anyopaque, data: ?*const anyopaque, size: usize) callconv(.c) void = null,
    is_eof: ?*const fn (user: ?*anyopaque) callconv(.c) bool = null,
    is_failed: ?*const fn (user: ?*anyopaque) callconv(.c) bool = null,
    user: ?*anyopaque = null,
};

/// Which of Jolt's own object-stream formats a save writes. @see
/// ffi/zjolt_core.h's ZJoltObjectStreamFormat.
pub const ObjectStreamFormat = enum(c_int) {
    text = 0,
    binary = 1,
};

pub const Color = extern struct {
    r: u8,
    g: u8,
    b: u8,
    a: u8,

    /// A dense 4-component vector. Here only as `toVec4`'s return type;
    /// nothing else in this package's surface needs a fourth lane.
    pub const Vec4 = extern struct { x: f32, y: f32, z: f32, w: f32 };

    /// Each channel divided by 255, in range [0, 1] — `JPH::Color::ToVec4`.
    pub fn toVec4(self: Color) Vec4 {
        return .{
            .x = @as(f32, @floatFromInt(self.r)) / 255.0,
            .y = @as(f32, @floatFromInt(self.g)) / 255.0,
            .z = @as(f32, @floatFromInt(self.b)) / 255.0,
            .w = @as(f32, @floatFromInt(self.a)) / 255.0,
        };
    }
};

/// How a body moves: never, by the velocity it is given, or by forces and
/// collisions.
pub const MotionType = enum(c_int) {
    static = 0,
    kinematic = 1,
    dynamic = 2,
};

/// How a step moves a body: to its end position at once, or by a sweep of its
/// shape there, which keeps a fast body from passing through a thin one.
pub const MotionQuality = enum(c_int) {
    discrete = 0,
    linear_cast = 1,
};

/// Whether a call that adds or moves a body wakes it.
pub const Activation = enum(c_int) {
    activate = 0,
    dont_activate = 1,
};

/// Which degrees of freedom a body may use, as a bit mask.
///
/// A packed struct, layout-identical to the C header's six-bit `c_int` — the
/// header uses enumerators only because C has no better way to name bits.
/// Write `.{ .translation_z = false }` rather than `@enumFromInt` of an OR.
pub const AllowedDofs = packed struct(u32) {
    translation_x: bool = true,
    translation_y: bool = true,
    translation_z: bool = true,
    rotation_x: bool = true,
    rotation_y: bool = true,
    rotation_z: bool = true,
    _reserved: u26 = 0,

    pub const all: AllowedDofs = .{};

    /// The translation axes, X/Y/Z in that order — what
    /// `MotionProperties::GetLinearDOFsMask` computes as a SIMD lane mask for
    /// `LockTranslation`, laid out as plain fields since nothing here masks
    /// vectors that way.
    pub fn linearMask(dofs: AllowedDofs) [3]bool {
        return .{ dofs.translation_x, dofs.translation_y, dofs.translation_z };
    }

    /// As `linearMask`, for the rotation axes — `GetAngularDOFsMask`.
    pub fn angularMask(dofs: AllowedDofs) [3]bool {
        return .{ dofs.rotation_x, dofs.rotation_y, dofs.rotation_z };
    }

    /// Movement in X and Y and rotation about Z — a body confined to a plane,
    /// which is Jolt's own `Plane2D`.
    pub const plane_2d: AllowedDofs = .{
        .translation_z = false,
        .rotation_x = false,
        .rotation_y = false,
    };
};

/// Which of a body's mass and inertia come from its shape, and which from its
/// description.
pub const OverrideMassProperties = enum(c_int) {
    calculate_mass_and_inertia = 0,
    calculate_inertia = 1,
    mass_and_inertia_provided = 2,
};

/// The kind of a shape, as Jolt numbers its own.
pub const ShapeSubType = enum(c_int) {
    /// Not a shape at all — what `zjoltShapeGetSubType` reports for a null
    /// handle. Distinct from `user_defined`, which is a shape of a kind this
    /// binding has no name for.
    none = 0,
    sphere = 1,
    box = 2,
    capsule = 3,
    convex_hull = 4,
    mesh = 5,
    scaled = 6,
    rotated_translated = 7,
    offset_center_of_mass = 8,
    triangle = 9,
    cylinder = 10,
    tapered_capsule = 11,
    tapered_cylinder = 12,
    static_compound = 13,
    mutable_compound = 14,
    height_field = 15,
    plane = 16,
    empty = 17,
    soft_body = 18,
    /// One of the sixteen `User*` slots Jolt reserves for shape types
    /// registered outside this library. Nothing here can construct one.
    user_defined = 19,
};

/// Whether a query hits the back of a triangle or a convex shape's inside.
pub const BackFaceMode = enum(c_int) {
    ignore = 0,
    collide = 1,
};

/// What a character stands on: ground, ground too steep to stand on, something
/// that does not hold it up, or nothing.
pub const GroundState = enum(c_int) {
    on_ground = 0,
    on_steep_ground = 1,
    not_supported = 2,
    in_air = 3,
};

/// What a contact validate callback decides about the pair it is shown.
pub const ValidateResult = enum(c_int) {
    accept_all_contacts_for_this_body_pair = 0,
    accept_contact = 1,
    reject_contact = 2,
    reject_all_contacts_for_this_body_pair = 3,
};

/// What a step silently dropped, if anything. Non-zero does not mean the step
/// failed — it means a limit in `PhysicsSystem.Options` is too low.
///
/// A packed struct for the same reason as `AllowedDofs`: it is a bit mask, and
/// `if (update_error.contact_constraints_full)` reads better than masking.
pub const UpdateError = packed struct(u32) {
    manifold_cache_full: bool = false,
    body_pair_cache_full: bool = false,
    contact_constraints_full: bool = false,
    _reserved: u29 = 0,

    pub const none: UpdateError = .{};

    pub fn any(self: UpdateError) bool {
        return @as(u32, @bitCast(self)) != 0;
    }
};

pub const Shape = opaque {};

pub const PhysicsMaterial = opaque {};

pub const PhysicsSystem = opaque {};

pub const JobSystem = opaque {};

pub const Body = opaque {};

pub const Character = opaque {};

pub const GroupFilter = opaque {};

pub const StepListener = opaque {};

pub const BodyAddBatch = opaque {};

pub const Allocator = extern struct {
    allocate: ?*const fn (user: ?*anyopaque, size: usize) callconv(.c) ?*anyopaque,
    reallocate: ?*const fn (user: ?*anyopaque, block: ?*anyopaque, old_size: usize, new_size: usize) callconv(.c) ?*anyopaque,
    free: ?*const fn (user: ?*anyopaque, block: ?*anyopaque) callconv(.c) void,
    aligned_allocate: ?*const fn (user: ?*anyopaque, size: usize, alignment: usize) callconv(.c) ?*anyopaque,
    aligned_free: ?*const fn (user: ?*anyopaque, block: ?*anyopaque) callconv(.c) void,
    user: ?*anyopaque,
};

pub const TraceFn = *const fn (user: ?*anyopaque, message: [*:0]const u8) callconv(.c) void;

/// Called when an assertion of Jolt fails, in a build with `enable_asserts`.
/// Returning true stops in the debugger.
pub const AssertFailedFn = *const fn (
    user: ?*anyopaque,
    expression: [*:0]const u8,
    message: ?[*:0]const u8,
    file: [*:0]const u8,
    line: u32,
) callconv(.c) bool;

pub const InitDesc = extern struct {
    allocator: ?*const Allocator = null,
    trace: ?TraceFn = null,
    assert_failed: ?AssertFailedFn = null,
    hooks_user: ?*anyopaque = null,
};

pub const AbiLayout = extern struct {
    layout_size: u32,
    config_id: u32,
    build_flags: u32,
    real_size: u32,
    object_layer_size: u32,
    default_allocate_alignment: u32,
};

pub extern fn zjoltVersion() u32;

pub extern fn zjoltJoltVersion() u32;

pub extern fn zjoltConfigId() u32;

pub const CpuFeature = enum(c_int) {
    sse = 1 << 0,
    sse4_1 = 1 << 1,
    sse4_2 = 1 << 2,
    avx = 1 << 3,
    avx2 = 1 << 4,
    avx512 = 1 << 5,
    f16c = 1 << 6,
    lzcnt = 1 << 7,
    tzcnt = 1 << 8,
    fmadd = 1 << 9,
    neon = 1 << 10,
};

pub extern fn zjoltCpuFeatures() u32;

pub extern fn zjoltDefaultAllocateAlignment() usize;

pub extern fn zjoltInitWithConfig(desc: ?*const InitDesc, config_id: u32) Result;

pub extern fn zjoltDeinit() void;

pub extern fn zjoltIsInitialized() bool;

pub extern fn zjoltLiveHandleCount() u32;

pub extern fn zjoltAbiLayout(out: *AbiLayout) void;

pub extern fn zjoltJobSystemCreateThreadPool(max_jobs: u32, max_barriers: u32, num_threads: i32, out: **JobSystem) Result;

pub const ThreadHookFn = *const fn (user: ?*anyopaque, thread_index: i32) callconv(.c) void;

pub extern fn zjoltJobSystemCreateThreadPoolWithHooks(max_jobs: u32, max_barriers: u32, num_threads: i32, thread_init: ?ThreadHookFn, thread_exit: ?ThreadHookFn, user: ?*anyopaque, out: **JobSystem) Result;

pub extern fn zjoltJobSystemSetNumThreads(job_system: *JobSystem, num_threads: i32) Result;

pub extern fn zjoltJobSystemCreateSingleThreaded(max_jobs: u32, out: **JobSystem) Result;

/// One unit of the step's work, handed to a host scheduler by
/// `HostJobSystem.queue_job(s)` and run back on the library through
/// `zjoltJobRun`.
pub const Job = opaque {};

pub const HostJobSystem = extern struct {
    get_max_concurrency: ?*const fn (user: ?*anyopaque) callconv(.c) u32 = null,
    queue_job: ?*const fn (user: ?*anyopaque, job: *Job) callconv(.c) void = null,
    queue_jobs: ?*const fn (user: ?*anyopaque, jobs: [*]const *Job, count: u32) callconv(.c) void = null,
    user: ?*anyopaque = null,
};

pub extern fn zjoltJobSystemCreateHost(host: *const HostJobSystem, max_barriers: u32, out: **JobSystem) Result;

pub extern fn zjoltJobRun(job: ?*Job) void;

pub extern fn zjoltJobAddRef(job: ?*Job) void;

pub extern fn zjoltJobRelease(job: ?*Job) void;

pub extern fn zjoltJobSystemDestroy(job_system: ?*JobSystem) void;

pub extern fn zjoltJobSystemGetMaxConcurrency(job_system: *const JobSystem) u32;

//=============================================================================
// Factory
//=============================================================================

pub const RttiInfo = extern struct {
    name: ?[*:0]const u8,
    hash: u32,
    size: i32,
    is_abstract: bool,
};

pub extern fn zjoltFactoryFind(name: [*:0]const u8, out: *RttiInfo) void;

pub extern fn zjoltFactoryFindByHash(hash: u32, out: *RttiInfo) void;

pub extern fn zjoltFactoryGetAllClasses(out: ?[*]RttiInfo, capacity: u32, out_count: *u32) Result;

//=============================================================================
// Floating-point control word
//=============================================================================

pub const FPControlWordState = extern struct {
    reserved: [1]u64,
};

pub extern fn zjoltFPFlushDenormalsEnter(out: *FPControlWordState) void;

pub extern fn zjoltFPFlushDenormalsLeave(state: *FPControlWordState) void;

//=============================================================================
// External profiler bridge
//=============================================================================

/// Called when a profiled scope starts. `user_data` is 64 zeroed bytes the host
/// may use to carry state to the matching `ExternalProfilerEndFn`.
pub const ExternalProfilerStartFn = *const fn (user: ?*anyopaque, name: [*:0]const u8, color: u32, user_data: [*]u8) callconv(.c) void;
/// Called when the scope that started with the same `user_data` ends.
pub const ExternalProfilerEndFn = *const fn (user: ?*anyopaque, user_data: [*]u8) callconv(.c) void;

pub extern fn zjoltExternalProfilerSetHooks(start: ?ExternalProfilerStartFn, end: ?ExternalProfilerEndFn, user: ?*anyopaque) Result;

pub extern fn zjoltExternalProfilerClearHooks() void;
