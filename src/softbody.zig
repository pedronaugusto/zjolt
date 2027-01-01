//! Soft bodies: cloth, rope, and jelly-like volumes simulated as a mesh of
//! particles rather than driven by a rigid shape.
//!
//! Two stages, same as Jolt's own: `SharedSettings` carries the topology
//! (vertices, faces, constraints) and is reference counted — build once,
//! stamp out many soft bodies from it; `createConstraints` derives edge,
//! shear and bend constraints from the faces automatically. `create`/
//! `createAndAdd` then place one instance in the world through
//! `BodyInterface::CreateSoftBody`, NOT `PhysicsSystem.bodies().create` —
//! but the resulting `BodyId` is ordinary afterward.
//!
//! Per step, vertices move on their own; `getVertexStates` is the bulk
//! read-back. There is no `PhysicsSystem.softBodies()` accessor: every
//! function below takes the `PhysicsSystem` it operates on directly.

const std = @import("std");
const c = @import("c/softbody.zig");
const foreign = @import("c/foreign.zig");
const err = @import("error.zig");
const math = @import("math.zig");
const body_mod = @import("body.zig");
const group_mod = @import("group.zig");
const material_mod = @import("material.zig");
const shape_mod = @import("shape.zig");
const stream_mod = @import("stream.zig");
const descriptor = @import("descriptor.zig");
const system_mod = @import("system.zig");

pub const BendType = c.SoftBodyBendType;
pub const LraType = c.SoftBodyLraType;

pub const Vertex = c.SoftBodyVertex;
pub const Face = c.SoftBodyFace;
pub const Edge = c.SoftBodyEdge;
pub const VolumeConstraint = c.SoftBodyVolumeConstraint;
pub const RodStretchShear = c.SoftBodyRodStretchShear;
pub const RodBendTwist = c.SoftBodyRodBendTwist;
pub const RodState = c.SoftBodyRodState;
pub const InvBind = c.SoftBodyInvBind;
pub const SkinWeight = c.SoftBodySkinWeight;
pub const Skinned = c.SoftBodySkinned;
pub const VertexAttributes = c.SoftBodyVertexAttributes;
pub const VertexState = c.SoftBodyVertexState;
pub const SkinnedVertex = c.SoftBodySkinnedVertex;
pub const CollideSoftBodyVertexIterator = c.CollideSoftBodyVertexIterator;

/// Jolt's own defaults for `VertexAttributes`, read out of a
/// default-constructed one rather than transcribed.
pub fn defaultVertexAttributes() VertexAttributes {
    var out: VertexAttributes = undefined;
    c.zjoltSoftBodyVertexAttributesInit(&out);
    return out;
}

//=============================================================================
// Shared settings
//=============================================================================

/// Topology shared by one or more soft bodies. Reference counted like a
/// `Shape`: build once, create as many soft bodies from it as you like,
/// release when done creating.
pub const SharedSettings = struct {
    handle: *c.SoftBodySharedSettings,

    pub fn create() err.Error!SharedSettings {
        var handle: *c.SoftBodySharedSettings = undefined;
        try err.check(c.zjoltSoftBodySharedSettingsCreate(&handle));
        return .{ .handle = handle };
    }

    pub fn addRef(self: SharedSettings) void {
        c.zjoltSoftBodySharedSettingsAddRef(self.handle);
    }

    pub fn release(self: SharedSettings) void {
        c.zjoltSoftBodySharedSettingsRelease(self.handle);
    }

    pub fn refCount(self: SharedSettings) u32 {
        return c.zjoltSoftBodySharedSettingsGetRefCount(self.handle);
    }

    /// A deep copy, reference count one, sharing nothing but material
    /// references. The only way to vary a finished topology — every other
    /// call here appends, with no remove and no reset.
    ///
    /// Inherits the original's optimisation state; re-`optimize` after
    /// adding to an already-optimised clone, same as the original needs.
    pub fn clone(self: SharedSettings) err.Error!SharedSettings {
        var handle: *c.SoftBodySharedSettings = undefined;
        try err.check(c.zjoltSoftBodySharedSettingsClone(self.handle, &handle));
        return .{ .handle = handle };
    }

    /// Replaces the material list `Face.material_index` indexes, taking a
    /// reference on each. `allocator` is used only for the call's duration.
    ///
    /// An empty list is `error.InvalidArgument` (Jolt indexes this
    /// unguarded). Pass `PhysicsMaterial.default()` for an unused slot —
    /// an existing face indexing past the new list refuses the whole call.
    pub fn setMaterials(
        self: SharedSettings,
        allocator: std.mem.Allocator,
        materials: []const material_mod.PhysicsMaterial,
    ) err.Error!void {
        // `PhysicsMaterial` wraps one pointer, so a slice of them is already
        // the array the C side wants — but that is a layout coincidence, not
        // a promise, and reinterpreting the slice would make it one.
        const handles = allocator.alloc(*const c.PhysicsMaterial, materials.len) catch
            return err.Error.OutOfMemory;
        defer allocator.free(handles);
        for (materials, 0..) |m, i| handles[i] = m.handle;

        try err.check(c.zjoltSoftBodySharedSettingsSetMaterials(
            self.handle,
            handles.ptr,
            try err.length(handles.len),
        ));
    }

    pub fn countMaterials(self: SharedSettings) err.Error!u32 {
        var count: u32 = 0;
        try err.check(c.zjoltSoftBodySharedSettingsGetMaterials(self.handle, null, 0, &count));
        return count;
    }

    /// The material list, in the order `Face.material_index` indexes it.
    /// The returned slice belongs to the caller; the materials themselves
    /// are BORROWED from the settings and live exactly as long — `addRef`
    /// one to outlive them. Settings that never had `setMaterials` called
    /// report exactly one material, Jolt's shared default.
    pub fn getMaterials(
        self: SharedSettings,
        allocator: std.mem.Allocator,
    ) err.Error![]material_mod.PhysicsMaterial {
        const count = try self.countMaterials();

        // Read into storage of the C type and copied across, for the reason
        // `setMaterials` copies the other way: a one-pointer wrapper happens
        // to share a layout with the pointer it wraps and is not promised to.
        const raw = allocator.alloc(*const c.PhysicsMaterial, count) catch
            return err.Error.OutOfMemory;
        defer allocator.free(raw);
        var got: u32 = 0;
        try err.check(c.zjoltSoftBodySharedSettingsGetMaterials(
            self.handle,
            raw.ptr,
            count,
            &got,
        ));

        const out = allocator.alloc(material_mod.PhysicsMaterial, got) catch
            return err.Error.OutOfMemory;
        for (raw[0..got], 0..) |m, i| out[i] = .{ .handle = m };
        return out;
    }

    /// Vertex indices used by every call below refer to the order vertices
    /// were appended in, across every `addVertices` call made on these
    /// settings so far — add all of a body's vertices before the faces and
    /// constraints that reference them.
    pub fn addVertices(self: SharedSettings, vertices: []const Vertex) err.Error!void {
        try err.check(c.zjoltSoftBodySharedSettingsAddVertices(
            self.handle,
            vertices.ptr,
            try err.length(vertices.len),
        ));
    }

    /// Fails without adding any of them if one repeats a vertex, or names a
    /// vertex index past the vertices added so far.
    pub fn addFaces(self: SharedSettings, faces: []const Face) err.Error!void {
        try err.check(c.zjoltSoftBodySharedSettingsAddFaces(
            self.handle,
            faces.ptr,
            try err.length(faces.len),
        ));
    }

    /// Fails without adding any of them if one connects a vertex to itself,
    /// or names a vertex index past the vertices added so far. Rest lengths
    /// stay at Jolt's placeholder until `calculateEdgeLengths` runs.
    pub fn addEdges(self: SharedSettings, edges: []const Edge) err.Error!void {
        try err.check(c.zjoltSoftBodySharedSettingsAddEdges(
            self.handle,
            edges.ptr,
            try err.length(edges.len),
        ));
    }

    /// Fails without adding any of them if one repeats a vertex among its
    /// four, or names a vertex index past the vertices added so far.
    pub fn addVolumeConstraints(self: SharedSettings, constraints: []const VolumeConstraint) err.Error!void {
        try err.check(c.zjoltSoftBodySharedSettingsAddVolumeConstraints(
            self.handle,
            constraints.ptr,
            try err.length(constraints.len),
        ));
    }

    /// Appends Cosserat rods — edges that also carry an ORIENTATION;
    /// `getRodStates` reads it back to place a leaf or cable on the rod.
    /// Fails, adding none, if one connects a vertex to itself or names a
    /// vertex index past those added so far. A rod's index (for
    /// `addRodBendTwistConstraints`) is its position across all calls so far.
    /// Inert until `calculateRodProperties` runs — required, not optional.
    pub fn addRodStretchShearConstraints(self: SharedSettings, rods: []const RodStretchShear) err.Error!void {
        try err.check(c.zjoltSoftBodySharedSettingsAddRodStretchShearConstraints(
            self.handle,
            rods.ptr,
            try err.length(rods.len),
        ));
    }

    /// Appends rod bend-twist constraints, limiting how far two rods may
    /// bend or twist relative to each other — without one, a rod spins
    /// freely about its own axis, so a chain wants one between each
    /// neighbouring pair. Fails, adding none, if one names the same rod
    /// twice or a rod index past those added so far.
    pub fn addRodBendTwistConstraints(self: SharedSettings, constraints: []const RodBendTwist) err.Error!void {
        try err.check(c.zjoltSoftBodySharedSettingsAddRodBendTwistConstraints(
            self.handle,
            constraints.ptr,
            try err.length(constraints.len),
        ));
    }

    /// For `Skinned.weights` to reference by index.
    pub fn addInvBindMatrices(self: SharedSettings, inv_binds: []const InvBind) err.Error!void {
        try err.check(c.zjoltSoftBodySharedSettingsAddInvBindMatrices(
            self.handle,
            inv_binds.ptr,
            try err.length(inv_binds.len),
        ));
    }

    /// Fails without adding any of them if one names a vertex index past the
    /// vertices added so far — Jolt indexes with it on every `skinVertices`
    /// call and on every step. A weight's `inv_bind_index` is not checked
    /// here, because the inverse bind matrix list is still allowed to grow;
    /// `skinVertices` checks it instead.
    pub fn addSkinnedConstraints(self: SharedSettings, constraints: []const Skinned) err.Error!void {
        try err.check(c.zjoltSoftBodySharedSettingsAddSkinnedConstraints(
            self.handle,
            constraints.ptr,
            try err.length(constraints.len),
        ));
    }

    /// Builds edge, shear and bend constraints from the faces already
    /// added instead of listing every edge by hand, and calls
    /// `calculateEdgeLengths` for you. `vertex_attributes` is indexed in
    /// parallel with the vertices added so far; Jolt repeats its last
    /// element for any vertex beyond the list, so it must have at least
    /// one entry.
    pub fn createConstraints(
        self: SharedSettings,
        vertex_attributes: []const VertexAttributes,
        bend_type: BendType,
        angle_tolerance_radians: f32,
    ) err.Error!void {
        try err.check(c.zjoltSoftBodySharedSettingsCreateConstraints(
            self.handle,
            vertex_attributes.ptr,
            try err.length(vertex_attributes.len),
            bend_type,
            angle_tolerance_radians,
        ));
    }

    /// Measures every edge constraint's rest length from its two vertices'
    /// current positions. `createConstraints` already does this for the
    /// edges it builds; call this too if you added edges directly through
    /// `addEdges`.
    pub fn calculateEdgeLengths(self: SharedSettings) void {
        c.zjoltSoftBodySharedSettingsCalculateEdgeLengths(self.handle);
    }

    /// Measures every volume constraint's rest volume from its four
    /// vertices' current positions. NOTHING calls this for you — unlike
    /// `createConstraints`, which never authors a volume constraint, so a
    /// tetrahedron keeps Jolt's placeholder rest volume of 1 until this
    /// runs, inflating or collapsing on creation if missed. Four coplanar
    /// vertices get a legal rest volume of zero ("keep it flat").
    pub fn calculateVolumeConstraintVolumes(self: SharedSettings) void {
        c.zjoltSoftBodySharedSettingsCalculateVolumeConstraintVolumes(self.handle);
    }

    /// Derives every rod's length, inverse mass, rest orientation, and
    /// each bend-twist constraint's rest rotation. Run once, after every
    /// rod/bend-twist constraint is added and before `optimize` — REQUIRED,
    /// not optional like `calculateEdgeLengths`: a skipped rod starts at a
    /// zero quaternion. Add bend-twist constraints FIRST; it may SWAP a
    /// rod's two vertices. `error.InvalidArgument` for coincident vertices.
    pub fn calculateRodProperties(self: SharedSettings) err.Error!void {
        try err.check(c.zjoltSoftBodySharedSettingsCalculateRodProperties(self.handle));
    }

    /// Works out which faces meet at each skinned vertex, giving it a
    /// normal — the direction `Skinned.back_stop_distance` is measured
    /// along. Neither `optimize` nor `createConstraints` does this;
    /// skipped, every skinned vertex has a zero normal, so only
    /// `max_distance` bites. Only a face with all three vertices skinned
    /// contributes. `error.InvalidArgument` past 255 such faces at one vertex.
    pub fn calculateSkinnedConstraintNormals(self: SharedSettings) err.Error!void {
        try err.check(c.zjoltSoftBodySharedSettingsCalculateSkinnedConstraintNormals(self.handle));
    }

    /// Reorders constraints so the solver can run groups of them in
    /// parallel. Call once, after every vertex, face and constraint has
    /// been added, and before creating any soft body from these settings.
    pub fn optimize(self: SharedSettings) void {
        c.zjoltSoftBodySharedSettingsOptimize(self.handle);
    }

    /// How long each of `optimizeWithRemap`'s seven remaps is: the length of
    /// the matching constraint list, read BEFORE optimising.
    pub const RemapCounts = c.SoftBodyRemapCounts;

    /// Where each remap is written. A null slice skips that one.
    pub const RemapBuffers = struct {
        edges: ?[]u32 = null,
        lra: ?[]u32 = null,
        rod_stretch_shear: ?[]u32 = null,
        rod_bend_twist: ?[]u32 = null,
        dihedral_bend: ?[]u32 = null,
        volume: ?[]u32 = null,
        skinned: ?[]u32 = null,

        comptime {
            // The Zig struct and the C one are the same seven names; a field
            // added to one alone would be silently dropped by the crossing
            // below, which is a remap written to the wrong buffer.
            descriptor.requireModelled(@This(), c.SoftBodyRemapBuffers);
            descriptor.requireModelled(c.SoftBodyRemapBuffers, @This());
        }
    };

    pub fn remapCounts(self: SharedSettings) err.Error!RemapCounts {
        var out: RemapCounts = .{};
        try err.check(c.zjoltSoftBodySharedSettingsGetRemapCounts(self.handle, &out));
        return out;
    }

    /// `optimize`, keeping the seven index maps Jolt builds while
    /// reordering: `out.edges[old] == new`, and so on. Any index recorded
    /// before optimising names a different constraint afterwards, and
    /// without these nothing says so. Every buffer is checked against
    /// `remapCounts` BEFORE anything is reordered, so
    /// `error.BufferTooSmall` leaves the settings untouched.
    pub fn optimizeWithRemap(self: SharedSettings, out: RemapBuffers) err.Error!void {
        var buffers: c.SoftBodyRemapBuffers = .{};
        var capacity: RemapCounts = .{};
        inline for (@typeInfo(RemapBuffers).@"struct".field_names) |name| {
            if (@field(out, name)) |slice| {
                @field(buffers, name) = slice.ptr;
                @field(capacity, name) = try err.length(slice.len);
            }
        }
        try err.check(c.zjoltSoftBodySharedSettingsOptimizeWithRemap(
            self.handle,
            &buffers,
            &capacity,
        ));
    }

    /// Jolt's binary form of the settings — every vertex, face, constraint
    /// and inverse bind matrix. Does NOT write the material list, which is
    /// Jolt's own split; `saveWithMaterials` writes both. This is the asset,
    /// not a body's runtime state.
    pub fn saveBinaryState(self: SharedSettings, stream: stream_mod.Stream) err.Error!void {
        try err.check(c.zjoltSoftBodySharedSettingsSaveBinaryState(self.handle, &stream));
    }

    /// Rebuilds what `saveBinaryState` wrote, with the default material on
    /// every face. Release the result with `release`.
    pub fn restoreBinaryState(stream: stream_mod.Stream) err.Error!SharedSettings {
        var handle: *c.SoftBodySharedSettings = undefined;
        try err.check(c.zjoltSoftBodySharedSettingsRestoreBinaryState(&stream, &handle));
        return .{ .handle = handle };
    }

    /// The settings AND the material list they index, in one stream.
    pub fn saveWithMaterials(self: SharedSettings, stream: stream_mod.Stream) err.Error!void {
        try err.check(c.zjoltSoftBodySharedSettingsSaveWithMaterials(self.handle, &stream));
    }

    /// Rebuilds what `saveWithMaterials` wrote, materials included.
    pub fn restoreWithMaterials(stream: stream_mod.Stream) err.Error!SharedSettings {
        var handle: *c.SoftBodySharedSettings = undefined;
        try err.check(c.zjoltSoftBodySharedSettingsRestoreWithMaterials(&stream, &handle));
        return .{ .handle = handle };
    }
};

//=============================================================================
// Creating a soft body
//=============================================================================

/// How a soft body is born. The defaults are Jolt's own, read out of a
/// default-constructed `SoftBodyCreationSettings` rather than transcribed —
/// see `Desc.toC`.
pub const Desc = struct {
    /// Required. A reference is taken for the lifetime of the body. It has a
    /// vertex, and was given `.optimize()` after its last constraint, or
    /// making the body is `error.InvalidArgument`.
    shared_settings: SharedSettings,
    object_layer: body_mod.ObjectLayer,

    position: math.RVec3 = math.rvec3_zero,
    rotation: math.Quat = math.quat_identity,
    user_data: u64 = 0,

    /// Exceptions to layer-based collision, on the same terms as
    /// `BodyDesc.collision_group`. The default makes none.
    collision_group: group_mod.CollisionGroup = .{},

    /// Solver iterations per step. Must be at least 1: Jolt sizes its
    /// sub-step as the step's delta time divided by this, so 0 makes every
    /// sub-step infinite. Refused rather than forwarded.
    num_iterations: u32 = 5,
    linear_damping: f32 = 0.1,
    max_linear_velocity: f32 = 500,
    restitution: f32 = 0,
    friction: f32 = 0.2,
    /// n * R * T: amount of substance times the ideal gas constant times
    /// absolute temperature. 0 disables internal pressure entirely.
    pressure: f32 = 0,
    gravity_factor: f32 = 1,
    /// Pushes vertices this far off the surface of whatever they collide
    /// with, to reduce z-fighting. Negative is refused — see
    /// `Body.setVertexRadius` for what Jolt's own assert does and does not
    /// catch.
    vertex_radius: f32 = 0,
    update_position: bool = true,
    /// Bakes `rotation` into the vertices and gives the body an identity
    /// rotation instead, which is slightly more accurate to simulate.
    make_rotation_identity: bool = true,
    allow_sleeping: bool = true,
    faces_double_sided: bool = false,

    fn toC(self: Desc) c.SoftBodyDesc {
        var out: c.SoftBodyDesc = undefined;
        // Start from Jolt's defaults so a field this wrapper does not model
        // still gets a sensible value rather than whatever was on the stack.
        c.zjoltSoftBodyDescInit(&out);
        out.shared_settings = self.shared_settings.handle;
        out.collision_group = group_mod.toC(self.collision_group);
        out.position = self.position;
        out.rotation = self.rotation;
        out.user_data = self.user_data;
        out.object_layer = self.object_layer;
        out.num_iterations = self.num_iterations;
        out.linear_damping = self.linear_damping;
        out.max_linear_velocity = self.max_linear_velocity;
        out.restitution = self.restitution;
        out.friction = self.friction;
        out.pressure = self.pressure;
        out.gravity_factor = self.gravity_factor;
        out.vertex_radius = self.vertex_radius;
        out.update_position = self.update_position;
        out.make_rotation_identity = self.make_rotation_identity;
        out.allow_sleeping = self.allow_sleeping;
        out.faces_double_sided = self.faces_double_sided;
        return out;
    }
};

/// Used by `scene.zig`, for the same reason `body.zig`'s `descToC` is.
pub fn descToC(desc: Desc) c.SoftBodyDesc {
    return desc.toC();
}

/// Creates a soft body without adding it to the simulation.
pub fn create(system: system_mod.PhysicsSystem, desc: Desc) err.Error!body_mod.BodyId {
    const c_desc = desc.toC();
    var id: body_mod.BodyId = body_mod.invalid_body_id;
    try err.check(c.zjoltSoftBodyCreate(system.handle, &c_desc, &id));
    return id;
}

/// Makes a soft body and adds it to the world.
pub fn createAndAdd(
    system: system_mod.PhysicsSystem,
    desc: Desc,
    activation: body_mod.Activation,
) err.Error!body_mod.BodyId {
    const c_desc = desc.toC();
    var id: body_mod.BodyId = body_mod.invalid_body_id;
    try err.check(c.zjoltSoftBodyCreateAndAdd(system.handle, &c_desc, activation, &id));
    return id;
}

/// As `create`, but the body takes `id` instead of the next one Jolt would
/// assign — see `BodyInterface.createWithId`, which this mirrors exactly,
/// `id` requirements included.
pub fn createWithId(
    system: system_mod.PhysicsSystem,
    desc: Desc,
    id: body_mod.BodyId,
) err.Error!body_mod.BodyId {
    const c_desc = desc.toC();
    var out: body_mod.BodyId = body_mod.invalid_body_id;
    try err.check(c.zjoltSoftBodyCreateWithId(system.handle, &c_desc, id, &out));
    return out;
}

/// As `createWithId`, followed immediately by adding the body.
pub fn createAndAddWithId(
    system: system_mod.PhysicsSystem,
    desc: Desc,
    id: body_mod.BodyId,
    activation: body_mod.Activation,
) err.Error!body_mod.BodyId {
    const c_desc = desc.toC();
    var out: body_mod.BodyId = body_mod.invalid_body_id;
    try err.check(c.zjoltSoftBodyCreateAndAddWithId(system.handle, &c_desc, id, activation, &out));
    return out;
}

/// The shared topology a live soft body was built from — the reference
/// `Desc.shared_settings` took at creation. Borrowed: not valid past the body's
/// own destruction. `null` for a rigid body or a stale id (indistinguishable
/// here; ask `BodyInterface.getBodyType` first). Mutable though borrowed:
/// mutating it reaches every OTHER body sharing this topology.
pub fn getSharedSettings(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
) ?SharedSettings {
    const handle = c.zjoltSoftBodyGetSharedSettings(system.handle, body) orelse return null;
    return .{ .handle = foreign.mutable(handle) };
}

//=============================================================================
// Per-step read-back
//=============================================================================

/// How many vertices a soft body has, which `getVertexStates` needs room for.
pub fn countVertexStates(system: system_mod.PhysicsSystem, body: body_mod.BodyId) err.Error!u32 {
    var count: u32 = 0;
    try err.check(c.zjoltSoftBodyGetVertexStates(system.handle, body, null, 0, &count));
    return count;
}

/// Reads every simulated vertex of one soft body into `buffer`, under a
/// single lock. Size `buffer` with `countVertexStates` first.
///
/// `position`/`velocity` are relative to the body's CENTER OF MASS
/// (`BodyInterface.getCenterOfMassPosition`/`.getRotation`), not world
/// space — add that position, rotated, to place a vertex in the world.
pub fn getVertexStates(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    buffer: []VertexState,
) err.Error![]VertexState {
    var count: u32 = 0;
    try err.check(c.zjoltSoftBodyGetVertexStates(
        system.handle,
        body,
        buffer.ptr,
        err.capacity(buffer.len),
        &count,
    ));
    return err.filled(buffer, count);
}

//=============================================================================
// Live properties of one soft body
//
// Each getter/setter resolves under a lock: `error.BodyNotFound` for a
// stale id, `error.InvalidArgument` for a RIGID body. None wake a sleeping body.
//=============================================================================

/// Solver iterations this body runs per step. @see `Desc.num_iterations` for
/// why 0 is refused.
pub fn getNumIterations(system: system_mod.PhysicsSystem, body: body_mod.BodyId) err.Error!u32 {
    var out: u32 = 0;
    try err.check(c.zjoltSoftBodyGetNumIterations(system.handle, body, &out));
    return out;
}

/// Sets how many times a step solves a soft body's constraints. More is
/// stiffer, and costs as much more.
pub fn setNumIterations(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    num_iterations: u32,
) err.Error!void {
    try err.check(c.zjoltSoftBodySetNumIterations(system.handle, body, num_iterations));
}

/// Internal gas pressure: n * R * T. 0 disables it.
///
/// The force it produces is computed from the volume the faces enclose, so it
/// means nothing on a body whose faces do not close a surface, and it squeezes
/// rather than inflates one whose faces wind inside out. `getVolume` is what
/// tells the two apart.
pub fn getPressure(system: system_mod.PhysicsSystem, body: body_mod.BodyId) err.Error!f32 {
    var out: f32 = 0;
    try err.check(c.zjoltSoftBodyGetPressure(system.handle, body, &out));
    return out;
}

/// Sets the pressure of the gas inside a soft body whose faces enclose a
/// volume: amount times gas constant times temperature. 0 for none.
pub fn setPressure(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    pressure: f32,
) err.Error!void {
    try err.check(c.zjoltSoftBodySetPressure(system.handle, body, pressure));
}

/// Whether the body's own position follows its vertices as they move. Turn it
/// off for a soft body pinned to the static world, whose vertices move but
/// whose origin should not.
pub fn getUpdatePosition(system: system_mod.PhysicsSystem, body: body_mod.BodyId) err.Error!bool {
    var out: bool = false;
    try err.check(c.zjoltSoftBodyGetUpdatePosition(system.handle, body, &out));
    return out;
}

/// Sets whether a soft body's own position follows its vertices.
pub fn setUpdatePosition(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    update_position: bool,
) err.Error!void {
    try err.check(c.zjoltSoftBodySetUpdatePosition(system.handle, body, update_position));
}

/// Whether ray casts, collide-shape and cast-shape hit this body's faces from
/// behind as well as from in front. Affects queries only; the solver's own
/// collision handling does not read it.
pub fn getFacesDoubleSided(system: system_mod.PhysicsSystem, body: body_mod.BodyId) err.Error!bool {
    var out: bool = false;
    try err.check(c.zjoltSoftBodyGetFacesDoubleSided(system.handle, body, &out));
    return out;
}

/// Sets whether a query hits a soft body's faces from behind.
pub fn setFacesDoubleSided(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    double_sided: bool,
) err.Error!void {
    try err.check(c.zjoltSoftBodySetFacesDoubleSided(system.handle, body, double_sided));
}

/// How far this body's vertices are held off the surface of whatever they
/// touch. Negative is `error.InvalidArgument`.
///
/// Jolt's own setter asserts on the value it is about to OVERWRITE, not
/// the one being set — so upstream notices a bad radius one call late, or
/// never. The check here is on the incoming value.
pub fn getVertexRadius(system: system_mod.PhysicsSystem, body: body_mod.BodyId) err.Error!f32 {
    var out: f32 = 0;
    try err.check(c.zjoltSoftBodyGetVertexRadius(system.handle, body, &out));
    return out;
}

/// Sets how far a soft body's vertices stay from what they collide with, in
/// metres.
pub fn setVertexRadius(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    vertex_radius: f32,
) err.Error!void {
    try err.check(c.zjoltSoftBodySetVertexRadius(system.handle, body, vertex_radius));
}

//=============================================================================
// One vertex at a time
//
// Only velocity and inverse mass are writable mid-simulation (a written
// position skips the solver's sweep); index past count is `error.InvalidArgument`.
//=============================================================================

/// One vertex's velocity, relative to the body's CENTRE OF MASS — the frame
/// `VertexState` uses, not world space.
pub fn getVertexVelocity(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    index: u32,
) err.Error!math.Vec3 {
    var out: math.Vec3 = math.vec3_zero;
    try err.check(c.zjoltSoftBodyGetVertexVelocity(system.handle, body, index, &out));
    return out;
}

/// Sets one vertex's velocity, relative to the body's centre of mass.
pub fn setVertexVelocity(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    index: u32,
    velocity: math.Vec3,
) err.Error!void {
    try err.check(c.zjoltSoftBodySetVertexVelocity(system.handle, body, index, &velocity));
}

/// One vertex's inverse mass. 0 pins it: it still takes part in every
/// constraint, but nothing moves it — which is how a cloth is nailed to a
/// flagpole, or to a hand.
///
/// Changing this does NOT recompute the body's own mass and inertia. @see
/// `calculateMassAndInertia`.
pub fn getVertexInvMass(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    index: u32,
) err.Error!f32 {
    var out: f32 = 0;
    try err.check(c.zjoltSoftBodyGetVertexInvMass(system.handle, body, index, &out));
    return out;
}

/// Sets one vertex's inverse mass. 0 holds it in place.
pub fn setVertexInvMass(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    index: u32,
    inv_mass: f32,
) err.Error!void {
    try err.check(c.zjoltSoftBodySetVertexInvMass(system.handle, body, index, inv_mass));
}

/// Recomputes the body's total mass and inertia from its vertices' current
/// inverse masses and positions. Jolt does this once, at creation, and never
/// again — a body with changed per-vertex inverse masses keeps its birth mass
/// until this runs. A single vertex with inverse mass 0 gives the WHOLE body
/// infinite mass and inertia, stopping it responding to an impulse.
pub fn calculateMassAndInertia(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
) err.Error!void {
    try err.check(c.zjoltSoftBodyCalculateMassAndInertia(system.handle, body));
}

//=============================================================================
// Cheap measurements
//=============================================================================

/// The volume the body's faces enclose, in its own local space. One pass over
/// the faces, no allocation.
///
/// NEGATIVE when the faces wind inside out, and merely a number — not zero —
/// for a surface that does not close, such as a sheet of cloth. Jolt computes
/// its pressure force from exactly this quantity.
pub fn getVolume(system: system_mod.PhysicsSystem, body: body_mod.BodyId) err.Error!f32 {
    var out: f32 = 0;
    try err.check(c.zjoltSoftBodyGetVolume(system.handle, body, &out));
    return out;
}

/// The box around every vertex, in the body's own local space rather than the
/// world's. Maintained by the solver as it steps, so this reads a cached value
/// instead of walking the vertices.
pub fn getLocalBounds(system: system_mod.PhysicsSystem, body: body_mod.BodyId) err.Error!math.AABox {
    var out: math.AABox = undefined;
    try err.check(c.zjoltSoftBodyGetLocalBounds(system.handle, body, &out));
    return out;
}

//=============================================================================
// Skinning to an animated skeleton
//
// Each frame, hand Jolt updated joint matrices; it skins every `Skinned`
// vertex, and the solver may pull it away by at most `Skinned.max_distance`.
//=============================================================================

/// Skins every vertex carrying a `Skinned` constraint to `joint_matrices`
/// (indexed by `InvBind.joint_index`). Matrices must be RELATIVE TO THE BODY'S
/// CENTRE-OF-MASS TRANSFORM, not world space — a world-space matrix is not
/// detectably wrong, just silently offset. `hard_skin_all` snaps every vertex
/// to its skinned position, a reset for spawn/teleport.
pub fn skinVertices(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    joint_matrices: []const math.Mat44,
    hard_skin_all: bool,
) err.Error!void {
    try err.check(c.zjoltSoftBodySkinVertices(
        system.handle,
        body,
        joint_matrices.ptr,
        try err.length(joint_matrices.len),
        hard_skin_all,
    ));
}

/// Where `skinVertices` last put each vertex, before the solver moved the
/// simulated one away from it, and what takes those positions to world space.
/// One entry per vertex, or none for a body with no skinned constraints; a
/// vertex without one has no meaningful entry. `buffer` needs room for them
/// all: `error.BufferTooSmall` otherwise.
pub fn getSkinnedVertices(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    buffer: []SkinnedVertex,
) err.Error!struct { transform: math.RMat44, vertices: []SkinnedVertex } {
    var count: u32 = 0;
    var transform: math.RMat44 = undefined;
    try err.check(c.zjoltSoftBodyGetSkinnedVertices(
        system.handle,
        body,
        buffer.ptr,
        err.capacity(buffer.len),
        &count,
        &transform,
    ));
    return .{ .transform = transform, .vertices = try err.filled(buffer, count) };
}

/// Whether the solver enforces this body's skin constraints at all.
///
/// Off does not stop `skinVertices`: it still hard-skins any vertex whose
/// `max_distance` is 0 and leaves the rest to simulate freely — the
/// difference between "cloth that follows the character" and "cloth
/// pinned at its kinematic vertices and otherwise loose".
pub fn getEnableSkinConstraints(system: system_mod.PhysicsSystem, body: body_mod.BodyId) err.Error!bool {
    var out: bool = false;
    try err.check(c.zjoltSoftBodyGetEnableSkinConstraints(system.handle, body, &out));
    return out;
}

/// Sets whether a skinned soft body is held near its skinned positions.
pub fn setEnableSkinConstraints(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    enable: bool,
) err.Error!void {
    try err.check(c.zjoltSoftBodySetEnableSkinConstraints(system.handle, body, enable));
}

/// Scales every skin constraint's `max_distance` at once, so a whole garment
/// can be tightened or loosened without touching the shared settings every
/// instance is stamped from. 1 is the default; 0 hard-skins every vertex.
pub fn getSkinnedMaxDistanceMultiplier(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
) err.Error!f32 {
    var out: f32 = 0;
    try err.check(c.zjoltSoftBodyGetSkinnedMaxDistanceMultiplier(system.handle, body, &out));
    return out;
}

/// Scales how far every skinned vertex may stray from its skinned position.
pub fn setSkinnedMaxDistanceMultiplier(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    multiplier: f32,
) err.Error!void {
    try err.check(c.zjoltSoftBodySetSkinnedMaxDistanceMultiplier(system.handle, body, multiplier));
}

//=============================================================================
// Rod state
//
// The read-back that makes rods worth having over edges: where a host
// collects a rod's orientation to place geometry riding on it.
//=============================================================================

/// How many rods a soft body has, which `getRodStates` needs room for.
pub fn countRodStates(system: system_mod.PhysicsSystem, body: body_mod.BodyId) err.Error!u32 {
    var count: u32 = 0;
    try err.check(c.zjoltSoftBodyGetRodStates(system.handle, body, null, 0, &count));
    return count;
}

/// Reads every rod into `buffer` under a single lock (size with
/// `countRodStates`; no rods reports zero). `RodState.vertex` identifies
/// WHICH rod each entry is — unordered, since `optimize` and
/// `calculateRodProperties` may reorder or swap it. `rotation` and
/// `angular_velocity` are CENTRE-OF-MASS relative, and `angular_velocity`
/// is meaningful only BETWEEN steps, not inside a contact callback.
pub fn getRodStates(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    buffer: []RodState,
) err.Error![]RodState {
    var count: u32 = 0;
    try err.check(c.zjoltSoftBodyGetRodStates(
        system.handle,
        body,
        buffer.ptr,
        err.capacity(buffer.len),
        &count,
    ));
    return err.filled(buffer, count);
}

//=============================================================================
// Hit read-back and manual update
//=============================================================================

/// Which face of `body` a sub-shape id names — turns a hit's `SubShapeId`
/// into an index into the shared settings' face list, in the order
/// `addFaces` built it (faces are never reordered, unlike constraints).
///
/// `error.InvalidArgument`, not Jolt's assert, for an id with bits left
/// over once the face index is extracted — an id from a different body's shape.
pub fn getFaceIndex(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    sub_shape_id: c.SubShapeId,
) err.Error!u32 {
    var out: u32 = 0;
    try err.check(c.zjoltSoftBodyGetFaceIndex(system.handle, body, sub_shape_id, &out));
    return out;
}

/// Runs one soft-body update immediately, on the calling thread, without going
/// through `PhysicsSystem.step` — for a body kept out of the simulation on
/// purpose; already IN the system, this updates it twice.
///
/// THREADING: takes locks on this body and everything it collides with. Never
/// call from inside a contact callback, a step listener, or while `step` runs.
pub fn customUpdate(
    system: system_mod.PhysicsSystem,
    body: body_mod.BodyId,
    delta_time: f32,
) err.Error!void {
    try err.check(c.zjoltSoftBodyCustomUpdate(system.handle, body, delta_time));
}

//=============================================================================
// Vertex-vs-shape collision
//
// What Shape::CollideSoftBodyVertices runs on: for each vertex, keep
// whichever call reports the deepest penetration. `CollideSoftBodyVertexIterator`
// is a strided view over caller-owned arrays; every field is required
// non-NULL wherever real Jolt shape code reads it (`collideSoftBodyVertices`,
// `CollideVsTriangles`), the same as the C ABI documents.
//=============================================================================

/// Resets one vertex's collision bookkeeping before a new collision pass —
/// SoftBodyVertex::ResetCollision. Pure constant writes; no Jolt call needed.
pub fn resetVertexCollision(
    largest_penetration: *f32,
    colliding_shape_index: *i32,
    has_contact: *bool,
) void {
    largest_penetration.* = -std.math.floatMax(f32);
    colliding_shape_index.* = -1;
    has_contact.* = false;
}

/// Lowest index among a constraint's own vertices —
/// SoftBodySharedSettings::Edge/Volume/RodStretchShear's own
/// GetMinVertexIndex, used while sorting constraints by locality. `vertices`
/// must be non-empty.
pub fn minVertexIndex(vertices: []const u32) u32 {
    var lowest = vertices[0];
    for (vertices[1..]) |v| lowest = @min(lowest, v);
    return lowest;
}

/// Scales `weights` so they sum to 1 — SoftBodySharedSettings::Skinned::
/// NormalizeWeights. Left alone if they already sum to 0 or less, same as
/// Jolt: an unweighted vertex stays unweighted rather than dividing by zero.
pub fn normalizeSkinWeights(weights: []SkinWeight) void {
    var total: f32 = 0;
    for (weights) |w| total += w.weight;
    if (total > 0) for (weights) |*w| {
        w.weight /= total;
    };
}

/// Runs `shape`'s own CollideSoftBodyVertices against `vertices`,
/// standalone — Shape::CollideSoftBodyVertices, dispatched directly rather
/// than through a soft body's collision pass. A soft body's own shape
/// (`Body.shape`, when it names a soft body) is a valid `shape` here too —
/// how two soft bodies collide with each other.
pub fn collideSoftBodyVertices(
    shape: shape_mod.Shape,
    center_of_mass_transform: math.Mat44,
    scale: math.Vec3,
    vertices: *const CollideSoftBodyVertexIterator,
    count: u32,
    colliding_shape_index: i32,
) err.Error!void {
    try err.check(c.zjoltShapeCollideSoftBodyVertices(
        shape.handle,
        &center_of_mass_transform,
        scale,
        vertices,
        count,
        colliding_shape_index,
    ));
}

/// Collides soft-body vertices against caller-supplied triangles —
/// CollideSoftBodyVerticesVsTriangles, the closest-point search
/// TriangleShape/MeshShape/HeightFieldShape build their own
/// CollideSoftBodyVertices from. `center_of_mass_transform`/`scale` are
/// fixed for its lifetime; `deinit` releases it.
pub const CollideVsTriangles = struct {
    handle: *c.CollideSoftBodyVerticesVsTriangles,

    pub fn init(
        center_of_mass_transform: math.Mat44,
        scale: math.Vec3,
    ) err.Error!CollideVsTriangles {
        var handle: *c.CollideSoftBodyVerticesVsTriangles = undefined;
        try err.check(c.zjoltCollideSoftBodyVerticesVsTrianglesCreate(
            &center_of_mass_transform,
            scale,
            &handle,
        ));
        return .{ .handle = handle };
    }

    pub fn deinit(self: CollideVsTriangles) void {
        c.zjoltCollideSoftBodyVerticesVsTrianglesDestroy(self.handle);
    }

    /// Begins vertex `index`'s closest-triangle search, discarding whatever
    /// `processTriangle` found for whichever vertex this last began.
    pub fn startVertex(
        self: CollideVsTriangles,
        vertex: *const CollideSoftBodyVertexIterator,
        index: u32,
    ) void {
        c.zjoltCollideSoftBodyVerticesVsTrianglesStartVertex(self.handle, vertex, index);
    }

    /// Considers one candidate triangle, LOCAL space and unscaled — kept
    /// only if closer than every triangle already seen since `startVertex`.
    pub fn processTriangle(
        self: CollideVsTriangles,
        v0: math.Vec3,
        v1: math.Vec3,
        v2: math.Vec3,
    ) void {
        c.zjoltCollideSoftBodyVerticesVsTrianglesProcessTriangle(self.handle, v0, v1, v2);
    }

    /// Commits the closest triangle found since `startVertex` into vertex
    /// `index` — a no-op unless it beats what was already recorded there.
    pub fn finishVertex(
        self: CollideVsTriangles,
        vertex: *const CollideSoftBodyVertexIterator,
        index: u32,
        colliding_shape_index: i32,
    ) void {
        c.zjoltCollideSoftBodyVerticesVsTrianglesFinishVertex(
            self.handle,
            vertex,
            index,
            colliding_shape_index,
        );
    }
};

/// One vertex's state after `markCcdContact` marked it as touching `body`.
pub const CcdContact = struct {
    collision_plane: math.Plane,
    colliding_shape_index: i32,
    has_contact: bool,
};

/// Marks one vertex as touching `body` via continuous collision detection —
/// SoftBodyVertex::MarkCCDContact. The returned `colliding_shape_index` is
/// stamped from `body`'s own id, NOT an index into a per-step
/// colliding-shape list the way a discrete contact's is.
pub fn markCcdContact(body: body_mod.BodyId, contact_plane: math.Plane) CcdContact {
    var out: CcdContact = undefined;
    c.zjoltSoftBodyVertexMarkCcdContact(
        body,
        &contact_plane,
        &out.collision_plane,
        &out.colliding_shape_index,
        &out.has_contact,
    );
    return out;
}

//=============================================================================
// Contact listener
//
// Fires as soft bodies collide with rigid ones — SEPARATE from the rigid listener in `system.zig` (silent if unset).
// Both callbacks run WITH ALL BODIES LOCKED — never call back into the system; copy what's needed and act after the step.
//=============================================================================

pub const ValidateResult = c.SoftBodyValidateResult;
pub const ContactSettings = c.SoftBodyContactSettings;
pub const VertexContact = c.SoftBodyVertexContact;
pub const ContactListener = c.SoftBodyContactListener;

/// Which vertices of a soft body touched something during one step.
///
/// A view over the solver's own arrays, not a copy: it is valid ONLY for the
/// duration of the `onSoftBodyContactAdded` call that was handed it. Keeping
/// one and reading it later reads freed solver state — nothing here hands
/// out a pointer into it.
pub const Manifold = struct {
    handle: *const c.SoftBodyManifold,

    pub fn countVertexContacts(self: Manifold) err.Error!u32 {
        var count: u32 = 0;
        try err.check(c.zjoltSoftBodyManifoldGetVertexContacts(self.handle, null, 0, &count));
        return count;
    }

    /// The vertices that touched something, and what each touched (only
    /// colliding ones — size with `countVertexContacts`, not vertex count).
    ///
    /// `normal` points from the soft body INTO what it touched (the push
    /// direction, not the pushed direction — a cloth on a floor reports
    /// down). `local_contact_point` is relative to the body's centre of mass.
    pub fn vertexContacts(
        self: Manifold,
        buffer: []VertexContact,
    ) err.Error![]VertexContact {
        var count: u32 = 0;
        try err.check(c.zjoltSoftBodyManifoldGetVertexContacts(
            self.handle,
            buffer.ptr,
            err.capacity(buffer.len),
            &count,
        ));
        return err.filled(buffer, count);
    }

    pub fn countSensorContacts(self: Manifold) err.Error!u32 {
        var count: u32 = 0;
        try err.check(c.zjoltSoftBodyManifoldGetSensorContacts(self.handle, null, 0, &count));
        return count;
    }

    /// The sensors this body is overlapping, reported once per body rather
    /// than once per vertex.
    ///
    /// Installing this listener is not merely how a host HEARS about these
    /// overlaps — it is what makes them happen: Jolt skips soft-body sensor
    /// checks entirely when no soft-body contact listener is installed.
    pub fn sensorContacts(
        self: Manifold,
        buffer: []body_mod.BodyId,
    ) err.Error![]body_mod.BodyId {
        var count: u32 = 0;
        try err.check(c.zjoltSoftBodyManifoldGetSensorContacts(
            self.handle,
            buffer.ptr,
            err.capacity(buffer.len),
            &count,
        ));
        return err.filled(buffer, count);
    }
};

/// Builds a soft-body contact listener from `context` and whichever of
/// `onSoftBodyContactValidate`/`onSoftBodyContactAdded` `T` declares (an
/// omitted one never fires). `context` must outlive the system. Validate fires
/// on bounding-box overlap, BEFORE any vertex test; Added fires once per body
/// per step, after every contact is handled — not once per contact.
pub fn contactListener(comptime T: type, context: *T) ContactListener {
    descriptor.requireAnyDecl(T, &.{
        "onSoftBodyContactValidate", "onSoftBodyContactAdded",
    });

    const Thunks = struct {
        fn selfOf(user: ?*anyopaque) *T {
            return foreign.context(T, user);
        }
        fn validate(
            user: ?*anyopaque,
            soft_body: body_mod.BodyId,
            other_body: body_mod.BodyId,
            settings: *ContactSettings,
        ) callconv(.c) ValidateResult {
            return T.onSoftBodyContactValidate(selfOf(user), soft_body, other_body, settings);
        }
        fn added(
            user: ?*anyopaque,
            soft_body: body_mod.BodyId,
            manifold: *const c.SoftBodyManifold,
        ) callconv(.c) void {
            T.onSoftBodyContactAdded(selfOf(user), soft_body, .{ .handle = manifold });
        }
    };

    return .{
        .on_contact_validate = if (@hasDecl(T, "onSoftBodyContactValidate")) Thunks.validate else null,
        .on_contact_added = if (@hasDecl(T, "onSoftBodyContactAdded")) Thunks.added else null,
        .user = context,
    };
}

/// `null` clears the listener. The struct is copied, so it need not outlive
/// the call — but its `user` pointer must outlive the system.
pub fn setContactListener(
    system: system_mod.PhysicsSystem,
    listener: ?*const ContactListener,
) err.Error!void {
    try err.check(c.zjoltSoftBodySetContactListener(system.handle, listener));
}
