//! ZJolt C declarations for soft bodies, their shared settings and their
//! per-instance state.
//!
//! Mirrors `ffi/zjolt_softbody.h` exactly: a declaration belongs to the module
//! named after the header that declares it, so there is nothing to decide and
//! nothing to drift. `src/c.zig` lists every one of these and is what the ABI
//! cross-check and the misuse sweep walk.

const core = @import("core.zig");
const group = @import("group.zig");
const shape = @import("shape.zig");

pub const Stream = core.Stream;

// Re-exported so a caller of this module sees one namespace rather than
// having to know which header a shared primitive came from.
pub const AABox = core.AABox;
pub const Activation = core.Activation;
pub const BodyId = core.BodyId;
pub const Mat44 = core.Mat44;
pub const RMat44 = core.RMat44;
pub const ObjectLayer = core.ObjectLayer;
pub const PhysicsMaterial = core.PhysicsMaterial;
pub const PhysicsSystem = core.PhysicsSystem;
pub const Plane = shape.Plane;
pub const Quat = core.Quat;
pub const RVec3 = core.RVec3;
pub const Result = core.Result;
pub const Shape = core.Shape;
pub const SubShapeId = core.SubShapeId;
pub const Vec3 = core.Vec3;
pub const max_physics_jobs = core.max_physics_jobs;
pub const CollisionGroup = group.CollisionGroup;

pub const SoftBodySharedSettings = opaque {};

/// A particle of a soft body, in the settings' own space. An `inv_mass` of 0
/// holds it in place.
pub const SoftBodyVertex = extern struct {
    position: Vec3,
    velocity: Vec3,
    inv_mass: f32,
};

/// A triangle of a soft body's surface, by three different vertices.
pub const SoftBodyFace = extern struct {
    vertex: [3]u32,
    material_index: u32,
};

/// A spring that holds two vertices at the distance they start at.
pub const SoftBodyEdge = extern struct {
    vertex: [2]u32,
    compliance: f32,
};

/// Keeps the volume of the tetrahedron four vertices make.
pub const SoftBodyVolumeConstraint = extern struct {
    vertex: [4]u32,
    compliance: f32,
};

/// A joint's inverse bind matrix, column-major, for a soft body skinned to a
/// skeleton.
pub const SoftBodyInvBind = extern struct {
    joint_index: u32,
    /// Jolt's own Mat44 layout: four columns of four floats each.
    matrix: [16]f32,
};

/// How much one joint moves a skinned vertex. The index is into the inverse
/// bind matrices, not the skeleton.
pub const SoftBodySkinWeight = extern struct {
    inv_bind_index: u32,
    weight: f32,
};

/// Ties a vertex to at most four joints, and limits how far it may stray from
/// where they put it. A weight of 0 ends the list.
pub const SoftBodySkinned = extern struct {
    vertex: u32,
    weights: [4]SoftBodySkinWeight,
    max_distance: f32,
    back_stop_distance: f32,
    back_stop_radius: f32,
};

/// The constraint made between two neighbouring faces: none, the distance
/// between their far vertices, or the angle between them.
pub const SoftBodyBendType = enum(c_int) {
    none = 0,
    distance = 1,
    dihedral = 2,
};

/// How the longest distance a vertex may be from its nearest fixed one is
/// measured: not at all, in a straight line, or along the surface.
pub const SoftBodyLraType = enum(c_int) {
    none = 0,
    euclidean_distance = 1,
    geodesic_distance = 2,
};

/// How soft the constraints that `createConstraints` makes at a vertex are.
/// Compliance is the inverse of stiffness: 0 is rigid.
pub const SoftBodyVertexAttributes = extern struct {
    compliance: f32,
    shear_compliance: f32,
    bend_compliance: f32,
    lra_type: SoftBodyLraType,
    lra_max_distance_multiplier: f32,
};

pub const SoftBodyDesc = extern struct {
    shared_settings: ?*const SoftBodySharedSettings,
    collision_group: CollisionGroup,
    position: RVec3,
    rotation: Quat,
    user_data: u64,
    object_layer: ObjectLayer,
    num_iterations: u32,
    linear_damping: f32,
    max_linear_velocity: f32,
    restitution: f32,
    friction: f32,
    pressure: f32,
    gravity_factor: f32,
    vertex_radius: f32,
    update_position: bool,
    make_rotation_identity: bool,
    allow_sleeping: bool,
    faces_double_sided: bool,
};

/// Where one vertex is now and how fast it moves, relative to the body's centre
/// of mass.
pub const SoftBodyVertexState = extern struct {
    position: Vec3,
    velocity: Vec3,
};

pub extern fn zjoltSoftBodyVertexAttributesInit(out: *SoftBodyVertexAttributes) void;

pub extern fn zjoltSoftBodySharedSettingsCreate(out: **SoftBodySharedSettings) Result;

pub extern fn zjoltSoftBodySharedSettingsAddRef(settings: *const SoftBodySharedSettings) void;

pub extern fn zjoltSoftBodySharedSettingsRelease(settings: *const SoftBodySharedSettings) void;

pub extern fn zjoltSoftBodySharedSettingsGetRefCount(settings: *const SoftBodySharedSettings) u32;

pub extern fn zjoltSoftBodySharedSettingsAddVertices(settings: *SoftBodySharedSettings, vertices: ?[*]const SoftBodyVertex, count: u32) Result;

pub extern fn zjoltSoftBodySharedSettingsAddFaces(settings: *SoftBodySharedSettings, faces: ?[*]const SoftBodyFace, count: u32) Result;

pub extern fn zjoltSoftBodySharedSettingsAddEdges(settings: *SoftBodySharedSettings, edges: ?[*]const SoftBodyEdge, count: u32) Result;

pub extern fn zjoltSoftBodySharedSettingsAddVolumeConstraints(settings: *SoftBodySharedSettings, constraints: ?[*]const SoftBodyVolumeConstraint, count: u32) Result;

pub extern fn zjoltSoftBodySharedSettingsAddInvBindMatrices(settings: *SoftBodySharedSettings, inv_binds: ?[*]const SoftBodyInvBind, count: u32) Result;

pub extern fn zjoltSoftBodySharedSettingsAddSkinnedConstraints(settings: *SoftBodySharedSettings, constraints: ?[*]const SoftBodySkinned, count: u32) Result;

pub extern fn zjoltSoftBodySharedSettingsCreateConstraints(settings: *SoftBodySharedSettings, vertex_attributes: ?[*]const SoftBodyVertexAttributes, vertex_attributes_count: u32, bend_type: SoftBodyBendType, angle_tolerance_radians: f32) Result;

pub extern fn zjoltSoftBodySharedSettingsCalculateEdgeLengths(settings: *SoftBodySharedSettings) void;

pub extern fn zjoltSoftBodySharedSettingsCalculateSkinnedConstraintNormals(settings: *SoftBodySharedSettings) Result;

pub extern fn zjoltSoftBodySharedSettingsOptimize(settings: *SoftBodySharedSettings) void;

/// How long each of `zjoltSoftBodySharedSettingsOptimizeWithRemap`'s seven
/// remaps is.
pub const SoftBodyRemapCounts = extern struct {
    edges: u32 = 0,
    lra: u32 = 0,
    rod_stretch_shear: u32 = 0,
    rod_bend_twist: u32 = 0,
    dihedral_bend: u32 = 0,
    volume: u32 = 0,
    skinned: u32 = 0,
};

/// Where to write each remap; null skips that one.
pub const SoftBodyRemapBuffers = extern struct {
    edges: ?[*]u32 = null,
    lra: ?[*]u32 = null,
    rod_stretch_shear: ?[*]u32 = null,
    rod_bend_twist: ?[*]u32 = null,
    dihedral_bend: ?[*]u32 = null,
    volume: ?[*]u32 = null,
    skinned: ?[*]u32 = null,
};

pub extern fn zjoltSoftBodySharedSettingsGetRemapCounts(settings: *const SoftBodySharedSettings, out: *SoftBodyRemapCounts) Result;

pub extern fn zjoltSoftBodySharedSettingsOptimizeWithRemap(settings: *SoftBodySharedSettings, out_remap: *const SoftBodyRemapBuffers, capacity: *const SoftBodyRemapCounts) Result;

pub extern fn zjoltSoftBodySharedSettingsSaveBinaryState(settings: *const SoftBodySharedSettings, stream: *const Stream) Result;

pub extern fn zjoltSoftBodySharedSettingsRestoreBinaryState(stream: *const Stream, out: **SoftBodySharedSettings) Result;

pub extern fn zjoltSoftBodySharedSettingsSaveWithMaterials(settings: *const SoftBodySharedSettings, stream: *const Stream) Result;

pub extern fn zjoltSoftBodySharedSettingsRestoreWithMaterials(stream: *const Stream, out: **SoftBodySharedSettings) Result;

pub extern fn zjoltSoftBodyDescInit(desc: *SoftBodyDesc) void;

pub extern fn zjoltSoftBodyCreate(system: *PhysicsSystem, desc: *const SoftBodyDesc, out: *BodyId) Result;

pub extern fn zjoltSoftBodyCreateAndAdd(system: *PhysicsSystem, desc: *const SoftBodyDesc, activation: Activation, out: *BodyId) Result;

pub extern fn zjoltSoftBodyCreateWithId(system: *PhysicsSystem, desc: *const SoftBodyDesc, id: BodyId, out: *BodyId) Result;

pub extern fn zjoltSoftBodyCreateAndAddWithId(system: *PhysicsSystem, desc: *const SoftBodyDesc, id: BodyId, activation: Activation, out: *BodyId) Result;

pub extern fn zjoltSoftBodyGetSharedSettings(system: *const PhysicsSystem, body: BodyId) ?*const SoftBodySharedSettings;

pub extern fn zjoltSoftBodyGetVertexStates(system: *const PhysicsSystem, body: BodyId, out_states: ?[*]SoftBodyVertexState, capacity: u32, out_count: *u32) Result;

pub extern fn zjoltSoftBodyGetNumIterations(system: *const PhysicsSystem, body: BodyId, out: *u32) Result;

pub extern fn zjoltSoftBodySetNumIterations(system: *PhysicsSystem, body: BodyId, num_iterations: u32) Result;

pub extern fn zjoltSoftBodyGetPressure(system: *const PhysicsSystem, body: BodyId, out: *f32) Result;

pub extern fn zjoltSoftBodySetPressure(system: *PhysicsSystem, body: BodyId, pressure: f32) Result;

pub extern fn zjoltSoftBodyGetUpdatePosition(system: *const PhysicsSystem, body: BodyId, out: *bool) Result;

pub extern fn zjoltSoftBodySetUpdatePosition(system: *PhysicsSystem, body: BodyId, update_position: bool) Result;

pub extern fn zjoltSoftBodyGetFacesDoubleSided(system: *const PhysicsSystem, body: BodyId, out: *bool) Result;

pub extern fn zjoltSoftBodySetFacesDoubleSided(system: *PhysicsSystem, body: BodyId, double_sided: bool) Result;

pub extern fn zjoltSoftBodyGetVertexRadius(system: *const PhysicsSystem, body: BodyId, out: *f32) Result;

pub extern fn zjoltSoftBodySetVertexRadius(system: *PhysicsSystem, body: BodyId, vertex_radius: f32) Result;

pub extern fn zjoltSoftBodyGetVertexVelocity(system: *const PhysicsSystem, body: BodyId, index: u32, out: *Vec3) Result;

pub extern fn zjoltSoftBodySetVertexVelocity(system: *PhysicsSystem, body: BodyId, index: u32, velocity: *const Vec3) Result;

pub extern fn zjoltSoftBodyGetVertexInvMass(system: *const PhysicsSystem, body: BodyId, index: u32, out: *f32) Result;

pub extern fn zjoltSoftBodySetVertexInvMass(system: *PhysicsSystem, body: BodyId, index: u32, inv_mass: f32) Result;

pub extern fn zjoltSoftBodyCalculateMassAndInertia(system: *PhysicsSystem, body: BodyId) Result;

pub extern fn zjoltSoftBodyGetVolume(system: *const PhysicsSystem, body: BodyId, out: *f32) Result;

pub extern fn zjoltSoftBodyGetLocalBounds(system: *const PhysicsSystem, body: BodyId, out: *AABox) Result;

pub extern fn zjoltSoftBodySkinVertices(system: *PhysicsSystem, body: BodyId, joint_matrices: ?[*]const Mat44, joint_count: u32, hard_skin_all: bool) Result;

/// Where the skeleton put a vertex, before the solver moved it.
pub const SoftBodySkinnedVertex = extern struct {
    position: Vec3,
    previous_position: Vec3,
    normal: Vec3,
};

pub extern fn zjoltSoftBodyGetSkinnedVertices(system: *const PhysicsSystem, body: BodyId, out_vertices: ?[*]SoftBodySkinnedVertex, capacity: u32, out_count: *u32, out_transform: ?*RMat44) Result;

pub extern fn zjoltSoftBodyGetEnableSkinConstraints(system: *const PhysicsSystem, body: BodyId, out: *bool) Result;

pub extern fn zjoltSoftBodySetEnableSkinConstraints(system: *PhysicsSystem, body: BodyId, enable: bool) Result;

pub extern fn zjoltSoftBodyGetSkinnedMaxDistanceMultiplier(system: *const PhysicsSystem, body: BodyId, out: *f32) Result;

pub extern fn zjoltSoftBodySetSkinnedMaxDistanceMultiplier(system: *PhysicsSystem, body: BodyId, multiplier: f32) Result;

/// A rod between two vertices: it keeps its length, and has an orientation.
pub const SoftBodyRodStretchShear = extern struct {
    vertex: [2]u32,
    compliance: f32,
};

/// Limits how far two rods bend and twist against each other.
pub const SoftBodyRodBendTwist = extern struct {
    rod: [2]u32,
    compliance: f32,
};

/// Where one rod is now, relative to the body's centre of mass.
pub const SoftBodyRodState = extern struct {
    vertex: [2]u32,
    rotation: Quat,
    angular_velocity: Vec3,
};

/// Whether a soft body collides with another body at all.
pub const SoftBodyValidateResult = enum(c_int) {
    accept_contact = 0,
    reject_contact = 1,
};

/// How a soft body collides with another body: a scale for the mass of each,
/// and whether they only sense each other. It is for every contact between the
/// two.
pub const SoftBodyContactSettings = extern struct {
    inv_mass_scale1: f32,
    inv_mass_scale2: f32,
    inv_inertia_scale2: f32,
    is_sensor: bool,
};

pub const SoftBodyManifold = opaque {};

/// A vertex that touches a body, and where, relative to the soft body's centre
/// of mass.
pub const SoftBodyVertexContact = extern struct {
    vertex: u32,
    body: BodyId,
    local_contact_point: Vec3,
    normal: Vec3,
};

/// Callbacks for a soft body's contacts: one before they are solved, one after.
/// They run during a step, on its threads.
pub const SoftBodyContactListener = extern struct {
    on_contact_validate: ?*const fn (
        user: ?*anyopaque,
        soft_body: BodyId,
        other_body: BodyId,
        io_settings: *SoftBodyContactSettings,
    ) callconv(.c) SoftBodyValidateResult = null,
    on_contact_added: ?*const fn (
        user: ?*anyopaque,
        soft_body: BodyId,
        manifold: *const SoftBodyManifold,
    ) callconv(.c) void = null,
    user: ?*anyopaque = null,
};

pub extern fn zjoltSoftBodySharedSettingsClone(settings: *const SoftBodySharedSettings, out: **SoftBodySharedSettings) Result;

pub extern fn zjoltSoftBodySharedSettingsSetMaterials(settings: *SoftBodySharedSettings, materials: ?[*]const *const PhysicsMaterial, count: u32) Result;

pub extern fn zjoltSoftBodySharedSettingsGetMaterials(settings: *const SoftBodySharedSettings, out_materials: ?[*]*const PhysicsMaterial, capacity: u32, out_count: *u32) Result;

pub extern fn zjoltSoftBodySharedSettingsAddRodStretchShearConstraints(settings: *SoftBodySharedSettings, rods: ?[*]const SoftBodyRodStretchShear, count: u32) Result;

pub extern fn zjoltSoftBodySharedSettingsAddRodBendTwistConstraints(settings: *SoftBodySharedSettings, constraints: ?[*]const SoftBodyRodBendTwist, count: u32) Result;

pub extern fn zjoltSoftBodySharedSettingsCalculateVolumeConstraintVolumes(settings: *SoftBodySharedSettings) void;

pub extern fn zjoltSoftBodySharedSettingsCalculateRodProperties(settings: *SoftBodySharedSettings) Result;

pub extern fn zjoltSoftBodyGetRodStates(system: *const PhysicsSystem, body: BodyId, out_states: ?[*]SoftBodyRodState, capacity: u32, out_count: *u32) Result;

pub extern fn zjoltSoftBodyGetFaceIndex(system: *const PhysicsSystem, body: BodyId, sub_shape_id: SubShapeId, out: *u32) Result;

pub extern fn zjoltSoftBodyCustomUpdate(system: *PhysicsSystem, body: BodyId, delta_time: f32) Result;

pub extern fn zjoltSoftBodyManifoldGetVertexContacts(manifold: *const SoftBodyManifold, out_contacts: ?[*]SoftBodyVertexContact, capacity: u32, out_count: *u32) Result;

pub extern fn zjoltSoftBodyManifoldGetSensorContacts(manifold: *const SoftBodyManifold, out_bodies: ?[*]BodyId, capacity: u32, out_count: *u32) Result;

pub extern fn zjoltSoftBodySetContactListener(system: *PhysicsSystem, listener: ?*const SoftBodyContactListener) Result;

/// A strided view of a soft body's vertices for a shape that collides with
/// them: it reads positions and masses, and writes the deepest plane found for
/// each.
pub const CollideSoftBodyVertexIterator = extern struct {
    position: ?[*]const u8 = null,
    position_stride: u32 = 0,
    inv_mass: ?[*]const u8 = null,
    inv_mass_stride: u32 = 0,
    collision_plane: ?[*]u8 = null,
    collision_plane_stride: u32 = 0,
    largest_penetration: ?[*]u8 = null,
    largest_penetration_stride: u32 = 0,
    colliding_shape_index: ?[*]u8 = null,
    colliding_shape_index_stride: u32 = 0,

    /// Records `penetration` as vertex `index`'s collision depth if it
    /// exceeds what `largest_penetration` already holds — JPH's own
    /// `CollideSoftBodyVertexIterator::UpdatePenetration`, done directly on
    /// caller memory with no ABI crossing. True means the caller must also
    /// write `collision_plane`/`colliding_shape_index` for `index`.
    pub fn updatePenetration(
        it: CollideSoftBodyVertexIterator,
        index: u32,
        penetration: f32,
    ) bool {
        const base = it.largest_penetration orelse return false;
        const slot: *align(1) f32 = @ptrCast(base + index * it.largest_penetration_stride);
        if (slot.* >= penetration) return false;
        slot.* = penetration;
        return true;
    }
};

pub extern fn zjoltShapeCollideSoftBodyVertices(shape_: *const Shape, center_of_mass_transform: *const Mat44, scale: Vec3, vertices: *const CollideSoftBodyVertexIterator, count: u32, colliding_shape_index: i32) Result;

pub const CollideSoftBodyVerticesVsTriangles = opaque {};

pub extern fn zjoltCollideSoftBodyVerticesVsTrianglesCreate(center_of_mass_transform: *const Mat44, scale: Vec3, out: **CollideSoftBodyVerticesVsTriangles) Result;
pub extern fn zjoltCollideSoftBodyVerticesVsTrianglesDestroy(collider: ?*CollideSoftBodyVerticesVsTriangles) void;
pub extern fn zjoltCollideSoftBodyVerticesVsTrianglesStartVertex(collider: *CollideSoftBodyVerticesVsTriangles, vertex: *const CollideSoftBodyVertexIterator, index: u32) void;
pub extern fn zjoltCollideSoftBodyVerticesVsTrianglesProcessTriangle(collider: *CollideSoftBodyVerticesVsTriangles, v0: Vec3, v1: Vec3, v2: Vec3) void;
pub extern fn zjoltCollideSoftBodyVerticesVsTrianglesFinishVertex(collider: *CollideSoftBodyVerticesVsTriangles, vertex: *const CollideSoftBodyVertexIterator, index: u32, colliding_shape_index: i32) void;

pub extern fn zjoltSoftBodyVertexMarkCcdContact(body: BodyId, contact_plane: *const Plane, out_collision_plane: *Plane, out_colliding_shape_index: *i32, out_has_contact: *bool) void;
