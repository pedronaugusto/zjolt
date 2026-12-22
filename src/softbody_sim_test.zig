//! Soft bodies in a running world, and the collision helpers a custom shape calls.

const std = @import("std");
const zjolt = @import("zjolt.zig");
const softbody_file = @import("softbody.zig");
const c = @import("c/softbody.zig");
const err = @import("error.zig");
const math = @import("math.zig");
const body_mod = @import("body.zig");
const shape_mod = @import("shape.zig");
const system_mod = @import("system.zig");
const Vertex = softbody_file.Vertex;
const Face = softbody_file.Face;
const Edge = softbody_file.Edge;
const VolumeConstraint = softbody_file.VolumeConstraint;
const RodStretchShear = softbody_file.RodStretchShear;
const RodState = softbody_file.RodState;
const SkinWeight = softbody_file.SkinWeight;
const Skinned = softbody_file.Skinned;
const VertexAttributes = softbody_file.VertexAttributes;
const VertexState = softbody_file.VertexState;
const CollideSoftBodyVertexIterator = softbody_file.CollideSoftBodyVertexIterator;
const defaultVertexAttributes = softbody_file.defaultVertexAttributes;
const SharedSettings = softbody_file.SharedSettings;
const create = softbody_file.create;
const createAndAdd = softbody_file.createAndAdd;
const countVertexStates = softbody_file.countVertexStates;
const getVertexStates = softbody_file.getVertexStates;
const getNumIterations = softbody_file.getNumIterations;
const setNumIterations = softbody_file.setNumIterations;
const getPressure = softbody_file.getPressure;
const setPressure = softbody_file.setPressure;
const setVertexRadius = softbody_file.setVertexRadius;
const getVertexVelocity = softbody_file.getVertexVelocity;
const setVertexVelocity = softbody_file.setVertexVelocity;
const getVertexInvMass = softbody_file.getVertexInvMass;
const setVertexInvMass = softbody_file.setVertexInvMass;
const calculateMassAndInertia = softbody_file.calculateMassAndInertia;
const getVolume = softbody_file.getVolume;
const getLocalBounds = softbody_file.getLocalBounds;
const skinVertices = softbody_file.skinVertices;
const getEnableSkinConstraints = softbody_file.getEnableSkinConstraints;
const setEnableSkinConstraints = softbody_file.setEnableSkinConstraints;
const getSkinnedMaxDistanceMultiplier = softbody_file.getSkinnedMaxDistanceMultiplier;
const setSkinnedMaxDistanceMultiplier = softbody_file.setSkinnedMaxDistanceMultiplier;
const countRodStates = softbody_file.countRodStates;
const getRodStates = softbody_file.getRodStates;
const getFaceIndex = softbody_file.getFaceIndex;
const customUpdate = softbody_file.customUpdate;
const resetVertexCollision = softbody_file.resetVertexCollision;
const minVertexIndex = softbody_file.minVertexIndex;
const normalizeSkinWeights = softbody_file.normalizeSkinWeights;
const collideSoftBodyVertices = softbody_file.collideSoftBodyVertices;
const CollideVsTriangles = softbody_file.CollideVsTriangles;
const markCcdContact = softbody_file.markCcdContact;
const ValidateResult = softbody_file.ValidateResult;
const ContactSettings = softbody_file.ContactSettings;
const VertexContact = softbody_file.VertexContact;
const Manifold = softbody_file.Manifold;
const contactListener = softbody_file.contactListener;
const setContactListener = softbody_file.setContactListener;

//=============================================================================
// Tests
//=============================================================================

/// Two object layers, so a soft body can be dropped on a static floor. The
/// smallest map that still rejects static-vs-static.
const TestLayers = struct {
    pub const static: system_mod.ObjectLayer = 0;
    pub const moving: system_mod.ObjectLayer = 1;

    pub const bp_static: system_mod.BroadPhaseLayer = 0;
    pub const bp_moving: system_mod.BroadPhaseLayer = 1;

    pub fn broadPhaseLayerCount() u32 {
        return 2;
    }

    pub fn broadPhaseLayerFor(layer: system_mod.ObjectLayer) system_mod.BroadPhaseLayer {
        return if (layer == static) bp_static else bp_moving;
    }

    pub fn objectCanCollideWithBroadPhase(
        object: system_mod.ObjectLayer,
        broad: system_mod.BroadPhaseLayer,
    ) bool {
        return if (object == static) broad == bp_moving else true;
    }

    pub fn objectsCanCollide(a: system_mod.ObjectLayer, b: system_mod.ObjectLayer) bool {
        return if (a == static) b == moving else true;
    }
};

/// A unit cube's eight corners, every one of them free to move.
const cube_vertices = [8]Vertex{
    .{ .position = math.vec3(-0.5, -0.5, -0.5), .velocity = math.vec3_zero, .inv_mass = 1 },
    .{ .position = math.vec3(0.5, -0.5, -0.5), .velocity = math.vec3_zero, .inv_mass = 1 },
    .{ .position = math.vec3(0.5, -0.5, 0.5), .velocity = math.vec3_zero, .inv_mass = 1 },
    .{ .position = math.vec3(-0.5, -0.5, 0.5), .velocity = math.vec3_zero, .inv_mass = 1 },
    .{ .position = math.vec3(-0.5, 0.5, -0.5), .velocity = math.vec3_zero, .inv_mass = 1 },
    .{ .position = math.vec3(0.5, 0.5, -0.5), .velocity = math.vec3_zero, .inv_mass = 1 },
    .{ .position = math.vec3(0.5, 0.5, 0.5), .velocity = math.vec3_zero, .inv_mass = 1 },
    .{ .position = math.vec3(-0.5, 0.5, 0.5), .velocity = math.vec3_zero, .inv_mass = 1 },
};

/// The cube's twelve triangles, every one of them wound counter-clockwise seen
/// from OUTSIDE. That winding is what makes the enclosed volume come back
/// positive rather than negative, and it is the only thing standing between a
/// pressurised body and one that squeezes itself flat.
const cube_faces = [12]Face{
    .{ .vertex = .{ 0, 1, 2 }, .material_index = 0 },
    .{ .vertex = .{ 0, 2, 3 }, .material_index = 0 },
    .{ .vertex = .{ 4, 6, 5 }, .material_index = 0 },
    .{ .vertex = .{ 4, 7, 6 }, .material_index = 0 },
    .{ .vertex = .{ 3, 2, 6 }, .material_index = 0 },
    .{ .vertex = .{ 3, 6, 7 }, .material_index = 0 },
    .{ .vertex = .{ 0, 4, 5 }, .material_index = 0 },
    .{ .vertex = .{ 0, 5, 1 }, .material_index = 0 },
    .{ .vertex = .{ 0, 3, 7 }, .material_index = 0 },
    .{ .vertex = .{ 0, 7, 4 }, .material_index = 0 },
    .{ .vertex = .{ 1, 5, 6 }, .material_index = 0 },
    .{ .vertex = .{ 1, 6, 2 }, .material_index = 0 },
};

fn buildCube() err.Error!SharedSettings {
    const settings = try SharedSettings.create();
    errdefer settings.release();
    try settings.addVertices(&cube_vertices);
    try settings.addFaces(&cube_faces);
    const attributes = [_]VertexAttributes{defaultVertexAttributes()};
    try settings.createConstraints(&attributes, .dihedral, std.math.degreesToRadians(8.0));
    settings.optimize();
    return settings;
}

test "a pressurised soft body settles on the floor with its volume intact" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const jobs = try system_mod.JobSystem.initSingleThreaded(c.max_physics_jobs);
    defer jobs.deinit();

    const system = try system_mod.PhysicsSystem.init(.{
        .layers = system_mod.layersFromType(TestLayers),
        .max_bodies = 64,
    });
    defer system.deinit();
    system.setGravity(math.gravity_earth);

    const floor_shape = try shape_mod.Shape.initBox(math.vec3(20, 0.5, 20), .{});
    defer floor_shape.release();
    _ = try system.bodies().createAndAdd(.{
        .shape = floor_shape,
        .object_layer = TestLayers.static,
        .motion_type = .static,
        .position = math.rvec3(0, -0.5, 0),
    }, .dont_activate);

    const settings = try buildCube();
    defer settings.release();

    const cube = try createAndAdd(system, .{
        .shared_settings = settings,
        .object_layer = TestLayers.moving,
        .position = math.rvec3(0, 4, 0),
        .pressure = 20,
        .vertex_radius = 0.01,
        // Sleeping mid-fall would make "it fell" a race with the sleep timer.
        .allow_sleeping = false,
    }, .activate);

    // The cube is a cube before anything has stepped: a unit cube encloses a
    // unit volume, and the sign is what says the faces were wound the right
    // way round.
    const volume_before = try getVolume(system, cube);
    try std.testing.expectApproxEqAbs(@as(f32, 1), volume_before, 0.05);
    try std.testing.expectEqual(@as(u32, cube_vertices.len), try countVertexStates(system, cube));

    var before: [cube_vertices.len]VertexState = undefined;
    _ = try getVertexStates(system, cube, &before);
    const com_before = system.bodies().getCenterOfMassPosition(cube);

    var elapsed: f32 = 0;
    const dt: f32 = 1.0 / 60.0;
    while (elapsed < 2.0) : (elapsed += dt) {
        _ = try system.step(dt, 1, jobs);
    }

    var after: [cube_vertices.len]VertexState = undefined;
    _ = try getVertexStates(system, cube, &after);
    const com_after = system.bodies().getCenterOfMassPosition(cube);

    // Every vertex is lower than it was: vertex states are relative to the
    // centre of mass, so a vertex's world height is that centre plus its own,
    // and it is the pair that says the body fell rather than merely deformed.
    for (before, after) |b, a| {
        const world_before = @as(f64, com_before.y) + b.position.y;
        const world_after = @as(f64, com_after.y) + a.position.y;
        try std.testing.expect(world_after < world_before - 1.0);
        try std.testing.expect(std.math.isFinite(a.position.x));
        try std.testing.expect(std.math.isFinite(a.velocity.y));
    }

    // And it stopped on the floor rather than falling through it: two seconds
    // of free fall from y = 4 would be far below it.
    try std.testing.expect(com_after.y > -0.5);
    try std.testing.expect(com_after.y < 3.0);

    // Pressure held the cube open. The exact volume depends on how far the
    // solver let the floor squash it, so this is a band, not a number: it did
    // not collapse and it did not explode.
    const volume_after = try getVolume(system, cube);
    try std.testing.expect(volume_after > 0.25);
    try std.testing.expect(volume_after < 8.0);

    // The bounds are local, so they stay around the origin no matter how far
    // the body has fallen.
    const bounds = try getLocalBounds(system, cube);
    try std.testing.expect(bounds.max.y > bounds.min.y);
    try std.testing.expect(bounds.min.y > -4.0);

    // The live properties read back what the body was born with, and take a
    // change while it is running.
    try std.testing.expectApproxEqAbs(@as(f32, 20), try getPressure(system, cube), 1.0e-3);
    try setPressure(system, cube, 0);
    try std.testing.expectEqual(@as(f32, 0), try getPressure(system, cube));

    try std.testing.expectEqual(@as(u32, 5), try getNumIterations(system, cube));
    try setNumIterations(system, cube, 3);
    try std.testing.expectEqual(@as(u32, 3), try getNumIterations(system, cube));

    try std.testing.expect(try getEnableSkinConstraints(system, cube));
    try setEnableSkinConstraints(system, cube, false);
    try std.testing.expect(!try getEnableSkinConstraints(system, cube));

    // Pinning a vertex is the one runtime write that changes what the solver
    // does, and it is only half of the change: the body keeps the mass it was
    // born with until the recalculation runs.
    try std.testing.expectEqual(@as(f32, 1), try getVertexInvMass(system, cube, 0));
    try setVertexInvMass(system, cube, 0, 0);
    try std.testing.expectEqual(@as(f32, 0), try getVertexInvMass(system, cube, 0));
    try calculateMassAndInertia(system, cube);

    try setVertexVelocity(system, cube, 1, math.vec3(0, 2, 0));
    const velocity = try getVertexVelocity(system, cube, 1);
    try std.testing.expectApproxEqAbs(@as(f32, 2), velocity.y, 1.0e-4);

    // Still steps, with a pinned vertex and a hand-written velocity in it.
    _ = try system.step(dt, 1, jobs);
    try std.testing.expect(std.math.isFinite(try getVolume(system, cube)));
}

test "a vertex index nothing has is refused, not asserted" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const E = err.Error;

    // Three vertices, so 0..2 exist and 3 does not. Jolt would index its
    // vertex array with a 3 unguarded — on every skinning call and on every
    // step — so this is the one place it can still be refused.
    const settings = try SharedSettings.create();
    defer settings.release();
    try settings.addVertices(cube_vertices[0..3]);

    const past_the_end = Skinned{
        .vertex = 3,
        .weights = @splat(SkinWeight{ .inv_bind_index = 0, .weight = 0 }),
        .max_distance = 1,
        .back_stop_distance = 1,
        .back_stop_radius = 0,
    };
    try std.testing.expectError(E.InvalidArgument, settings.addSkinnedConstraints(&.{past_the_end}));

    // Refused without adding any of the batch: an in-range constraint that
    // travelled with a bad one is not half-applied.
    var in_range = past_the_end;
    in_range.vertex = 2;
    try std.testing.expectError(
        E.InvalidArgument,
        settings.addSkinnedConstraints(&.{ in_range, past_the_end }),
    );
    try settings.addSkinnedConstraints(&.{in_range});

    // The same index rule holds for the three sibling Add* calls, which reach
    // Jolt's vertex array by exactly the same route.
    try std.testing.expectError(E.InvalidArgument, settings.addFaces(&.{
        .{ .vertex = .{ 0, 1, 3 }, .material_index = 0 },
    }));
    try std.testing.expectError(E.InvalidArgument, settings.addEdges(&.{
        .{ .vertex = .{ 0, 3 }, .compliance = 0 },
    }));
    try std.testing.expectError(E.InvalidArgument, settings.addVolumeConstraints(&.{
        .{ .vertex = .{ 0, 1, 2, 3 }, .compliance = 1.0e-5 },
    }));

    // A negative vertex radius is refused at creation. Jolt's own assert is on
    // the value SetVertexRadius is about to overwrite, so upstream would take
    // this one and blame the next caller.
    const cube = try buildCube();
    defer cube.release();

    const system = try system_mod.PhysicsSystem.init(.{
        .layers = system_mod.layersFromType(TestLayers),
        .max_bodies = 8,
    });
    defer system.deinit();

    try std.testing.expectError(E.InvalidArgument, create(system, .{
        .shared_settings = cube,
        .object_layer = TestLayers.moving,
        .vertex_radius = -0.01,
    }));
    try std.testing.expectError(E.InvalidArgument, create(system, .{
        .shared_settings = cube,
        .object_layer = TestLayers.moving,
        .num_iterations = 0,
    }));

    const body = try createAndAdd(system, .{
        .shared_settings = cube,
        .object_layer = TestLayers.moving,
        .position = math.rvec3(0, 1, 0),
    }, .activate);

    // And on the live body, at both ends of the per-vertex surface.
    try std.testing.expectEqual(@as(u32, cube_vertices.len), try countVertexStates(system, body));
    try std.testing.expectError(E.InvalidArgument, getVertexInvMass(system, body, cube_vertices.len));
    try std.testing.expectError(
        E.InvalidArgument,
        setVertexVelocity(system, body, cube_vertices.len, math.vec3(0, 1, 0)),
    );
    try std.testing.expectError(E.InvalidArgument, setVertexRadius(system, body, -1));

    // Skinning a body whose settings carry no skinned constraints at all is
    // the other half of the same class of mistake: Jolt sizes the skinning
    // state only when there is one, then asserts that it fits.
    try std.testing.expectError(E.InvalidArgument, skinVertices(system, body, &.{}, false));

    // A rigid body is not a soft body, and is told so rather than
    // reinterpreted.
    const box = try shape_mod.Shape.initBox(math.vec3(0.5, 0.5, 0.5), .{});
    defer box.release();
    const rigid = try system.bodies().createAndAdd(.{
        .shape = box,
        .object_layer = TestLayers.moving,
        .motion_type = .dynamic,
        .position = math.rvec3(4, 1, 0),
    }, .activate);
    try std.testing.expectError(E.InvalidArgument, getVolume(system, rigid));
    try std.testing.expectError(E.InvalidArgument, setPressure(system, rigid, 1));

    // A body id nothing owns is a different answer again.
    try std.testing.expectError(E.BodyNotFound, getPressure(system, body_mod.invalid_body_id));
}

test "a skinned cloth follows the joint matrices it is handed each frame" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const jobs = try system_mod.JobSystem.initSingleThreaded(c.max_physics_jobs);
    defer jobs.deinit();

    const system = try system_mod.PhysicsSystem.init(.{
        .layers = system_mod.layersFromType(TestLayers),
        .max_bodies = 8,
    });
    defer system.deinit();
    system.setGravity(math.gravity_earth);

    // A flat two-triangle patch, every corner skinned to one joint. A
    // max_distance of 0 makes each of them kinematic: the solver puts the
    // vertex exactly on its skinned position and nothing else gets a say,
    // which is what lets this assert on a position rather than on a band.
    const patch = [4]Vertex{
        .{ .position = math.vec3(-0.5, 0, -0.5), .velocity = math.vec3_zero, .inv_mass = 1 },
        .{ .position = math.vec3(0.5, 0, -0.5), .velocity = math.vec3_zero, .inv_mass = 1 },
        .{ .position = math.vec3(0.5, 0, 0.5), .velocity = math.vec3_zero, .inv_mass = 1 },
        .{ .position = math.vec3(-0.5, 0, 0.5), .velocity = math.vec3_zero, .inv_mass = 1 },
    };
    const patch_faces = [2]Face{
        .{ .vertex = .{ 0, 1, 2 }, .material_index = 0 },
        .{ .vertex = .{ 0, 2, 3 }, .material_index = 0 },
    };

    const settings = try SharedSettings.create();
    defer settings.release();
    try settings.addVertices(&patch);
    try settings.addFaces(&patch_faces);
    try settings.addInvBindMatrices(&.{.{ .joint_index = 0, .matrix = math.mat44_identity.m }});

    var skinned: [patch.len]Skinned = undefined;
    for (&skinned, 0..) |*sk, i| {
        sk.* = .{
            .vertex = @intCast(i),
            .weights = @splat(SkinWeight{ .inv_bind_index = 0, .weight = 0 }),
            .max_distance = 0,
            .back_stop_distance = 0,
            .back_stop_radius = 0,
        };
        sk.weights[0] = .{ .inv_bind_index = 0, .weight = 1 };
    }
    try settings.addSkinnedConstraints(&skinned);

    const attributes = [_]VertexAttributes{defaultVertexAttributes()};
    try settings.createConstraints(&attributes, .distance, std.math.degreesToRadians(8.0));
    try settings.calculateSkinnedConstraintNormals();
    settings.optimize();

    const cloth = try createAndAdd(system, .{
        .shared_settings = settings,
        .object_layer = TestLayers.moving,
        .position = math.rvec3(0, 5, 0),
        // The body's own origin stays put, so a vertex state — which is
        // relative to the centre of mass — reads as the offset the joint
        // asked for rather than as the offset minus wherever the body drifted.
        .update_position = false,
        .allow_sleeping = false,
    }, .activate);

    // One joint, translated a metre along +Z, expressed relative to the body's
    // centre-of-mass transform. Column-major: the translation is the fourth
    // column, so index 14 is its z.
    var joint = math.mat44_identity;
    joint.m[14] = 1;

    var elapsed: f32 = 0;
    const dt: f32 = 1.0 / 60.0;
    var first = true;
    while (elapsed < 0.5) : (elapsed += dt) {
        // The first call is the reset: without it the skinning state has no
        // previous position to interpolate from and the first step lurches.
        try skinVertices(system, cloth, &.{joint}, first);
        first = false;
        _ = try system.step(dt, 1, jobs);
    }

    var states: [patch.len]VertexState = undefined;
    _ = try getVertexStates(system, cloth, &states);
    for (patch, states) |bind, state| {
        try std.testing.expectApproxEqAbs(bind.position.x, state.position.x, 0.02);
        try std.testing.expectApproxEqAbs(bind.position.y, state.position.y, 0.02);
        try std.testing.expectApproxEqAbs(bind.position.z + 1.0, state.position.z, 0.02);
    }

    // What the skinning asked for, apart from what the solver made of it.
    var skinned_vertices: [patch.len]softbody_file.SkinnedVertex = undefined;
    const pose = try softbody_file.getSkinnedVertices(system, cloth, &skinned_vertices);
    try std.testing.expectEqual(patch.len, pose.vertices.len);
    for (patch, pose.vertices) |bind, vertex| {
        try std.testing.expectApproxEqAbs(bind.position.z + 1.0, vertex.position.z, 1.0e-4);
        try std.testing.expectApproxEqAbs(vertex.position.z, vertex.previous_position.z, 1.0e-4);
        const length = vertex.normal.x * vertex.normal.x + vertex.normal.y * vertex.normal.y + vertex.normal.z * vertex.normal.z;
        try std.testing.expectApproxEqAbs(@as(f32, 1), length, 1.0e-4);
    }
    try std.testing.expectError(error.BufferTooSmall, softbody_file.getSkinnedVertices(system, cloth, skinned_vertices[0..1]));

    // Gravity was on the whole time and did not win: that is the skin
    // constraints doing the work, not an absence of forces.
    try std.testing.expect(try getEnableSkinConstraints(system, cloth));
    try setSkinnedMaxDistanceMultiplier(system, cloth, 0.5);
    try std.testing.expectApproxEqAbs(
        @as(f32, 0.5),
        try getSkinnedMaxDistanceMultiplier(system, cloth),
        1.0e-4,
    );

    // A joint index past the matrices handed over is the one thing the count
    // argument exists to catch, and Jolt only catches it by asserting.
    try std.testing.expectError(err.Error.InvalidArgument, skinVertices(system, cloth, &.{}, false));
}

/// Collects what a soft-body contact listener is told, so a test can assert on
/// it after the step rather than from inside a callback that runs on a job
/// thread with every body locked.
///
/// Nothing here allocates, calls back into the system, or can fail — which is
/// the shape every real listener wants, for the same reasons.
const RecordingListener = struct {
    validate_calls: u32 = 0,
    added_calls: u32 = 0,
    saw_floor: bool = false,
    saw_sensor: bool = false,
    touching_vertices: u32 = 0,
    contact_body: body_mod.BodyId = body_mod.invalid_body_id,
    contact_normal: math.Vec3 = math.vec3_zero,
    contact_point: math.Vec3 = math.vec3_zero,
    soft_body_seen: body_mod.BodyId = body_mod.invalid_body_id,

    floor: body_mod.BodyId,
    sensor: body_mod.BodyId,
    reject_everything: bool = false,

    pub fn onSoftBodyContactValidate(
        self: *RecordingListener,
        soft_body: body_mod.BodyId,
        other_body: body_mod.BodyId,
        settings: *ContactSettings,
    ) ValidateResult {
        self.validate_calls += 1;
        self.soft_body_seen = soft_body;
        if (other_body == self.floor) self.saw_floor = true;
        // Left exactly as Jolt filled it, which is what a listener that only
        // wants to accept or reject is meant to be able to do.
        _ = settings;
        return if (self.reject_everything) .reject_contact else .accept_contact;
    }

    pub fn onSoftBodyContactAdded(
        self: *RecordingListener,
        soft_body: body_mod.BodyId,
        manifold: Manifold,
    ) void {
        self.added_calls += 1;
        self.soft_body_seen = soft_body;

        var contacts: [64]VertexContact = undefined;
        const touching = manifold.vertexContacts(&contacts) catch return;
        if (touching.len > self.touching_vertices) {
            self.touching_vertices = @intCast(touching.len);
        }
        for (touching) |contact| {
            if (contact.body == self.floor) {
                self.contact_body = contact.body;
                self.contact_normal = contact.normal;
                self.contact_point = contact.local_contact_point;
            }
        }

        var sensors: [8]body_mod.BodyId = undefined;
        const overlapping = manifold.sensorContacts(&sensors) catch return;
        for (overlapping) |id| {
            if (id == self.sensor) self.saw_sensor = true;
        }
    }
};

test "a soft-body contact listener reports which vertices touched what" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const jobs = try system_mod.JobSystem.initSingleThreaded(c.max_physics_jobs);
    defer jobs.deinit();

    const system = try system_mod.PhysicsSystem.init(.{
        .layers = system_mod.layersFromType(TestLayers),
        .max_bodies = 64,
    });
    defer system.deinit();
    system.setGravity(math.gravity_earth);

    const floor_shape = try shape_mod.Shape.initBox(math.vec3(20, 0.5, 20), .{});
    defer floor_shape.release();
    const floor = try system.bodies().createAndAdd(.{
        .shape = floor_shape,
        .object_layer = TestLayers.static,
        .motion_type = .static,
        .position = math.rvec3(0, -0.5, 0),
    }, .dont_activate);

    // A sensor slab the cube falls through on its way down. Jolt gathers
    // sensors for a soft body ONLY when a soft-body contact listener is
    // installed, so this half of the test is not merely observed through the
    // listener — it does not happen without one.
    const sensor_shape = try shape_mod.Shape.initBox(math.vec3(3, 0.1, 3), .{});
    defer sensor_shape.release();
    const sensor = try system.bodies().createAndAdd(.{
        .shape = sensor_shape,
        .object_layer = TestLayers.static,
        .motion_type = .static,
        .position = math.rvec3(0, 2, 0),
        .is_sensor = true,
    }, .dont_activate);

    var recorder = RecordingListener{ .floor = floor, .sensor = sensor };
    const listener = contactListener(RecordingListener, &recorder);
    try setContactListener(system, &listener);

    const settings = try buildCube();
    defer settings.release();

    const cube = try createAndAdd(system, .{
        .shared_settings = settings,
        .object_layer = TestLayers.moving,
        .position = math.rvec3(0, 4, 0),
        .pressure = 20,
        .vertex_radius = 0.01,
        .allow_sleeping = false,
    }, .activate);

    var elapsed: f32 = 0;
    const dt: f32 = 1.0 / 60.0;
    while (elapsed < 2.0) : (elapsed += dt) {
        _ = try system.step(dt, 1, jobs);
    }

    // The validate half fires on a bounding-box overlap, before any vertex is
    // tested, and it names the pair.
    try std.testing.expect(recorder.validate_calls > 0);
    try std.testing.expect(recorder.saw_floor);
    try std.testing.expectEqual(cube, recorder.soft_body_seen);

    // The added half fires once per body per step, and its manifold is the
    // only way to learn which vertices touched and what they touched.
    try std.testing.expect(recorder.added_calls > 0);
    try std.testing.expect(recorder.touching_vertices > 0);
    try std.testing.expect(recorder.touching_vertices <= cube_vertices.len);
    try std.testing.expectEqual(floor, recorder.contact_body);

    // Resting on the floor, so the normal points up out of it, and the
    // contact point is somewhere on the cube rather than a stale zero.
    // Pointing DOWN, into the floor: a contact normal here is the direction
    // the soft body pushes on what it touched, not the direction it is pushed.
    try std.testing.expect(recorder.contact_normal.y < -0.5);
    try std.testing.expect(std.math.isFinite(recorder.contact_point.x));
    try std.testing.expect(std.math.isFinite(recorder.contact_point.y));

    try std.testing.expect(recorder.saw_sensor);

    // And the decision the validate callback returns is a decision: rejecting
    // every contact takes the floor away, and the cube falls through it.
    const resting_y = system.bodies().getCenterOfMassPosition(cube).y;
    try std.testing.expect(resting_y > -1.0);

    recorder.reject_everything = true;
    elapsed = 0;
    while (elapsed < 1.0) : (elapsed += dt) {
        _ = try system.step(dt, 1, jobs);
    }
    try std.testing.expect(system.bodies().getCenterOfMassPosition(cube).y < resting_y - 2.0);

    // Clearing the listener is what a host does before dropping the context
    // it points at; the system must not go on calling into it.
    try setContactListener(system, null);
    const calls_before = recorder.validate_calls;
    _ = try system.step(dt, 1, jobs);
    try std.testing.expectEqual(calls_before, recorder.validate_calls);
}

/// A tetrahedron whose four faces wind outwards, six times its volume being 2
/// — deliberately not 1, which is the placeholder rest volume Jolt leaves a
/// volume constraint at.
const tet_vertices = [4]Vertex{
    .{ .position = math.vec3(0, 0, 0), .velocity = math.vec3_zero, .inv_mass = 1 },
    .{ .position = math.vec3(2, 0, 0), .velocity = math.vec3_zero, .inv_mass = 1 },
    .{ .position = math.vec3(0, 1, 0), .velocity = math.vec3_zero, .inv_mass = 1 },
    .{ .position = math.vec3(0, 0, 1), .velocity = math.vec3_zero, .inv_mass = 1 },
};

const tet_faces = [4]Face{
    .{ .vertex = .{ 0, 2, 1 }, .material_index = 0 },
    .{ .vertex = .{ 0, 3, 2 }, .material_index = 0 },
    .{ .vertex = .{ 0, 1, 3 }, .material_index = 0 },
    .{ .vertex = .{ 1, 2, 3 }, .material_index = 0 },
};

fn buildTetrahedron(measure_rest_volume: bool) err.Error!SharedSettings {
    const settings = try SharedSettings.create();
    errdefer settings.release();
    try settings.addVertices(&tet_vertices);
    try settings.addFaces(&tet_faces);
    try settings.addVolumeConstraints(&.{
        .{ .vertex = .{ 0, 1, 2, 3 }, .compliance = 1.0e-5 },
    });
    if (measure_rest_volume) settings.calculateVolumeConstraintVolumes();
    settings.optimize();
    return settings;
}

test "a volume constraint holds the volume it was measured at, not Jolt's placeholder" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const jobs = try system_mod.JobSystem.initSingleThreaded(c.max_physics_jobs);
    defer jobs.deinit();

    const system = try system_mod.PhysicsSystem.init(.{
        .layers = system_mod.layersFromType(TestLayers),
        .max_bodies = 8,
    });
    defer system.deinit();
    // No gravity: the only thing that can move a vertex here is the volume
    // constraint, which is what makes the two numbers below attributable.
    system.setGravity(math.vec3_zero);

    const measured = try buildTetrahedron(true);
    defer measured.release();
    const unmeasured = try buildTetrahedron(false);
    defer unmeasured.release();

    const with = try createAndAdd(system, .{
        .shared_settings = measured,
        .object_layer = TestLayers.moving,
        .position = math.rvec3(0, 0, 0),
        .allow_sleeping = false,
    }, .activate);
    const without = try createAndAdd(system, .{
        .shared_settings = unmeasured,
        .object_layer = TestLayers.moving,
        .position = math.rvec3(20, 0, 0),
        .allow_sleeping = false,
    }, .activate);

    // Both start as the same tetrahedron: eight sixths of a unit volume.
    const rest_volume: f32 = 2.0 / 6.0;
    try std.testing.expectApproxEqAbs(rest_volume, try getVolume(system, with), 1.0e-3);
    try std.testing.expectApproxEqAbs(rest_volume, try getVolume(system, without), 1.0e-3);

    var elapsed: f32 = 0;
    const dt: f32 = 1.0 / 60.0;
    while (elapsed < 1.0) : (elapsed += dt) {
        _ = try system.step(dt, 1, jobs);
    }

    // Measured, the constraint is already satisfied and nothing moves.
    try std.testing.expectApproxEqAbs(rest_volume, try getVolume(system, with), 0.05);

    // Unmeasured, it is not: Jolt's placeholder is a SIX-times-volume of 1, so
    // the solver spends every step crushing the tetrahedron until its volume
    // is a sixth of a unit — half what it was authored at, from a call that
    // was never made. That number is the placeholder itself, not a wobble.
    try std.testing.expectApproxEqAbs(
        @as(f32, 1.0 / 6.0),
        try getVolume(system, without),
        0.02,
    );
}

test "a rod's rotation tracks the direction between its two vertices" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const jobs = try system_mod.JobSystem.initSingleThreaded(c.max_physics_jobs);
    defer jobs.deinit();

    const system = try system_mod.PhysicsSystem.init(.{
        .layers = system_mod.layersFromType(TestLayers),
        .max_bodies = 8,
    });
    defer system.deinit();
    system.setGravity(math.gravity_earth);

    // A rope laid out along +X with its first vertex pinned, so gravity has
    // to swing it: a rope that started vertical would never turn, and the
    // whole point here is that the rotations FOLLOW the vertices.
    const rope = [4]Vertex{
        .{ .position = math.vec3(0, 0, 0), .velocity = math.vec3_zero, .inv_mass = 0 },
        .{ .position = math.vec3(1, 0, 0), .velocity = math.vec3_zero, .inv_mass = 1 },
        .{ .position = math.vec3(2, 0, 0), .velocity = math.vec3_zero, .inv_mass = 1 },
        .{ .position = math.vec3(3, 0, 0), .velocity = math.vec3_zero, .inv_mass = 1 },
    };

    const settings = try SharedSettings.create();
    defer settings.release();
    try settings.addVertices(&rope);
    try settings.addRodStretchShearConstraints(&.{
        .{ .vertex = .{ 0, 1 }, .compliance = 0 },
        .{ .vertex = .{ 1, 2 }, .compliance = 0 },
        .{ .vertex = .{ 2, 3 }, .compliance = 0 },
    });
    // Without these, each rod is free to spin about its own axis at constant
    // velocity, and they are also what tells calculateRodProperties which
    // rods are neighbours.
    try settings.addRodBendTwistConstraints(&.{
        .{ .rod = .{ 0, 1 }, .compliance = 0.01 },
        .{ .rod = .{ 1, 2 }, .compliance = 0.01 },
    });
    try settings.calculateRodProperties();
    settings.optimize();

    const strand = try createAndAdd(system, .{
        .shared_settings = settings,
        .object_layer = TestLayers.moving,
        .position = math.rvec3(0, 5, 0),
        .update_position = false,
        .allow_sleeping = false,
    }, .activate);

    try std.testing.expectEqual(@as(u32, 3), try countRodStates(system, strand));

    var elapsed: f32 = 0;
    const dt: f32 = 1.0 / 60.0;
    while (elapsed < 1.0) : (elapsed += dt) {
        _ = try system.step(dt, 1, jobs);
    }

    var states: [3]RodState = undefined;
    const rods = try getRodStates(system, strand, &states);
    try std.testing.expectEqual(@as(usize, 3), rods.len);

    var vertices: [rope.len]VertexState = undefined;
    _ = try getVertexStates(system, strand, &vertices);

    var swung = false;
    for (rods) |rod| {
        const a = vertices[rod.vertex[0]].position;
        const b = vertices[rod.vertex[1]].position;
        const delta = math.vec3(b.x - a.x, b.y - a.y, b.z - a.z);
        const length = @sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
        try std.testing.expect(length > 0.5);

        // The rod's rotation takes its local +Z onto the direction between
        // its two vertices — that is the whole contract of a Cosserat rod's
        // orientation, and it is what makes it usable for placing geometry.
        const tangent = try rod.rotation.rotateVector(math.vec3(0, 0, 1));
        try std.testing.expectApproxEqAbs(delta.x / length, tangent.x, 0.05);
        try std.testing.expectApproxEqAbs(delta.y / length, tangent.y, 0.05);
        try std.testing.expectApproxEqAbs(delta.z / length, tangent.z, 0.05);

        if (@abs(delta.y / length) > 0.3) swung = true;
    }

    // And the rope really did swing, so the rotations above tracked a change
    // rather than agreeing with a pose nothing disturbed.
    try std.testing.expect(swung);

    // The rope kept its length: rods are inextensible where a spring is not.
    const tip = vertices[3].position;
    const root = vertices[0].position;
    const span = @sqrt((tip.x - root.x) * (tip.x - root.x) +
        (tip.y - root.y) * (tip.y - root.y) +
        (tip.z - root.z) * (tip.z - root.z));
    try std.testing.expect(span > 1.5);
    try std.testing.expect(span < 3.2);

    // A body without rods answers zero rather than failing, which is what
    // lets a host ask unconditionally.
    const cube_settings = try buildCube();
    defer cube_settings.release();
    const cube = try createAndAdd(system, .{
        .shared_settings = cube_settings,
        .object_layer = TestLayers.moving,
        .position = math.rvec3(20, 5, 0),
    }, .activate);
    try std.testing.expectEqual(@as(u32, 0), try countRodStates(system, cube));

    // A rod of zero length has no direction to build a frame from, and is
    // refused rather than left to produce a NaN quaternion that every rod
    // downstream of it in the chain would inherit.
    const degenerate = try SharedSettings.create();
    defer degenerate.release();
    try degenerate.addVertices(&.{
        .{ .position = math.vec3(0, 0, 0), .velocity = math.vec3_zero, .inv_mass = 1 },
        .{ .position = math.vec3(0, 0, 0), .velocity = math.vec3_zero, .inv_mass = 1 },
    });
    try degenerate.addRodStretchShearConstraints(&.{.{ .vertex = .{ 0, 1 }, .compliance = 0 }});
    try std.testing.expectError(err.Error.InvalidArgument, degenerate.calculateRodProperties());

    // And the index checks on the two authoring calls, which stand between a
    // caller and an unguarded index into Jolt's own arrays.
    try std.testing.expectError(
        err.Error.InvalidArgument,
        degenerate.addRodStretchShearConstraints(&.{.{ .vertex = .{ 0, 2 }, .compliance = 0 }}),
    );
    try std.testing.expectError(
        err.Error.InvalidArgument,
        degenerate.addRodStretchShearConstraints(&.{.{ .vertex = .{ 1, 1 }, .compliance = 0 }}),
    );
    try std.testing.expectError(
        err.Error.InvalidArgument,
        degenerate.addRodBendTwistConstraints(&.{.{ .rod = .{ 0, 1 }, .compliance = 0 }}),
    );
    try std.testing.expectError(
        err.Error.InvalidArgument,
        degenerate.addRodBendTwistConstraints(&.{.{ .rod = .{ 0, 0 }, .compliance = 0 }}),
    );
}

test "a cloned topology is independent of the one it was copied from" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const material_lib = @import("material.zig");

    const original = try buildCube();
    defer original.release();
    try std.testing.expectEqual(@as(u32, 1), original.refCount());

    const copy = try original.clone();
    defer copy.release();

    // A fresh reference count, not a share of the original's.
    try std.testing.expectEqual(@as(u32, 1), copy.refCount());
    try std.testing.expectEqual(@as(u32, 1), original.refCount());

    // Both carry Jolt's single shared default material until told otherwise.
    try std.testing.expectEqual(@as(u32, 1), try original.countMaterials());
    try std.testing.expectEqual(@as(u32, 1), try copy.countMaterials());

    const canvas = try material_lib.PhysicsMaterial.init(.{ .debug_name = "canvas" });
    defer canvas.release();
    const rope = try material_lib.PhysicsMaterial.init(.{ .debug_name = "rope" });
    defer rope.release();

    try copy.setMaterials(std.testing.allocator, &.{ canvas, rope });

    // Changing the copy left the original where it was, which is the whole
    // reason to clone rather than to keep adding to one settings object.
    try std.testing.expectEqual(@as(u32, 2), try copy.countMaterials());
    try std.testing.expectEqual(@as(u32, 1), try original.countMaterials());

    const listed = try copy.getMaterials(std.testing.allocator);
    defer std.testing.allocator.free(listed);
    try std.testing.expectEqual(@as(usize, 2), listed.len);
    try std.testing.expect(listed[0].eql(canvas));
    try std.testing.expect(listed[1].eql(rope));

    // And the copy is a whole topology, not a header: a body built from it
    // has the original's geometry.
    const system = try system_mod.PhysicsSystem.init(.{
        .layers = system_mod.layersFromType(TestLayers),
        .max_bodies = 8,
    });
    defer system.deinit();

    const body = try createAndAdd(system, .{
        .shared_settings = copy,
        .object_layer = TestLayers.moving,
        .position = math.rvec3(0, 1, 0),
    }, .dont_activate);
    try std.testing.expectEqual(@as(u32, cube_vertices.len), try countVertexStates(system, body));
    try std.testing.expectApproxEqAbs(@as(f32, 1), try getVolume(system, body), 0.05);

    // An empty material list is refused rather than accepted as a clear: it
    // would be an out-of-bounds read for every face already added.
    try std.testing.expectError(
        err.Error.InvalidArgument,
        copy.setMaterials(std.testing.allocator, &.{}),
    );
    try std.testing.expectEqual(@as(u32, 2), try copy.countMaterials());
}

test "a ray cast at a soft body names the face it hit and the material on it" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const material_lib = @import("material.zig");

    const system = try system_mod.PhysicsSystem.init(.{
        .layers = system_mod.layersFromType(TestLayers),
        .max_bodies = 8,
    });
    defer system.deinit();

    const hull = try material_lib.PhysicsMaterial.init(.{ .debug_name = "hull" });
    defer hull.release();
    const lid = try material_lib.PhysicsMaterial.init(.{ .debug_name = "lid" });
    defer lid.release();

    // The cube's faces 2 and 3 are its top, so those two get the second
    // material and everything else keeps the first.
    var faces = cube_faces;
    faces[2].material_index = 1;
    faces[3].material_index = 1;

    const settings = try SharedSettings.create();
    defer settings.release();
    try settings.addVertices(&cube_vertices);
    try settings.setMaterials(std.testing.allocator, &.{ hull, lid });
    try settings.addFaces(&faces);
    const attributes = [_]VertexAttributes{defaultVertexAttributes()};
    try settings.createConstraints(&attributes, .dihedral, std.math.degreesToRadians(8.0));
    settings.optimize();

    const cube = try createAndAdd(system, .{
        .shared_settings = settings,
        .object_layer = TestLayers.moving,
        .position = math.rvec3(0, 0, 0),
    }, .activate);

    // Straight down the middle from above, so the first thing in the way is
    // one of the two top faces.
    const hit = (try system.queries().castRayClosest(
        math.rvec3(0, 5, 0),
        math.vec3(0, -10, 0),
        null,
        null,
    )) orelse return error.TestUnexpectedResult;
    try std.testing.expectEqual(cube, hit.body);

    // The sub shape id a hit carries is opaque until this turns it into the
    // index of a face the host itself added.
    const face = try getFaceIndex(system, cube, hit.sub_shape_id);
    try std.testing.expect(face == 2 or face == 3);

    // And the material that comes back is the one assigned to that face,
    // which is the only reason a soft body has a material list at all.
    const material = hit.material orelse return error.TestUnexpectedResult;
    try std.testing.expect(material_lib.PhysicsMaterial.eql(.{ .handle = material }, lid));

    // A sub shape id that names nothing in this body is refused rather than
    // decoded into a plausible-looking face index. A rigid body's shape hands
    // out the empty id, which is all ones.
    const box = try shape_mod.Shape.initBox(math.vec3(0.5, 0.5, 0.5), .{});
    defer box.release();
    const rigid = try system.bodies().createAndAdd(.{
        .shape = box,
        .object_layer = TestLayers.moving,
        .motion_type = .dynamic,
        .position = math.rvec3(10, 0, 0),
    }, .dont_activate);
    try std.testing.expectError(
        err.Error.InvalidArgument,
        getFaceIndex(system, cube, zjolt.SubShapeId.empty),
    );
    try std.testing.expectError(
        err.Error.InvalidArgument,
        getFaceIndex(system, rigid, hit.sub_shape_id),
    );
}

test "customUpdate advances a soft body with no step at all" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const system = try system_mod.PhysicsSystem.init(.{
        .layers = system_mod.layersFromType(TestLayers),
        .max_bodies = 8,
    });
    defer system.deinit();
    system.setGravity(math.gravity_earth);

    const settings = try buildCube();
    defer settings.release();

    const cube = try createAndAdd(system, .{
        .shared_settings = settings,
        .object_layer = TestLayers.moving,
        .position = math.rvec3(0, 10, 0),
        .allow_sleeping = false,
    }, .activate);

    const before = system.bodies().getCenterOfMassPosition(cube);

    // No job system, no PhysicsSystem.step: this is the whole point. A host
    // that has just teleported a cloth onto a character settles it like this,
    // before anything sees the pose it teleported into.
    var i: u32 = 0;
    while (i < 30) : (i += 1) {
        try customUpdate(system, cube, 1.0 / 60.0);
    }

    const after = system.bodies().getCenterOfMassPosition(cube);
    try std.testing.expect(after.y < before.y - 0.5);

    // Half a second of free fall is about 1.2 m, and nothing was in the way.
    try std.testing.expect(after.y > before.y - 2.0);

    // A delta of zero would make every sub-step infinite, and a negative one
    // would run the solver backwards. Both are refused.
    try std.testing.expectError(err.Error.InvalidArgument, customUpdate(system, cube, 0));
    try std.testing.expectError(err.Error.InvalidArgument, customUpdate(system, cube, -0.1));

    // And a rigid body has no soft-body update to run.
    const box = try shape_mod.Shape.initBox(math.vec3(0.5, 0.5, 0.5), .{});
    defer box.release();
    const rigid = try system.bodies().createAndAdd(.{
        .shape = box,
        .object_layer = TestLayers.moving,
        .motion_type = .dynamic,
        .position = math.rvec3(10, 1, 0),
    }, .activate);
    try std.testing.expectError(err.Error.InvalidArgument, customUpdate(system, rigid, 1.0 / 60.0));
    try std.testing.expectError(
        err.Error.BodyNotFound,
        customUpdate(system, body_mod.invalid_body_id, 1.0 / 60.0),
    );
}

test "updatePenetration records only the deepest value seen so far" {
    var largest_penetration = [1]f32{-std.math.floatMax(f32)};
    const it: CollideSoftBodyVertexIterator = .{
        .largest_penetration = @ptrCast(&largest_penetration),
        .largest_penetration_stride = @sizeOf(f32),
    };
    try std.testing.expect(it.updatePenetration(0, 0.1));
    try std.testing.expectEqual(@as(f32, 0.1), largest_penetration[0]);

    // A shallower write loses: the deepest one already recorded stands.
    try std.testing.expect(!it.updatePenetration(0, 0.05));
    try std.testing.expectEqual(@as(f32, 0.1), largest_penetration[0]);

    try std.testing.expect(it.updatePenetration(0, 0.2));
    try std.testing.expectEqual(@as(f32, 0.2), largest_penetration[0]);
}

test "updatePenetration is false with no write when largest_penetration is unset" {
    const it: CollideSoftBodyVertexIterator = .{};
    try std.testing.expect(!it.updatePenetration(0, 1.0));
}

test "resetVertexCollision resets to Jolt's own sentinel values" {
    var largest_penetration: f32 = 5.0;
    var colliding_shape_index: i32 = 3;
    var has_contact = true;
    resetVertexCollision(&largest_penetration, &colliding_shape_index, &has_contact);
    try std.testing.expectEqual(-std.math.floatMax(f32), largest_penetration);
    try std.testing.expectEqual(@as(i32, -1), colliding_shape_index);
    try std.testing.expect(!has_contact);
}

test "minVertexIndex matches what Edge/Volume/RodStretchShear compute by hand" {
    const edge = Edge{ .vertex = .{ 7, 2 }, .compliance = 0 };
    try std.testing.expectEqual(@as(u32, 2), minVertexIndex(&edge.vertex));

    const volume = VolumeConstraint{ .vertex = .{ 5, 1, 9, 3 }, .compliance = 0 };
    try std.testing.expectEqual(@as(u32, 1), minVertexIndex(&volume.vertex));

    const rod = RodStretchShear{ .vertex = .{ 4, 4 }, .compliance = 0 };
    try std.testing.expectEqual(@as(u32, 4), minVertexIndex(&rod.vertex));
}

test "normalizeSkinWeights sums to 1, and leaves an unweighted vertex at 0" {
    var weights = [4]SkinWeight{
        .{ .inv_bind_index = 0, .weight = 1 },
        .{ .inv_bind_index = 1, .weight = 3 },
        .{ .inv_bind_index = 2, .weight = 0 },
        .{ .inv_bind_index = 3, .weight = 0 },
    };
    normalizeSkinWeights(&weights);
    try std.testing.expectApproxEqAbs(@as(f32, 0.25), weights[0].weight, 1e-6);
    try std.testing.expectApproxEqAbs(@as(f32, 0.75), weights[1].weight, 1e-6);
    try std.testing.expectEqual(@as(f32, 0), weights[2].weight);

    var unweighted = [4]SkinWeight{
        .{ .inv_bind_index = 0, .weight = 0 },
        .{ .inv_bind_index = 0, .weight = 0 },
        .{ .inv_bind_index = 0, .weight = 0 },
        .{ .inv_bind_index = 0, .weight = 0 },
    };
    normalizeSkinWeights(&unweighted);
    for (unweighted) |w| try std.testing.expectEqual(@as(f32, 0), w.weight);
}

test "collideSoftBodyVertices against a box matches BoxShape's own math" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const box = try shape_mod.Shape.initBox(math.vec3(1, 1, 1), .{});
    defer box.release();

    // Inside the box, closest to the top face: half_extent.y (1) minus the
    // vertex's own height (0.4) is the expected penetration.
    var positions = [1]math.Vec3{math.vec3(0, 0.4, 0)};
    var inv_masses = [1]f32{1};
    var planes = [1]math.Plane{.{ .normal = math.vec3_zero, .constant = 0 }};
    var largest_penetration = [1]f32{-std.math.floatMax(f32)};
    var colliding_shape_index = [1]i32{-1};
    const vertices: CollideSoftBodyVertexIterator = .{
        .position = @ptrCast(&positions),
        .position_stride = @sizeOf(math.Vec3),
        .inv_mass = @ptrCast(&inv_masses),
        .inv_mass_stride = @sizeOf(f32),
        .collision_plane = @ptrCast(&planes),
        .collision_plane_stride = @sizeOf(math.Plane),
        .largest_penetration = @ptrCast(&largest_penetration),
        .largest_penetration_stride = @sizeOf(f32),
        .colliding_shape_index = @ptrCast(&colliding_shape_index),
        .colliding_shape_index_stride = @sizeOf(i32),
    };

    try collideSoftBodyVertices(box, math.mat44_identity, math.vec3(1, 1, 1), &vertices, 1, 42);
    try std.testing.expectApproxEqAbs(@as(f32, 0.6), largest_penetration[0], 1e-5);
    try std.testing.expectEqual(@as(i32, 42), colliding_shape_index[0]);
    try std.testing.expectApproxEqAbs(@as(f32, 0), planes[0].normal.x, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 1), planes[0].normal.y, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 0), planes[0].normal.z, 1e-5);

    // A vertex with no mass is skipped outright, the same as Jolt's own
    // built-in shapes skip a pinned vertex: nothing is written for it.
    inv_masses[0] = 0;
    largest_penetration[0] = -std.math.floatMax(f32);
    colliding_shape_index[0] = -1;
    try collideSoftBodyVertices(box, math.mat44_identity, math.vec3(1, 1, 1), &vertices, 1, 42);
    try std.testing.expectEqual(-std.math.floatMax(f32), largest_penetration[0]);
    try std.testing.expectEqual(@as(i32, -1), colliding_shape_index[0]);
}

test "collideSoftBodyVertices dispatches into a soft body's own SoftBodyShape" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const system = try system_mod.PhysicsSystem.init(.{
        .layers = system_mod.layersFromType(TestLayers),
        .max_bodies = 8,
    });
    defer system.deinit();

    const settings = try buildCube();
    defer settings.release();
    const cube = try createAndAdd(system, .{
        .shared_settings = settings,
        .object_layer = TestLayers.moving,
        .position = math.rvec3(0, 5, 0),
    }, .activate);

    var lock = system.lockRead(cube);
    defer lock.release();
    const cube_shape = lock.body().?.shape().?;

    // A soft body's own CollideSoftBodyVertices is Jolt's own no-op — soft
    // bodies do not collide against each other's vertices in this Jolt
    // version — so a real dispatch through a valid vtable leaves every
    // field exactly as it was, rather than crashing or writing garbage.
    var positions = [1]math.Vec3{math.vec3(0, 0, 0)};
    var inv_masses = [1]f32{1};
    var planes = [1]math.Plane{.{ .normal = math.vec3(0, 1, 0), .constant = 7 }};
    var largest_penetration = [1]f32{-1.0};
    var colliding_shape_index = [1]i32{-1};
    const vertices: CollideSoftBodyVertexIterator = .{
        .position = @ptrCast(&positions),
        .position_stride = @sizeOf(math.Vec3),
        .inv_mass = @ptrCast(&inv_masses),
        .inv_mass_stride = @sizeOf(f32),
        .collision_plane = @ptrCast(&planes),
        .collision_plane_stride = @sizeOf(math.Plane),
        .largest_penetration = @ptrCast(&largest_penetration),
        .largest_penetration_stride = @sizeOf(f32),
        .colliding_shape_index = @ptrCast(&colliding_shape_index),
        .colliding_shape_index_stride = @sizeOf(i32),
    };
    try collideSoftBodyVertices(cube_shape, math.mat44_identity, math.vec3(1, 1, 1), &vertices, 1, 9);
    try std.testing.expectEqual(@as(f32, -1.0), largest_penetration[0]);
    try std.testing.expectEqual(@as(i32, -1), colliding_shape_index[0]);
    try std.testing.expectEqual(@as(f32, 7), planes[0].constant);
}

test "CollideVsTriangles keeps the closest triangle a vertex was tested against" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const collider = try CollideVsTriangles.init(math.mat44_identity, math.vec3(1, 1, 1));
    defer collider.deinit();

    var positions = [1]math.Vec3{math.vec3(0, 0.3, 0)};
    var planes = [1]math.Plane{.{ .normal = math.vec3_zero, .constant = 0 }};
    var largest_penetration = [1]f32{-std.math.floatMax(f32)};
    var colliding_shape_index = [1]i32{-1};
    const vertex: CollideSoftBodyVertexIterator = .{
        .position = @ptrCast(&positions),
        .position_stride = @sizeOf(math.Vec3),
        .collision_plane = @ptrCast(&planes),
        .collision_plane_stride = @sizeOf(math.Plane),
        .largest_penetration = @ptrCast(&largest_penetration),
        .largest_penetration_stride = @sizeOf(f32),
        .colliding_shape_index = @ptrCast(&colliding_shape_index),
        .colliding_shape_index_stride = @sizeOf(i32),
    };

    collider.startVertex(&vertex, 0);
    // A large CCW (seen from +Y) triangle in the y=0 plane, well under the
    // vertex: closest point is its interior, straight down.
    collider.processTriangle(math.vec3(-10, 0, -10), math.vec3(0, 0, 10), math.vec3(10, 0, -10));
    // A second, farther-away candidate must lose to the first.
    collider.processTriangle(math.vec3(-10, -5, -10), math.vec3(0, -5, 10), math.vec3(10, -5, -10));
    collider.finishVertex(&vertex, 0, 3);

    try std.testing.expectApproxEqAbs(@as(f32, -0.3), largest_penetration[0], 1e-5);
    try std.testing.expectEqual(@as(i32, 3), colliding_shape_index[0]);
    try std.testing.expectApproxEqAbs(@as(f32, 0), planes[0].normal.x, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 1), planes[0].normal.y, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 0), planes[0].constant, 1e-5);
}

test "markCcdContact stamps the given plane and a body-derived shape index" {
    const plane = math.Plane{ .normal = math.vec3(0, 1, 0), .constant = -2 };
    const result = markCcdContact(77, plane);
    try std.testing.expectEqual(plane.normal.x, result.collision_plane.normal.x);
    try std.testing.expectEqual(plane.normal.y, result.collision_plane.normal.y);
    try std.testing.expectEqual(plane.normal.z, result.collision_plane.normal.z);
    try std.testing.expectEqual(plane.constant, result.collision_plane.constant);
    try std.testing.expect(result.has_contact);

    // Two different bodies stamp two different shape indices.
    const other = markCcdContact(78, plane);
    try std.testing.expect(other.colliding_shape_index != result.colliding_shape_index);
}
