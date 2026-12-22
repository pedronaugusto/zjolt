//! A hinge, a six-DOF and activation, each through a step.

const std = @import("std");
const zjolt = @import("zjolt.zig");
const constraint_file = @import("constraint.zig");
const c = @import("c/constraint.zig");
const system_mod = @import("system.zig");
const world_body = constraint_file.world_body;
const SubType = constraint_file.SubType;
const SixDofAxis = constraint_file.SixDofAxis;
const Constraint = constraint_file.Constraint;
const count = constraint_file.count;

//=============================================================================
// The behavioural tests
//
// A hinge takes five DOF away and leaves one; a six-DOF joint reports
// back, axis by axis, exactly the limits it was told to keep. Not one test per entry point — `misuse_sweep_test.zig`/`abi_test.zig` cover the rest mechanically.
//=============================================================================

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

test "a hinge constrains a body to rotation about its axis" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const jobs = try zjolt.JobSystem.initSingleThreaded(c.max_physics_jobs);
    defer jobs.deinit();

    const system = try zjolt.PhysicsSystem.init(.{
        .layers = zjolt.layersFromType(TestLayers),
        .max_bodies = 64,
    });
    defer system.deinit();

    // No gravity: the only thing acting on the body is the impulse below and
    // the hinge's reaction to it, which is what the assertions are about.
    system.setGravity(zjolt.vec3(0, 0, 0));

    const shape = try zjolt.Shape.initBox(zjolt.vec3(0.5, 0.5, 0.5), .{});
    defer shape.release();

    const anchor = zjolt.rvec3(0, 4, 0);
    const door = try system.bodies().createAndAdd(.{
        .shape = shape,
        .object_layer = TestLayers.moving,
        .motion_type = .dynamic,
        .position = anchor,
    }, .activate);

    // Hinged to the world about Y, at the body's own position. Body 1 is the
    // world, so the hinge frame is the world frame.
    var hinge = try Constraint.initHinge(system, world_body, door, .{
        .point1 = anchor,
        .point2 = anchor,
        .hinge_axis1 = zjolt.vec3(0, 1, 0),
        .normal_axis1 = zjolt.vec3(1, 0, 0),
        .hinge_axis2 = zjolt.vec3(0, 1, 0),
        .normal_axis2 = zjolt.vec3(1, 0, 0),
    });
    defer hinge.release();

    try std.testing.expectEqual(SubType.hinge, hinge.subType());
    try std.testing.expectEqual(@as(u32, 0), count(system));

    try hinge.addTo(system);
    try std.testing.expect(hinge.isAddedTo(system));
    try std.testing.expectEqual(@as(u32, 1), count(system));

    // Twist about all three axes at once. Only the Y component may survive.
    system.bodies().addAngularImpulse(door, zjolt.vec3(1000, 1000, 1000));

    var elapsed: f32 = 0;
    const dt: f32 = 1.0 / 60.0;
    while (elapsed < 0.5) : (elapsed += dt) {
        _ = try system.step(dt, 1, jobs);
    }

    const angular = system.bodies().getAngularVelocity(door);
    try std.testing.expect(angular.y > 1.0);
    try std.testing.expect(@abs(angular.x) < 5.0e-2);
    try std.testing.expect(@abs(angular.z) < 5.0e-2);

    // And the point stays where it was pinned: a hinge removes all three
    // translations too.
    const transform = system.bodies().getTransform(door);
    try std.testing.expect(@abs(transform.position.x - anchor.x) < 1.0e-2);
    try std.testing.expect(@abs(transform.position.y - anchor.y) < 1.0e-2);
    try std.testing.expect(@abs(transform.position.z - anchor.z) < 1.0e-2);

    // The hinge angle is a real reading, not a stub: the body has turned.
    try std.testing.expect(@abs(try hinge.hingeCurrentAngle()) > 0.1);

    // Removing gives the system's reference back and stops the solving.
    try hinge.removeFrom(system);
    try std.testing.expect(!hinge.isAddedTo(system));
    try std.testing.expectEqual(@as(u32, 0), count(system));
}

test "a six-DOF constraint reports back the limits it was told to keep" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const system = try zjolt.PhysicsSystem.init(.{
        .layers = zjolt.layersFromType(TestLayers),
        .max_bodies = 64,
    });
    defer system.deinit();

    const shape = try zjolt.Shape.initBox(zjolt.vec3(0.5, 0.5, 0.5), .{});
    defer shape.release();

    const body = try system.bodies().createAndAdd(.{
        .shape = shape,
        .object_layer = TestLayers.moving,
        .motion_type = .dynamic,
        .position = zjolt.rvec3(0, 0, 0),
    }, .activate);

    // Never added to a system: GetLimitsMin/GetLimitsMax read stored state,
    // not solved state, so nothing here depends on stepping.
    var joint = try Constraint.initSixDof(system, world_body, body, .{});
    defer joint.release();

    try joint.sixDofSetTranslationLimits(zjolt.vec3(-1.0, -2.0, -3.0), zjolt.vec3(1.0, 2.0, 3.0));

    // Comfortably inside [-pi, pi] and, for the default CONE swing, already
    // symmetric on Y and Z — chosen so Jolt's own sanitising in
    // UpdateRotationLimits leaves them untouched, which is the point: what
    // comes back should be what was asked for, not merely "something".
    try joint.sixDofSetRotationLimits(zjolt.vec3(-0.5, -0.3, -0.3), zjolt.vec3(0.5, 0.3, 0.3));

    const expected = [_]struct { axis: SixDofAxis, min: f32, max: f32 }{
        .{ .axis = .translation_x, .min = -1.0, .max = 1.0 },
        .{ .axis = .translation_y, .min = -2.0, .max = 2.0 },
        .{ .axis = .translation_z, .min = -3.0, .max = 3.0 },
        .{ .axis = .rotation_x, .min = -0.5, .max = 0.5 },
        .{ .axis = .rotation_y, .min = -0.3, .max = 0.3 },
        .{ .axis = .rotation_z, .min = -0.3, .max = 0.3 },
    };
    for (expected) |case| {
        const limits = try joint.sixDofLimits(case.axis);
        try std.testing.expectApproxEqAbs(case.min, limits.min, 1.0e-5);
        try std.testing.expectApproxEqAbs(case.max, limits.max, 1.0e-5);
    }
}

test "activating a constraint wakes both bodies it joins, not a third" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const system = try zjolt.PhysicsSystem.init(.{
        .layers = zjolt.layersFromType(TestLayers),
        .max_bodies = 64,
    });
    defer system.deinit();

    const shape = try zjolt.Shape.initBox(zjolt.vec3(0.5, 0.5, 0.5), .{});
    defer shape.release();

    const bodies = system.bodies();
    const a = try bodies.createAndAdd(.{
        .shape = shape,
        .object_layer = TestLayers.moving,
        .motion_type = .dynamic,
        .position = zjolt.rvec3(0, 0, 0),
    }, .dont_activate);
    const b = try bodies.createAndAdd(.{
        .shape = shape,
        .object_layer = TestLayers.moving,
        .motion_type = .dynamic,
        .position = zjolt.rvec3(2, 0, 0),
    }, .dont_activate);
    // Bystander: joined to nothing, must stay asleep throughout.
    const bystander = try bodies.createAndAdd(.{
        .shape = shape,
        .object_layer = TestLayers.moving,
        .motion_type = .dynamic,
        .position = zjolt.rvec3(4, 0, 0),
    }, .dont_activate);

    try std.testing.expect(!bodies.isActive(a));
    try std.testing.expect(!bodies.isActive(b));

    var point = try Constraint.initPoint(system, a, b, .{
        .point1 = zjolt.rvec3(1, 0, 0),
        .point2 = zjolt.rvec3(1, 0, 0),
    });
    defer point.release();

    try point.addTo(system);

    try point.activate(system);
    try std.testing.expect(bodies.isActive(a));
    try std.testing.expect(bodies.isActive(b));
    try std.testing.expect(!bodies.isActive(bystander));
}
