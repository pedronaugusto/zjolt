//! What an ordinary call does to a body, a ragdoll, a character or a job
//! system that is not in the state the call needs: an id whose body is gone, a
//! body added twice, one used before it is in the simulation. Jolt asserts
//! most of these, and where assertions are off writes through a freed pointer.
//! Here each is a returned error or nothing at all, as its entry point says.

const std = @import("std");
const builtin = @import("builtin");
const zjolt = @import("zjolt.zig");
const fixture = @import("integration_test.zig");
const constraint = @import("constraint.zig");
const softbody = @import("softbody.zig");
const Chain = @import("ragdoll_test.zig").Chain;
const buildGrid = @import("softbody_test.zig").buildGrid;

const Layers = fixture.Layers;
const World = fixture.World;

/// A world with one shape to make bodies of.
const Scene = struct {
    world: World,
    sphere: zjolt.Shape,

    fn init() !Scene {
        try zjolt.init(.{ .allocator = std.testing.allocator });
        errdefer zjolt.deinit();
        const sphere = try zjolt.Shape.initSphere(0.5, .{});
        errdefer sphere.release();
        return .{ .world = try .init(), .sphere = sphere };
    }

    fn deinit(self: *Scene) void {
        self.sphere.release();
        self.world.deinit();
        zjolt.deinit();
    }

    fn bodies(self: *const Scene) zjolt.BodyInterface {
        return self.world.system.bodies();
    }

    /// A ball `height` up, as `motion`, not yet in the simulation.
    fn ball(self: *const Scene, height: f32, motion: zjolt.MotionType) !zjolt.BodyId {
        return self.bodies().create(.{
            .shape = self.sphere,
            .object_layer = if (motion == .static) Layers.static else Layers.moving,
            .motion_type = motion,
            .position = zjolt.rvec3(0, height, 0),
        });
    }
};

/// The slot of an id, which the next body to take it has too.
fn slotOf(id: zjolt.BodyId) u32 {
    return id & 0x7fffff;
}

//=============================================================================
// Destroying
//=============================================================================

test "destroying a body a second time leaves alone the body that has its slot" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const bodies = scene.bodies();

    const first = try scene.ball(5, .dynamic);
    try bodies.add(first, .activate);
    bodies.destroy(first);
    bodies.destroy(first);

    const second = try scene.ball(5, .dynamic);
    try bodies.add(second, .activate);
    try std.testing.expectEqual(slotOf(first), slotOf(second));
    bodies.destroy(first);
    bodies.remove(first);

    try std.testing.expect(bodies.isAdded(second));
    try scene.world.stepFor(0.1);
    try std.testing.expect(bodies.getPosition(second).y < 5);
}

test "destroying what was never a body does nothing" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const before = scene.world.system.numBodies();

    // None, one whose slot is past max_bodies, one whose slot was never used,
    // and one with the bit that no id has.
    for ([_]zjolt.BodyId{ zjolt.invalid_body_id, 0x007f_ffff, 1000, 0x8000_0000 }) |id| {
        scene.bodies().destroy(id);
        scene.bodies().remove(id);
        try std.testing.expectError(error.BodyNotFound, scene.bodies().unassignId(id));
    }
    try std.testing.expectEqual(before, scene.world.system.numBodies());
}

test "a character and a ragdoll go whether their bodies are in the simulation or gone" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const system = scene.world.system;
    const bodies = scene.bodies();
    const empty = system.numBodies();

    const in: zjolt.RigidCharacter = try .init(system, .{ .shape = scene.sphere, .layer = Layers.moving });
    try in.addToPhysicsSystem(.activate);
    try scene.world.stepFor(0.1);
    in.deinit();
    try std.testing.expectEqual(empty, system.numBodies());

    // A body destroyed by its id, and its slot taken by the next one.
    const walker: zjolt.RigidCharacter = try .init(system, .{ .shape = scene.sphere, .layer = Layers.moving });
    try walker.addToPhysicsSystem(.activate);
    bodies.destroy(walker.bodyId());
    const next = try scene.ball(5, .dynamic);
    try std.testing.expectEqual(slotOf(walker.bodyId()), slotOf(next));
    walker.deinit();
    try bodies.add(next, .activate);

    var chain: Chain = try .build(.dynamic);
    defer chain.deinit();
    const ragdoll = try chain.settings.createRagdoll(system, .init(1), 0);
    try ragdoll.addToPhysicsSystem(.activate, true);
    var ids: [2]zjolt.BodyId = undefined;
    _ = try ragdoll.getBodyIds(&ids);
    bodies.destroy(ids[0]);
    ragdoll.release();
    try std.testing.expectEqual(empty + 1, system.numBodies());
    try scene.world.stepFor(0.1);
    try std.testing.expect(bodies.isActive(next));
}

//=============================================================================
// In the simulation, or not yet
//=============================================================================

test "a body is added once, and only one that is added is woken" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const bodies = scene.bodies();
    const ball = try scene.ball(5, .dynamic);

    try std.testing.expectError(error.InvalidArgument, bodies.activate(ball));
    try std.testing.expect(!bodies.isActive(ball));

    try bodies.add(ball, .dont_activate);
    try std.testing.expectError(error.InvalidArgument, bodies.add(ball, .activate));
    try std.testing.expect(!bodies.isActive(ball));
    try bodies.activate(ball);
    try std.testing.expect(bodies.isActive(ball));

    bodies.remove(ball);
    bodies.remove(ball);
    try std.testing.expectError(error.InvalidArgument, bodies.activate(ball));

    bodies.destroy(ball);
    try std.testing.expectError(error.BodyNotFound, bodies.add(ball, .activate));
    try std.testing.expectError(error.BodyNotFound, bodies.activate(ball));
}

test "a push on a body that is not added yet is kept until it is" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const bodies = scene.bodies();

    const Push = struct {
        fn all(to: zjolt.BodyInterface, id: zjolt.BodyId) void {
            const side = zjolt.vec3(10, 0, 0);
            const at = zjolt.rvec3(0, 5, 0);
            to.addImpulse(id, side);
            to.addImpulseAtPoint(id, side, at);
            to.addAngularImpulse(id, side);
            to.addForce(id, side);
            to.addForceAtPoint(id, side, at);
            to.addTorque(id, side);
            to.addForceAndTorque(id, side, side);
        }
    };

    const early = try scene.ball(5, .dynamic);
    Push.all(bodies, early);
    try std.testing.expect(!bodies.isActive(early));
    try std.testing.expect(bodies.getLinearVelocity(early).x > 0);
    try scene.world.stepFor(0.1);
    try std.testing.expectApproxEqAbs(@as(f32, 5), @as(f32, @floatCast(bodies.getPosition(early).y)), 1e-5);

    // The same pushes on a body that is in wake it.
    const late = try scene.ball(15, .dynamic);
    try bodies.add(late, .dont_activate);
    Push.all(bodies, late);
    try std.testing.expect(bodies.isActive(late));
    try std.testing.expectEqual(bodies.getLinearVelocity(late), bodies.getLinearVelocity(early));

    try bodies.add(early, .activate);
    try scene.world.stepFor(0.1);
    try std.testing.expect(bodies.getPosition(early).x > 0);
}

test "a joint does nothing until both its bodies are in the simulation" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const bodies = scene.bodies();
    const system = scene.world.system;

    const upper = try scene.ball(7, .dynamic);
    const lower = try scene.ball(5, .dynamic);
    try bodies.add(upper, .activate);

    const joint = try zjolt.Constraint.initDistance(system, upper, lower, .{
        .point1 = zjolt.rvec3(0, 7, 0),
        .point2 = zjolt.rvec3(0, 5, 0),
    });
    defer joint.release();
    try joint.addTo(system);
    defer joint.removeFrom(system) catch unreachable;

    try std.testing.expect(!joint.isActive());
    try std.testing.expectError(error.InvalidArgument, joint.activate(system));
    try scene.world.stepFor(0.1);
    try std.testing.expect(!bodies.isActive(lower));
    try std.testing.expect(bodies.getPosition(upper).y < 7);

    try bodies.add(lower, .activate);
    try joint.activate(system);
    try std.testing.expect(joint.isActive());
    try scene.world.stepFor(0.1);

    // Out again under the joint, as a game hides one of two linked things.
    bodies.remove(upper);
    try std.testing.expect(!joint.isActive());
    try scene.world.stepFor(0.1);
    try std.testing.expect(!bodies.isActive(upper));
}

test "a rigid character that is not in the simulation is pushed but not woken" {
    var scene: Scene = try .init();
    defer scene.deinit();

    const walker = try zjolt.RigidCharacter.init(scene.world.system, .{
        .shape = scene.sphere,
        .position = zjolt.rvec3(0, 3, 0),
        .layer = Layers.moving,
    });
    defer walker.deinit();

    walker.addImpulse(zjolt.vec3(100, 0, 0));
    try std.testing.expect(walker.getLinearVelocity().x > 0);
    try std.testing.expectError(error.InvalidArgument, walker.activate());

    try walker.addToPhysicsSystem(.activate);
    try std.testing.expectError(error.InvalidArgument, walker.addToPhysicsSystem(.activate));
    try walker.activate();
    try scene.world.stepFor(0.1);

    walker.removeFromPhysicsSystem();
    walker.removeFromPhysicsSystem();
    walker.addImpulse(zjolt.vec3(1, 0, 0));
    try scene.world.stepFor(0.1);
}

test "a ragdoll goes in once, and comes out of where it is" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const system = scene.world.system;
    const empty = constraint.count(system);

    var chain: Chain = try .build(.dynamic);
    defer chain.deinit();
    var ragdoll = try chain.settings.createRagdoll(system, .init(1), 0);
    defer ragdoll.release();

    ragdoll.removeFromPhysicsSystem(true);
    try ragdoll.addImpulse(zjolt.vec3(10, 0, 0), true);
    try std.testing.expect(!ragdoll.isActive(true));
    try std.testing.expectError(error.InvalidArgument, ragdoll.activate(true));
    try scene.world.stepFor(0.1);

    try ragdoll.addToPhysicsSystem(.activate, true);
    try std.testing.expectError(error.InvalidArgument, ragdoll.addToPhysicsSystem(.activate, true));
    try std.testing.expectEqual(empty + 1, constraint.count(system));
    try ragdoll.activate(true);
    try scene.world.stepFor(0.1);

    // One part taken out by its id: the rest still comes out whole.
    var ids: [2]zjolt.BodyId = undefined;
    _ = try ragdoll.getBodyIds(&ids);
    scene.bodies().remove(ids[1]);
    try scene.world.stepFor(0.1);
    ragdoll.removeFromPhysicsSystem(true);
    try std.testing.expect(!scene.bodies().isAdded(ids[0]));
    try std.testing.expectEqual(empty, constraint.count(system));
}

test "a ragdoll that lost a part says so, and the rest of it still goes" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const system = scene.world.system;
    const empty = constraint.count(system);
    var chain: Chain = try .build(.dynamic);
    defer chain.deinit();
    const ragdoll = try chain.settings.createRagdoll(system, .init(1), 0);
    var pose = try zjolt.SkeletonPose.init();
    defer pose.deinit();
    try pose.setSkeleton(chain.skeleton);
    try pose.calculateJointMatrices();

    try ragdoll.addToPhysicsSystem(.activate, true);
    var ids: [2]zjolt.BodyId = undefined;
    _ = try ragdoll.getBodyIds(&ids);
    scene.bodies().destroy(ids[1]);
    // Its slot goes to a body that the ragdoll has nothing to do with.
    const other = try scene.ball(20, .dynamic);
    try std.testing.expectEqual(slotOf(ids[1]), slotOf(other));

    const gone = error.BodyNotFound;
    const push = zjolt.vec3(1, 0, 0);
    try std.testing.expect(ragdoll.isActive(true));
    try std.testing.expectError(gone, ragdoll.setGroupId(.init(3), true));
    try std.testing.expectError(gone, ragdoll.activate(true));
    try std.testing.expectError(gone, ragdoll.rootTransform(true));
    try std.testing.expectError(gone, ragdoll.getPose(pose, true));
    try std.testing.expectError(gone, ragdoll.setPose(pose, true));
    try std.testing.expectError(gone, ragdoll.driveToPoseUsingKinematics(pose, 0.1, true));
    try std.testing.expectError(gone, ragdoll.driveToPoseUsingMotors(pose, true));
    try std.testing.expectError(gone, ragdoll.driveToPoseUsingMotorsWithVelocity(pose, pose, 0.1, true));
    try std.testing.expectError(gone, ragdoll.setLinearVelocity(push, true));
    try std.testing.expectError(gone, ragdoll.addLinearVelocity(push, true));
    try std.testing.expectError(gone, ragdoll.setLinearAndAngularVelocity(push, push, true));
    try std.testing.expectError(gone, ragdoll.addImpulse(push, true));
    ragdoll.resetWarmStart();
    try scene.world.stepFor(0.1);

    ragdoll.removeFromPhysicsSystem(true);
    try std.testing.expect(!ragdoll.isActive(true));
    try std.testing.expectError(gone, ragdoll.addToPhysicsSystem(.activate, true));
    try std.testing.expectEqual(empty, constraint.count(system));
    ragdoll.release();
    try std.testing.expect(!scene.bodies().isAdded(other));
    try scene.world.stepFor(0.1);
}

test "a ragdoll does not put a joint in the world a second time" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const system = scene.world.system;
    const empty = constraint.count(system);
    var chain: Chain = try .build(.dynamic);
    defer chain.deinit();
    const ragdoll = try chain.settings.createRagdoll(system, .init(1), 0);
    var ids: [2]zjolt.BodyId = undefined;
    _ = try ragdoll.getBodyIds(&ids);

    // Its bodies taken out by their ids, and its joint left.
    try ragdoll.addToPhysicsSystem(.activate, true);
    try system.batch().remove(&ids);
    try std.testing.expectError(error.InvalidArgument, ragdoll.addToPhysicsSystem(.activate, true));
    for (ids) |id| try std.testing.expect(!scene.bodies().isAdded(id));
    try std.testing.expectEqual(empty + 1, constraint.count(system));
    ragdoll.removeFromPhysicsSystem(true);
    try std.testing.expectEqual(empty, constraint.count(system));

    // Its joint put in by hand before it.
    const joint = ragdoll.getConstraint(0).?;
    try joint.addTo(system);
    try std.testing.expectError(error.InvalidArgument, ragdoll.addToPhysicsSystem(.activate, true));
    try joint.removeFrom(system);
    try ragdoll.addToPhysicsSystem(.activate, true);
    try std.testing.expectEqual(empty + 1, constraint.count(system));
    try scene.world.stepFor(0.1);

    ragdoll.release();
    try std.testing.expectEqual(empty, constraint.count(system));
    for (0..50) |_| _ = try scene.bodies().createAndAdd(.{
        .shape = scene.sphere,
        .object_layer = Layers.moving,
        .position = zjolt.rvec3(0, 3, 0),
    }, .activate);
    try scene.world.stepFor(0.1);
}

test "a ragdoll is driven only when its time, its parts and its joints can be" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const system = scene.world.system;
    const refused = error.InvalidArgument;
    var pose = try zjolt.SkeletonPose.init();
    defer pose.deinit();

    var chain: Chain = try .build(.dynamic);
    defer chain.deinit();
    const ragdoll = try chain.settings.createRagdoll(system, .init(1), 0);
    defer ragdoll.release();
    try ragdoll.addToPhysicsSystem(.activate, true);
    try pose.setSkeleton(chain.skeleton);
    try pose.calculateJointMatrices();
    for ([_]f32{ 0, -1, std.math.nan(f32), std.math.inf(f32) }) |seconds| {
        try std.testing.expectError(refused, ragdoll.driveToPoseUsingKinematics(pose, seconds, true));
        try std.testing.expectError(refused, ragdoll.driveToPoseUsingMotorsWithVelocity(pose, pose, seconds, true));
    }
    try ragdoll.driveToPoseUsingKinematics(pose, 0.1, true);

    // A static part, which has no velocity to drive it with.
    var fixed: Chain = try .build(.static);
    defer fixed.deinit();
    const held = try fixed.settings.createRagdoll(system, .init(2), 0);
    defer held.release();
    try pose.setSkeleton(fixed.skeleton);
    try pose.calculateJointMatrices();
    try std.testing.expectError(refused, held.driveToPoseUsingKinematics(pose, 0.1, true));

    // Settings without the table that says which joint moves which part.
    const loose = try zjolt.RagdollSettings.init();
    defer loose.release();
    const body: zjolt.BodyDesc = .{ .shape = scene.sphere, .object_layer = Layers.moving };
    try loose.build(std.testing.allocator, chain.skeleton, &.{
        .{ .body = body },
        .{ .body = body, .to_parent = .{} },
    });
    const untold = try loose.createRagdoll(system, .init(3), 0);
    defer untold.release();
    try pose.setSkeleton(chain.skeleton);
    try pose.calculateJointMatrices();
    try std.testing.expectError(refused, untold.driveToPoseUsingMotors(pose, true));
    try std.testing.expectError(refused, untold.driveToPoseUsingMotorsWithVelocity(pose, pose, 0.1, true));
    loose.calculateBodyIndexToConstraintIndex();
    try untold.driveToPoseUsingMotors(pose, true);

    // A pose made before the skeleton got another joint.
    _ = try chain.skeleton.addJoint("late", 0);
    try pose.setSkeleton(chain.skeleton);
    try std.testing.expectError(refused, ragdoll.setPose(pose, true));
    try std.testing.expectError(refused, ragdoll.driveToPoseUsingMotors(pose, true));
}

test "a joint outlives the bodies it joins" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const system = scene.world.system;
    const bodies = scene.bodies();
    const upper = try scene.ball(7, .dynamic);
    const lower = try scene.ball(5, .dynamic);
    try system.batch().add(&.{ upper, lower }, .activate);
    const joint = try zjolt.Constraint.initPoint(system, upper, lower, .{});
    defer joint.release();
    try joint.addTo(system);
    try scene.world.stepFor(0.1);

    bodies.destroy(lower);
    try std.testing.expectEqual(slotOf(lower), slotOf(try scene.ball(30, .dynamic)));
    try std.testing.expect(!joint.isActive());
    try scene.world.stepFor(0.1);

    // Not a joint to the world, which has no id either.
    const saved = try zjolt.Scene.init();
    defer saved.release();
    try std.testing.expectError(error.BodyNotFound, saved.captureFrom(system));
    try joint.removeFrom(system);
    try std.testing.expectError(error.BodyNotFound, joint.addTo(system));
    try std.testing.expectError(error.BodyNotFound, joint.activate(system));
    bodies.destroy(upper);
}

test "adding many joints one by one does not copy them each time" {
    var memory: std.testing.FailingAllocator = .init(std.testing.allocator, .{});
    try zjolt.init(.{ .allocator = memory.allocator() });
    defer zjolt.deinit();
    const sphere = try zjolt.Shape.initSphere(0.5, .{});
    defer sphere.release();
    var world: World = try .init();
    defer world.deinit();
    const body = try world.system.bodies().create(.{ .shape = sphere, .object_layer = Layers.moving });

    var joints: [300]zjolt.Constraint = undefined;
    for (&joints) |*joint| joint.* = try .initPoint(world.system, body, constraint.world_body, .{});
    defer for (joints) |joint| joint.release();
    const before = memory.alloc_index + memory.resize_index;
    for (joints) |joint| try joint.addTo(world.system);
    try std.testing.expect(memory.alloc_index + memory.resize_index - before < 30);
    for (joints) |joint| try joint.removeFrom(world.system);
}

test "a character whose body was destroyed by its id says so" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const system = scene.world.system;
    const walker = try zjolt.RigidCharacter.init(system, .{ .shape = scene.sphere, .layer = Layers.moving });
    defer walker.deinit();
    scene.bodies().destroy(walker.bodyId());
    try std.testing.expectError(error.BodyNotFound, walker.setLayer(Layers.static));
    try std.testing.expectError(error.BodyNotFound, walker.setShape(scene.sphere, 1));
    // Also where the new shape would have no room.
    _ = try scene.bodies().createAndAdd(.{ .shape = scene.sphere, .motion_type = .static, .object_layer = Layers.static }, .dont_activate);
    try std.testing.expectError(error.BodyNotFound, walker.setShape(scene.sphere, 0.01));
    try std.testing.expectError(error.BodyNotFound, walker.activate());
    walker.postSimulation(0.05);

    // The body inside a virtual character, which goes on without it.
    const ghost = try zjolt.Character.init(system, .{ .shape = scene.sphere, .inner_body_shape = scene.sphere, .inner_body_layer = Layers.moving });
    defer ghost.deinit();
    scene.bodies().destroy(ghost.innerBodyId());
    ghost.setPosition(zjolt.rvec3(0, 5, 0));
    ghost.setUserData(7);
    try ghost.update(1.0 / 60.0, zjolt.gravity_earth, null, null);
}

test "a saved state does not go back onto a body that is not added" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const bodies = scene.bodies();
    const system = scene.world.system;
    const ball = try scene.ball(5, .dynamic);
    try bodies.add(ball, .activate);
    try scene.world.stepFor(0.1);
    const before = bodies.getPosition(ball);

    const saved = saved: {
        var lock = system.lockWrite(ball);
        defer lock.release();
        break :saved try system.state().saveBodyStateAlloc(std.testing.allocator, lock.body().?);
    };
    defer std.testing.allocator.free(saved);

    bodies.remove(ball);
    {
        var lock = system.lockWrite(ball);
        defer lock.release();
        try std.testing.expectError(
            error.InvalidArgument,
            system.state().restoreBodyState(lock.body().?, saved),
        );
    }
    try std.testing.expect(!bodies.isActive(ball));
    try scene.world.stepFor(0.1);

    try bodies.add(ball, .dont_activate);
    {
        var lock = system.lockWrite(ball);
        defer lock.release();
        try system.state().restoreBodyState(lock.body().?, saved);
    }
    try std.testing.expect(bodies.isActive(ball));
    try std.testing.expectEqual(before, bodies.getPosition(ball));
    try scene.world.stepFor(0.1);
    try std.testing.expect(bodies.getPosition(ball).y < before.y);
}

//=============================================================================
// Static and soft bodies
//=============================================================================

test "a body that can never move is left alone or refused" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const bodies = scene.bodies();

    const rock = try scene.ball(0, .static);
    try bodies.add(rock, .dont_activate);
    try std.testing.expectError(error.InvalidArgument, bodies.setMotionType(rock, .dynamic, .activate));
    try std.testing.expectError(error.InvalidArgument, bodies.setMotionType(rock, .kinematic, .activate));
    try bodies.setMotionType(rock, .static, .activate);
    try std.testing.expectError(
        error.InvalidArgument,
        bodies.moveKinematic(rock, zjolt.rvec3(0, 1, 0), null, 0.1),
    );
    bodies.resetSleepTimer(rock);
    bodies.setMaxLinearVelocity(rock, 1);
    bodies.setMaxAngularVelocity(rock, 1);

    // Made static, but able to change.
    const gate = try bodies.createAndAdd(.{
        .shape = scene.sphere,
        .object_layer = Layers.moving,
        .motion_type = .static,
        .allow_dynamic_or_kinematic = true,
        .position = zjolt.rvec3(5, 3, 0),
    }, .dont_activate);
    try bodies.setMotionType(gate, .kinematic, .activate);
    for ([_]f32{ 0, -0.1, std.math.nan(f32) }) |dt| {
        try std.testing.expectError(
            error.InvalidArgument,
            bodies.moveKinematic(gate, zjolt.rvec3(5, 4, 0), null, dt),
        );
    }
    try bodies.moveKinematic(gate, zjolt.rvec3(5, 4, 0), null, 0.1);
    bodies.resetSleepTimer(gate);
    bodies.setMaxLinearVelocity(gate, -1);
    try std.testing.expectEqual(@as(f32, 500), bodies.getMaxLinearVelocity(gate));
    try scene.world.stepFor(0.1);
    try std.testing.expect(bodies.getPosition(gate).y > 3);

    bodies.destroy(gate);
    try std.testing.expectError(error.BodyNotFound, bodies.setMotionType(gate, .static, .activate));
    try std.testing.expectError(
        error.BodyNotFound,
        bodies.moveKinematic(gate, zjolt.rvec3(5, 4, 0), null, 0.1),
    );
}

test "a soft body refuses what only a rigid body can do" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const bodies = scene.bodies();

    const settings = try buildGrid(4);
    defer settings.release();
    settings.optimize();
    const cloth = try softbody.createAndAdd(scene.world.system, .{
        .shared_settings = settings,
        .object_layer = Layers.moving,
        .position = zjolt.rvec3(0, 5, 0),
    }, .activate);

    try std.testing.expectError(error.InvalidArgument, bodies.setMotionType(cloth, .static, .activate));
    try std.testing.expectError(
        error.InvalidArgument,
        bodies.moveKinematic(cloth, zjolt.rvec3(0, 6, 0), null, 0.1),
    );
    bodies.setIsSensor(cloth, true);
    try std.testing.expect(!bodies.isSensor(cloth));
    bodies.setUseManifoldReduction(cloth, false);
    try std.testing.expect(!bodies.applyBuoyancyImpulse(
        cloth,
        zjolt.rvec3(0, 10, 0),
        zjolt.vec3(0, 1, 0),
        1,
        0.5,
        0.01,
        zjolt.vec3_zero,
        zjolt.vec3(0, -9.81, 0),
        0.1,
    ));
    try scene.world.stepFor(0.1);
}

test "a soft body needs vertices, and settings that are optimized last" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const system = scene.world.system;
    const refused = error.InvalidArgument;

    const empty: zjolt.SoftBodySharedSettings = try .create();
    defer empty.release();
    try std.testing.expectError(refused, softbody.create(system, .{
        .shared_settings = empty,
        .object_layer = Layers.moving,
    }));

    const settings = try buildGrid(4);
    defer settings.release();
    var desc: softbody.Desc = .{
        .shared_settings = settings,
        .object_layer = Layers.moving,
        .position = zjolt.rvec3(0, 5, 0),
    };
    try std.testing.expectError(refused, softbody.create(system, desc));

    // A scene holds the settings as they are until its bodies are made.
    const plan: zjolt.Scene = try .init();
    defer plan.release();
    _ = try plan.addSoftBody(desc);
    try std.testing.expectError(refused, plan.createBodies(system));

    settings.optimize();
    try plan.createBodies(system);
    desc.pressure = std.math.nan(f32);
    try std.testing.expectError(refused, softbody.create(system, desc));
    desc.pressure = 0;
    _ = try softbody.createAndAdd(system, desc, .activate);
    try settings.addEdges(&.{.{ .vertex = .{ 0, 15 }, .compliance = 0 }});
    try std.testing.expectError(refused, softbody.create(system, desc));
    try scene.world.stepFor(0.1);
}

test "a body that can move has a mass" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const bodies = scene.bodies();
    const system = scene.world.system;
    const refused = error.InvalidArgument;

    const plane = try zjolt.Shape.initPlane(zjolt.vec3(0, 1, 0), 0, .{});
    defer plane.release();
    const triangle = try zjolt.Shape.initMesh(
        &.{ zjolt.vec3(0, 0, 0), zjolt.vec3(0, 0, 1), zjolt.vec3(1, 0, 0) },
        &.{ 0, 1, 2 },
        .{},
    );
    defer triangle.release();

    for ([_]zjolt.Shape{ plane, triangle }) |shape| {
        var desc: zjolt.BodyDesc = .{
            .shape = shape,
            .object_layer = Layers.moving,
            .position = zjolt.rvec3(0, 9, 0),
        };
        for ([_]zjolt.MotionType{ .dynamic, .kinematic }) |motion| {
            desc.motion_type = motion;
            try std.testing.expectError(refused, bodies.create(desc));
        }
        desc.override_mass_properties = .calculate_inertia;
        desc.mass = 5;
        bodies.destroy(try bodies.create(desc));
        desc.override_mass_properties = .mass_and_inertia_provided;
        desc.mass_properties_override = scene.sphere.massProperties();
        bodies.destroy(try bodies.create(desc));
        try std.testing.expectError(refused, zjolt.Character.init(system, .{
            .shape = scene.sphere,
            .inner_body_shape = shape,
            .inner_body_layer = Layers.moving,
        }));
    }

    const ball = try scene.ball(5, .dynamic);
    try bodies.add(ball, .activate);
    const mass = bodies.getInverseMassUnchecked(ball);
    try std.testing.expectError(refused, bodies.setShape(ball, plane, true, .activate));
    try bodies.setShape(ball, triangle, false, .activate);
    try std.testing.expectError(refused, bodies.notifyShapeChanged(ball, zjolt.vec3_zero, true, .activate));
    try std.testing.expectEqual(mass, bodies.getInverseMassUnchecked(ball));
    try scene.world.stepFor(0.1);
    try std.testing.expect(bodies.getPosition(ball).y < 5);
    try bodies.setShape(ball, scene.sphere, true, .activate);
    bodies.destroy(ball);
    try std.testing.expectError(error.BodyNotFound, bodies.setShape(ball, plane, true, .activate));

    try std.testing.expectError(refused, zjolt.RigidCharacter.init(system, .{
        .shape = scene.sphere,
        .layer = Layers.moving,
        .mass = 0,
    }));
}

test "a body with a number that Jolt cannot use is refused" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const nan = std.math.nan(f32);

    const good: zjolt.BodyDesc = .{ .shape = scene.sphere, .object_layer = Layers.moving };
    var descs: [7]zjolt.BodyDesc = @splat(good);
    descs[0].position.x = nan;
    descs[1].linear_velocity = zjolt.vec3(0, nan, 0);
    descs[2].linear_velocity = zjolt.vec3(0, 2 * good.max_linear_velocity, 0);
    descs[3].friction = -1;
    descs[4].gravity_factor = std.math.inf(f32);
    descs[5].inertia_multiplier = 0;
    descs[6].linear_damping = nan;
    for (descs) |desc| try std.testing.expectError(error.InvalidArgument, scene.bodies().create(desc));
}

//=============================================================================
// Shapes
//=============================================================================

test "a shape is not made of a number that is not finite" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();
    const Shape = zjolt.Shape;
    const ball = try Shape.initSphere(0.5, .{});
    defer ball.release();
    const good = zjolt.vec3(1, 2, 3);

    for ([_]f32{ std.math.nan(f32), std.math.inf(f32) }) |bad| {
        const at = zjolt.vec3(0, bad, 0);
        var samples: [16]f32 = @splat(0);
        samples[9] = bad;
        for ([_]zjolt.Error!Shape{
            Shape.initBox(zjolt.vec3(1, bad, 1), .{}),
            Shape.initBox(good, .{ .density = bad }),
            Shape.initSphere(bad, .{}),
            Shape.initCapsule(1, bad, .{}),
            Shape.initCylinder(bad, 1, .{}),
            Shape.initTriangle(good, at, zjolt.vec3(1, 0, 0), .{}),
            Shape.initTaperedCapsule(1, bad, 0.5, .{}),
            Shape.initTaperedCylinder(1, 0.5, bad, .{}),
            Shape.initConvexHull(&.{ good, at, zjolt.vec3(1, 0, 0), zjolt.vec3(0, 0, 1) }, .{}),
            Shape.initPlane(zjolt.vec3(0, 1, 0), bad, .{}),
            Shape.initEmpty(at),
            Shape.initMesh(&.{ good, at, zjolt.vec3(1, 0, 0) }, &.{ 0, 1, 2 }, .{}),
            Shape.initHeightField(&samples, 4, .{}),
            Shape.initStaticCompound(&.{zjolt.compoundChild(ball, .{ .position = at })}),
            Shape.initScaled(ball, at),
            Shape.initRotatedTranslated(ball, at, zjolt.quat_identity),
            Shape.initOffsetCenterOfMass(ball, at),
            ball.scaleShape(at),
        }) |made| try std.testing.expectError(error.InvalidArgument, made);
        try std.testing.expectError(error.InvalidArgument, ball.setDensity(bad));
    }
}

test "a compound cannot hold itself" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();
    const refused = error.InvalidArgument;
    const ball = try zjolt.Shape.initSphere(0.5, .{});
    defer ball.release();
    const inner = try zjolt.MutableCompound.init(&.{zjolt.compoundChild(ball, .{})});
    defer inner.release();
    const moved = try zjolt.Shape.initRotatedTranslated(
        inner.asShape(),
        zjolt.vec3(1, 0, 0),
        zjolt.quat_identity,
    );
    defer moved.release();
    const outer = try zjolt.MutableCompound.init(&.{zjolt.compoundChild(moved, .{})});
    defer outer.release();

    for ([_]zjolt.Shape{ inner.asShape(), moved, outer.asShape() }) |holder| {
        try std.testing.expectError(refused, inner.addChild(zjolt.compoundChild(holder, .{})));
        try std.testing.expectError(
            refused,
            inner.replaceChild(0, holder, zjolt.vec3_zero, zjolt.quat_identity),
        );
    }
    try std.testing.expectEqual(1, inner.childCount());
    _ = try inner.addChild(zjolt.compoundChild(ball, .{}));
    _ = try outer.addChild(zjolt.compoundChild(inner.asShape(), .{}));
}

test "a scale that a shape cannot take is refused wherever there is one" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const queries = scene.world.system.queries();
    const refused = error.InvalidArgument;
    const ball = scene.sphere;
    const position = zjolt.rvec3(0, 5, 0);

    for ([_]zjolt.Vec3{
        zjolt.vec3(1, 2, 1),
        zjolt.vec3_zero,
        zjolt.vec3(1, 1, std.math.nan(f32)),
    }) |scale| {
        try std.testing.expectError(refused, zjolt.Shape.initScaled(ball, scale));
        try std.testing.expectError(refused, queries.castShapeClosest(.{
            .shape = ball,
            .position = position,
            .direction = zjolt.vec3(0, -9, 0),
            .scale = scale,
        }, null));
        try std.testing.expectError(refused, queries.collideShapeClosest(.{
            .shape = ball,
            .position = position,
            .scale = scale,
        }, null));
        try std.testing.expectError(
            refused,
            zjolt.TransformedShape.init(ball, position, .{ .scale = scale }),
        );
    }
}

//=============================================================================
// Batches
//=============================================================================

test "a batch that names a body twice is refused whole" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const batch = scene.world.system.batch();
    const ball = try scene.ball(5, .dynamic);
    const twice = [_]zjolt.BodyId{ ball, ball };

    try std.testing.expectError(error.InvalidArgument, batch.add(&twice, .activate));
    try scene.bodies().add(ball, .activate);
    try std.testing.expectError(error.InvalidArgument, batch.remove(&twice));
    try std.testing.expectError(error.InvalidArgument, batch.destroy(&twice));
    try std.testing.expectError(error.InvalidArgument, batch.unassignIds(std.testing.allocator, &twice));
    try std.testing.expect(scene.bodies().isAdded(ball));
    try scene.world.stepFor(0.1);
}

test "a staged body is not added, and can be destroyed" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const bodies = scene.bodies();
    const batch = scene.world.system.batch();

    var ids: [5]zjolt.BodyId = undefined;
    for (&ids, 0..) |*id, i| id.* = try scene.ball(@floatFromInt(3 + 2 * i), .dynamic);
    const staged = try batch.prepare(&ids);

    try std.testing.expectError(error.InvalidArgument, bodies.add(ids[0], .activate));
    try std.testing.expectError(error.InvalidArgument, batch.add(ids[0..1], .activate));
    try std.testing.expectError(error.InvalidArgument, batch.prepare(ids[0..1]));
    try scene.world.stepFor(0.1);

    // Out of the batch by each of the ways a body goes, and its slot taken by
    // the next one.
    bodies.destroy(ids[1]);
    const other = try scene.ball(20, .dynamic);
    try std.testing.expectEqual(slotOf(ids[1]), slotOf(other));
    bodies.destroy(ids[1]);
    try bodies.add(other, .activate);
    try batch.destroy(ids[2..3]);
    const loose = try bodies.unassignId(ids[3]);
    try loose.destroy();

    try batch.finalize(staged, .activate);
    try std.testing.expectError(error.InvalidArgument, batch.finalize(staged, .activate));
    for (ids, [_]bool{ true, false, false, false, true }) |id, added|
        try std.testing.expectEqual(added, bodies.isAdded(id));
    try scene.world.stepFor(0.1);
    try std.testing.expect(bodies.getPosition(ids[4]).y < 11);
    try std.testing.expect(bodies.isActive(other));

    // All of a batch gone, then finalized; and aborted with one gone.
    const last = [_]zjolt.BodyId{ try scene.ball(30, .dynamic), try scene.ball(33, .dynamic) };
    const emptied = try batch.prepare(last[0..1]);
    bodies.destroy(last[0]);
    try batch.finalize(emptied, .activate);
    const dropped = try batch.prepare(last[1..]);
    try batch.abort(dropped);
    try bodies.add(last[1], .activate);
}

test "a staged body goes in where and as it was last put" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const system = scene.world.system;
    const bodies = scene.bodies();
    const batch = system.batch();
    const big = try zjolt.Shape.initSphere(1, .{});
    defer big.release();
    const walker = try zjolt.RigidCharacter.init(system, .{ .shape = scene.sphere, .layer = Layers.moving });
    defer walker.deinit();

    // Each changed by another of the calls that reach a body's place, shape or
    // layer, after the tree of the batch was built.
    var ids: [6]zjolt.BodyId = undefined;
    for (ids[0..5]) |*id| id.* = try scene.ball(3, .dynamic);
    ids[5] = walker.bodyId();
    const staged = try batch.prepare(&ids);
    try bodies.setObjectLayer(ids[0], Layers.static);
    bodies.setPositionAndRotation(ids[0], zjolt.rvec3(0, 50, 0), null, .dont_activate);
    try bodies.applyBodyCreationSettings(ids[1], .{
        .shape = scene.sphere,
        .object_layer = Layers.static,
        .position = zjolt.rvec3(10, 50, 0),
    });
    try bodies.setShape(ids[2], big, true, .dont_activate);
    bodies.setPositionAndRotation(ids[2], zjolt.rvec3(20, 50, 0), null, .dont_activate);
    bodies.setPositionAndRotation(ids[3], zjolt.rvec3(30, 50, 0), zjolt.quat_identity, .dont_activate);
    bodies.setPositionAndRotation(ids[4], zjolt.rvec3(40, 50, 0), null, .dont_activate);
    try walker.setLayer(Layers.static);
    walker.setPosition(zjolt.rvec3(50, 50, 0), .dont_activate);
    try batch.finalize(staged, .dont_activate);

    // The broad phase has each where it is now, and a layer that it was not in
    // then lets it go again.
    for (ids, 0..) |id, i| {
        const hit = (try system.queries().castRayClosest(
            zjolt.rvec3(@floatFromInt(10 * i), 60, 0),
            zjolt.vec3(0, -20, 0),
            .{},
            null,
        )) orelse return error.TestExpectedEqual;
        try std.testing.expectEqual(id, hit.body);
    }
    try scene.world.stepFor(0.1);
    for (ids[0..5]) |id| bodies.destroy(id);
    try scene.world.stepFor(0.1);
}

test "a batch call that is refused leaves the batch that holds its bodies" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const batch = scene.world.system.batch();
    const ids = [_]zjolt.BodyId{ try scene.ball(3, .dynamic), try scene.ball(6, .dynamic) };
    const twice = [_]zjolt.BodyId{ ids[0], ids[0] };

    const staged = try batch.prepare(&ids);
    try std.testing.expectError(error.InvalidArgument, batch.destroy(&twice));
    try std.testing.expectError(error.InvalidArgument, batch.unassignIds(std.testing.allocator, &twice));
    try batch.finalize(staged, .activate);
    for (ids) |id| try std.testing.expect(scene.bodies().isAdded(id));
}

test "a body destroyed while another thread prepares it is in no batch" {
    if (builtin.single_threaded) return error.SkipZigTest;
    var scene: Scene = try .init();
    defer scene.deinit();
    const system = scene.world.system;

    const Destroyer = struct {
        /// Odd while it is the other thread's turn.
        turn: std.atomic.Value(u32) = .init(0),
        done: std.atomic.Value(bool) = .init(false),
        id: zjolt.BodyId = undefined,

        fn run(self: *@This(), bodies: zjolt.BodyInterface) void {
            while (!self.done.load(.acquire)) {
                const now = self.turn.load(.acquire);
                if (now % 2 == 0) continue;
                bodies.destroy(self.id);
                self.turn.store(now +% 1, .release);
            }
        }
    };
    var destroyer: Destroyer = .{};
    const thread: std.Thread = try .spawn(.{}, Destroyer.run, .{ &destroyer, scene.bodies() });
    defer {
        destroyer.done.store(true, .release);
        thread.join();
    }

    for (0..20_000) |round| {
        destroyer.id = try scene.ball(3, .dynamic);
        destroyer.turn.store(1, .release);
        for (0..round % 200) |_| std.atomic.spinLoopHint();
        const staged = system.batch().prepare(&.{destroyer.id});
        while (destroyer.turn.load(.acquire) != 2) std.atomic.spinLoopHint();
        if (staged) |batch| try system.batch().finalize(batch, .activate) else |refused| try std.testing.expectEqual(error.BodyNotFound, refused);
        try std.testing.expectEqual(@as(u32, 0), system.numActiveBodies(.rigid_body));
    }
    try scene.world.stepFor(0.1);
}

test "several threads prepare batches while the world steps" {
    if (builtin.single_threaded) return error.SkipZigTest;
    var scene: Scene = try .init();
    defer scene.deinit();

    // Each thread has a batch of its own for every body, all of them pending at
    // once, and then throws them away again.
    const each = 100;
    const Loader = struct {
        fn run(world: *const Scene, ids: *const [each]zjolt.BodyId, failed: *std.atomic.Value(bool)) void {
            for (0..10) |_| load(world.world.system.batch(), ids) catch {
                failed.store(true, .monotonic);
                return;
            };
        }

        fn load(batch: zjolt.Batch, ids: *const [each]zjolt.BodyId) !void {
            var staged: [each]zjolt.AddBatch = undefined;
            for (ids, &staged) |*id, *out| out.* = try batch.prepare(id[0..1]);
            for (staged) |one| try batch.abort(one);
        }
    };

    var ids: [4][each]zjolt.BodyId = undefined;
    for (&ids, 0..) |*group, x| for (group, 0..) |*id, y| {
        id.* = try scene.bodies().create(.{
            .shape = scene.sphere,
            .object_layer = Layers.moving,
            .position = zjolt.rvec3(@floatFromInt(3 * x), @floatFromInt(3 * y), 0),
        });
    };
    var failed: std.atomic.Value(bool) = .init(false);
    var threads: [4]std.Thread = undefined;
    for (&threads, &ids) |*thread, *group|
        thread.* = try .spawn(.{}, Loader.run, .{ &scene, group, &failed });
    for (0..20) |_| try scene.world.stepFor(1.0 / 60.0);
    for (threads) |thread| thread.join();
    try std.testing.expect(!failed.load(.monotonic));

    for (&ids) |*group| try scene.world.system.batch().add(group, .activate);
    try scene.world.stepFor(0.1);
}

test "a failed unassign leaves every body with its id" {
    var jolt_memory: std.testing.FailingAllocator = .init(std.testing.allocator, .{});
    try zjolt.init(.{ .allocator = jolt_memory.allocator() });
    defer zjolt.deinit();
    const sphere = try zjolt.Shape.initSphere(0.5, .{});
    defer sphere.release();
    var world: World = try .init();
    defer world.deinit();
    const bodies = world.system.bodies();
    const batch = world.system.batch();
    var ids: [3]zjolt.BodyId = undefined;
    for (&ids) |*id| id.* = try bodies.create(.{ .shape = sphere, .object_layer = Layers.moving });

    // The two lists of the result, then each of the three handles. Before the
    // handles the call takes two lists of its own from the same memory.
    for (0..2) |allowed| {
        var failing: std.testing.FailingAllocator = .init(std.testing.allocator, .{ .fail_index = allowed });
        try std.testing.expectError(error.OutOfMemory, batch.unassignIds(failing.allocator(), &ids));
    }
    for (2..5) |allowed| {
        jolt_memory.fail_index = jolt_memory.alloc_index + allowed;
        defer jolt_memory.fail_index = std.math.maxInt(usize);
        try std.testing.expectError(error.OutOfMemory, batch.unassignIds(std.testing.allocator, &ids));
    }
    for (ids) |id| try bodies.setObjectLayer(id, Layers.moving);

    const loose = try batch.unassignIds(std.testing.allocator, &ids);
    defer std.testing.allocator.free(loose);
    for (loose) |body| try body.?.destroy();
}

//=============================================================================
// Object layers
//=============================================================================

/// Two object layers, each its own broad-phase layer, and nothing said about
/// any other, as a host's table is that is an array.
const TwoLayers = struct {
    pub const broadPhaseLayerCount = Layers.broadPhaseLayerCount;
    pub const objectCanCollideWithBroadPhase = Layers.objectCanCollideWithBroadPhase;
    pub const objectsCanCollide = Layers.objectsCanCollide;

    pub fn broadPhaseLayerFor(layer: zjolt.ObjectLayer) zjolt.BroadPhaseLayer {
        return @truncate(layer);
    }
};

test "an object layer that the host's table does not place is refused at every door" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();
    const system = try zjolt.PhysicsSystem.init(.{
        .layers = zjolt.layersFromType(TwoLayers),
        .max_bodies = 64,
    });
    defer system.deinit();
    const bodies = system.bodies();
    const sphere = try zjolt.Shape.initSphere(0.5, .{});
    defer sphere.release();
    const cloth = try buildGrid(3);
    defer cloth.release();
    cloth.optimize();

    const refused = error.InvalidArgument;
    // The first past the table, and Jolt's own "no layer".
    for ([_]zjolt.ObjectLayer{ 2, std.math.maxInt(zjolt.ObjectLayer) }) |layer| {
        const ball: zjolt.BodyDesc = .{ .shape = sphere, .object_layer = layer };
        try std.testing.expectError(refused, bodies.create(ball));
        try std.testing.expectError(refused, bodies.createAndAdd(ball, .activate));
        try std.testing.expectError(refused, bodies.createWithId(ball, 7));
        try std.testing.expectError(refused, softbody.create(system, .{
            .shared_settings = cloth,
            .object_layer = layer,
        }));
        try std.testing.expectError(refused, zjolt.Character.init(system, .{
            .shape = sphere,
            .inner_body_shape = sphere,
            .inner_body_layer = layer,
        }));
        try std.testing.expectError(refused, zjolt.RigidCharacter.init(system, .{
            .shape = sphere,
            .layer = layer,
        }));

        const scene: zjolt.Scene = try .init();
        defer scene.release();
        // "No layer" is wrong for any world, so a scene does not take it.
        if (scene.addBody(ball)) |_| {
            try std.testing.expectError(refused, scene.createBodies(system));
        } else |e| {
            try std.testing.expectEqual(refused, e);
            try std.testing.expectEqual(std.math.maxInt(zjolt.ObjectLayer), layer);
        }
    }
    try std.testing.expectEqual(@as(u32, 0), system.numBodies());

    const ball = try bodies.createAndAdd(.{ .shape = sphere, .object_layer = Layers.moving }, .activate);
    try std.testing.expectError(refused, bodies.setObjectLayer(ball, 2));
    try std.testing.expectEqual(Layers.moving, bodies.getObjectLayer(ball));
    try bodies.setObjectLayer(ball, Layers.static);
    bodies.destroy(ball);
    try std.testing.expectError(error.BodyNotFound, bodies.setObjectLayer(ball, Layers.moving));

    const walker: zjolt.RigidCharacter = try .init(system, .{ .shape = sphere, .layer = Layers.moving });
    defer walker.deinit();
    try std.testing.expectError(refused, walker.setLayer(2));
    try walker.setLayer(Layers.static);

    // A ragdoll's parts go in as its settings have them.
    var one: zjolt.PhysicsSystem = try .init(.{
        .layers = zjolt.layersFromType(OneLayer),
        .max_bodies = 64,
    });
    defer one.deinit();
    var chain: Chain = try .build(.dynamic);
    defer chain.deinit();
    try std.testing.expectError(refused, chain.settings.createRagdoll(one, .init(1), 0));
}

const OneLayer = struct {
    pub const broadPhaseLayerFor = TwoLayers.broadPhaseLayerFor;
    pub const objectCanCollideWithBroadPhase = Layers.objectCanCollideWithBroadPhase;
    pub const objectsCanCollide = Layers.objectsCanCollide;

    pub fn broadPhaseLayerCount() u32 {
        return 1;
    }
};

//=============================================================================
// Systems
//=============================================================================

test "a system with a limit that Jolt cannot hold is refused" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();
    const layers = zjolt.layersFromType(Layers);
    const most = std.math.maxInt(u32);
    for ([_]zjolt.PhysicsSystem.Options{
        .{ .layers = layers, .max_bodies = most },
        .{ .layers = layers, .max_body_pairs = most },
        .{ .layers = layers, .max_contact_constraints = most },
        .{ .layers = layers, .temp_allocator_size = most + 4097 },
    }) |opts| try std.testing.expectError(error.InvalidArgument, zjolt.PhysicsSystem.init(opts));
}

//=============================================================================
// Job systems
//=============================================================================

/// Says it has `threads` of them, and runs each job where it is queued.
const CountedJobs = struct {
    threads: u32,
    count: u32 = 0,

    pub fn getMaxConcurrency(self: *CountedJobs) u32 {
        return self.threads;
    }

    pub fn queueJob(self: *CountedJobs, job: zjolt.JobSystem.Job) void {
        self.count += 1;
        job.run();
        job.release();
    }

    pub fn queueJobs(self: *CountedJobs, jobs: []const zjolt.JobSystem.Job) void {
        for (jobs) |job| self.queueJob(job);
    }
};

/// Balls far enough apart to fall alone, many enough to take every kind of job
/// as often as it can be taken, and fast enough to be cast.
fn fillWithBalls(scene: *const Scene) !void {
    for (0..900) |i| {
        _ = try scene.bodies().createAndAdd(.{
            .shape = scene.sphere,
            .object_layer = Layers.moving,
            .position = zjolt.rvec3(@floatFromInt(i % 30), 1, @floatFromInt(i / 30)),
            .linear_velocity = zjolt.vec3(0, -200, 0),
            .motion_quality = .linear_cast,
        }, .activate);
    }
}

test "a job system that no step fits is refused where it is made" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();
    const refused = error.InvalidArgument;

    for ([_]u32{ 0, 1, 16, (1 << 31) + 1, std.math.maxInt(u32) }) |max_jobs|
        try std.testing.expectError(refused, zjolt.JobSystem.initSingleThreaded(max_jobs));
    try std.testing.expectError(refused, zjolt.JobSystem.initThreadPool(.{ .max_jobs = 8, .num_threads = 2 }));
    try std.testing.expectError(refused, zjolt.JobSystem.initThreadPool(.{ .max_barriers = 0 }));

    const pool = try zjolt.JobSystem.initThreadPool(.{ .max_jobs = 32, .num_threads = 2 });
    defer pool.deinit();
    try std.testing.expectError(refused, pool.setNumThreads(3));
    try pool.setNumThreads(1);
}

test "a number of jobs that is no power of two is rounded up to one" {
    var scene: Scene = try .init();
    defer scene.deinit();
    try fillWithBalls(&scene);

    // Jolt finds a job by the bits of its index, and 33 of them mix it up. The
    // step takes more than that, and no more than the 64 there are.
    const single = try zjolt.JobSystem.initSingleThreaded(33);
    defer single.deinit();
    const pool = try zjolt.JobSystem.initThreadPool(.{ .max_jobs = 33, .num_threads = 2 });
    defer pool.deinit();
    for ([_]zjolt.JobSystem{ single, pool }) |jobs| {
        for (0..10) |_| _ = try scene.world.system.step(1.0 / 60.0, 1, jobs);
    }
}

test "a step that its job system has too few jobs for is refused" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const system = scene.world.system;

    const few = try zjolt.JobSystem.initThreadPool(.{ .max_jobs = 32, .num_threads = 2 });
    defer few.deinit();
    const enough = try zjolt.JobSystem.initThreadPool(.{ .max_jobs = 64, .num_threads = 2 });
    defer enough.deinit();

    // What is in the world decides how many jobs a step has.
    _ = try system.step(1.0 / 60.0, 1, few);
    try fillWithBalls(&scene);
    try std.testing.expectError(error.InvalidArgument, system.step(1.0 / 60.0, 1, few));
    for (0..10) |_| _ = try system.step(1.0 / 60.0, 1, enough);

    try std.testing.expectError(error.InvalidArgument, system.step(1.0 / 60.0, 3, enough));
    try std.testing.expectError(error.InvalidArgument, system.step(1.0 / 60.0, 1000, scene.world.jobs));
}

test "a collision step takes no more jobs than the docs say" {
    for ([_]u32{ 0, 1, 2, 4, 32 }) |threads| {
        var scene: Scene = try .init();
        defer scene.deinit();
        try fillWithBalls(&scene);

        var counted: CountedJobs = .{ .threads = threads };
        const jobs = try zjolt.JobSystem.initHost(CountedJobs, &counted, 1);
        defer jobs.deinit();
        for (0..10) |_| {
            counted.count = 0;
            _ = try scene.world.system.step(1.0 / 60.0, 1, jobs);
            try std.testing.expect(counted.count > 0);
            try std.testing.expect(counted.count <= 12 + 12 * @max(threads, 1));
        }
    }
}

test "a step of many collision steps has the jobs for all of them" {
    for ([_]u32{ 1, 4 }) |threads| {
        var scene: Scene = try .init();
        defer scene.deinit();
        try fillWithBalls(&scene);
        var counted: CountedJobs = .{ .threads = threads };
        const jobs = try zjolt.JobSystem.initHost(CountedJobs, &counted, 1);
        defer jobs.deinit();
        for (1..17) |collision_steps| {
            counted.count = 0;
            _ = try scene.world.system.step(1.0 / 60.0, @intCast(collision_steps), jobs);
            try std.testing.expect(counted.count <= collision_steps * (12 + 12 * threads));
        }
    }
    if (builtin.single_threaded) return;

    // All of them live until the last one is done, and a pool that has too few
    // waits for one for ever.
    var scene: Scene = try .init();
    defer scene.deinit();
    try fillWithBalls(&scene);
    const pool = try zjolt.JobSystem.initThreadPool(.{ .max_jobs = 256, .num_threads = 3 });
    defer pool.deinit();
    const fits = 255 / (12 + 12 * 4);
    for (1..fits + 1) |collision_steps|
        _ = try scene.world.system.step(1.0 / 60.0, @intCast(collision_steps), pool);
    for ([_]i32{ 7, 8, 9, 16 }) |collision_steps|
        try std.testing.expectError(error.InvalidArgument, scene.world.system.step(1.0 / 60.0, collision_steps, pool));
}

test "more worlds than barriers step or are refused, and none hangs" {
    if (builtin.single_threaded) return error.SkipZigTest;
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();
    const jobs = try zjolt.JobSystem.initThreadPool(.{ .max_barriers = 1, .num_threads = 2 });
    defer jobs.deinit();

    var wrong: std.atomic.Value(u32) = .init(0);
    const Steps = struct {
        fn run(system: zjolt.PhysicsSystem, pool: zjolt.JobSystem, failures: *std.atomic.Value(u32)) void {
            for (0..100) |_| {
                _ = system.step(1.0 / 60.0, 1, pool) catch |failure| {
                    if (failure != error.InvalidArgument) _ = failures.fetchAdd(1, .monotonic);
                };
            }
        }
    };

    var worlds: [4]World = undefined;
    var made: usize = 0;
    defer for (worlds[0..made]) |*world| world.deinit();
    while (made < worlds.len) : (made += 1) worlds[made] = try .init();

    var threads: [worlds.len]std.Thread = undefined;
    var started: usize = 0;
    {
        defer for (threads[0..started]) |thread| thread.join();
        for (&worlds, &threads) |*world, *thread| {
            thread.* = try .spawn(.{}, Steps.run, .{ world.system, jobs, &wrong });
            started += 1;
        }
    }
    try std.testing.expectEqual(@as(u32, 0), wrong.load(.monotonic));

    // The refused steps left nothing taken.
    for (&worlds) |*world| _ = try world.system.step(1.0 / 60.0, 1, jobs);
}

//=============================================================================
// Listeners
//=============================================================================

test "a step listener is attached once, and detached it is called no more" {
    var scene: Scene = try .init();
    defer scene.deinit();
    const system = scene.world.system;
    try scene.bodies().add(try scene.ball(5, .dynamic), .activate);

    const Counter = struct {
        calls: u32 = 0,

        pub fn onStep(self: *@This(), _: *const zjolt.StepListenerContext) void {
            self.calls += 1;
        }
    };
    var counter: Counter = .{};
    var listener: zjolt.StepListener(Counter) = .init(&counter);
    try listener.detach(system);

    try listener.attach(system);
    try std.testing.expectError(error.InvalidArgument, listener.attach(system));
    _ = try system.step(1.0 / 60.0, 1, scene.world.jobs);
    try std.testing.expectEqual(@as(u32, 1), counter.calls);

    try listener.detach(system);
    try listener.detach(system);
    _ = try system.step(1.0 / 60.0, 1, scene.world.jobs);
    try std.testing.expectEqual(@as(u32, 1), counter.calls);

    try listener.attach(system);
    _ = try system.step(1.0 / 60.0, 1, scene.world.jobs);
    try std.testing.expectEqual(@as(u32, 2), counter.calls);
    try listener.detach(system);
}
