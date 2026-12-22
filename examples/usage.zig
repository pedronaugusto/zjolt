//! The README's Usage section, as a program that has to compile and run: a
//! ball dropped into a world of one gravity and no floor. The tests build and
//! run this, and the docs check holds README.md's block to the marked region.

const std = @import("std");
const zjolt = @import("zjolt");

/// Which layers exist, and what collides with what: plain Zig functions,
/// which `zjolt.layersFromType` turns into Jolt's three layer interfaces.
const Layers = struct {
    pub const static: zjolt.ObjectLayer = 0;
    pub const moving: zjolt.ObjectLayer = 1;

    pub const bp_static: zjolt.BroadPhaseLayer = 0;
    pub const bp_moving: zjolt.BroadPhaseLayer = 1;

    pub fn broadPhaseLayerCount() u32 {
        return 2;
    }

    pub fn broadPhaseLayerFor(layer: zjolt.ObjectLayer) zjolt.BroadPhaseLayer {
        return if (layer == static) bp_static else bp_moving;
    }

    pub fn objectCanCollideWithBroadPhase(
        object: zjolt.ObjectLayer,
        broad: zjolt.BroadPhaseLayer,
    ) bool {
        return if (object == static) broad == bp_moving else true;
    }

    pub fn objectsCanCollide(a: zjolt.ObjectLayer, b: zjolt.ObjectLayer) bool {
        return if (a == static) b == moving else true;
    }
};

pub fn main(init: std.process.Init) !void {
    const gpa = init.gpa;

    // --- README:usage ---
    try zjolt.init(.{ .allocator = gpa });
    defer zjolt.deinit();

    const jobs = try zjolt.JobSystem.initThreadPool(.{});
    defer jobs.deinit();

    const system = try zjolt.PhysicsSystem.init(.{ .layers = zjolt.layersFromType(Layers) });
    defer system.deinit();

    const shape = try zjolt.Shape.initSphere(0.5, .{});
    defer shape.release();

    const ball = try system.bodies().createAndAdd(.{
        .shape = shape,
        .object_layer = Layers.moving,
        .position = zjolt.rvec3(0, 10, 0),
    }, .activate);

    // Per frame:
    var frame: usize = 0;
    while (frame < 60) : (frame += 1) {
        const update_error = try system.step(1.0 / 60.0, 1, jobs);
        if (update_error.contact_constraints_full) return error.ContactConstraintsFull;
    }

    const transform = system.bodies().getTransform(ball);
    // --- README:usage ---

    // The ball began at y = 10, so falling is what says the library stepped.
    if (!(transform.position.y < 10)) return error.BallDidNotFall;
}
