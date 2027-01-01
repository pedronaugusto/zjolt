//! What an ordinary call does to a body, a ragdoll, a character or a job
//! system that is not in the state the call needs: an id whose body is gone, a
//! body added twice, one used before it is in the simulation. Jolt asserts
//! most of these, and where assertions are off writes through a freed pointer.
//! Here each is a returned error or nothing at all, as its entry point says.

const std = @import("std");
const zjolt = @import("zjolt.zig");
const fixture = @import("integration_test.zig");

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
    bodies.add(first, .activate);
    bodies.destroy(first);
    bodies.destroy(first);

    const second = try scene.ball(5, .dynamic);
    bodies.add(second, .activate);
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
