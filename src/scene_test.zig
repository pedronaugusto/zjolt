//! A scene saved and restored through each of its forms.

const std = @import("std");
const zjolt = @import("zjolt.zig");
const scene_file = @import("scene.zig");
const c = @import("c/scene.zig");
const err = @import("error.zig");
const body_mod = @import("body.zig");
const system_mod = @import("system.zig");
const stream_mod = @import("stream.zig");
const Scene = scene_file.Scene;

//=============================================================================
// Tests
//=============================================================================

const TestLayers = struct {
    pub const static: body_mod.ObjectLayer = 0;
    pub const moving: body_mod.ObjectLayer = 1;

    pub const bp_static: system_mod.BroadPhaseLayer = 0;
    pub const bp_moving: system_mod.BroadPhaseLayer = 1;

    pub fn broadPhaseLayerCount() u32 {
        return 2;
    }

    pub fn broadPhaseLayerFor(layer: body_mod.ObjectLayer) system_mod.BroadPhaseLayer {
        return if (layer == static) bp_static else bp_moving;
    }

    pub fn objectCanCollideWithBroadPhase(
        object: body_mod.ObjectLayer,
        broad: system_mod.BroadPhaseLayer,
    ) bool {
        return if (object == static) broad == bp_moving else true;
    }

    pub fn objectsCanCollide(a: body_mod.ObjectLayer, b: body_mod.ObjectLayer) bool {
        return if (a == static) b == moving else true;
    }
};

test "a scene survives a round trip through a buffer and back into a world" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const left = zjolt.rvec3(-1, 4, 0);
    const right = zjolt.rvec3(2, 4, 0);

    const shape = try zjolt.Shape.initBox(zjolt.vec3(0.25, 0.25, 0.25), .{});
    defer shape.release();

    // The scene is authored against a system that is then thrown away: it is
    // only there because a joint reaches a scene through a live constraint.
    const buffer = blk: {
        const authoring = try zjolt.PhysicsSystem.init(.{
            .layers = zjolt.layersFromType(TestLayers),
            .max_bodies = 64,
        });
        defer authoring.deinit();

        const scene = try Scene.init();
        defer scene.release();

        const bodies = authoring.bodies();
        const a = try bodies.createAndAdd(.{
            .shape = shape,
            .object_layer = TestLayers.moving,
            .position = left,
            .user_data = 0xA1,
        }, .activate);
        const b = try bodies.createAndAdd(.{
            .shape = shape,
            .object_layer = TestLayers.moving,
            .position = right,
            .user_data = 0xB2,
        }, .activate);

        try std.testing.expectEqual(@as(u32, 0), try scene.addBody(.{
            .shape = shape,
            .object_layer = TestLayers.moving,
            .position = left,
            .user_data = 0xA1,
        }));
        try std.testing.expectEqual(@as(u32, 1), try scene.addBody(.{
            .shape = shape,
            .object_layer = TestLayers.moving,
            .position = right,
            .user_data = 0xB2,
        }));

        const rod = try zjolt.Constraint.initDistance(authoring, a, b, .{
            .point1 = left,
            .point2 = right,
            .min_distance = 3,
            .max_distance = 3,
        });
        defer rod.release();
        try scene.addConstraint(rod, 0, 1);

        // A joint to itself is the mistake Jolt asserts on rather than
        // refusing, so it is refused here.
        try std.testing.expectError(
            err.Error.InvalidArgument,
            scene.addConstraint(rod, 1, 1),
        );

        break :blk try scene.saveAlloc(std.testing.allocator);
    };
    defer std.testing.allocator.free(buffer);

    const loaded = try Scene.restore(buffer);
    defer loaded.release();

    try std.testing.expectEqual(@as(u32, 2), loaded.bodyCount());
    try std.testing.expectEqual(@as(u32, 0), loaded.softBodyCount());
    try std.testing.expectEqual(@as(u32, 1), loaded.constraintCount());

    const restored_desc = try loaded.body(1);
    // Pinned rather than assumed: Jolt does not write a rigid body's user data
    // (it does write a soft body's), so this is 0 and not 0xB2. A Jolt upgrade
    // that starts saving it should fail here and be documented, not silently
    // change what a level carries.
    try std.testing.expectEqual(@as(u64, 0), restored_desc.user_data);
    try std.testing.expectApproxEqAbs(
        @as(f64, @floatCast(right.x)),
        @as(f64, @floatCast(restored_desc.position.x)),
        1e-4,
    );

    const joint = try loaded.constraint(0);
    try std.testing.expectEqual(@as(u32, 0), joint.body1);
    try std.testing.expectEqual(@as(u32, 1), joint.body2);
    try std.testing.expect(joint.enabled);

    // And it becomes a world again, with the bodies where they were.
    const system = try zjolt.PhysicsSystem.init(.{
        .layers = zjolt.layersFromType(TestLayers),
        .max_bodies = 64,
    });
    defer system.deinit();

    try loaded.createBodies(system);
    try std.testing.expectEqual(@as(u32, 2), system.numBodies());
    try std.testing.expectEqual(@as(u32, 1), zjolt.constraintCount(system));

    var ids: [4]zjolt.BodyId = undefined;
    const created = try system.getBodies(&ids);
    try std.testing.expectEqual(@as(usize, 2), created.len);

    const bodies = system.bodies();
    const expected_positions = [_]zjolt.RVec3{ left, right };
    for (created, &expected_positions) |id, expected| {
        const position = bodies.getPosition(id);
        try std.testing.expectApproxEqAbs(
            @as(f64, @floatCast(expected.x)),
            @as(f64, @floatCast(position.x)),
            1e-3,
        );
        try std.testing.expectApproxEqAbs(
            @as(f64, @floatCast(expected.y)),
            @as(f64, @floatCast(position.y)),
            1e-3,
        );
    }

    // Capturing the world back into a scene agrees with what was stamped out
    // of it, which is the one thing that says the two directions match.
    const captured = try Scene.init();
    defer captured.release();
    try captured.captureFrom(system);
    try std.testing.expectEqual(@as(u32, 2), captured.bodyCount());
    try std.testing.expectEqual(@as(u32, 1), captured.constraintCount());
}

test "a scene's text object stream is diffable text, and its scalar fields round-trip through a host stream" {
    if (!zjolt.options.object_stream) return error.SkipZigTest;

    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const shape = try zjolt.Shape.initBox(zjolt.vec3(0.25, 0.25, 0.25), .{});
    defer shape.release();

    const scene = try Scene.init();
    defer scene.release();
    _ = try scene.addBody(.{
        .shape = shape,
        .object_layer = TestLayers.moving,
        .position = zjolt.rvec3(1, 2, 3),
    });

    var stream_buffer: [1 << 16]u8 = undefined;
    var writer: stream_mod.BufferWriter = .{ .buffer = &stream_buffer };
    try scene.saveObjectStream(.text, stream_mod.hostStream(stream_mod.BufferWriter, &writer));
    const text = writer.slice();

    // The point of the text form: every field is written by name rather than
    // packed, which is what makes it something a person can open and diff —
    // `Scene.save`'s checksummed binary payload has no equivalent at any
    // setting. "mPosition" is the exact attribute name
    // `JPH_ADD_ATTRIBUTE(BodyCreationSettings, mPosition)` registers.
    try std.testing.expect(std.mem.find(u8, text, "mPosition") != null);

    var reader: stream_mod.BufferReader = .{ .buffer = text };
    const loaded = try Scene.restoreObjectStream(stream_mod.hostStream(stream_mod.BufferReader, &reader));
    defer loaded.release();
    try std.testing.expectEqual(@as(u32, 1), loaded.bodyCount());

    // A rigid body's SHAPE does not survive this round trip — Jolt's own
    // registration, not a gap here: the object stream serialises only
    // `BodyCreationSettings::mShape` (unbuilt ShapeSettings), and this ABI
    // always builds from `mShapePtr`, documented upstream as "cannot be
    // serialized". `body()` itself refuses a shapeless entry, so this reads
    // the raw descriptor to show what actually comes back.
    var raw: c.BodyDesc = undefined;
    try err.check(c.zjoltSceneGetBody(loaded.handle, 0, &raw));
    try std.testing.expect(raw.shape == null);
    try std.testing.expectApproxEqAbs(@as(f64, 1), @as(f64, @floatCast(raw.position.x)), 1e-3);
    try std.testing.expectApproxEqAbs(@as(f64, 2), @as(f64, @floatCast(raw.position.y)), 1e-3);
    try std.testing.expectApproxEqAbs(@as(f64, 3), @as(f64, @floatCast(raw.position.z)), 1e-3);
}

test "the object stream reports Unsupported without -Dobject_stream=true, not silently doing nothing" {
    if (zjolt.options.object_stream) return error.SkipZigTest;

    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const scene = try Scene.init();
    defer scene.release();

    var stream_buffer: [64]u8 = undefined;
    var writer: stream_mod.BufferWriter = .{ .buffer = &stream_buffer };
    try std.testing.expectError(
        err.Error.Unsupported,
        scene.saveObjectStream(.text, stream_mod.hostStream(stream_mod.BufferWriter, &writer)),
    );

    var reader: stream_mod.BufferReader = .{ .buffer = &stream_buffer };
    try std.testing.expectError(
        err.Error.Unsupported,
        Scene.restoreObjectStream(stream_mod.hostStream(stream_mod.BufferReader, &reader)),
    );
}
