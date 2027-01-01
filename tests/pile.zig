//! A pile of boxes and capsules falls over, and the bytes of its state after two
//! seconds go to stdout. tests/two_processors.zig compares those of two builds.

const std = @import("std");
const zjolt = @import("zjolt");

const Layers = struct {
    pub fn broadPhaseLayerCount() u32 {
        return 2;
    }
    pub fn broadPhaseLayerFor(layer: zjolt.ObjectLayer) zjolt.BroadPhaseLayer {
        return @intCast(layer);
    }
    pub fn objectCanCollideWithBroadPhase(object: zjolt.ObjectLayer, broad: zjolt.BroadPhaseLayer) bool {
        return object == 1 or broad == 1;
    }
    pub fn objectsCanCollide(a: zjolt.ObjectLayer, b: zjolt.ObjectLayer) bool {
        return a == 1 or b == 1;
    }
};

pub fn main(init: std.process.Init) !void {
    try zjolt.init(.{ .allocator = init.gpa });
    defer zjolt.deinit();
    const jobs = try zjolt.JobSystem.initSingleThreaded(2048);
    defer jobs.deinit();
    const system = try zjolt.PhysicsSystem.init(.{ .layers = zjolt.layersFromType(Layers) });
    defer system.deinit();
    const bodies = system.bodies();

    const floor = try zjolt.Shape.initBox(.{ .x = 50, .y = 1, .z = 50 }, .{});
    defer floor.release();
    _ = try bodies.createAndAdd(.{ .shape = floor, .object_layer = 0, .motion_type = .static, .position = zjolt.rvec3(0, -1, 0) }, .dont_activate);

    const box = try zjolt.Shape.initBox(.{ .x = 0.5, .y = 0.3, .z = 0.4 }, .{});
    defer box.release();
    const capsule = try zjolt.Shape.initCapsule(0.4, 0.3, .{});
    defer capsule.release();
    for (0..96) |i| {
        const column: f32 = @floatFromInt(i % 4);
        const row: f32 = @floatFromInt(i / 4);
        _ = try bodies.createAndAdd(.{
            .shape = if (i % 3 == 0) capsule else box,
            .object_layer = 1,
            .position = zjolt.rvec3(1.1 * column + 0.13 * row, 0.5 + 0.9 * row, 0.07 * row * column),
            .angular_velocity = .{ .x = 0.3 * column, .y = 0.1 * row, .z = -0.2 },
        }, .activate);
    }

    for (0..120) |_| _ = try system.step(1.0 / 60.0, 1, jobs);

    const state = try system.state().saveAlloc(init.gpa, .{ .state = .all });
    defer init.gpa.free(state);
    var stdout = std.Io.File.stdout().writerStreaming(init.io, &.{});
    try stdout.interface.writeAll(state);
}
