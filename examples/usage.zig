//! zjolt usage: a ball falls for a second in a world that holds nothing else.
//! The block below is README.md's, whole; the tests build it, run it and
//! compare what it prints.

// --- README:usage ---
const std = @import("std");
const zjolt = @import("zjolt");

const Layers = struct { // 0 is what never moves, 1 is what does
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
    const jobs = try zjolt.JobSystem.initThreadPool(.{});
    defer jobs.deinit();
    const system = try zjolt.PhysicsSystem.init(.{ .layers = zjolt.layersFromType(Layers) });
    defer system.deinit();
    const shape = try zjolt.Shape.initSphere(0.5, .{});
    defer shape.release();
    const ball = try system.bodies().createAndAdd(.{ .shape = shape, .object_layer = 1, .position = zjolt.rvec3(0, 10, 0) }, .activate);
    for (0..60) |_| _ = try system.step(1.0 / 60.0, 1, jobs);
    var stdout = std.Io.File.stdout().writerStreaming(init.io, &.{});
    try stdout.interface.print("a second later the ball is at y {d:.1}\n", .{system.bodies().getTransform(ball).position.y});
}
// --- README:usage ---
