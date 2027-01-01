//! What a system answers to a call that comes while it steps.

const std = @import("std");
const builtin = @import("builtin");
const zjolt = @import("zjolt.zig");
const fixture = @import("integration_test.zig");

const Layers = fixture.Layers;
const World = fixture.World;

test "a system is stepped by one thread at a time" {
    if (builtin.single_threaded) return error.SkipZigTest;
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();
    const sphere = try zjolt.Shape.initSphere(0.5, .{});
    defer sphere.release();
    var world: World = try .init();
    defer world.deinit();
    for (0..200) |i| _ = try world.system.bodies().createAndAdd(.{
        .shape = sphere,
        .object_layer = Layers.moving,
        .position = zjolt.rvec3(@floatFromInt(i % 20), @floatFromInt(1 + i / 20), 0),
    }, .activate);
    const jobs = try zjolt.JobSystem.initThreadPool(.{ .num_threads = 2 });
    defer jobs.deinit();

    const Stepper = struct {
        done: std.atomic.Value(u32) = .init(0),
        refused: std.atomic.Value(u32) = .init(0),
        wrong: std.atomic.Value(u32) = .init(0),

        fn run(self: *@This(), system: zjolt.PhysicsSystem, on: zjolt.JobSystem) void {
            for (0..300) |_| {
                const result = system.step(1.0 / 60.0, 1, on);
                const counter = if (result) |_| &self.done else |failure| switch (failure) {
                    error.InvalidArgument => &self.refused,
                    else => &self.wrong,
                };
                _ = counter.fetchAdd(1, .monotonic);
            }
        }
    };
    var stepper: Stepper = .{};
    var threads: [3]std.Thread = undefined;
    var started: usize = 0;
    {
        defer for (threads[0..started]) |thread| thread.join();
        for (&threads) |*thread| {
            thread.* = try .spawn(.{}, Stepper.run, .{ &stepper, world.system, jobs });
            started += 1;
        }
    }
    try std.testing.expectEqual(@as(u32, 0), stepper.wrong.load(.monotonic));
    try std.testing.expect(stepper.done.load(.monotonic) > 0);
    try std.testing.expect(stepper.refused.load(.monotonic) > 0);
    _ = try world.system.step(1.0 / 60.0, 1, jobs);
}
