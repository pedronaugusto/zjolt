//! Rollback: a world put back to an earlier frame and stepped again with the
//! same inputs has to arrive at the same bytes. Netcode that predicts and
//! corrects depends on exactly this, so what is compared is the whole saved
//! state of every frame, not a few positions within a tolerance.

const std = @import("std");
const zjolt = @import("zjolt.zig");
const fixture = @import("integration_test.zig");

const Layers = fixture.Layers;
const World = fixture.World;

const dt: f32 = 1.0 / 60.0;
const frame_count = 90;
/// How far each frame is rolled back before it is confirmed.
const window = 7;

/// What a match holds: a pyramid that is hit while it settles (contacts, warm
/// starting, sleeping), a jointed chain, a body with continuous collision and
/// a player.
const Match = struct {
    world: World,
    box: zjolt.Shape,
    ball: zjolt.Shape,
    capsule: zjolt.Shape,
    joints: [3]zjolt.Constraint,
    bullet: zjolt.BodyId,
    player: zjolt.Character,

    fn init() !Match {
        var world = try World.init();
        errdefer world.deinit();
        const bodies = world.system.bodies();

        const box = try zjolt.Shape.initBox(zjolt.vec3(0.5, 0.5, 0.5), .{});
        errdefer box.release();
        const ball = try zjolt.Shape.initSphere(0.25, .{});
        errdefer ball.release();
        const capsule = try zjolt.Shape.initCapsule(0.5, 0.3, .{});
        errdefer capsule.release();

        for (0..4) |row| {
            for (0..4 - row) |column| {
                const x: f32 = @floatFromInt(column);
                const y: f32 = @floatFromInt(row);
                _ = try bodies.createAndAdd(.{
                    .shape = box,
                    .object_layer = Layers.moving,
                    .position = zjolt.rvec3(x * 1.05 + y * 0.5, 0.6 + y * 1.1, 0),
                }, .activate);
            }
        }

        const bullet = try bodies.createAndAdd(.{
            .shape = ball,
            .object_layer = Layers.moving,
            .position = zjolt.rvec3(-6, 1.2, 0.1),
            .motion_quality = .linear_cast,
        }, .activate);

        var joints: [3]zjolt.Constraint = undefined;
        var made: usize = 0;
        errdefer for (joints[0..made]) |joint| joint.release();
        var previous = try bodies.createAndAdd(.{
            .shape = ball,
            .object_layer = Layers.moving,
            .position = zjolt.rvec3(0, 4, 5),
        }, .activate);
        for (&joints, 1..) |*joint, i| {
            const x: f32 = @floatFromInt(i);
            const link = try bodies.createAndAdd(.{
                .shape = ball,
                .object_layer = Layers.moving,
                .position = zjolt.rvec3(x, 4, 5),
            }, .activate);
            joint.* = try zjolt.Constraint.initPoint(world.system, previous, link, .{
                .point1 = zjolt.rvec3(x - 0.5, 4, 5),
                .point2 = zjolt.rvec3(x - 0.5, 4, 5),
            });
            made += 1;
            try joint.addTo(world.system);
            previous = link;
        }

        const player = try zjolt.Character.init(world.system, .{
            .shape = capsule,
            .position = zjolt.rvec3(-3, 0.9, 0),
        });

        return .{
            .world = world,
            .box = box,
            .ball = ball,
            .capsule = capsule,
            .joints = joints,
            .bullet = bullet,
            .player = player,
        };
    }

    fn deinit(self: *Match) void {
        self.player.deinit();
        for (self.joints) |joint| {
            joint.removeFrom(self.world.system) catch @panic("the joint is in the system");
            joint.release();
        }
        const world = &self.world;
        world.deinit();
        self.box.release();
        self.ball.release();
        self.capsule.release();
    }

    /// One frame. Everything it does follows from the frame's number and the
    /// state of the world, as a replayed input would.
    fn advance(self: *Match, frame: usize, jobs: zjolt.JobSystem) !void {
        const bodies = self.world.system.bodies();
        if (frame % 30 == 10) bodies.setLinearVelocity(self.bullet, zjolt.vec3(60, 2, 0));

        var velocity = self.player.getLinearVelocity();
        velocity.y = if (self.player.groundState() == .on_ground) 0 else velocity.y + zjolt.gravity_earth.y * dt;
        velocity.x = if (frame % 40 < 30) 3 else -2;
        self.player.setLinearVelocity(velocity);
        const settings = zjolt.defaultCharacterUpdateSettings();
        try self.player.update(dt, zjolt.gravity_earth, &settings, null);

        const update_error = try self.world.system.step(dt, 1, jobs);
        try std.testing.expectEqual(zjolt.UpdateError.none, update_error);
    }

    fn save(self: *Match, gpa: std.mem.Allocator) ![]u8 {
        return self.world.system.state().saveAlloc(gpa, .{
            .characters = .{ .characters = &.{self.player.handle} },
        });
    }

    fn restore(self: *Match, bytes: []const u8) !void {
        try self.world.system.state().restore(bytes, .{
            .characters = .{ .characters = &.{self.player.handle} },
        });
    }
};

/// Plays the match once without interruption, and keeps every frame's state.
/// Then plays it again on the same world, rolling every frame back `window`
/// frames before it is confirmed, and compares each state on every pass.
fn expectRollbackIsExact(jobs: zjolt.JobSystem) !void {
    var arena: std.heap.ArenaAllocator = .init(std.testing.allocator);
    defer arena.deinit();
    const gpa = arena.allocator();

    var match = try Match.init();
    defer match.deinit();

    // states[n] is the world before frame n.
    var states: [frame_count + 1][]u8 = undefined;
    states[0] = try match.save(gpa);
    for (0..frame_count) |frame| {
        try match.advance(frame, jobs);
        states[frame + 1] = try match.save(gpa);
    }

    try match.restore(states[0]);
    for (0..frame_count) |frame| {
        try match.advance(frame, jobs);
        const back = frame + 1 -| window;
        try match.restore(states[back]);
        for (back..frame + 1) |again| {
            try match.advance(again, jobs);
            const now = try match.save(std.testing.allocator);
            defer std.testing.allocator.free(now);
            const divergence = try zjolt.compareState(states[again + 1], now);
            if (divergence.diverged) {
                std.log.err("frame {d}, rolled back from {d} to {d}, differs from byte {d}", .{
                    again, frame, back, divergence.offset,
                });
                return error.TestUnexpectedResult;
            }
        }
    }

    // The match did something: bodies in contact that never moved would pass
    // everything above.
    try std.testing.expect((try zjolt.compareState(states[0], states[frame_count])).diverged);
}

test "rolling back and stepping again reproduces every frame bit for bit" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();
    const jobs = try zjolt.JobSystem.initSingleThreaded(zjolt.c.core.max_physics_jobs);
    defer jobs.deinit();
    try expectRollbackIsExact(jobs);
}

test "rolling back is as exact when a thread pool steps the world" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();
    const jobs = try zjolt.JobSystem.initThreadPool(.{ .num_threads = 4 });
    defer jobs.deinit();
    try expectRollbackIsExact(jobs);
}
