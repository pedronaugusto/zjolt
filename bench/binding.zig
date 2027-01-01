//! Each binding against the same work written in C++ against Jolt
//! (bench/baseline.cpp), measured through shakedown in ReleaseFast, so what
//! the boundary and the Zig layer cost is a number. Timings are evidence,
//! never a correctness gate; `--smoke` runs each row once.
const std = @import("std");
const shakedown = @import("shakedown");
const zjolt = @import("zjolt");
const baseline = @import("baseline");
const provenance = @import("preflight_bench_options");

/// The world: a pyramid of boxes this many wide at its foot, on a floor.
const pyramid_rows = 20;
const box_count = pyramid_rows * (pyramid_rows + 1) / 2;
const frame = 1.0 / 60.0;
/// The frames one sample steps: the pyramid settling, from the same start.
const step_frames = 60;
const ray_count = 64;

const Failed = error{Failed};

const Layers = struct {
    pub const static: zjolt.ObjectLayer = 0;
    pub const moving: zjolt.ObjectLayer = 1;

    pub fn broadPhaseLayerCount() u32 {
        return 2;
    }

    pub fn broadPhaseLayerFor(layer: zjolt.ObjectLayer) zjolt.BroadPhaseLayer {
        return @intCast(layer);
    }

    pub fn objectCanCollideWithBroadPhase(object: zjolt.ObjectLayer, broad: zjolt.BroadPhaseLayer) bool {
        return object == moving or broad == moving;
    }

    pub fn objectsCanCollide(a: zjolt.ObjectLayer, b: zjolt.ObjectLayer) bool {
        return a == moving or b == moving;
    }
};

const World = struct {
    system: zjolt.PhysicsSystem,
    jobs: zjolt.JobSystem,
    boxes: [box_count]zjolt.BodyId,

    fn init() !World {
        const jobs = try zjolt.JobSystem.initSingleThreaded(zjolt.c.core.max_physics_jobs);
        errdefer jobs.deinit();
        const system = try zjolt.PhysicsSystem.init(.{ .layers = zjolt.layersFromType(Layers), .max_bodies = 1024 });
        errdefer system.deinit();
        const bodies = system.bodies();
        const floor = try zjolt.Shape.initBox(zjolt.vec3(200, 0.5, 200), .{ .convex_radius = 0.05 });
        defer floor.release();
        _ = try bodies.createAndAdd(.{
            .shape = floor,
            .object_layer = Layers.static,
            .motion_type = .static,
            .position = zjolt.rvec3(0, -0.5, 0),
        }, .dont_activate);
        const box = try zjolt.Shape.initBox(zjolt.vec3(0.5, 0.5, 0.5), .{ .convex_radius = 0.05 });
        defer box.release();
        var world: World = .{ .system = system, .jobs = jobs, .boxes = undefined };
        var made: usize = 0;
        for (0..pyramid_rows) |row| for (0..pyramid_rows - row) |column| {
            const x: f32 = @floatFromInt(column);
            const y: f32 = @floatFromInt(row);
            world.boxes[made] = try bodies.createAndAdd(.{
                .shape = box,
                .object_layer = Layers.moving,
                .position = zjolt.rvec3(x * 1.05 + y * 0.525, 0.55 + y * 1.05, 0),
            }, .activate);
            made += 1;
        };
        system.optimizeBroadPhase();
        return world;
    }

    fn deinit(world: World) void {
        world.system.deinit();
        world.jobs.deinit();
    }
};

const Context = struct {
    /// What the step rows build anew for every sample.
    fresh: World = undefined,
    fresh_c: *anyopaque = undefined,
    /// What the rest read: the pyramid after a second.
    settled: World,
    settled_c: *anyopaque,
    /// What the rows that write to a body write to: the same boxes, never
    /// stepped again, so no other row reads what these leave behind.
    pushed: World,
    pushed_c: *anyopaque,
    rays: [ray_count][3]f32,
    state: []u8,

    fn openZig(c: *Context) Failed!void {
        c.fresh = World.init() catch return error.Failed;
    }

    fn closeZig(c: *Context) Failed!void {
        c.fresh.deinit();
    }

    fn openC(c: *Context) Failed!void {
        c.fresh_c = baseline.zjolt_baseline_open(pyramid_rows) orelse return error.Failed;
    }

    fn closeC(c: *Context) Failed!void {
        baseline.zjolt_baseline_close(c.fresh_c);
    }

    fn stepZig(c: *Context, n: u64) Failed!void {
        for (0..n) |_| {
            const result = c.fresh.system.step(frame, 1, c.fresh.jobs) catch return error.Failed;
            if (result != zjolt.UpdateError.none) return error.Failed;
        }
    }

    fn stepC(c: *Context, n: u64) Failed!void {
        if (baseline.zjolt_baseline_step(c.fresh_c, frame, n) != 0) return error.Failed;
    }

    fn raycastZig(c: *Context, n: u64) Failed!void {
        const queries = c.settled.system.queries();
        var hits: u64 = 0;
        for (0..n) |i| {
            const at = c.rays[i % ray_count];
            const hit = queries.castRayClosest(zjolt.rvec3(at[0], at[1], at[2]), zjolt.vec3(0, -100, 0), null, null) catch return error.Failed;
            hits += @intFromBool(hit != null);
        }
        if (hits != n) return error.Failed;
    }

    fn raycastC(c: *Context, n: u64) Failed!void {
        if (baseline.zjolt_baseline_raycast(c.settled_c, &c.rays, ray_count, n) != n) return error.Failed;
    }

    fn positionZig(c: *Context, n: u64) Failed!void {
        const bodies = c.settled.system.bodies();
        var sum: f32 = 0;
        for (0..n) |i| sum += @floatCast(bodies.getPosition(c.settled.boxes[i % box_count]).y);
        std.mem.doNotOptimizeAway(sum);
    }

    fn positionC(c: *Context, n: u64) Failed!void {
        std.mem.doNotOptimizeAway(baseline.zjolt_baseline_position(c.settled_c, n));
    }

    fn rotationZig(c: *Context, n: u64) Failed!void {
        const bodies = c.settled.system.bodies();
        var sum: f32 = 0;
        for (0..n) |i| sum += bodies.getRotation(c.settled.boxes[i % box_count]).w;
        std.mem.doNotOptimizeAway(sum);
    }

    fn rotationC(c: *Context, n: u64) Failed!void {
        std.mem.doNotOptimizeAway(baseline.zjolt_baseline_rotation(c.settled_c, n));
    }

    fn velocityZig(c: *Context, n: u64) Failed!void {
        const bodies = c.settled.system.bodies();
        var sum: f32 = 0;
        for (0..n) |i| sum += bodies.getLinearVelocity(c.settled.boxes[i % box_count]).y;
        std.mem.doNotOptimizeAway(sum);
    }

    fn velocityC(c: *Context, n: u64) Failed!void {
        std.mem.doNotOptimizeAway(baseline.zjolt_baseline_velocity(c.settled_c, n));
    }

    fn setVelocityZig(c: *Context, n: u64) Failed!void {
        const bodies = c.pushed.system.bodies();
        for (0..n) |i| bodies.setLinearVelocity(c.pushed.boxes[i % box_count], zjolt.vec3(0, sign(i), 0));
    }

    fn setVelocityC(c: *Context, n: u64) Failed!void {
        baseline.zjolt_baseline_set_velocity(c.pushed_c, n);
    }

    fn impulseZig(c: *Context, n: u64) Failed!void {
        const bodies = c.pushed.system.bodies();
        for (0..n) |i| bodies.addImpulse(c.pushed.boxes[i % box_count], zjolt.vec3(0, sign(i), 0));
    }

    fn impulseC(c: *Context, n: u64) Failed!void {
        baseline.zjolt_baseline_impulse(c.pushed_c, n);
    }

    /// One and minus one in turn, so what the writes add up to stays small.
    fn sign(i: usize) f32 {
        return if (i % 2 == 0) 1 else -1;
    }

    fn rollbackZig(c: *Context, n: u64) Failed!void {
        const state = c.settled.system.state();
        for (0..n) |_| {
            const saved = state.save(c.state, .{}) catch return error.Failed;
            state.restore(saved, .{}) catch return error.Failed;
        }
    }

    fn rollbackC(c: *Context, n: u64) Failed!void {
        if (!baseline.zjolt_baseline_rollback(c.settled_c, n)) return error.Failed;
    }
};

pub fn main(init: std.process.Init) !void {
    const gpa = init.gpa;
    const args = try init.minimal.args.toSlice(init.arena.allocator());
    const options = try shakedown.bench.Options.fromArguments(args[1..]);
    const metadata: shakedown.bench.Metadata = .{ .commit = provenance.commit };
    var stdout_buffer: [4096]u8 = undefined;
    var stdout = std.Io.File.stdout().writerStreaming(init.io, &stdout_buffer);
    const Row = shakedown.bench.Row(Context, Failed);

    try zjolt.init(.{ .allocator = gpa });
    defer zjolt.deinit();

    const settled = try World.init();
    defer settled.deinit();
    const settled_c = baseline.zjolt_baseline_open(pyramid_rows) orelse return error.BaselineOpen;
    defer baseline.zjolt_baseline_close(settled_c);
    for (0..step_frames) |_| _ = try settled.system.step(frame, 1, settled.jobs);
    if (baseline.zjolt_baseline_step(settled_c, frame, step_frames) != 0) return error.BaselineStep;
    const pushed = try World.init();
    defer pushed.deinit();
    const pushed_c = baseline.zjolt_baseline_open(pyramid_rows) orelse return error.BaselineOpen;
    defer baseline.zjolt_baseline_close(pushed_c);

    const state = try gpa.alloc(u8, try settled.system.state().size(.{}));
    defer gpa.free(state);
    var context: Context = .{ .settled = settled, .settled_c = settled_c, .pushed = pushed, .pushed_c = pushed_c, .rays = undefined, .state = state };
    for (&context.rays, 0..) |*ray, i| ray.* = .{ @as(f32, @floatFromInt(i)) * pyramid_rows / ray_count, 50, 0.1 };

    const zig_world: Row.Fixture = .{ .lifetime = .batch, .setup = Context.openZig, .teardown = Context.closeZig };
    const c_world: Row.Fixture = .{ .lifetime = .batch, .setup = Context.openC, .teardown = Context.closeC };
    const rows = [_]Row{
        .{ .name = "step_zig", .unit = "frame", .initial = step_frames, .grow = false, .run = Context.stepZig, .fixture = zig_world },
        .{ .name = "step_c", .unit = "frame", .initial = step_frames, .grow = false, .run = Context.stepC, .fixture = c_world },
        .{ .name = "raycast_zig", .unit = "ray", .initial = 100, .run = Context.raycastZig },
        .{ .name = "raycast_c", .unit = "ray", .initial = 100, .run = Context.raycastC },
        .{ .name = "position_zig", .unit = "read", .initial = 1000, .run = Context.positionZig },
        .{ .name = "position_c", .unit = "read", .initial = 1000, .run = Context.positionC },
        .{ .name = "rotation_zig", .unit = "read", .initial = 1000, .run = Context.rotationZig },
        .{ .name = "rotation_c", .unit = "read", .initial = 1000, .run = Context.rotationC },
        .{ .name = "velocity_zig", .unit = "read", .initial = 1000, .run = Context.velocityZig },
        .{ .name = "velocity_c", .unit = "read", .initial = 1000, .run = Context.velocityC },
        .{ .name = "set_velocity_zig", .unit = "write", .initial = 1000, .run = Context.setVelocityZig },
        .{ .name = "set_velocity_c", .unit = "write", .initial = 1000, .run = Context.setVelocityC },
        .{ .name = "impulse_zig", .unit = "write", .initial = 1000, .run = Context.impulseZig },
        .{ .name = "impulse_c", .unit = "write", .initial = 1000, .run = Context.impulseC },
        .{ .name = "rollback_zig", .unit = "restore", .initial = 10, .run = Context.rollbackZig },
        .{ .name = "rollback_c", .unit = "restore", .initial = 10, .run = Context.rollbackC },
    };
    try shakedown.bench.run(Failed, gpa, init.io, &stdout.interface, &context, &rows, metadata, options);
    try stdout.interface.flush();
}
