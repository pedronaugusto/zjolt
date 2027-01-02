//! What a system answers to a call that comes while it steps: from a callback
//! of that step, which holds the locks the call would take, and from a second
//! thread. A change is refused by name, a read is answered, and neither hangs.

const std = @import("std");
const builtin = @import("builtin");
const zjolt = @import("zjolt.zig");
const fixture = @import("integration_test.zig");
const constraint = @import("constraint.zig");
const Chain = @import("ragdoll_test.zig").Chain;

const Layers = fixture.Layers;
const World = fixture.World;

/// Everything a callback could call into its own system for.
const Caller = struct {
    world: *World,
    shape: zjolt.Shape,
    /// One that is in the world, one that is not, and a joint between them.
    awake: zjolt.BodyId,
    spare: zjolt.BodyId,
    joint: zjolt.Constraint,
    staged: zjolt.AddBatch,
    walker: zjolt.RigidCharacter,
    ghost: zjolt.Character,
    ragdoll: zjolt.Ragdoll,
    /// How often a callback came, and what was wrong the last time.
    calls: std.atomic.Value(u32) = .init(0),
    wrong: std.atomic.Value(u32) = .init(0),

    fn call(self: *Caller) void {
        _ = self.calls.fetchAdd(1, .monotonic);
        self.ask() catch {
            _ = self.wrong.fetchAdd(1, .monotonic);
        };
    }

    fn ask(self: *Caller) !void {
        const system = self.world.system;
        const bodies = system.bodies();
        const batch = system.batch();
        const desc: zjolt.BodyDesc = .{ .shape = self.shape, .object_layer = Layers.moving };
        const no = error.InvalidArgument;
        const up = zjolt.vec3(0, 1, 0);

        try std.testing.expectError(no, system.step(1.0 / 60.0, 1, self.world.jobs));
        try std.testing.expectError(no, bodies.create(desc));
        try std.testing.expectError(no, bodies.createAndAdd(desc, .activate));
        try std.testing.expectError(no, bodies.add(self.spare, .activate));
        try std.testing.expectError(no, bodies.activate(self.awake));
        try std.testing.expectError(no, bodies.setObjectLayer(self.awake, Layers.static));
        try std.testing.expectError(no, bodies.unassignId(self.spare));
        bodies.destroy(self.awake);
        bodies.remove(self.awake);
        bodies.setLinearVelocity(self.awake, up);
        bodies.addImpulse(self.awake, up);
        bodies.setPositionAndRotation(self.awake, zjolt.rvec3(0, 50, 0), null, .activate);

        try std.testing.expectError(no, batch.add(&.{self.spare}, .activate));
        try std.testing.expectError(no, batch.prepare(&.{self.spare}));
        try std.testing.expectError(no, batch.finalize(self.staged, .activate));
        try std.testing.expectError(no, batch.abort(self.staged));
        try std.testing.expectError(no, batch.remove(&.{self.awake}));
        try std.testing.expectError(no, batch.destroy(&.{self.awake}));

        try std.testing.expectError(no, zjolt.Constraint.initPoint(system, self.awake, self.spare, .{}));
        try std.testing.expectError(no, self.joint.addTo(system));
        try std.testing.expectError(no, self.joint.removeFrom(system));
        try std.testing.expectError(no, self.joint.activate(system));
        try std.testing.expectError(no, self.ragdoll.addToPhysicsSystem(.activate, true));
        try std.testing.expectError(no, self.ragdoll.setLinearVelocity(up, true));
        try std.testing.expectError(no, self.walker.setLayer(Layers.static));
        try std.testing.expectError(no, self.walker.addToPhysicsSystem(.activate));
        try std.testing.expectError(no, self.ghost.update(1.0 / 60.0, zjolt.gravity_earth, null, null));
        self.ragdoll.removeFromPhysicsSystem(true);
        self.ragdoll.release();
        self.ghost.setPosition(zjolt.rvec3(0, 60, 0));
        self.ghost.deinit();
        self.walker.deinit();
        system.optimizeBroadPhase();
        try std.testing.expectError(no, system.setContactListener(null));

        var lock = system.lockWrite(self.awake);
        defer lock.release();
        try std.testing.expect(lock.body() == null);

        // What only reads is answered.
        try std.testing.expect(bodies.isAdded(self.awake));
        try std.testing.expect(!bodies.isAdded(self.spare));
        try std.testing.expect(bodies.getPosition(self.awake).y < 40);
        try std.testing.expectEqual(Layers.moving, bodies.getObjectLayer(self.awake));
        const floor = try system.queries().castRayClosest(zjolt.rvec3(90, 5, 90), zjolt.vec3(0, -10, 0), .{}, null);
        try std.testing.expectEqual(self.world.floor, floor.?.body);
        try std.testing.expect(!self.ragdoll.isActive(true));
        _ = try self.ragdoll.rootTransform(true);
        self.walker.postSimulation(0.05);
        var active: [64]zjolt.BodyId = undefined;
        _ = try system.getActiveBodies(.rigid_body, &active);
    }

    pub fn onContactAdded(self: *Caller, _: *const zjolt.ContactInfo, _: *zjolt.ContactSettings) void {
        self.call();
    }
    pub fn onStep(self: *Caller, _: *const zjolt.StepListenerContext) void {
        self.call();
    }
    pub fn onBodyActivated(self: *Caller, _: zjolt.BodyId, _: u64) void {
        self.call();
    }
    pub fn onBodyDeactivated(self: *Caller, _: zjolt.BodyId, _: u64) void {
        self.call();
    }
};

test "a callback that calls into its own system is answered, and never waits for itself" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();
    const sphere = try zjolt.Shape.initSphere(0.5, .{});
    defer sphere.release();

    // On the thread that steps, on those of a pool, and on those of a host.
    const Host = struct {
        /// The next job of each thread. What finds no place here is run where
        /// it is queued.
        next: [2]std.atomic.Value(?*zjolt.c.core.Job) = @splat(.init(null)),
        over: std.atomic.Value(bool) = .init(false),

        pub fn getMaxConcurrency(_: *@This()) u32 {
            return 2;
        }
        pub fn queueJob(self: *@This(), job: zjolt.JobSystem.Job) void {
            for (&self.next) |*next|
                if (next.cmpxchgStrong(null, job.handle, .acq_rel, .acquire) == null) return;
            run(job);
        }
        pub fn queueJobs(self: *@This(), jobs: []const zjolt.JobSystem.Job) void {
            for (jobs) |job| self.queueJob(job);
        }
        /// A step ends without the jobs that the thread that steps ran itself,
        /// so one can still be here when all is over: it is released too.
        fn work(self: *@This(), index: usize) void {
            while (true) {
                const over = self.over.load(.acquire);
                if (self.next[index].swap(null, .acq_rel)) |job| {
                    run(.{ .handle = job });
                } else if (over) return else std.Thread.yield() catch {};
            }
        }
        fn run(job: zjolt.JobSystem.Job) void {
            job.run();
            job.release();
        }
    };
    var host: Host = .{};
    const on_threads: [2]?zjolt.JobSystem = if (builtin.single_threaded) .{ null, null } else .{
        try .initThreadPool(.{ .num_threads = 2 }),
        try .initHost(Host, &host, 4),
    };
    defer for (on_threads) |made| if (made) |jobs| jobs.deinit();
    var threads: [if (builtin.single_threaded) 0 else 2]std.Thread = undefined;
    var started: usize = 0;
    defer for (threads[0..started]) |thread| thread.join();
    defer host.over.store(true, .release);
    for (&threads, 0..) |*thread, index| {
        thread.* = try .spawn(.{}, Host.work, .{ &host, index });
        started += 1;
    }

    for ([_]?zjolt.JobSystem{ null, on_threads[0], on_threads[1] }, 0..) |made, i| {
        if (i > 0 and made == null) continue;
        var world: World = try .init();
        defer world.deinit();
        const jobs = made orelse world.jobs;
        const system = world.system;
        const bodies = system.bodies();
        var chain: Chain = try .build(.dynamic);
        defer chain.deinit();

        var ids: [3]zjolt.BodyId = undefined;
        for (&ids, 0..) |*id, x| id.* = try bodies.create(.{
            .shape = sphere,
            .object_layer = Layers.moving,
            .position = zjolt.rvec3(@floatFromInt(3 * x), 0.6, 0),
        });
        var caller: Caller = .{
            .world = &world,
            .shape = sphere,
            .awake = ids[0],
            .spare = ids[1],
            .joint = try .initPoint(system, ids[0], ids[1], .{}),
            .staged = try system.batch().prepare(ids[2..]),
            .walker = try .init(system, .{ .shape = sphere, .layer = Layers.moving, .position = zjolt.rvec3(-5, 3, 0) }),
            .ghost = try .init(system, .{ .shape = sphere, .inner_body_shape = sphere, .inner_body_layer = Layers.moving, .position = zjolt.rvec3(-9, 3, 0) }),
            .ragdoll = try chain.settings.createRagdoll(system, .init(1), 0),
        };
        defer caller.joint.release();
        defer caller.walker.deinit();
        defer caller.ghost.deinit();
        defer caller.ragdoll.release();

        const contact = zjolt.contactListener(Caller, &caller);
        try system.setContactListener(&contact);
        const activation = zjolt.bodyActivationListener(Caller, &caller);
        try system.setBodyActivationListener(&activation);
        var listener: zjolt.StepListener(Caller) = .init(&caller);
        try listener.attach(system);

        try bodies.add(ids[0], .activate);
        try std.testing.expectEqual(@as(u32, 1), caller.calls.load(.monotonic));
        for (0..180) |_| _ = try system.step(1.0 / 60.0, 1, jobs);
        try std.testing.expect(caller.calls.load(.monotonic) > 181);
        try std.testing.expectEqual(@as(u32, 0), caller.wrong.load(.monotonic));

        // After the step all of it is as it was, and can be done.
        try std.testing.expect(!bodies.isActive(ids[0]));
        try listener.detach(system);
        try system.setContactListener(null);
        try system.setBodyActivationListener(null);
        try system.batch().finalize(caller.staged, .activate);
        try caller.joint.addTo(system);
        try caller.joint.removeFrom(system);
        try std.testing.expectEqual(@as(u32, 0), constraint.count(system));
    }
}

/// The bytes of a saved state, which asks for a step and for another restore
/// while the restore reads them.
const AskingReader = struct {
    bytes: zjolt.StreamBufferReader,
    world: *World,
    saved: []const u8,
    step: ?anyerror = null,
    restore: ?anyerror = null,
    asked: bool = false,

    pub fn read(self: *AskingReader, data: []u8) void {
        if (!self.asked) {
            self.asked = true;
            if (self.world.system.step(1.0 / 60.0, 1, self.world.jobs)) |_| {} else |failure| self.step = failure;
            if (self.world.system.state().restore(self.saved, .{})) |_| {} else |failure| self.restore = failure;
        }
        self.bytes.read(data);
    }

    pub fn isEof(self: *AskingReader) bool {
        return self.bytes.isEof();
    }

    pub fn isFailed(self: *AskingReader) bool {
        return self.bytes.isFailed();
    }
};

/// A listener whose step waits for another thread to have its restore refused.
const RestoringListener = struct {
    system: zjolt.PhysicsSystem,
    saved: []const u8,
    result: ?anyerror = null,
    failed: bool = false,

    pub fn onStep(self: *RestoringListener, _: *const zjolt.StepListenerContext) void {
        const thread = std.Thread.spawn(.{}, restore, .{self}) catch {
            self.failed = true;
            return;
        };
        thread.join();
    }

    fn restore(self: *RestoringListener) void {
        if (self.system.state().restore(self.saved, .{})) |_| {} else |failure| self.result = failure;
    }
};

test "a restore has the system to itself" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();
    var world: World = try .init();
    defer world.deinit();
    const system = world.system;
    const sphere = try zjolt.Shape.initSphere(0.5, .{});
    defer sphere.release();
    _ = try system.bodies().createAndAdd(.{ .shape = sphere, .object_layer = Layers.moving }, .activate);
    const saved = try system.state().saveAlloc(std.testing.allocator, .{});
    defer std.testing.allocator.free(saved);
    var streamed: [16 * 1024]u8 = undefined;
    var writer: zjolt.StreamBufferWriter = .{ .buffer = &streamed };
    try system.state().saveStream(zjolt.hostStream(zjolt.StreamBufferWriter, &writer), .{});

    var reader: AskingReader = .{ .bytes = .{ .buffer = streamed[0..writer.written] }, .world = &world, .saved = saved };
    try system.state().restoreStream(zjolt.hostStream(AskingReader, &reader), .{});
    try std.testing.expect(reader.asked);
    try std.testing.expectEqual(@as(?anyerror, error.InvalidArgument), reader.step);
    try std.testing.expectEqual(@as(?anyerror, error.InvalidArgument), reader.restore);

    // Neither of them took the turn with it.
    _ = try system.step(1.0 / 60.0, 1, world.jobs);
    try system.state().restore(saved, .{});
    if (builtin.single_threaded) return;

    var listener: RestoringListener = .{ .system = system, .saved = saved };
    var attached: zjolt.StepListener(RestoringListener) = .init(&listener);
    try attached.attach(system);
    _ = try system.step(1.0 / 60.0, 1, world.jobs);
    try std.testing.expect(!listener.failed);
    try std.testing.expectEqual(@as(?anyerror, error.InvalidArgument), listener.result);
}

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
