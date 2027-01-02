//! The fuzz targets. Whatever bytes arrive as a saved shape, scene, world or
//! settings object, restoring them either refuses or gives something the
//! simulation can use: Jolt's own asserts are on in this build, so a value it
//! cannot work with stops the case. Each property mutates blobs this package
//! saved and seals them again, so what is tested is the parser behind the
//! checksum and not the checksum.

const std = @import("std");
const shakedown = @import("shakedown");
const zjolt = @import("zjolt.zig");
const fixture = @import("integration_test.zig");

const Layers = fixture.Layers;
const World = fixture.World;
const Source = shakedown.Source;
const gen = shakedown.gen;

/// The most bytes a case's blob holds.
const max_blob = 1 << 15;

/// Words that a length, an index, a type or a float is unlikely to survive.
const hostile_words = [_]u32{
    0, 1, 2, 0x7fff_ffff, 0x8000_0000, 0xffff_ffff, 0x00ff_ffff, 0x0001_0000,
    0x7fc0_0000, // NaN
    0x7f80_0000, // infinity
    0xff80_0000,
    0x7f7f_ffff, // the largest float
    0x3f80_0000, // one
    0xbf80_0000,
    0x0000_0001, // the smallest
};

/// A blob from `seeds` with a few of its bytes and words replaced.
fn corrupted(source: *Source, out: []u8, seeds: []const []const u8) []u8 {
    const blob = gen.mutated(source, out, seeds);
    if (blob.len < 4) return blob;
    for (0..gen.intRange(source, usize, 0, 3)) |_| {
        const at = gen.intRange(source, usize, 0, blob.len - 4);
        const word = hostile_words[gen.intRange(source, usize, 0, hostile_words.len - 1)];
        std.mem.writeInt(u32, blob[at..][0..4], word, .little);
    }
    return blob;
}

/// The framing every saved buffer has: the payload's length at 16, the CRC-32
/// of all that follows it at 24, and the payload last. See `ContainerFormat` in ffi/zjolt_internal.h.
const Container = struct {
    header: []const u8,

    fn of(blob: []const u8) Container {
        const size = std.mem.readInt(u64, blob[16..24], .little);
        return .{ .header = blob[0 .. blob.len - @as(usize, @intCast(size))] };
    }

    fn payload(self: Container, blob: []const u8) []const u8 {
        return blob[self.header.len..];
    }

    fn seal(self: Container, out: []u8, bytes: []const u8) []const u8 {
        const blob = out[0 .. self.header.len + bytes.len];
        @memcpy(blob[0..self.header.len], self.header);
        std.mem.writeInt(u64, blob[16..24], bytes.len, .little);
        @memcpy(blob[self.header.len..], bytes);
        std.mem.writeInt(u32, blob[24..28], std.hash.Crc32.hash(blob[28..]), .little);
        return blob;
    }
};

/// Room for a payload and for it again in its framing.
const Sealed = [2 * max_blob + 256]u8;

/// The library, on an allocator that lives for the whole campaign: a case is
/// given a testing allocator of its own, which a world that outlives it would
/// leave blocks in. What any case leaked is still found, at the end.
const Host = struct {
    checked: *std.heap.SafeAllocator,

    fn start() !Host {
        const checked = try std.heap.page_allocator.create(std.heap.SafeAllocator);
        checked.* = .init(std.heap.page_allocator, .{});
        try zjolt.init(.{ .allocator = checked.allocator(), .assert_failed = assertFailed });
        return .{ .checked = checked };
    }

    /// True while a step runs, on whichever thread its jobs do, or the broad
    /// phase is built.
    var stepping: std.atomic.Value(bool) = .init(false);

    /// Jolt's own assert is a finding, named where it was made, but for those
    /// that check arithmetic. Decomposing an inertia tensor is held to a
    /// tolerance, and Jolt falls back to a sphere's where it fails. A matrix
    /// is asserted to be a rotation by zeros that an overflow turns into NaN.
    /// And values each fit for use can overflow when simulated together, in a
    /// world nobody restored as well: a step has to survive that, not avoid it.
    fn assertFailed(_: ?*anyopaque, expression: [*:0]const u8, message: ?[*:0]const u8, file: [*:0]const u8, line: u32) callconv(.c) bool {
        const said = std.mem.span(expression);
        const where = std.mem.span(file);
        if (std.mem.endsWith(u8, where, "EigenValueSymmetric.h")) return false;
        if (std.mem.endsWith(u8, where, "MassProperties.cpp") and std.mem.find(u8, said, ".IsClose(") != null) return false;
        if (std.mem.startsWith(u8, said, "mCol[")) return false;
        if (stepping.load(.acquire)) {
            for ([_][]const u8{ "Jolt/Math/", "Jolt/Geometry/" }) |directory| if (std.mem.find(u8, where, directory) != null) return false;
            for ([_][]const u8{ "isfinite(", ".IsNaN()", ".IsNormalized(", "inStiffness > 0.0f", "inBounds.mMin", "inAngularVelocity.Length() <=" }) |check| if (std.mem.find(u8, said, check) != null) return false;
        }
        std.debug.panic("{s}:{d}: {s} {s}", .{ file, line, expression, message orelse "" });
    }

    fn stop(self: *Host) void {
        zjolt.deinit();
        if (self.checked.deinit() != 0) @panic("a case leaked");
        std.heap.page_allocator.destroy(self.checked);
    }
};

fn step(system: zjolt.PhysicsSystem, jobs: zjolt.JobSystem) !void {
    Host.stepping.store(true, .release);
    defer Host.stepping.store(false, .release);
    _ = try system.step(1.0 / 60.0, 1, jobs);
}

fn optimize(system: zjolt.PhysicsSystem) void {
    Host.stepping.store(true, .release);
    defer Host.stepping.store(false, .release);
    system.optimizeBroadPhase();
}

/// Saved blobs of one kind, split into the framing and the payloads.
const Seeds = struct {
    container: Container,
    payloads: []const []const u8,

    fn from(arena: std.mem.Allocator, blobs: []const []const u8) !Seeds {
        const container: Container = .of(blobs[0]);
        const payloads = try arena.alloc([]const u8, blobs.len);
        for (blobs, payloads) |blob, *payload| payload.* = container.payload(blob);
        return .{ .container = container, .payloads = payloads };
    }

    fn draw(self: Seeds, source: *Source, storage: *Sealed) []const u8 {
        const bytes = corrupted(source, storage[0..max_blob], self.payloads);
        return self.container.seal(storage[max_blob..], bytes);
    }
};

const triangle_grid: struct { vertices: [25]zjolt.Vec3, indices: [96]u32 } = blk: {
    var vertices: [25]zjolt.Vec3 = undefined;
    for (&vertices, 0..) |*vertex, i| vertex.* = zjolt.vec3(@floatFromInt(i % 5), @floatFromInt((i * 7) % 3), @floatFromInt(i / 5));
    var indices: [4 * 4 * 6]u32 = undefined;
    for (0..16) |cell| {
        const at: u32 = @intCast(cell / 4 * 5 + cell % 4);
        indices[cell * 6 ..][0..6].* = .{ at, at + 5, at + 1, at + 1, at + 5, at + 6 };
    }
    break :blk .{ .vertices = vertices, .indices = indices };
};

/// One of every kind of shape a save can hold.
fn makeShapes(list: *[16]zjolt.Shape) ![]zjolt.Shape {
    var made: usize = 0;
    errdefer for (list[0..made]) |shape| shape.release();
    const box = try zjolt.Shape.initBox(zjolt.vec3(1, 0.5, 2), .{});
    list[0] = box;
    made = 1;
    const sphere = try zjolt.Shape.initSphere(0.5, .{});
    list[1] = sphere;
    made = 2;
    const hull_points = [_]zjolt.Vec3{
        zjolt.vec3(0, 0, 0), zjolt.vec3(1, 0, 0), zjolt.vec3(0, 1, 0),
        zjolt.vec3(0, 0, 1), zjolt.vec3(1, 1, 0), zjolt.vec3(1, 1, 1),
    };
    var heights: [64]f32 = undefined;
    for (&heights, 0..) |*height, i| height.* = @floatFromInt((i * 5) % 4);
    const children = [_]zjolt.CompoundChild{
        .{ .shape = box.handle, .position = zjolt.vec3(-2, 0, 0) },
        .{ .shape = sphere.handle, .position = zjolt.vec3(2, 0, 0) },
        .{ .shape = sphere.handle, .position = zjolt.vec3(0, 3, 0) },
    };
    const turned = try zjolt.Quat.fromAxisAngle(zjolt.vec3(0, 1, 0), 0.7);
    inline for (.{
        zjolt.Shape.initCapsule(0.5, 0.3, .{}),
        zjolt.Shape.initCylinder(0.5, 0.3, .{}),
        zjolt.Shape.initTriangle(zjolt.vec3(0, 0, 0), zjolt.vec3(1, 0, 0), zjolt.vec3(0, 1, 0), .{}),
        zjolt.Shape.initTaperedCapsule(0.5, 0.2, 0.4, .{}),
        zjolt.Shape.initTaperedCylinder(0.5, 0.2, 0.4, .{}),
        zjolt.Shape.initConvexHull(&hull_points, .{}),
        zjolt.Shape.initPlane(zjolt.vec3(0, 1, 0), 0, .{}),
        zjolt.Shape.initMesh(&triangle_grid.vertices, &triangle_grid.indices, .{}),
        zjolt.Shape.initHeightField(&heights, 8, .{}),
        zjolt.Shape.initStaticCompound(&children),
        zjolt.Shape.initScaled(sphere, zjolt.vec3(2, 2, 2)),
        zjolt.Shape.initRotatedTranslated(box, zjolt.vec3(1, 2, 3), turned),
        zjolt.Shape.initOffsetCenterOfMass(box, zjolt.vec3(0, -0.5, 0)),
    }) |shape| {
        list[made] = try shape;
        made += 1;
    }
    return list[0..made];
}

/// Everything a game does with a shape it loaded.
fn useShape(world: *World, shape: zjolt.Shape) !void {
    _ = shape.localBounds();
    _ = shape.massProperties();
    const bodies = world.system.bodies();
    const body = bodies.createAndAdd(.{
        .shape = shape,
        .object_layer = Layers.static,
        .motion_type = .static,
        .position = zjolt.rvec3(0, 10, 0),
    }, .dont_activate) catch return;
    defer bodies.destroy(body);
    const queries = world.system.queries();
    _ = try queries.castRayClosest(zjolt.rvec3(0.1, 20, 0.1), zjolt.vec3(0, -20, 0), .{}, null);
    _ = try queries.countPointHits(zjolt.rvec3(0, 10, 0), null);
    const ball = try zjolt.Shape.initSphere(0.5, .{});
    defer ball.release();
    const falling = try bodies.createAndAdd(.{
        .shape = ball,
        .object_layer = Layers.moving,
        .position = zjolt.rvec3(0, 10.2, 0),
    }, .activate);
    defer bodies.destroy(falling);
    try step(world.system, world.jobs);
}

const ShapeCase = struct { seeds: Seeds, world: *World };

fn shapeProperty(context: *const ShapeCase, case: *shakedown.Case) !void {
    var storage: Sealed = undefined;
    const blob = context.seeds.draw(case.source, &storage);
    const shape = zjolt.Shape.restore(blob) catch |e| return refused(e);
    defer shape.release();
    try useShape(context.world, shape);
    const again = try shape.saveAlloc(std.testing.allocator);
    defer std.testing.allocator.free(again);
    // What was accepted is a shape like any other: it can be loaded again.
    const copy = try zjolt.Shape.restore(again);
    copy.release();
}

/// The one refusal a corrupt blob gets.
fn refused(e: zjolt.Error) !void {
    try std.testing.expectEqual(error.BadFormat, e);
}

test "any bytes restored as a shape are refused or can be simulated" {
    var host = try Host.start();
    defer host.stop();
    var arena: std.heap.ArenaAllocator = .init(std.heap.page_allocator);
    defer arena.deinit();
    var world = try World.init();
    defer world.deinit();

    var list: [16]zjolt.Shape = undefined;
    const shapes = try makeShapes(&list);
    defer for (shapes) |shape| shape.release();
    var blobs: [16][]const u8 = undefined;
    for (shapes, blobs[0..shapes.len]) |shape, *blob| blob.* = try shape.saveAlloc(arena.allocator());

    const context: ShapeCase = .{ .seeds = try .from(arena.allocator(), blobs[0..shapes.len]), .world = &world };
    try shakedown.check(std.testing.allocator, &context, shapeProperty, .{});
}

fn sceneProperty(seeds: *const Seeds, case: *shakedown.Case) !void {
    var storage: Sealed = undefined;
    const scene = zjolt.Scene.restore(seeds.draw(case.source, &storage)) catch |e| return refused(e);
    defer scene.release();
    var world = try World.init();
    defer world.deinit();
    scene.createBodies(world.system) catch return;
    for (0..2) |_| try step(world.system, world.jobs);
}

test "any bytes restored as a scene are refused or can be simulated" {
    var host = try Host.start();
    defer host.stop();
    var arena: std.heap.ArenaAllocator = .init(std.heap.page_allocator);
    defer arena.deinit();

    var world = try World.init();
    defer world.deinit();
    const joints = try populate(&world);
    defer releaseJoints(&world, joints);
    const scene = try zjolt.Scene.init();
    defer scene.release();
    try scene.captureFrom(world.system);
    const blob = try scene.saveAlloc(arena.allocator());
    const seeds: Seeds = try .from(arena.allocator(), &.{blob});
    try shakedown.check(std.testing.allocator, &seeds, sceneProperty, .{
        .regressions = &.{
            // A joint anchored 1e11 m away overflows the step, and a body ends at NaN.
            "0:2:3:52d:52:3:af:ed:3:5ea:d:3e:d:50b:c",
        },
    });
}

test "a body at NaN hides no other, and is found again once it is put back" {
    var host = try Host.start();
    defer host.stop();

    const shape = try zjolt.Shape.initBox(zjolt.vec3(0.5, 0.5, 0.5), .{});
    defer shape.release();

    const count = 17;
    for (0..count) |lost| {
        var world = try World.init();
        defer world.deinit();
        world.system.setGravity(zjolt.vec3(0, 0, 0));
        const bodies = world.system.bodies();

        var row: [count]zjolt.BodyId = undefined;
        for (&row, 0..) |*id, i| id.* = try bodies.createAndAdd(.{
            .shape = shape,
            .object_layer = Layers.moving,
            .position = zjolt.rvec3(@as(f32, @floatFromInt(i)) * 3, 5, 0),
            .allow_sleeping = false,
        }, .activate);

        // The step overflows on a joint this far from its body.
        const joint = try zjolt.Constraint.initFixed(world.system, row[lost], zjolt.world_body, .{
            .space = .local_to_body_com,
            .point1 = zjolt.rvec3(0, 1.0e11, 0),
        });
        defer joint.release();
        try joint.addTo(world.system);
        for (0..6) |_| try step(world.system, world.jobs);
        try std.testing.expect(std.math.isNan(bodies.getPosition(row[lost]).x));

        optimize(world.system);
        for (row, 0..) |id, i| {
            const hit = try world.system.queries().castRayClosest(
                zjolt.rvec3(@as(f32, @floatFromInt(i)) * 3, 10, 0),
                zjolt.vec3(0, -9, 0),
                null,
                null,
            );
            if (i == lost)
                try std.testing.expect(hit == null)
            else
                try std.testing.expectEqual(id, (hit orelse return error.TestUnexpectedResult).body);
        }

        // Put back among the others, it is found and collides again.
        try joint.removeFrom(world.system);
        const below = (lost + 1) % count;
        const above = zjolt.rvec3(@as(f32, @floatFromInt(below)) * 3, 7, 0);
        bodies.setPositionRotationAndVelocity(row[lost], above, zjolt.quat_identity, zjolt.vec3(0, -10, 0), zjolt.vec3(0, 0, 0));
        const back = try world.system.queries().castRayClosest(
            zjolt.rvec3(above.x, 10, 0),
            zjolt.vec3(0, -9, 0),
            null,
            null,
        );
        try std.testing.expectEqual(row[lost], (back orelse return error.TestUnexpectedResult).body);
        for (0..12) |_| try step(world.system, world.jobs);
        try std.testing.expect(bodies.getLinearVelocity(row[below]).y < -1);
    }
}

/// A few bodies held together by one of each kind of constraint.
fn populate(world: *World) ![4]zjolt.Constraint {
    const bodies = world.system.bodies();
    const box = try zjolt.Shape.initBox(zjolt.vec3(0.5, 0.5, 0.5), .{});
    defer box.release();
    var ids: [5]zjolt.BodyId = undefined;
    for (&ids, 0..) |*id, i| {
        const x: f32 = @floatFromInt(i);
        id.* = try bodies.createAndAdd(.{
            .shape = box,
            .object_layer = Layers.moving,
            .position = zjolt.rvec3(x * 1.1, 0.6, 0),
        }, .activate);
    }
    const system = world.system;
    const joints: [4]zjolt.Constraint = .{
        try .initPoint(system, ids[0], ids[1], .{ .point1 = zjolt.rvec3(0.55, 0.6, 0), .point2 = zjolt.rvec3(0.55, 0.6, 0) }),
        try .initDistance(system, ids[1], ids[2], .{ .point1 = zjolt.rvec3(1.1, 0.6, 0), .point2 = zjolt.rvec3(2.2, 0.6, 0) }),
        try .initHinge(system, ids[2], ids[3], .{ .point1 = zjolt.rvec3(2.75, 0.6, 0), .point2 = zjolt.rvec3(2.75, 0.6, 0) }),
        try .initFixed(system, ids[3], ids[4], .{ .auto_detect_point = true }),
    };
    for (joints) |joint| try joint.addTo(system);
    return joints;
}

fn releaseJoints(world: *World, joints: [4]zjolt.Constraint) void {
    for (joints) |joint| {
        joint.removeFrom(world.system) catch @panic("the joint is in the system");
        joint.release();
    }
}

const StateCase = struct {
    seeds: Seeds,
    world: *World,
    player: zjolt.Character,
    /// What the world is put back to after a refusal.
    good: []const u8,

    fn characters(self: *const StateCase) [1]*zjolt.c.character.Character {
        return .{self.player.handle};
    }
};

fn stateProperty(context: *const StateCase, case: *shakedown.Case) !void {
    var storage: Sealed = undefined;
    const blob = context.seeds.draw(case.source, &storage);
    const state = context.world.system.state();
    const characters = context.characters();
    if (state.restore(blob, .{ .characters = .{ .characters = &characters } })) {
        try stepOnce(context);
    } else |e| try refused(e);
    // A refusal can leave the world part way, as documented; a good state
    // always puts it right.
    try state.restore(context.good, .{ .characters = .{ .characters = &characters } });
    try stepOnce(context);
}

fn stepOnce(context: *const StateCase) !void {
    const settings = zjolt.defaultCharacterUpdateSettings();
    try context.player.update(1.0 / 60.0, zjolt.gravity_earth, &settings, null);
    try step(context.world.system, context.world.jobs);
}

test "any bytes restored as a world's state are refused or can be simulated" {
    var host = try Host.start();
    defer host.stop();
    var arena: std.heap.ArenaAllocator = .init(std.heap.page_allocator);
    defer arena.deinit();
    var world = try World.init();
    defer world.deinit();
    const joints = try populate(&world);
    defer releaseJoints(&world, joints);
    const capsule = try zjolt.Shape.initCapsule(0.5, 0.3, .{});
    defer capsule.release();
    const player = try zjolt.Character.init(world.system, .{ .shape = capsule, .position = zjolt.rvec3(-1, 0.9, 0) });
    defer player.deinit();

    var context: StateCase = .{ .seeds = undefined, .world = &world, .player = player, .good = undefined };
    var blobs: [3][]const u8 = undefined;
    for (&blobs) |*blob| {
        for (0..5) |_| try stepOnce(&context);
        const characters = context.characters();
        blob.* = try world.system.state().saveAlloc(arena.allocator(), .{ .characters = .{ .characters = &characters } });
    }
    context.seeds = try .from(arena.allocator(), &blobs);
    context.good = blobs[0];
    try shakedown.check(std.testing.allocator, &context, stateProperty, .{});
}

/// Bytes read back through a stream, which has no checksum to seal.
fn streamOf(reader: *zjolt.StreamBufferReader) zjolt.Stream {
    return zjolt.hostStream(zjolt.StreamBufferReader, reader);
}

fn constraintSettingsProperty(seeds: *const []const []const u8, case: *shakedown.Case) !void {
    var storage: [max_blob]u8 = undefined;
    var reader: zjolt.StreamBufferReader = .{ .buffer = corrupted(case.source, &storage, seeds.*) };
    const settings = zjolt.ConstraintSettings.restoreBinaryState(streamOf(&reader)) catch |e| return refused(e);
    settings.deinit();
}

test "any bytes restored as constraint settings are refused or freed" {
    var host = try Host.start();
    defer host.stop();
    var arena: std.heap.ArenaAllocator = .init(std.heap.page_allocator);
    defer arena.deinit();
    var world = try World.init();
    defer world.deinit();
    const joints = try populate(&world);
    defer releaseJoints(&world, joints);

    var blobs: [4][]const u8 = undefined;
    for (joints, &blobs) |joint, *blob| {
        const settings = try joint.constraintSettings();
        defer settings.deinit();
        var writer: zjolt.StreamBufferWriter = .{ .buffer = try arena.allocator().alloc(u8, 4096) };
        try settings.saveBinaryState(zjolt.hostStream(zjolt.StreamBufferWriter, &writer));
        try std.testing.expect(!writer.overflowed);
        blob.* = writer.slice();
    }
    const seeds: []const []const u8 = &blobs;
    try shakedown.check(std.testing.allocator, &seeds, constraintSettingsProperty, .{});
}

fn animationProperty(seeds: *const []const []const u8, case: *shakedown.Case) !void {
    var storage: [max_blob]u8 = undefined;
    var reader: zjolt.StreamBufferReader = .{ .buffer = corrupted(case.source, &storage, seeds.*) };
    const animation = zjolt.SkeletalAnimation.restoreBinaryState(streamOf(&reader)) catch |e| return refused(e);
    defer animation.release();
    const skeleton = try zjolt.Skeleton.init();
    defer skeleton.release();
    _ = try skeleton.addJoint("root", null);
    const pose = try zjolt.SkeletonPose.init();
    defer pose.deinit();
    try pose.setSkeleton(skeleton);
    for ([_]f32{ 0, 0.5, 100 }) |time| animation.sample(time, pose) catch |e| {
        // A joint renamed to one this skeleton does not have.
        return std.testing.expectEqual(error.InvalidArgument, e);
    };
}

test "any bytes restored as an animation are refused or can be sampled" {
    var host = try Host.start();
    defer host.stop();
    const animation = try zjolt.SkeletalAnimation.init();
    defer animation.release();
    const joint = try animation.addAnimatedJoint("root");
    for (0..4) |i| try animation.addKeyframe(joint, @floatFromInt(i), zjolt.quat_identity, zjolt.vec3(0, 1, 0));
    var storage: [4096]u8 = undefined;
    var writer: zjolt.StreamBufferWriter = .{ .buffer = &storage };
    try animation.saveBinaryState(zjolt.hostStream(zjolt.StreamBufferWriter, &writer));
    const seeds: []const []const u8 = &.{writer.slice()};
    try shakedown.check(std.testing.allocator, &seeds, animationProperty, .{});
}

const SoftBodyCase = struct { seeds: []const []const u8, with_materials: bool, world: *World };

fn softBodyProperty(context: *const SoftBodyCase, case: *shakedown.Case) !void {
    var storage: [max_blob]u8 = undefined;
    var reader: zjolt.StreamBufferReader = .{ .buffer = corrupted(case.source, &storage, context.seeds) };
    const stream = streamOf(&reader);
    const Settings = zjolt.SoftBodySharedSettings;
    const settings = (if (context.with_materials) Settings.restoreWithMaterials(stream) else Settings.restoreBinaryState(stream)) catch |e| return refused(e);
    defer settings.release();
    const world = context.world;
    const body = zjolt.createAndAddSoftBody(world.system, .{
        .shared_settings = settings,
        .object_layer = Layers.moving,
        .position = zjolt.rvec3(0, 0.5, 0),
    }, .activate) catch return;
    defer world.system.bodies().destroy(body);
    for (0..2) |_| try step(world.system, world.jobs);
    _ = try world.system.queries().castRayClosest(zjolt.rvec3(1.2, 5, 1.2), zjolt.vec3(0, -10, 0), .{}, null);
}

/// A saved cloth, into `storage`.
fn saveCloth(storage: []u8, with_materials: bool) ![]const u8 {
    const settings = try @import("softbody_test.zig").buildGrid(5);
    defer settings.release();
    settings.optimize();
    var writer: zjolt.StreamBufferWriter = .{ .buffer = storage };
    const stream = zjolt.hostStream(zjolt.StreamBufferWriter, &writer);
    if (with_materials) try settings.saveWithMaterials(stream) else try settings.saveBinaryState(stream);
    try std.testing.expect(!writer.overflowed);
    return writer.slice();
}

test "any bytes restored as soft body settings are refused or can be simulated" {
    var host = try Host.start();
    defer host.stop();
    var world = try World.init();
    defer world.deinit();
    var storage: [max_blob]u8 = undefined;
    const context: SoftBodyCase = .{ .seeds = &.{try saveCloth(&storage, false)}, .with_materials = false, .world = &world };
    try shakedown.check(std.testing.allocator, &context, softBodyProperty, .{});
}

test "any bytes restored as soft body settings with materials are refused or can be simulated" {
    var host = try Host.start();
    defer host.stop();
    var world = try World.init();
    defer world.deinit();
    var storage: [max_blob]u8 = undefined;
    const context: SoftBodyCase = .{ .seeds = &.{try saveCloth(&storage, true)}, .with_materials = true, .world = &world };
    try shakedown.check(std.testing.allocator, &context, softBodyProperty, .{});
}

const GroomCase = struct { seeds: Seeds, compute: zjolt.ComputeSystem, world: *World };

fn groomProperty(context: *const GroomCase, case: *shakedown.Case) !void {
    var storage: Sealed = undefined;
    const hair = zjolt.Hair.initFromGroom(context.compute, context.seeds.draw(case.source, &storage), .{}) catch |e| return refused(e);
    defer hair.deinit();
    for (0..2) |_| try hair.update(context.world.system, 1.0 / 60.0);
}

test "any bytes restored as a groom are refused or can be simulated" {
    if (!zjolt.isCpuComputeSupported()) return error.SkipZigTest;
    var host = try Host.start();
    defer host.stop();
    var arena: std.heap.ArenaAllocator = .init(std.heap.page_allocator);
    defer arena.deinit();
    var world = try World.init();
    defer world.deinit();
    const compute = try zjolt.ComputeSystem.initCpu();
    defer compute.deinit();
    const groom = @import("hair.zig").testGroom();
    const hair = try zjolt.Hair.init(compute, .{
        .vertices = &groom.vertices,
        .strands = &groom.strands,
        .materials = &.{groom.material},
        .simulation_bounds_padding = zjolt.vec3(0.5, 0.5, 0.5),
        .grid_size = .{ 4, 4, 4 },
    });
    defer hair.deinit();
    const context: GroomCase = .{
        .seeds = try .from(arena.allocator(), &.{try hair.saveGroomAlloc(arena.allocator())}),
        .compute = compute,
        .world = &world,
    };
    try shakedown.check(std.testing.allocator, &context, groomProperty, .{});
}
