//! The mirrored query defaults and the shape-against-shape queries.

const std = @import("std");
const zjolt = @import("zjolt.zig");
const query_file = @import("query.zig");
const c = @import("c/query.zig");
const math = @import("math.zig");
const body_mod = @import("body.zig");
const shape_mod = @import("shape.zig");
const CollideShapeHit = query_file.CollideShapeHit;
const RayCastSettings = query_file.RayCastSettings;
const CollideShapeSettings = query_file.CollideShapeSettings;
const ShapeCastSettings = query_file.ShapeCastSettings;
const ShapePair = query_file.ShapePair;
const collideShapeVsShapeClosest = query_file.collideShapeVsShapeClosest;
const countShapeVsShapeOverlaps = query_file.countShapeVsShapeOverlaps;
const collideShapeVsShapeAll = query_file.collideShapeVsShapeAll;
const collideShapeVsShapePerLeafAll = query_file.collideShapeVsShapePerLeafAll;
const pruneContactPoints = query_file.pruneContactPoints;

test "pruneContactPoints keeps the four points that form the widest polygon" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    // A "plus" of six points in the z = 0 plane: four arm tips ten units
    // out, plus the origin and a point just off it (both inside the
    // quadrilateral the four arms form, so reduction must drop them).
    // Equal penetration depth on every point makes distance from the
    // origin the only tiebreaker, so every step is traceable by hand
    // from ManifoldBetweenTwoFaces.cpp's own algorithm.
    var points_1 = [_]math.Vec3{
        math.vec3(0, 0, 0),
        math.vec3(10, 0, 0),
        math.vec3(-10, 0, 0),
        math.vec3(0, 10, 0),
        math.vec3(0, -10, 0),
        math.vec3(1, 1, 0),
    };
    var points_2 = points_1;

    const reduced = try pruneContactPoints(math.vec3(0, 0, 1), &points_1, &points_2);

    try std.testing.expectEqual(@as(usize, 4), reduced.on_1.len);
    try std.testing.expectEqual(@as(usize, 4), reduced.on_2.len);

    // The exact order Jolt's own algorithm builds it in: the point furthest
    // from the origin first (an arbitrary pick among the four tied arms,
    // broken by array order), then the arm opposite it, then the two
    // remaining arms in the order that maximises the polygon's area.
    const expected = [_]math.Vec3{
        math.vec3(10, 0, 0),
        math.vec3(0, -10, 0),
        math.vec3(-10, 0, 0),
        math.vec3(0, 10, 0),
    };
    for (expected, reduced.on_1, reduced.on_2) |want, got_1, got_2| {
        try std.testing.expectApproxEqAbs(want.x, got_1.x, 1.0e-4);
        try std.testing.expectApproxEqAbs(want.y, got_1.y, 1.0e-4);
        try std.testing.expectApproxEqAbs(want.x, got_2.x, 1.0e-4);
        try std.testing.expectApproxEqAbs(want.y, got_2.y, 1.0e-4);
    }

    // Nothing left to reduce: Jolt's own precondition is that this makes no
    // sense for four points or fewer, so it is refused rather than answered
    // with a no-op.
    var four = [_]math.Vec3{
        math.vec3(10, 0, 0),
        math.vec3(-10, 0, 0),
        math.vec3(0, 10, 0),
        math.vec3(0, -10, 0),
    };
    try std.testing.expectError(
        error.InvalidArgument,
        pruneContactPoints(math.vec3(0, 0, 1), &four, &four),
    );
}

test "the mirrored ray cast defaults are the library's" {
    // `RayCastSettings` carries Zig field defaults so a caller can override
    // one thing and leave the rest; that is a second copy of numbers the C++
    // side owns. This is what stops the copy from drifting.
    var from_library: RayCastSettings = undefined;
    c.zjoltRayCastSettingsInit(&from_library);
    try std.testing.expectEqual(RayCastSettings{}, from_library);
}

test "the mirrored shape query settings defaults are the library's" {
    // Same reason as the ray cast defaults above: `CollideShapeSettings` and
    // `ShapeCastSettings` carry Zig field defaults so a caller can override
    // one thing, and that is a second copy of numbers the C++ side owns.
    var collide: CollideShapeSettings = undefined;
    c.zjoltCollideShapeSettingsInit(&collide);
    try std.testing.expectEqual(CollideShapeSettings{}, collide);

    var cast: ShapeCastSettings = undefined;
    c.zjoltShapeCastSettingsInit(&cast);
    try std.testing.expectEqual(ShapeCastSettings{}, cast);
}

test "two boxes overlap by exactly as much as they are pushed together" {
    // The characteristic behaviour of the shape-versus-shape surface: no
    // system, no body, no step — two shapes and two placements, and a
    // penetration depth that is the overlap and not something near it.
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const half = 0.5;
    const box = try shape_mod.Shape.initBox(math.vec3(half, half, half), .{});
    defer box.release();

    // Overlapping along x by 0.1: the gap between centres is 0.9 and the two
    // half extents sum to 1.
    const overlap = 0.1;
    const together: ShapePair = .{
        .first = .{ .shape = box, .position = math.rvec3_zero },
        .second = .{
            .shape = box,
            .position = math.rvec3(2 * half - overlap, 0, 0),
        },
    };

    const hit = try collideShapeVsShapeClosest(together, null, null);
    try std.testing.expect(hit != null);
    try std.testing.expectApproxEqAbs(
        @as(f32, overlap),
        hit.?.penetration_depth,
        1.0e-3,
    );

    // Nothing found them, so nothing names a body.
    try std.testing.expectEqual(body_mod.invalid_body_id, hit.?.body);

    // And the count-then-fill pair agrees with the closest form.
    try std.testing.expectEqual(
        @as(u32, 1),
        try countShapeVsShapeOverlaps(together, null, null),
    );

    // Pulled apart by half a metre, with no separation distance asked for,
    // there is nothing to report.
    var apart = together;
    apart.second.position = math.rvec3(2 * half + 0.5, 0, 0);
    try std.testing.expectEqual(
        @as(?CollideShapeHit, null),
        try collideShapeVsShapeClosest(apart, null, null),
    );

    // Unless it is asked for: a metre of separation distance turns the same
    // miss into a hit whose depth is the NEGATIVE gap.
    const near_miss = try collideShapeVsShapeClosest(
        apart,
        .{ .max_separation_distance = 1 },
        null,
    );
    try std.testing.expect(near_miss != null);
    try std.testing.expectApproxEqAbs(
        @as(f32, -0.5),
        near_miss.?.penetration_depth,
        1.0e-3,
    );
}

test "collideShapeVsShapePerLeafAll reports one hit where collideShapeVsShapeAll floods one per triangle" {
    // Jolt's own motivating case for CollideShapeVsShapePerLeaf: a
    // triangle mesh overlapped by a convex shape touching several
    // triangles at once. Neither shape is a compound, so the whole
    // mesh-versus-box pair is exactly one leaf pair — this reports one
    // hit for it however many triangles the box touches, while the
    // exhaustive form reports one per triangle.
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    // A 4x4x4 box built as a mesh — eight corners, twelve outward-facing
    // triangles, the same construction a mesh floor uses anywhere else in
    // this package's tests.
    const half = 2.0;
    const vertices = [_]math.Vec3{
        math.vec3(-half, -half, -half), math.vec3(-half, -half, half),
        math.vec3(-half, half, -half),  math.vec3(-half, half, half),
        math.vec3(half, -half, -half),  math.vec3(half, -half, half),
        math.vec3(half, half, -half),   math.vec3(half, half, half),
    };
    const indices = [_]u32{
        0, 1, 3, 0, 3, 2, // -x
        4, 6, 7, 4, 7, 5, // +x
        0, 4, 5, 0, 5, 1, // -y
        2, 3, 7, 2, 7, 6, // +y
        0, 2, 6, 0, 6, 4, // -z
        1, 5, 7, 1, 7, 3, // +z
    };
    const mesh = try shape_mod.Shape.initMesh(&vertices, &indices, .{});
    defer mesh.release();

    // Sunk half a metre into the mesh's +y face, straddling the diagonal
    // seam between that face's two triangles — the box's 1.5-unit half
    // extent easily reaches both sides of it.
    const box = try shape_mod.Shape.initBox(math.vec3(1.5, 1.5, 1.5), .{});
    defer box.release();

    const pair: ShapePair = .{
        .first = .{ .shape = mesh, .position = math.rvec3_zero },
        .second = .{ .shape = box, .position = math.rvec3(0, 3, 0) },
    };

    var exhaustive_buf: [8]CollideShapeHit = undefined;
    const exhaustive = try collideShapeVsShapeAll(pair, null, null, &exhaustive_buf);
    try std.testing.expect(exhaustive.len >= 2);

    var per_leaf_buf: [8]CollideShapeHit = undefined;
    const per_leaf = try collideShapeVsShapePerLeafAll(pair, null, null, &per_leaf_buf);
    try std.testing.expectEqual(@as(usize, 1), per_leaf.len);
    try std.testing.expect(per_leaf.len < exhaustive.len);

    // The exhaustive count-then-fill form agrees with the buffer just
    // filled -- the two are the same traversal, one buffered and one not.
    try std.testing.expectEqual(
        @as(u32, @intCast(exhaustive.len)),
        try countShapeVsShapeOverlaps(pair, null, null),
    );
}
