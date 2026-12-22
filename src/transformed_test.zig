//! A placed shape: its placement, and a compound taken apart into its leaves.

const std = @import("std");
const zjolt = @import("zjolt.zig");
const transformed_file = @import("transformed.zig");
const math = @import("math.zig");
const shape_mod = @import("shape.zig");
const body_mod = @import("body.zig");
const TransformedShape = transformed_file.TransformedShape;

test "a transformed shape reports the placement it was given" {
    // The one thing that cannot be checked by reflection: `worldTransform`
    // must report the placement `init` took, not the centre-of-mass transform
    // Jolt keeps beside it.
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const sphere = try shape_mod.Shape.initSphere(0.5, .{});
    defer sphere.release();

    const ts = try TransformedShape.init(sphere, math.rvec3(1, 2, 3), .{});
    defer ts.deinit();

    const placement = ts.worldTransform();
    try std.testing.expectEqual(@as(math.Real, 2), placement.position.y);
    try std.testing.expectEqual(@as(f32, 1), placement.scale.x);
    try std.testing.expectEqual(@as(f32, 1), placement.rotation.w);

    // And the wrapper is genuinely queryable on its own: a ray straight at it
    // hits, and the hit names no body because none was supplied.
    const hit = try ts.castRayClosest(
        math.rvec3(1, 2, 0),
        math.vec3(0, 0, 6),
        null,
        null,
    );
    try std.testing.expect(hit != null);
    try std.testing.expectEqual(body_mod.invalid_body_id, hit.?.body);
}

test "collectTransformedShapes decomposes a compound into its known leaves" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const sphere = try shape_mod.Shape.initSphere(0.5, .{});
    defer sphere.release();
    const box = try shape_mod.Shape.initBox(math.vec3(0.5, 0.5, 0.5), .{});
    defer box.release();

    // Two children ten metres apart, each at a position this test already
    // knows by construction -- the thing a whole-body handle cannot report
    // and a per-child sub-shape id cannot be synthesized to ask for.
    const compound = try shape_mod.Shape.initStaticCompound(&.{
        shape_mod.compoundChild(sphere, .{ .position = math.vec3(-5, 0, 0) }),
        shape_mod.compoundChild(box, .{ .position = math.vec3(5, 0, 0) }),
    });
    defer compound.release();

    const ts = try TransformedShape.init(compound, math.rvec3(0, 0, 0), .{});
    defer ts.deinit();

    // A box spanning both children's known positions finds exactly two
    // leaves -- the compound's two actual children, each reported at the
    // position it was built with, not the whole compound reported twice.
    const covers_both: math.AABox = .{
        .min = math.vec3(-6, -1, -1),
        .max = math.vec3(6, 1, 1),
    };
    const leaves = try ts.collectTransformedShapes(std.testing.allocator, covers_both, null);
    defer {
        for (leaves) |leaf| leaf.deinit();
        std.testing.allocator.free(leaves);
    }
    try std.testing.expectEqual(@as(usize, 2), leaves.len);

    var saw_sphere_side = false;
    var saw_box_side = false;
    for (leaves) |leaf| {
        const placement = leaf.worldTransform();
        if (std.math.approxEqAbs(math.Real, placement.position.x, -5, 1.0e-3))
            saw_sphere_side = true;
        if (std.math.approxEqAbs(math.Real, placement.position.x, 5, 1.0e-3))
            saw_box_side = true;

        // Each leaf is queryable on its own, at the path Jolt baked into it
        // during collection -- not the empty sub-shape id a whole-body
        // handle would report for a shape it cannot decompose.
        const leaf_hit = try leaf.castRayClosest(
            math.rvec3(placement.position.x, placement.position.y, -10),
            math.vec3(0, 0, 20),
            null,
            null,
        );
        try std.testing.expect(leaf_hit != null);
    }
    try std.testing.expect(saw_sphere_side);
    try std.testing.expect(saw_box_side);

    // A box overlapping only one child's known position finds exactly that
    // one, not both.
    const covers_sphere_only: math.AABox = .{
        .min = math.vec3(-6, -1, -1),
        .max = math.vec3(-4, 1, 1),
    };
    const one = try ts.collectTransformedShapes(std.testing.allocator, covers_sphere_only, null);
    defer {
        for (one) |leaf| leaf.deinit();
        std.testing.allocator.free(one);
    }
    try std.testing.expectEqual(@as(usize, 1), one.len);
    try std.testing.expectApproxEqAbs(
        @as(math.Real, -5),
        one[0].worldTransform().position.x,
        1.0e-3,
    );

    // A box nowhere near either child finds nothing, and the empty result
    // needs no handle destroyed and no allocation freed.
    const covers_neither: math.AABox = .{
        .min = math.vec3(90, 90, 90),
        .max = math.vec3(91, 91, 91),
    };
    const none = try ts.collectTransformedShapes(std.testing.allocator, covers_neither, null);
    try std.testing.expectEqual(@as(usize, 0), none.len);
}
