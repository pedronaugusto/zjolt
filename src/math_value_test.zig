//! The constants, quaternions, matrices and ray primitives of `math.zig`.

const std = @import("std");
const zjolt = @import("zjolt.zig");
const math_file = @import("math.zig");
const err = @import("error.zig");
const Real = math_file.Real;
const Quat = math_file.Quat;
const Mat44 = math_file.Mat44;
const RMat44 = math_file.RMat44;
const AABox = math_file.AABox;
const MassProperties = math_file.MassProperties;
const vec3_zero = math_file.vec3_zero;
const quat_identity = math_file.quat_identity;
const mat44_identity = math_file.mat44_identity;
const gravity_earth = math_file.gravity_earth;
const vec3 = math_file.vec3;
const rvec3 = math_file.rvec3;
const closest_point = math_file.closest_point;
const ray = math_file.ray;
const orientedBoxOverlapsAABox = math_file.orientedBoxOverlapsAABox;
const orientedBoxOverlapsOrientedBox = math_file.orientedBoxOverlapsOrientedBox;

test "identity constants are what their names claim" {
    try std.testing.expectEqual(@as(f32, 1), quat_identity.w);
    try std.testing.expectEqual(@as(f32, 0), vec3_zero.x);
    try std.testing.expectEqual(@as(f32, -9.81), gravity_earth.y);
}

test "an axis-angle rotation is unit length" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const q = try Quat.fromAxisAngle(vec3(0, 1, 0), std.math.pi / 2.0);
    const length = @sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    try std.testing.expectApproxEqAbs(@as(f32, 1), length, 1e-6);
}

test "a swing-twist decomposition recomposes to the original rotation" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    // An axis with no zero component and an angle nowhere near a multiple of
    // pi, so neither GetSwingTwist's degenerate branch (a 180-degree turn
    // about Y or Z) nor a trivially-identity twist is exercised by accident.
    const raw = vec3(0.3, 0.7, -0.2);
    const len = @sqrt(raw.x * raw.x + raw.y * raw.y + raw.z * raw.z);
    const axis = vec3(raw.x / len, raw.y / len, raw.z / len);
    const q = try Quat.fromAxisAngle(axis, 1.1);

    const parts = q.swingTwist();
    const recomposed = parts.swing.multiply(parts.twist);

    try std.testing.expectApproxEqAbs(q.x, recomposed.x, 1e-5);
    try std.testing.expectApproxEqAbs(q.y, recomposed.y, 1e-5);
    try std.testing.expectApproxEqAbs(q.z, recomposed.z, 1e-5);
    try std.testing.expectApproxEqAbs(q.w, recomposed.w, 1e-5);
}

test "quaternion multiply matches applying two rotations in sequence to a vector" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    // rhs applied first, then lhs: the Hamilton product order this module
    // documents on Quat.multiply.
    const rhs = try Quat.fromAxisAngle(vec3(0, 0, 1), std.math.pi / 2.0);
    const lhs = try Quat.fromAxisAngle(vec3(0, 1, 0), std.math.pi / 2.0);
    const composed = lhs.multiply(rhs);

    const v = vec3(1, 0, 0);
    const sequential = try lhs.rotateVector(try rhs.rotateVector(v));
    const direct = try composed.rotateVector(v);

    try std.testing.expectApproxEqAbs(sequential.x, direct.x, 1e-5);
    try std.testing.expectApproxEqAbs(sequential.y, direct.y, 1e-5);
    try std.testing.expectApproxEqAbs(sequential.z, direct.z, 1e-5);
}

test "euler angles round-trip through Quat.fromEulerAngles and Quat.eulerAngles" {
    // Well away from the Y = +-pi/2 gimbal lock singularity, where the X/Z
    // split becomes arbitrary and a round trip is not expected to hold.
    const angles = vec3(0.2, -0.5, 0.9);
    const q = Quat.fromEulerAngles(angles);
    const back = q.eulerAngles();

    try std.testing.expectApproxEqAbs(angles.x, back.x, 1e-4);
    try std.testing.expectApproxEqAbs(angles.y, back.y, 1e-4);
    try std.testing.expectApproxEqAbs(angles.z, back.z, 1e-4);
}

test "Quat.fromAxisAngle refuses a non-unit axis and rotates correctly with a unit one" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    try std.testing.expectError(err.Error.InvalidArgument, Quat.fromAxisAngle(vec3(2, 0, 0), 1.0));

    const q = try Quat.fromAxisAngle(vec3(0, 1, 0), std.math.pi / 2.0);
    const rotated = try q.rotateVector(vec3(1, 0, 0));
    try std.testing.expectApproxEqAbs(@as(f32, 0), rotated.x, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 0), rotated.y, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, -1), rotated.z, 1e-5);
}

test "mat44 composes with its rigid inverse to the identity and carries its translation" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const rotation = try Quat.fromAxisAngle(vec3(0, 1, 0), 0.6);
    const translation = vec3(1, 2, 3);
    const m = try Mat44.fromRotationTranslation(rotation, translation);

    const inv = m.inverseRotationTranslation();
    const identity_ish = inv.multiply(m);
    for (0..16) |i| {
        const expected: f32 = if (i % 5 == 0) 1 else 0; // diagonal: 0, 5, 10, 15
        try std.testing.expectApproxEqAbs(expected, identity_ish.m[i], 1e-4);
    }

    const transformed = m.transformPoint(vec3_zero);
    try std.testing.expectApproxEqAbs(translation.x, transformed.x, 1e-5);
    try std.testing.expectApproxEqAbs(translation.y, transformed.y, 1e-5);
    try std.testing.expectApproxEqAbs(translation.z, transformed.z, 1e-5);
}

test "rmat44 transforms a point and its rigid inverse undoes it" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const rotation = try Quat.fromAxisAngle(vec3(1, 0, 0), 0.4);
    const translation = rvec3(5, -2, 100);
    const m = try RMat44.fromRotationTranslation(rotation, translation);
    const inv = m.inverseRotationTranslation();

    const original = rvec3(1, 1, 1);
    const world = m.transformPoint(original);
    const back = inv.transformPoint(world);

    try std.testing.expectApproxEqAbs(original.x, back.x, 1e-3);
    try std.testing.expectApproxEqAbs(original.y, back.y, 1e-3);
    try std.testing.expectApproxEqAbs(original.z, back.z, 1e-3);
}

test "lerp matches its endpoints and slerp stays unit length" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    const a = quat_identity;
    const b = try Quat.fromAxisAngle(vec3(0, 0, 1), std.math.pi / 2.0);

    const lerp_start = a.lerp(b, 0.0);
    const lerp_end = a.lerp(b, 1.0);
    try std.testing.expectApproxEqAbs(a.w, lerp_start.w, 1e-6);
    try std.testing.expectApproxEqAbs(b.w, lerp_end.w, 1e-6);

    const slerp_mid = a.slerp(b, 0.5);
    const length = @sqrt(slerp_mid.x * slerp_mid.x + slerp_mid.y * slerp_mid.y +
        slerp_mid.z * slerp_mid.z + slerp_mid.w * slerp_mid.w);
    try std.testing.expectApproxEqAbs(@as(f32, 1), length, 1e-6);
}

test "Vec3.lerp and RVec3.lerp interpolate componentwise" {
    const mid = vec3(0, 0, 0).lerp(vec3(10, -4, 2), 0.5);
    try std.testing.expectApproxEqAbs(@as(f32, 5), mid.x, 1e-6);
    try std.testing.expectApproxEqAbs(@as(f32, -2), mid.y, 1e-6);
    try std.testing.expectApproxEqAbs(@as(f32, 1), mid.z, 1e-6);

    const rmid = rvec3(0, 0, 0).lerp(rvec3(10, -4, 2), 0.5);
    try std.testing.expectApproxEqAbs(@as(Real, 5), rmid.x, 1e-6);
}

test "Mat44.decompose recovers a hand-built scale and unscaled rotation" {
    // A 90-degree rotation about Z (x axis -> y axis) with axis columns
    // scaled by (2, 3, 4) and a translation of (5, 6, 7). Built directly as a
    // struct literal, not through Mat44.fromRotationTranslation, so this does
    // not depend on that call or on zjolt.init.
    const m: Mat44 = .{ .m = .{
        0,  2, 0, 0,
        -3, 0, 0, 0,
        0,  0, 4, 0,
        5,  6, 7, 1,
    } };

    const result = m.decompose();
    try std.testing.expectApproxEqAbs(@as(f32, 2), result.scale.x, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 3), result.scale.y, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 4), result.scale.z, 1e-5);

    const expected_rt = [16]f32{
        0,  1, 0, 0,
        -1, 0, 0, 0,
        0,  0, 1, 0,
        5,  6, 7, 1,
    };
    for (0..16) |i| {
        try std.testing.expectApproxEqAbs(expected_rt[i], result.rotation_translation.m[i], 1e-5);
    }
}

test "Mat44.decompose flips the sign into scale, not the rotation, for a mirrored input" {
    // The same rotation as above, but with the Z axis column negated: a
    // mirror (negative-determinant) matrix rather than a proper scale.
    const m: Mat44 = .{ .m = .{
        0,  1, 0,  0,
        -1, 0, 0,  0,
        0,  0, -1, 0,
        0,  0, 0,  1,
    } };

    const result = m.decompose();
    // The rotation stays proper (determinant +1): X cross Y should equal Z,
    // not -Z, so the mirroring must have gone into scale.z's sign instead.
    try std.testing.expectApproxEqAbs(@as(f32, -1), result.scale.z, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 1), result.rotation_translation.m[10], 1e-5);
}

test "Mat44.quaternion matches a hand-computed 90-degree rotation about Z" {
    const m: Mat44 = .{ .m = .{
        0,  1, 0, 0,
        -1, 0, 0, 0,
        0,  0, 1, 0,
        0,  0, 0, 1,
    } };

    const q = m.quaternion();
    const half_sqrt2: f32 = 0.70710678;
    try std.testing.expectApproxEqAbs(@as(f32, 0), q.x, 1e-6);
    try std.testing.expectApproxEqAbs(@as(f32, 0), q.y, 1e-6);
    try std.testing.expectApproxEqAbs(half_sqrt2, q.z, 1e-6);
    try std.testing.expectApproxEqAbs(half_sqrt2, q.w, 1e-6);
}

test "RVec3.toVec3RoundDown and RoundUp bracket the true value and are exact under double precision" {
    const v = rvec3(1.0 / 3.0, -7.5, 1000000.25);
    const down = v.toVec3RoundDown();
    const up = v.toVec3RoundUp();

    // True regardless of build precision: a directed rounding must never
    // overshoot the direction it is named for, compared at full precision.
    try std.testing.expect(@as(f64, down.x) <= @as(f64, v.x));
    try std.testing.expect(@as(f64, down.y) <= @as(f64, v.y));
    try std.testing.expect(@as(f64, down.z) <= @as(f64, v.z));
    try std.testing.expect(@as(f64, up.x) >= @as(f64, v.x));
    try std.testing.expect(@as(f64, up.y) >= @as(f64, v.y));
    try std.testing.expect(@as(f64, up.z) >= @as(f64, v.z));

    // Under -Ddouble_precision, Real is f64 and there is real rounding to get
    // right — an ordinary nearest-rounding cast would fail this. Halfway
    // between 1.0f and the next float up is exactly representable as a
    // double, so both bounds have an exact expected value.
    if (Real == f64) {
        const eps: f64 = @floatCast(std.math.floatEps(f32));
        const halfway = rvec3(1.0 + eps / 2.0, 0, 0);
        const d = halfway.toVec3RoundDown();
        const u = halfway.toVec3RoundUp();
        try std.testing.expectEqual(@as(f32, 1.0), d.x);
        try std.testing.expectEqual(@as(f32, 1.0) + std.math.floatEps(f32), u.x);
    }
}

test "MassProperties.decomposePrincipalMomentsOfInertia sorts an already-diagonal tensor" {
    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    // A diagonal inertia tensor: its own eigenvectors are the standard basis,
    // sorted here into descending eigenvalue order (4, 3, 2), which reorders
    // the axes to (Z, Y, X) — and that reordering is left-handed, so the
    // handedness fix-up must flip the reported X axis's sign.
    const properties: MassProperties = .{ .mass = 1, .inertia = .{
        2, 0, 0,
        0, 3, 0,
        0, 0, 4,
    } };

    const result = try properties.decomposePrincipalMomentsOfInertia();
    try std.testing.expectApproxEqAbs(@as(f32, 4), result.diagonal.x, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 3), result.diagonal.y, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 2), result.diagonal.z, 1e-5);

    const expected_rotation = [16]f32{
        0,  0, 1, 0,
        0,  1, 0, 0,
        -1, 0, 0, 0,
        0,  0, 0, 1,
    };
    for (0..16) |i| {
        try std.testing.expectApproxEqAbs(expected_rotation[i], result.rotation.m[i], 1e-5);
    }
}

test "closest_point.baryCentricCoordinatesTriangle finds the centroid for a symmetric triangle facing the origin" {
    // The plane x + y + z = 1 through the standard basis vectors: by
    // symmetry its closest point to the origin is its own centroid,
    // (1/3, 1/3, 1/3), which is exactly u = v = w = 1/3.
    const result = closest_point.baryCentricCoordinatesTriangle(vec3(1, 0, 0), vec3(0, 1, 0), vec3(0, 0, 1));
    try std.testing.expect(result.well_defined);
    try std.testing.expectApproxEqAbs(@as(f32, 1.0 / 3.0), result.u, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 1.0 / 3.0), result.v, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 1.0 / 3.0), result.w, 1e-5);
}

test "closest_point.baryCentricCoordinatesLine finds the midpoint for a symmetric segment" {
    const result = closest_point.baryCentricCoordinatesLine(vec3(1, 0, 0), vec3(0, 1, 0));
    try std.testing.expect(result.well_defined);
    try std.testing.expectApproxEqAbs(@as(f32, 0.5), result.u, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 0.5), result.v, 1e-5);
}

test "closest_point.line lands strictly between two symmetric endpoints" {
    const result = closest_point.line(vec3(1, 0, 0), vec3(0, 1, 0));
    try std.testing.expectEqual(@as(u32, 0b11), result.set);
    try std.testing.expectApproxEqAbs(@as(f32, 0.5), result.point.x, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 0.5), result.point.y, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 0), result.point.z, 1e-5);
}

test "closest_point.triangle finds the interior centroid of a symmetric triangle" {
    const result = closest_point.triangle(vec3(1, 0, 0), vec3(0, 1, 0), vec3(0, 0, 1));
    try std.testing.expectEqual(@as(u32, 0b111), result.set);
    try std.testing.expectApproxEqAbs(@as(f32, 1.0 / 3.0), result.point.x, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 1.0 / 3.0), result.point.y, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 1.0 / 3.0), result.point.z, 1e-5);
}

test "closest_point.tetrahedron reports the origin itself when it is the centroid" {
    // Alternating corners of a cube: a regular tetrahedron centred exactly on
    // the origin, which therefore lies in its interior.
    const result = closest_point.tetrahedron(
        vec3(1, 1, 1),
        vec3(-1, -1, 1),
        vec3(-1, 1, -1),
        vec3(1, -1, -1),
    );
    try std.testing.expectEqual(@as(u32, 0b1111), result.set);
    try std.testing.expectApproxEqAbs(@as(f32, 0), result.point.x, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 0), result.point.y, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 0), result.point.z, 1e-5);
}

test "ray intersection primitives match hand-computed fractions" {
    const no_hit = std.math.floatMax(f32);

    // Triangle in the z = 1 plane; a ray straight up through its interior
    // hits it at fraction 1, straight up outside it misses entirely.
    const tri_v0 = vec3(0, 0, 1);
    const tri_v1 = vec3(1, 0, 1);
    const tri_v2 = vec3(0, 1, 1);
    try std.testing.expectApproxEqAbs(@as(f32, 1.0), ray.triangle(vec3(0.2, 0.2, 0), vec3(0, 0, 1), tri_v0, tri_v1, tri_v2), 1e-5);
    try std.testing.expectEqual(no_hit, ray.triangle(vec3(5, 5, 0), vec3(0, 0, 1), tri_v0, tri_v1, tri_v2));

    // Unit sphere at the origin, ray along +X starting 5 units to the left:
    // enters at x = -1 (fraction 4), exits at x = 1 (fraction 6).
    try std.testing.expectApproxEqAbs(@as(f32, 4.0), ray.sphere(vec3(-5, 0, 0), vec3(1, 0, 0), vec3_zero, 1.0), 1e-5);
    const sphere_range = ray.sphereMinMax(vec3(-5, 0, 0), vec3(1, 0, 0), vec3_zero, 1.0);
    try std.testing.expectEqual(@as(u32, 2), sphere_range.count);
    try std.testing.expectApproxEqAbs(@as(f32, 4.0), sphere_range.min_fraction, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 6.0), sphere_range.max_fraction, 1e-5);

    // Same ray against a cylinder/capsule of radius 1 whose finite extent
    // (half-height 2 or 1) comfortably contains y = 0: both reduce to the
    // same infinite-cylinder crossing as the sphere case's equatorial ring.
    try std.testing.expectApproxEqAbs(@as(f32, 4.0), ray.cylinder(vec3(-5, 0, 0), vec3(1, 0, 0), 2.0, 1.0), 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 4.0), ray.capsule(vec3(-5, 0, 0), vec3(1, 0, 0), 1.0, 1.0), 1e-5);

    // A [-1,1]^3 box, same ray: enters at x = -1 (fraction 4), exits at
    // x = 1 (fraction 6).
    const box: AABox = .{ .min = vec3(-1, -1, -1), .max = vec3(1, 1, 1) };
    try std.testing.expectApproxEqAbs(@as(f32, 4.0), ray.aabox(vec3(-5, 0, 0), vec3(1, 0, 0), box), 1e-5);
    const box_range = ray.aaboxMinMax(vec3(-5, 0, 0), vec3(1, 0, 0), box);
    try std.testing.expectApproxEqAbs(@as(f32, 4.0), box_range.min, 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 6.0), box_range.max, 1e-5);
    try std.testing.expect(ray.aaboxHits(vec3(-5, 0, 0), vec3(1, 0, 0), box));
    try std.testing.expect(!ray.aaboxHits(vec3(-5, 5, 5), vec3(1, 0, 0), box));
}

test "orientedBoxOverlapsAABox and orientedBoxOverlapsOrientedBox agree with an obvious overlap and an obvious miss" {
    const identity_orientation = mat44_identity;
    const unit_half_extents = vec3(1, 1, 1);
    const unit_box: AABox = .{ .min = vec3(-1, -1, -1), .max = vec3(1, 1, 1) };
    const far_box: AABox = .{ .min = vec3(10, 10, 10), .max = vec3(12, 12, 12) };

    try std.testing.expect(orientedBoxOverlapsAABox(identity_orientation, unit_half_extents, unit_box, 1e-6));
    try std.testing.expect(!orientedBoxOverlapsAABox(identity_orientation, unit_half_extents, far_box, 1e-6));

    var far_orientation = mat44_identity;
    far_orientation.m[12] = 20;
    try std.testing.expect(orientedBoxOverlapsOrientedBox(identity_orientation, unit_half_extents, identity_orientation, unit_half_extents, 1e-6));
    try std.testing.expect(!orientedBoxOverlapsOrientedBox(identity_orientation, unit_half_extents, far_orientation, unit_half_extents, 1e-6));
}
