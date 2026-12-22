//! Production source layers, lowest first. Every production source has one
//! place; test code is in no layer.
const gantry = @import("gantry");

pub const layers: []const gantry.rules.Layer = &.{
    .{ .name = "vector algebra and reflection", .patterns = &.{ "src/vec.zig", "src/descriptor.zig" } },
    .{ .name = "C boundary", .patterns = &.{ "src/c.zig", "src/c/**", "src/error.zig" } },
    .{ .name = "allocator, streams and reflection", .patterns = &.{ "src/factory.zig", "src/memory.zig", "src/reflect.zig", "src/stream.zig" } },
    .{ .name = "values, materials and groups", .patterns = &.{ "src/group.zig", "src/material.zig", "src/math.zig" } },
    .{ .name = "geometry and shapes", .patterns = &.{ "src/customshape.zig", "src/geometry.zig", "src/scale.zig", "src/shape.zig", "src/tree.zig" } },
    .{ .name = "bodies and queries", .patterns = &.{ "src/batch.zig", "src/body.zig", "src/broadphase.zig", "src/collision.zig", "src/query.zig", "src/state.zig", "src/transformed.zig" } },
    .{ .name = "the world", .patterns = &.{"src/system.zig"} },
    .{ .name = "what lives in a world", .patterns = &.{ "src/character.zig", "src/constraint.zig", "src/solver_part.zig", "src/debug.zig", "src/hair.zig", "src/ragdoll.zig", "src/scene.zig", "src/softbody.zig", "src/vehicle.zig" } },
    .{ .name = "bindings", .patterns = &.{"src/zjolt.zig"} },
};

pub const entries: []const []const u8 = &.{"src/zjolt.zig"};

pub const modules: []const gantry.NamedModule = &.{};

pub const references: []const gantry.rules.ReferenceRule = &.{
    .{ .name = "named dependencies", .unresolved_only = true, .except_targets = &.{
        "aegis",
        "builtin",
        "shakedown",
        "std",
        "zjolt_h",
        "zjolt_options",
    } },
    .{ .name = "source siblings", .suffix = ".zig", .relative = true, .except_targets = &.{"src/**"} },
};

pub const required = [_][]const u8{
    "src/c.zig",
    "src/zjolt.zig",
};

/// Tokens only their owners may spell.
pub const owned: []const gantry.rules.TokenRule = &.{};
