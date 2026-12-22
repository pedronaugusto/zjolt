//! What a project that depends on zjolt writes: the library brought up on the
//! project's allocator, one shape built, and the build options read back.
const std = @import("std");
const zjolt = @import("zjolt");

pub fn main(init: std.process.Init) !void {
    try zjolt.init(.{ .allocator = init.gpa });
    defer zjolt.deinit();

    const shape = try zjolt.Shape.initBox(zjolt.vec3(1, 2, 3), .{});
    defer shape.release();

    // `options` crosses the module boundary with the types it decided.
    if (zjolt.options.double_precision != (@sizeOf(zjolt.Real) == 8)) return error.OptionsDisagreeWithLayout;
}
