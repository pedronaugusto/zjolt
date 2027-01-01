//! What -Dcross_platform_deterministic promises, for two x86-64 processors: one
//! with the instructions every one of them has, and one with AVX2 and a fused
//! multiply-add. tests/pile.zig is the simulation; the build compiles it twice.

const std = @import("std");
const programs = @import("programs");

test "a simulation ends in the same bytes for a processor with fused multiply-add and one without" {
    const gpa = std.testing.allocator;
    const io = std.testing.io;
    const host = try std.zig.system.resolveTargetQuery(io, .{});
    for ([_]std.Target.x86.Feature{ .avx2, .bmi, .bmi2, .f16c, .fma, .lzcnt, .movbe }) |instructions|
        if (!host.cpu.has(.x86, instructions)) return error.SkipZigTest;

    const plain = try std.process.run(gpa, io, .{ .argv = &.{programs.x86_64} });
    defer gpa.free(plain.stdout);
    defer gpa.free(plain.stderr);
    const fused = try std.process.run(gpa, io, .{ .argv = &.{programs.x86_64_v3} });
    defer gpa.free(fused.stdout);
    defer gpa.free(fused.stderr);

    try std.testing.expectEqualStrings("", plain.stderr);
    try std.testing.expectEqualStrings("", fused.stderr);
    try std.testing.expect(plain.stdout.len > 0);
    try std.testing.expectEqualSlices(u8, plain.stdout, fused.stdout);
}
