//! Every call that changes a body, puts a constraint in the world or reaches the
//! parts of a ragdoll goes through ffi/zjolt_access.h, which takes the lock and
//! says by name why it cannot be done. Jolt checks little of that and asserts
//! the rest, so a call that goes another way writes through what is gone in a
//! build without assertions. This refuses any other way.
const std = @import("std");
const aegis = @import("aegis");
const Io = std.Io;

const directory = "ffi";
/// The files that are that way.
const home = [_][]const u8{ "zjolt_access.h", "zjolt_access.cpp" };
/// The largest source file read.
const max_file_bytes = 1 << 20;

/// What Jolt gives to who reaches past it, and what to write instead.
const ways = [_]struct { text: []const u8, instead: []const u8 }{
    .{ .text = "GetBodyInterface(", .instead = "zjolt::Reads, zjolt::ChangeBody or zjolt::WriteBodies" },
    .{ .text = "GetBodyInterfaceNoLock(", .instead = "zjolt::Reads, zjolt::ChangeBody or zjolt::WriteBodies" },
    .{ .text = "GetBodyLockInterface(", .instead = "zjolt::ReadLocks or zjolt::HostLocks" },
    .{ .text = "GetBodyLockInterfaceNoLock(", .instead = "zjolt::BodyInStep" },
    .{ .text = "GetNarrowPhaseQuery(", .instead = "zjolt::Queries" },
    .{ .text = "JPH::BodyLockWrite", .instead = "zjolt::WriteBody" },
    .{ .text = "JPH::BodyLockMultiWrite", .instead = "zjolt::WriteBodies" },
    .{ .text = "const_cast<JPH::Body *>", .instead = "zjolt::WriteBody" },
    .{ .text = "system.AddConstraint", .instead = "zjolt::AddConstraints or zjolt::AddVehicle" },
    .{ .text = "system.RemoveConstraint", .instead = "zjolt::RemoveConstraint or zjolt::RemoveVehicle" },
    .{ .text = "JPH::Ragdoll", .instead = "zjolt::CreateRagdoll or zjolt::RagdollParts" },
};

pub fn main(init: std.process.Init) !u8 {
    const io = init.io;
    var arena: std.heap.ArenaAllocator = .init(init.gpa);
    defer arena.deinit();
    const a = arena.allocator();
    var findings: std.ArrayList(u8) = .empty;
    var dir = try Io.Dir.cwd().openDir(io, directory, .{ .iterate = true });
    defer dir.close(io);
    var at_home: usize = 0;
    var it = dir.iterate();
    while (try it.next(io)) |entry| {
        const source = std.mem.endsWith(u8, entry.name, ".cpp") or std.mem.endsWith(u8, entry.name, ".h");
        if (entry.kind != .file or !source) continue;
        const text = try aegis.own.readFile(io, dir, entry.name, a, .fromRaw(max_file_bytes));
        if (isHome(entry.name)) at_home += 1 else try check(a, &findings, entry.name, text);
    }
    if (at_home != home.len) try findings.print(a, "{s}/{s} is not there\n", .{ directory, home[0] });
    if (findings.items.len == 0) return 0;
    var buffer: [4096]u8 = undefined;
    var stderr = Io.File.stderr().writerStreaming(io, &buffer);
    try stderr.interface.writeAll(findings.items);
    try stderr.interface.flush();
    return 1;
}

fn isHome(name: []const u8) bool {
    for (home) |file| if (std.mem.eql(u8, name, file)) return true;
    return false;
}

fn check(a: std.mem.Allocator, findings: *std.ArrayList(u8), name: []const u8, text: []const u8) !void {
    var number: usize = 0;
    var lines = std.mem.splitScalar(u8, text, '\n');
    while (lines.next()) |line| {
        number += 1;
        const code = line[0 .. std.mem.find(u8, line, "//") orelse line.len];
        for (ways) |way| {
            const start = std.mem.find(u8, code, way.text) orelse continue;
            // `JPH::Ragdoll` is not `JPH::RagdollSettings`.
            const end = start + way.text.len;
            if (std.mem.endsWith(u8, way.text, "Ragdoll") and end < code.len and std.ascii.isAlphanumeric(code[end])) continue;
            try findings.print(a, "{s}/{s}:{d}: `{s}` goes past ffi/zjolt_access.h; use {s}\n", .{ directory, name, number, way.text, way.instead });
        }
    }
}

test "each way past the access header is refused, and only that" {
    var arena: std.heap.ArenaAllocator = .init(std.testing.allocator);
    defer arena.deinit();
    const a = arena.allocator();
    for (ways) |way| {
        var source: std.ArrayList(u8) = .empty;
        try source.print(a, "\n  system->{s} x;\n", .{way.text});
        var expected: std.ArrayList(u8) = .empty;
        try expected.print(a, "ffi/x.cpp:2: `{s}` goes past ffi/zjolt_access.h; use {s}\n", .{ way.text, way.instead });
        var findings: std.ArrayList(u8) = .empty;
        try check(a, &findings, "x.cpp", source.items);
        try std.testing.expectEqualStrings(expected.items, findings.items);
    }
    var findings: std.ArrayList(u8) = .empty;
    try check(a, &findings, "x.cpp",
        \\// Not through GetBodyInterface().
        \\const JPH::RagdollSettings *settings = zjolt::ToJolt(handle);
        \\JPH::BodyLockMultiRead lock(zjolt::ReadLocks(system), ids, 2);
        \\scene->AddConstraint(settings);
        \\
    );
    try std.testing.expectEqualStrings("", findings.items);
}
