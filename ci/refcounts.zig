//! `zjoltLiveHandleCount` is what lets `zjoltDeinit` refuse while the host
//! still owns something. Two rules hold its arithmetic:
//!
//! 1. A Jolt reference count moves on the host's behalf only inside
//!    `zjolt::HostRetain` and `zjolt::HostRelease`. A bare `AddRef()` or
//!    `Release()` elsewhere in ffi/ moves Jolt's count and not this one.
//! 2. The two ends of a `zjolt*AddRef`/`zjolt*Release` pair account the same
//!    way: through those two, or through the handle's own `refs`.
//!
//! A handle kind with no such pair is not seen here; the tests see it, where
//! `zjoltDeinit` refuses.
const std = @import("std");
const aegis = @import("aegis");
const Io = std.Io;

const directory = "ffi";
/// The file that defines the two functions of rule 1.
const home = "zjolt_internal.h";
/// The bare calls `home` holds: HostRetain's and HostRelease's.
const home_calls = 2;
/// The largest source file read.
const max_file_bytes = 1 << 20;

pub fn main(init: std.process.Init) !u8 {
    const io = init.io;
    var arena: std.heap.ArenaAllocator = .init(init.gpa);
    defer arena.deinit();
    const a = arena.allocator();
    var check: Check = .{ .a = a };
    var dir = try Io.Dir.cwd().openDir(io, directory, .{ .iterate = true });
    defer dir.close(io);
    var it = dir.iterate();
    while (try it.next(io)) |entry| {
        const source = std.mem.endsWith(u8, entry.name, ".cpp") or std.mem.endsWith(u8, entry.name, ".h");
        if (entry.kind != .file or !source) continue;
        const name = try a.dupe(u8, entry.name);
        try check.file(name, try aegis.own.readFile(io, dir, name, a, .fromRaw(max_file_bytes)));
    }
    try check.finish();
    if (check.findings.items.len == 0) return 0;
    var buffer: [4096]u8 = undefined;
    var stderr = Io.File.stderr().writerStreaming(io, &buffer);
    try stderr.interface.writeAll(check.findings.items);
    try stderr.interface.flush();
    return 1;
}

/// How an entry point moves the live handle count.
const Accounting = enum { none, jolt, own };

/// The two ends of a pair, by the name they share.
const Pair = struct { retain: ?Accounting = null, release: ?Accounting = null };

const Check = struct {
    a: std.mem.Allocator,
    pairs: std.array_hash_map.String(Pair) = .empty,
    /// The bare calls seen in `home`.
    home_seen: usize = 0,
    findings: std.ArrayList(u8) = .empty,

    fn file(check: *Check, name: []const u8, text: []const u8) !void {
        const is_home = std.mem.eql(u8, name, home);
        var number: usize = 0;
        var lines = std.mem.splitScalar(u8, text, '\n');
        while (lines.next()) |line| {
            number += 1;
            if (bareCall(line)) {
                if (is_home) check.home_seen += 1 else try check.findings.print(check.a, "{s}/{s}:{d}: a Jolt reference count moves outside zjolt::HostRetain and zjolt::HostRelease\n", .{ directory, name, number });
            }
            if (!std.mem.endsWith(u8, name, ".cpp")) continue;
            const entry = definedEntryPoint(line) orelse continue;
            const start = lines.index.? - line.len - 1;
            try check.entryPoint(entry, accounting(body(text[start..])));
        }
    }

    fn entryPoint(check: *Check, name: []const u8, how: Accounting) !void {
        const retain = std.mem.endsWith(u8, name, "AddRef");
        const stem = name[0 .. name.len - if (retain) "AddRef".len else "Release".len];
        const slot = try check.pairs.getOrPut(check.a, stem);
        if (!slot.found_existing) slot.value_ptr.* = .{};
        if (retain) slot.value_ptr.retain = how else slot.value_ptr.release = how;
    }

    fn finish(check: *Check) !void {
        if (check.home_seen != home_calls) try check.findings.print(check.a, "{s}/{s}: {d} bare reference count calls; HostRetain's and HostRelease's are the {d}\n", .{ directory, home, check.home_seen, home_calls });
        var paired: usize = 0;
        for (check.pairs.keys(), check.pairs.values()) |stem, pair| {
            const retain = pair.retain orelse continue;
            // A lone release hands back something else, a lock say.
            const release = pair.release orelse continue;
            paired += 1;
            if (retain != release or retain == .none) try check.findings.print(check.a, "{s}AddRef accounts by {t} and {s}Release by {t}\n", .{ stem, retain, stem, release });
        }
        if (paired == 0) try check.findings.appendSlice(check.a, "no zjolt*AddRef/zjolt*Release pair was found: the check read nothing\n");
    }
};

/// Whether `line` calls `AddRef()` or `Release()` on an object.
fn bareCall(line: []const u8) bool {
    for ([_][]const u8{ "->AddRef()", ".AddRef()", "->Release()", ".Release()" }) |call| {
        if (std.mem.find(u8, line, call) != null) return true;
    }
    return false;
}

/// The `zjolt*AddRef` or `zjolt*Release` whose definition starts at `line`:
/// at column zero, and not a declaration.
fn definedEntryPoint(line: []const u8) ?[]const u8 {
    if (line.len == 0 or line[0] == ' ' or std.mem.endsWith(u8, std.mem.trimEnd(u8, line, " \r"), ";")) return null;
    const start = std.mem.find(u8, line, "zjolt") orelse return null;
    const end = std.mem.findScalarPos(u8, line, start, '(') orelse return null;
    const name = line[start..end];
    for (name) |char| if (!std.ascii.isAlphanumeric(char) and char != '_') return null;
    return if (std.mem.endsWith(u8, name, "AddRef") or std.mem.endsWith(u8, name, "Release")) name else null;
}

/// `text` up to the brace that closes the first one it opens.
fn body(text: []const u8) []const u8 {
    var depth: usize = 0;
    for (text, 0..) |char, index| switch (char) {
        '{' => depth += 1,
        '}' => {
            depth -|= 1;
            if (depth == 0) return text[0..index];
        },
        else => {},
    };
    return text;
}

fn accounting(text: []const u8) Accounting {
    for ([_][]const u8{ "HostRetain", "HostRelease", "Own(" }) |call| {
        if (std.mem.find(u8, text, call) != null) return .jolt;
    }
    return if (std.mem.find(u8, text, "refs.fetch_") != null) .own else .none;
}

/// The findings of `home` as it stands plus one .cpp file.
fn testFindings(a: std.mem.Allocator, source: []const u8) ![]const u8 {
    var check: Check = .{ .a = a };
    try check.file(home, "held->AddRef();\nheld->Release();\n");
    try check.file("x.cpp", source);
    try check.finish();
    return check.findings.items;
}

const good_pair =
    \\void zjoltFooAddRef(ZJoltFoo *foo) {
    \\  zjolt::HostRetain(foo);
    \\}
    \\void zjoltFooRelease(ZJoltFoo *foo) {
    \\  zjolt::HostRelease(foo);
    \\}
    \\
;

test "a pair that accounts one way passes, and a lone release is no pair" {
    var arena: std.heap.ArenaAllocator = .init(std.testing.allocator);
    defer arena.deinit();
    const lone = "void zjoltLockRelease(ZJoltLock *lock) {\n  Unlock(lock);\n}\n";
    try std.testing.expectEqualStrings("", try testFindings(arena.allocator(), good_pair ++ lone));
}

test "a bare call, a pair that disagrees and a check that read nothing are refused" {
    var arena: std.heap.ArenaAllocator = .init(std.testing.allocator);
    defer arena.deinit();
    const a = arena.allocator();
    try std.testing.expectEqualStrings(
        "ffi/x.cpp:7: a Jolt reference count moves outside zjolt::HostRetain and zjolt::HostRelease\n",
        try testFindings(a, good_pair ++ "  shape->AddRef();\n"),
    );
    const own = "void zjoltBarAddRef(ZJoltBar *bar) {\n  bar->refs.fetch_add(1);\n}\nvoid zjoltBarRelease(ZJoltBar *bar) {\n  HostRelease(bar);\n}\n";
    try std.testing.expectEqualStrings("zjoltBarAddRef accounts by own and zjoltBarRelease by jolt\n", try testFindings(a, own));
    try std.testing.expectEqualStrings("no zjolt*AddRef/zjolt*Release pair was found: the check read nothing\n", try testFindings(a, ""));
}
