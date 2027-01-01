//! The coverage gate. Every public name Jolt declares in a header is spelled
//! out by an entry point in `ffi/*.h` or has a verdict in
//! `ci/coverage/verdicts_*.txt`, whose evidence resolves against the tree:
//!
//!   BOUND, EXTENSION  names zjolt symbols the headers declare
//!   LANGUAGE          a Zig facility from a closed list
//!   ZIG               a declaration in `src/`
//!   INTERNAL          what `--classify` computes from upstream's own markers
//!   GAP               work; fails while any remain
//!
//! An entry point no Zig code calls fails too, unless `zig_native.txt` names
//! the declaration that computes the same answer and the test that proves it.
//! `coverage <directory of Jolt/> [--names | --classify | --gaps]`

const std = @import("std");
const Io = std.Io;
const mem = std.mem;
const Allocator = mem.Allocator;

const max_file_bytes = 1 << 23;
const ledger_dir = "ci/coverage";

/// A directory of upstream headers. `deep` claims its subdirectories too; the
/// two that do not have subdirectories claimed as areas of their own.
const Area = struct {
    dir: []const u8,
    deep: bool = true,

    fn label(area: Area) []const u8 {
        return if (area.dir.len == 0) "Jolt (root headers)" else area.dir;
    }

    fn holds(area: Area, path: []const u8) bool {
        const dir = Io.Dir.path.dirnamePosix(path) orelse "";
        if (mem.eql(u8, dir, area.dir)) return true;
        return area.deep and mem.startsWith(u8, dir, area.dir) and dir[area.dir.len] == '/';
    }
};

const areas = [_]Area{
    .{ .dir = "", .deep = false },   .{ .dir = "Physics", .deep = false }, .{ .dir = "Physics/Body" },
    .{ .dir = "Physics/Collision" }, .{ .dir = "Physics/Constraints" },    .{ .dir = "Physics/Character" },
    .{ .dir = "Physics/Ragdoll" },   .{ .dir = "Physics/Vehicle" },        .{ .dir = "Physics/SoftBody" },
    .{ .dir = "Physics/Hair" },      .{ .dir = "Skeleton" },               .{ .dir = "Core" },
    .{ .dir = "Geometry" },          .{ .dir = "Math" },                   .{ .dir = "Renderer" },
    .{ .dir = "ObjectStream" },      .{ .dir = "AABBTree" },               .{ .dir = "TriangleSplitter" },
    .{ .dir = "Compute" },           .{ .dir = "Shaders" },
};

const Verdict = enum { BOUND, EXTENSION, LANGUAGE, ZIG, INTERNAL, GAP };

/// The Zig facilities LANGUAGE evidence may name, matched as prefixes, so the
/// verdict cannot become a home for anything inconvenient.
const facilities = [_][]const u8{
    "@Vector",    "@shuffle",   "@reduce",  "@splat",        "@select",     "@bitCast",        "@ptrCast",
    "@floatCast", "@intCast",   "@as",      "@clz",          "@ctz",        "@popCount",       "@min",
    "@max",       "@abs",       "@sqrt",    "@mulAdd",       "@byteSwap",   "@atomicRmw",      "@prefetch",
    "std.math",   "std.mem",    "std.sort", "std.ArrayList", "std.HashMap", "std.AutoHashMap", "std.PriorityQueue",
    "std.hash",   "std.Thread", "std.heap", "std.fmt",       "std.ascii",
};
/// Words in LANGUAGE evidence that name a facility with no `@` or `std.`.
const language_words = [_][]const u8{ "Zig slices", "defer" };

const Set = std.array_hash_map.String(void);
const Map = std.array_hash_map.String([]const u8);

const File = struct { path: []const u8, text: []const u8 };

pub fn main(init: std.process.Init) !u8 {
    var arena: std.heap.ArenaAllocator = .init(init.gpa);
    defer arena.deinit();
    const a = arena.allocator();
    const args = try init.minimal.args.toSlice(a);
    var out_buffer: [4096]u8 = undefined;
    var err_buffer: [4096]u8 = undefined;
    var stdout = Io.File.stdout().writerStreaming(init.io, &out_buffer);
    var stderr = Io.File.stderr().writerStreaming(init.io, &err_buffer);
    const code = try run(a, init.io, &stdout.interface, &stderr.interface, args[1..]);
    try stdout.interface.flush();
    try stderr.interface.flush();
    return code;
}

fn run(a: Allocator, io: Io, out: *Io.Writer, err: *Io.Writer, args: []const [:0]const u8) !u8 {
    if (args.len == 0 or args.len > 2) {
        try err.writeAll("usage: coverage <upstream> [--names | --classify | --gaps]\n");
        return 2;
    }
    var upstream = try Io.Dir.cwd().openDir(io, args[0], .{});
    defer upstream.close(io);
    const jolt = try readTree(a, io, upstream, "Jolt", ".h");
    const headers = try readTree(a, io, Io.Dir.cwd(), "ffi", ".h");
    const unbound = try findUnbound(a, jolt, headers);
    const mode: []const u8 = if (args.len == 2) args[1] else "";
    if (mem.eql(u8, mode, "--names")) {
        for (unbound.rows) |row| try out.print("{s}\t{s}\n", .{ row.area, row.name });
        return 0;
    }
    const internal = try classify(a, jolt, unbound.rows);
    if (mem.eql(u8, mode, "--classify")) {
        for (internal.keys(), internal.values()) |name, evidence| try out.print("{s}\tINTERNAL\t{s}\n", .{ name, evidence });
        return 0;
    }
    if (mode.len != 0 and !mem.eql(u8, mode, "--gaps")) {
        try err.print("unknown mode {s}\n", .{mode});
        return 2;
    }
    var gate: Gate = .{
        .a = a,
        .err = err,
        .headers = headers,
        .zig = try readTree(a, io, Io.Dir.cwd(), "src", ".zig"),
        .ledgers = try readTree(a, io, Io.Dir.cwd(), ledger_dir, ".txt"),
        .unbound = unbound.rows,
        .internal = internal,
    };
    try gate.checkAreas(jolt);
    try gate.checkVerdicts(mode.len != 0);
    try gate.checkSurface();
    try out.print("coverage: {d} public Jolt names, {d} spelled out by an entry point, {d} with a verdict\n", .{
        unbound.public, unbound.public - unbound.rows.len, unbound.rows.len,
    });
    if (gate.fails != 0) {
        try err.print("coverage: {d} problem(s)\n", .{gate.fails});
        return 1;
    }
    return 0;
}

//=============================================================================
// Reading
//=============================================================================

/// Every file under `root` with `extension`, in byte order of its path, which
/// is written from `root` on and with forward slashes on every host.
fn readTree(a: Allocator, io: Io, dir: Io.Dir, root: []const u8, extension: []const u8) ![]const File {
    var files: std.ArrayList(File) = .empty;
    var opened = try dir.openDir(io, root, .{ .iterate = true });
    defer opened.close(io);
    var walker = try opened.walk(a);
    defer walker.deinit();
    while (try walker.next(io)) |entry| {
        if (entry.kind != .file or !mem.endsWith(u8, entry.path, extension)) continue;
        const path = try a.dupe(u8, entry.path);
        mem.replaceScalar(u8, path, '\\', '/');
        try files.append(a, .{ .path = path, .text = try opened.readFileAlloc(io, entry.path, a, .limited(max_file_bytes)) });
    }
    mem.sortUnstable(File, files.items, {}, struct {
        fn lessThan(_: void, x: File, y: File) bool {
            return mem.lessThan(u8, x.path, y.path);
        }
    }.lessThan);
    if (files.items.len == 0) return error.NothingToRead;
    return files.items;
}

fn isWord(c: u8) bool {
    return std.ascii.isAlphanumeric(c) or c == '_';
}

fn trimLeft(line: []const u8) []const u8 {
    return mem.trimStart(u8, line, " \t");
}

/// Whether `line` opens with one of `words` followed by white space.
fn opensWith(line: []const u8, words: []const []const u8) bool {
    const text = trimLeft(line);
    for (words) |word| {
        if (mem.startsWith(u8, text, word) and text.len > word.len and std.ascii.isWhitespace(text[word.len])) return true;
    }
    return false;
}

const Access = enum { public, hidden };

/// The access specifier `line` is, if it is one.
fn accessOf(line: []const u8) ?Access {
    const text = trimLeft(line);
    if (mem.startsWith(u8, text, "public:")) return .public;
    if (mem.startsWith(u8, text, "private:") or mem.startsWith(u8, text, "protected:")) return .hidden;
    return null;
}

/// The first `name(` of a line: where it starts and the name.
const Call = struct {
    at: usize,
    name: []const u8,

    fn find(line: []const u8) ?Call {
        var i: usize = 0;
        while (i < line.len) {
            if (!std.ascii.isAlphabetic(line[i]) and line[i] != '_') {
                i += 1;
                continue;
            }
            var end = i;
            while (end < line.len and isWord(line[end])) end += 1;
            var paren = end;
            while (paren < line.len and std.ascii.isWhitespace(line[paren])) paren += 1;
            if (paren < line.len and line[paren] == '(') return .{ .at = i, .name = line[i..end] };
            i = end;
        }
        return null;
    }

    /// `obj.name(`, `obj->name(` and `ns::name(` use something declared
    /// elsewhere.
    fn isUse(call: Call, line: []const u8) bool {
        return call.at > 0 and mem.findScalar(u8, ".>:", line[call.at - 1]) != null;
    }
};

/// A data member, which Jolt names `mSomething`, without the prefix. A line
/// with a parenthesis is a method or an initialiser call.
fn memberOf(line: []const u8) ?[]const u8 {
    if (mem.findScalar(u8, line, '(') != null) return null;
    for (line, 0..) |c, i| {
        if (c != 'm' or i == 0 or isWord(line[i - 1])) continue;
        if (i + 1 == line.len or !std.ascii.isUpper(line[i + 1])) continue;
        var end = i + 1;
        while (end < line.len and isWord(line[end])) end += 1;
        return line[i + 1 .. end];
    }
    return null;
}

/// Takes `/* */` spans out of the lines of one file. Prose in one reads
/// exactly like a declaration, and a declaration can carry one.
const Comments = struct {
    open: bool = false,

    /// `line` without its spans, or null when all of it is inside one.
    fn strip(comments: *Comments, a: Allocator, line: []const u8) !?[]const u8 {
        var rest = line;
        if (comments.open) {
            const end = mem.find(u8, rest, "*/") orelse return null;
            rest = rest[end + 2 ..];
            comments.open = false;
        }
        if (mem.find(u8, rest, "/*") == null) return rest;
        var kept: std.ArrayList(u8) = .empty;
        while (mem.find(u8, rest, "/*")) |start| {
            try kept.appendSlice(a, rest[0..start]);
            const end = mem.find(u8, rest[start + 2 ..], "*/") orelse {
                comments.open = true;
                return kept.items;
            };
            rest = rest[start + 2 + end + 2 ..];
        }
        try kept.appendSlice(a, rest);
        return kept.items;
    }

    /// The same, without a `//` comment either.
    fn stripAll(comments: *Comments, a: Allocator, line: []const u8) !?[]const u8 {
        return withoutLineComment(try comments.strip(a, line) orelse return null);
    }
};

fn withoutLineComment(line: []const u8) []const u8 {
    return line[0 .. mem.find(u8, line, "//") orelse line.len];
}

fn lines(text: []const u8) LineIterator {
    return .{ .inner = mem.splitScalar(u8, text, '\n') };
}

const LineIterator = struct {
    inner: mem.SplitIterator(u8, .scalar),
    number: usize = 0,

    fn next(it: *LineIterator) ?[]const u8 {
        const line = it.inner.next() orelse return null;
        it.number += 1;
        return mem.trimEnd(u8, line, "\r");
    }
};

//=============================================================================
// Harvesting
//=============================================================================

const not_a_method = [_][]const u8{ "if", "for", "while", "switch", "return", "sizeof", "alignof", "static_assert", "do", "else", "catch", "new", "delete", "defined" };

fn isOneOf(name: []const u8, names: []const []const u8) bool {
    for (names) |candidate| if (mem.eql(u8, name, candidate)) return true;
    return false;
}

/// A name a C ABI could carry: not an operator, a macro or a keyword.
fn isBindable(name: []const u8) bool {
    if (name.len < 4 or !std.ascii.isUpper(name[0]) or mem.startsWith(u8, name, "JPH_")) return false;
    for (name) |c| if (std.ascii.isLower(c)) return true;
    return false;
}

/// The public methods and free functions a header declares.
fn harvestMethods(a: Allocator, text: []const u8, names: *Set) !void {
    var public = true; // Namespace scope has no specifier.
    var comments: Comments = .{};
    var it = lines(text);
    while (it.next()) |raw| {
        if (accessOf(raw)) |access| {
            public = access == .public;
            continue;
        }
        if (opensWith(raw, &.{ "class", "struct" })) public = true;
        if (!public) continue;
        const line = try comments.strip(a, raw) orelse continue;
        if (mem.find(u8, line, "JPH_ASSERT") != null or mem.startsWith(u8, trimLeft(line), "//")) continue;
        const call = Call.find(line) orelse continue;
        if (call.isUse(line) or !isBindable(call.name)) continue;
        try names.put(a, call.name, {});
    }
}

/// Whether `line` opens a settings type at namespace scope.
fn opensSettings(line: []const u8) bool {
    if (!mem.startsWith(u8, line, "class") and !mem.startsWith(u8, line, "struct")) return false;
    if (mem.findScalar(u8, line, ';') != null and mem.findScalar(u8, line, '{') == null) return false;
    var words = mem.tokenizeAny(u8, line, " \t:{");
    _ = words.next();
    var name = words.next() orelse return false;
    for (name) |c| {
        if (std.ascii.isLower(c) or std.ascii.isDigit(c)) break;
    } else name = words.next() orelse return false; // JPH_EXPORT
    return mem.find(u8, name, "Settings") != null;
}

/// The public fields of a header's settings types, which are an API no method
/// reaches.
fn harvestSettings(a: Allocator, text: []const u8, names: *Set) !void {
    var inside = false;
    var public = false;
    var opened = false;
    var depth: isize = 0;
    var comments: Comments = .{};
    var it = lines(text);
    while (it.next()) |raw| {
        const line = try comments.strip(a, raw) orelse continue;
        if (mem.startsWith(u8, trimLeft(line), "//")) continue;
        if (!inside and opensSettings(line)) {
            inside = true;
            public = mem.startsWith(u8, line, "struct");
            depth = 0;
            opened = false;
        }
        if (!inside) continue;
        if (accessOf(line)) |access| {
            public = access == .public;
            continue;
        }
        const change = braces(line);
        if (change != 0) opened = true;
        depth += change;
        if (opened and depth <= 0) {
            inside = false;
            continue;
        }
        if (public) if (memberOf(line)) |name| try names.put(a, name, {});
    }
}

fn braces(line: []const u8) isize {
    return @as(isize, @intCast(mem.countScalar(u8, line, '{'))) - @as(isize, @intCast(mem.countScalar(u8, line, '}')));
}

//=============================================================================
// Matching
//=============================================================================

/// `name` in lower case, split at camelCase boundaries and underscores.
fn splitWords(a: Allocator, name: []const u8) ![]const []const u8 {
    var words: std.ArrayList([]const u8) = .empty;
    var start: usize = 0;
    for (0..name.len + 1) |i| {
        const cut = i == name.len or name[i] == '_' or
            (i > start and std.ascii.isUpper(name[i]) and !std.ascii.isUpper(name[i - 1]));
        if (!cut) continue;
        if (i > start) try words.append(a, try std.ascii.allocLowerString(a, name[start..i]));
        start = if (i < name.len and name[i] == '_') i + 1 else i;
    }
    return words.items;
}

/// Whether the words of an upstream name appear, whole and in order, among the
/// words of one bound name. A substring match let `Tan` match `TestAnimation`,
/// and a false match is the direction nobody is asked about; a deliberate
/// rename reads as unbound instead, and the ledger answers for it.
fn isSpelledOut(name: []const []const u8, bound: []const []const []const u8) bool {
    for (bound) |candidate| {
        var matched: usize = 0;
        for (candidate) |word| {
            if (matched < name.len and mem.eql(u8, word, name[matched])) matched += 1;
        }
        if (matched == name.len) return true;
    }
    return false;
}

/// Every `zjolt…` identifier of `text` that a parenthesis follows directly.
fn collectEntryPoints(a: Allocator, text: []const u8, names: *Set) !void {
    var from: usize = 0;
    while (mem.findPos(u8, text, from, "zjolt")) |at| {
        var end = at;
        while (end < text.len and isWord(text[end])) end += 1;
        if (end < text.len and text[end] == '(') try names.put(a, text[at..end], {});
        from = end;
    }
}

/// Every declarator of `text`, a struct field or a parameter: an identifier
/// directly before `,` `;` `)` or `[`. Comments do not count.
fn collectDeclarators(a: Allocator, text: []const u8, names: *Set) !void {
    var it = lines(text);
    while (it.next()) |raw| {
        const line = withoutLineComment(raw);
        for (line, 0..) |c, end| {
            if (mem.findScalar(u8, ",;)[", c) == null) continue;
            var start = end;
            while (start > 0 and (std.ascii.isLower(line[start - 1]) or std.ascii.isDigit(line[start - 1]) or line[start - 1] == '_')) start -= 1;
            if (start == end or start == 0 or !std.ascii.isLower(line[start])) continue;
            if (line[start - 1] == ' ' or line[start - 1] == '*') try names.put(a, line[start..end], {});
        }
    }
}

fn wordsOfAll(a: Allocator, names: Set) ![]const []const []const u8 {
    const all = try a.alloc([]const []const u8, names.count());
    for (names.keys(), all) |name, *words| words.* = try splitWords(a, name);
    return all;
}

const Unbound = struct {
    const Row = struct { area: []const u8, name: []const u8 };
    rows: []const Row,
    /// Every public name of the areas, matched ones included.
    public: usize,
};

/// The public Jolt names no entry point, field or parameter spells out.
fn findUnbound(a: Allocator, jolt: []const File, headers: []const File) !Unbound {
    var entry_points: Set = .empty;
    var declarators: Set = .empty;
    for (headers) |header| {
        try collectEntryPoints(a, header.text, &entry_points);
        try collectDeclarators(a, header.text, &declarators);
    }
    for (entry_points.keys()) |name| try declarators.put(a, name, {});
    const callable = try wordsOfAll(a, entry_points);
    const spelled = try wordsOfAll(a, declarators);

    var rows: std.ArrayList(Unbound.Row) = .empty;
    var public: usize = 0;
    for (areas) |area| {
        var methods: Set = .empty;
        var fields: Set = .empty;
        for (jolt) |file| {
            if (!area.holds(file.path)) continue;
            try harvestMethods(a, file.text, &methods);
            try harvestSettings(a, file.text, &fields);
        }
        var names: Set = .empty;
        for (methods.keys()) |name| {
            if (!isSpelledOut(try splitWords(a, name), callable)) try names.put(a, name, {});
        }
        for (fields.keys()) |name| {
            if (!isSpelledOut(try splitWords(a, name), spelled)) try names.put(a, name, {});
        }
        public += methods.count() + fields.count();
        sortSet(&names);
        for (names.keys()) |name| try rows.append(a, .{ .area = area.label(), .name = name });
    }
    return .{ .rows = rows.items, .public = public };
}

fn sortSet(set: *Set) void {
    set.sortUnstable(struct {
        keys: []const []const u8,
        pub fn lessThan(ctx: @This(), x: usize, y: usize) bool {
            return mem.lessThan(u8, ctx.keys[x], ctx.keys[y]);
        }
    }{ .keys = set.keys() });
}

//=============================================================================
// What upstream itself keeps internal
//=============================================================================

/// The evidence for every unbound name upstream does not offer a C++ host: it
/// marks the name internal, declares it nowhere public, or declares it only
/// under a macro whose one `#define` in the tree is commented out.
fn classify(a: Allocator, jolt: []const File, unbound: []const Unbound.Row) !Map {
    var marked: Map = .empty;
    var public: Set = .empty;
    var gates: Gates = .{};
    for (jolt) |file| try gates.collectMacros(a, file.text);
    for (jolt) |file| {
        try collectMarked(a, file, &marked);
        try collectPublic(a, file.text, &public);
        try gates.collectDeclared(a, file.text);
    }
    var names: Set = .empty;
    for (unbound) |row| try names.put(a, row.name, {});
    sortSet(&names);
    var evidence: Map = .empty;
    for (names.keys()) |name| {
        const reason = marked.get(name) orelse
            if (!public.contains(name))
                "no public declaration"
            else if (gates.of(name)) |macro|
                try a.print("only declared under {s}, whose sole #define upstream is commented out", .{macro})
            else
                continue;
        try evidence.put(a, name, reason);
    }
    return evidence;
}

/// The names a file marks internal, in Jolt's own words: a warning that a whole
/// file is, a banner over the rest of it or over a doxygen group, a doc comment
/// that opens with "Internal" over a class or a function, or the suffix
/// `Internal`.
fn collectMarked(a: Allocator, file: File, marked: *Map) !void {
    var whole_file = false;
    var section = false;
    var group = false;
    var pending = false;
    var class_depth: ?isize = null;
    var depth: isize = 0;
    var comments: Comments = .{};
    var it = lines(file.text);
    while (it.next()) |raw| {
        const text = trimLeft(raw);
        if (mem.find(u8, raw, "WARNING: This class is an internal part of ") != null and
            mem.find(u8, raw, "no functions that can be called by users of the library") != null)
        {
            whole_file = true;
            continue;
        }
        if (mem.find(u8, raw, "INTERNAL USE ONLY") != null or mem.find(u8, raw, "FUNCTIONS BELOW THIS LINE ARE FOR INTERNAL USE") != null) {
            section = true;
            group = mem.find(u8, raw, "@name") != null;
            continue;
        }
        if (group and mem.startsWith(u8, text, "///@}")) {
            section = false;
            group = false;
            continue;
        }
        if (mem.startsWith(u8, text, "///")) {
            if (opensWith(text[3..], &.{"Internal"}) or mem.find(u8, text, "INTERNAL CLASS DO NOT USE") != null) pending = true;
            continue;
        }
        const line = try comments.stripAll(a, raw) orelse continue;
        if (pending and opensWith(line, &.{ "class", "struct" }) and !mem.endsWith(u8, mem.trimEnd(u8, line, " \t"), ";")) {
            class_depth = depth;
            pending = false;
        }
        depth += braces(line);
        if (class_depth) |at| {
            if (depth <= at and mem.findScalar(u8, line, '}') != null) class_depth = null;
        }
        const call = Call.find(line) orelse continue;
        defer pending = false;
        if (call.isUse(line) or isOneOf(call.name, &not_a_method) or mem.startsWith(u8, call.name, "operator") or mem.startsWith(u8, call.name, "JPH_")) continue;
        const kind = if (mem.endsWith(u8, call.name, "Internal"))
            "suffix"
        else if (whole_file)
            "file"
        else if (section)
            "section"
        else if (class_depth != null)
            "class"
        else if (pending)
            "declaration"
        else
            continue;
        const entry = try marked.getOrPut(a, call.name);
        if (!entry.found_existing) entry.value_ptr.* = try a.print("marked internal upstream: Jolt/{s} ({s})", .{ file.path, kind });
    }
}

/// The names with a declaration in public scope: every class around it has to
/// be public there too. Namespace scope is.
fn collectPublic(a: Allocator, text: []const u8, public: *Set) !void {
    const Scope = struct { depth: usize, public: bool };
    var scopes: std.ArrayList(Scope) = .empty;
    var depth: usize = 0;
    var pending: ?bool = null;
    var comments: Comments = .{};
    var it = lines(text);
    while (it.next()) |raw| {
        const line = try comments.stripAll(a, raw) orelse continue;
        if (mem.startsWith(u8, trimLeft(line), "#")) continue;
        if (!mem.endsWith(u8, mem.trimEnd(u8, line, " \t"), ";")) {
            // A class starts private, a struct or a union public.
            if (namesType(line, "struct") or namesType(line, "union")) pending = true else if (namesType(line, "class")) pending = false;
        }
        if (accessOf(line)) |access| {
            if (scopes.items.len > 0) scopes.items[scopes.items.len - 1].public = access == .public;
            continue;
        }
        for (0..mem.countScalar(u8, line, '{')) |_| {
            depth += 1;
            if (pending) |starts_public| try scopes.append(a, .{ .depth = depth, .public = starts_public });
            pending = null;
        }
        for (0..mem.countScalar(u8, line, '}')) |_| {
            if (scopes.items.len > 0 and scopes.items[scopes.items.len - 1].depth == depth) _ = scopes.pop();
            depth -|= 1;
        }
        const reachable = for (scopes.items) |scope| {
            if (!scope.public) break false;
        } else true;
        if (!reachable) continue;
        if (Call.find(line)) |call| {
            if (!call.isUse(line)) try public.put(a, call.name, {});
        }
        if (memberOf(line)) |name| try public.put(a, name, {});
    }
}

/// Whether `line` holds `keyword` followed by a name.
fn namesType(line: []const u8, keyword: []const u8) bool {
    var from: usize = 0;
    while (mem.findPos(u8, line, from, keyword)) |at| : (from = at + 1) {
        if (at > 0 and isWord(line[at - 1])) continue;
        const rest = line[at + keyword.len ..];
        const name = trimLeft(rest);
        if (name.len < rest.len and name.len > 0 and (std.ascii.isAlphabetic(name[0]) or name[0] == '_')) return true;
    }
    return false;
}

/// The macros upstream leaves commented out, and what is declared under them.
const Gates = struct {
    macros: Set = .empty,
    /// Names with a declaration outside every such macro.
    open: Set = .empty,
    gated: Map = .empty,

    fn of(gates: Gates, name: []const u8) ?[]const u8 {
        return if (gates.open.contains(name)) null else gates.gated.get(name);
    }

    fn collectMacros(gates: *Gates, a: Allocator, text: []const u8) !void {
        var it = lines(text);
        while (it.next()) |line| {
            const prefix = "//#define ";
            if (!mem.startsWith(u8, line, prefix ++ "JPH_")) continue;
            const macro = firstMacro(line[prefix.len..]) orelse continue;
            try gates.macros.put(a, macro, {});
        }
    }

    fn collectDeclared(gates: *Gates, a: Allocator, text: []const u8) !void {
        var stack: std.ArrayList(?[]const u8) = .empty;
        var comments: Comments = .{};
        var it = lines(text);
        while (it.next()) |raw| {
            const text_line = trimLeft(raw);
            if (mem.startsWith(u8, text_line, "#")) {
                const directive = trimLeft(text_line[1..]);
                const top = if (stack.items.len > 0) &stack.items[stack.items.len - 1] else null;
                if (mem.startsWith(u8, directive, "if")) {
                    try stack.append(a, if (isNegated(directive)) null else gates.gateOf(directive));
                } else if (mem.startsWith(u8, directive, "elif")) {
                    if (top) |gate| gate.* = gates.gateOf(directive);
                } else if (mem.startsWith(u8, directive, "else")) {
                    if (top) |gate| gate.* = null;
                } else if (mem.startsWith(u8, directive, "endif")) {
                    _ = stack.pop();
                }
                continue;
            }
            const line = try comments.stripAll(a, raw) orelse continue;
            const call = Call.find(line) orelse continue;
            if (call.isUse(line)) continue;
            const gate = for (stack.items) |gate| {
                if (gate) |macro| break macro;
            } else {
                try gates.open.put(a, call.name, {});
                continue;
            };
            const entry = try gates.gated.getOrPut(a, call.name);
            if (!entry.found_existing) entry.value_ptr.* = gate;
        }
    }

    fn isNegated(directive: []const u8) bool {
        return mem.startsWith(u8, directive, "ifndef") or mem.find(u8, directive, "!defined") != null or mem.find(u8, directive, "! defined") != null;
    }

    fn gateOf(gates: Gates, directive: []const u8) ?[]const u8 {
        const macro = firstMacro(directive) orelse return null;
        return if (gates.macros.contains(macro)) macro else null;
    }

    fn firstMacro(text: []const u8) ?[]const u8 {
        const at = mem.find(u8, text, "JPH_") orelse return null;
        var end = at;
        while (end < text.len and (std.ascii.isUpper(text[end]) or std.ascii.isDigit(text[end]) or text[end] == '_')) end += 1;
        return text[at..end];
    }
};

//=============================================================================
// The gate
//=============================================================================

const Gate = struct {
    a: Allocator,
    err: *Io.Writer,
    headers: []const File,
    zig: []const File,
    ledgers: []const File,
    unbound: []const Unbound.Row,
    internal: Map,
    fails: usize = 0,

    fn fail(gate: *Gate, comptime format: []const u8, args: anytype) !void {
        gate.fails += 1;
        try gate.err.print(format ++ "\n", args);
    }

    /// A directory missing from `areas` is a place a capability can hide.
    fn checkAreas(gate: *Gate, jolt: []const File) !void {
        var reported: Set = .empty;
        for (jolt) |file| {
            const claimed = for (areas) |area| {
                if (area.holds(file.path)) break true;
            } else false;
            const dir = Io.Dir.path.dirnamePosix(file.path) orelse "";
            if (claimed or reported.contains(dir)) continue;
            try reported.put(gate.a, dir, {});
            try gate.fail("Jolt/{s}: no area of ci/coverage.zig claims this directory", .{dir});
        }
    }

    const Fields = struct {
        file: File,
        it: LineIterator,

        /// The next line's tab-separated fields; comments and blanks skipped.
        fn next(fields: *Fields, a: Allocator) !?[]const []const u8 {
            while (fields.it.next()) |line| {
                if (line.len == 0 or line[0] == '#') continue;
                var list: std.ArrayList([]const u8) = .empty;
                var it = mem.splitScalar(u8, line, '\t');
                while (it.next()) |field| try list.append(a, field);
                return list.items;
            }
            return null;
        }
    };

    fn ledger(gate: *Gate, name: []const u8) !Fields {
        for (gate.ledgers) |file| if (mem.eql(u8, file.path, name)) return .{ .file = file, .it = lines(file.text) };
        try gate.fail("{s}/{s} is missing", .{ ledger_dir, name });
        return .{ .file = .{ .path = name, .text = "" }, .it = lines("") };
    }

    fn checkVerdicts(gate: *Gate, list_gaps: bool) !void {
        const a = gate.a;
        var symbols: Set = .empty;
        for (gate.headers) |header| try collectSymbols(a, header.text, &symbols);
        var needed: Set = .empty;
        for (gate.unbound) |row| try needed.put(a, try mem.concat(a, u8, &.{ row.area, "\t", row.name }), {});
        var answered: Set = .empty;
        var gaps: usize = 0;
        for (gate.ledgers) |file| {
            if (!mem.startsWith(u8, file.path, "verdicts_")) continue;
            var fields: Fields = .{ .file = file, .it = lines(file.text) };
            while (try fields.next(a)) |row| {
                const at = fields.it.number;
                if (row.len != 4) {
                    try gate.fail("{s}:{d}: not area, name, verdict and evidence", .{ file.path, at });
                    continue;
                }
                const key = try mem.concat(a, u8, &.{ row[0], "\t", row[1] });
                try answered.put(a, key, {});
                if (!needed.contains(key)) try gate.fail("{s}:{d}: {s} in {s} is spelled out by an entry point now, or gone upstream; delete the line", .{ file.path, at, row[1], row[0] });
                const verdict = std.meta.stringToEnum(Verdict, row[2]) orelse {
                    try gate.fail("{s}:{d}: unknown verdict {s}", .{ file.path, at, row[2] });
                    continue;
                };
                if (try gate.evidenceProblem(verdict, row[1], row[3], symbols)) |problem| {
                    try gate.fail("{s}:{d}: {s}: {s}", .{ file.path, at, row[1], problem });
                }
                if (verdict != .GAP) continue;
                gaps += 1;
                if (list_gaps) try gate.err.print("  {s}: {s}\n", .{ row[0], row[1] });
            }
        }
        for (needed.keys()) |key| if (!answered.contains(key)) try gate.fail("no verdict for {s}", .{key});
        if (gaps > 0) try gate.fail("{d} gap(s), listed by --gaps", .{gaps});
    }

    fn evidenceProblem(gate: *Gate, verdict: Verdict, name: []const u8, evidence: []const u8, symbols: Set) !?[]const u8 {
        const a = gate.a;
        switch (verdict) {
            .GAP => return null,
            .BOUND, .EXTENSION => {
                var named: usize = 0;
                var from: usize = 0;
                while (nextSymbol(evidence, from)) |symbol| {
                    from = symbol.end;
                    named += 1;
                    const text = evidence[symbol.start..symbol.end];
                    if (from < evidence.len and evidence[from] == '*') {
                        const known = for (symbols.keys()) |candidate| {
                            if (mem.startsWith(u8, candidate, text)) break true;
                        } else false;
                        if (!known) return try a.print("nothing in ffi/ starts with {s}", .{text});
                    } else if (!symbols.contains(text)) return try a.print("{s} is not in ffi/", .{text});
                }
                return if (named == 0) "the evidence names no zjolt symbol" else null;
            },
            .LANGUAGE => {
                var named: usize = 0;
                for (language_words) |word| named += mem.count(u8, evidence, word);
                var tokens = mem.tokenizeAny(u8, evidence, " ,;()");
                while (tokens.next()) |token| {
                    if (token[0] != '@' and !mem.startsWith(u8, token, "std.")) continue;
                    named += 1;
                    for (facilities) |facility| {
                        if (mem.startsWith(u8, token, facility)) break;
                    } else return try a.print("{s} is not a facility this check recognises", .{token});
                }
                return if (named == 0) "the evidence names no Zig facility" else null;
            },
            .ZIG => return gate.declarationProblem(evidence),
            .INTERNAL => {
                const computed = gate.internal.get(name) orelse return "upstream does not mark it internal; see --classify";
                return if (mem.eql(u8, computed, evidence)) null else try a.print("the evidence is: {s}", .{computed});
            },
        }
    }

    /// `src/FILE.zig:decl` or `src/FILE.zig:Type.member`, which has to exist
    /// and be public. Anything after a space is a remark.
    fn declarationProblem(gate: *Gate, reference: []const u8) !?[]const u8 {
        const word = reference[0 .. mem.findScalar(u8, reference, ' ') orelse reference.len];
        const colon = mem.findScalar(u8, word, ':') orelse return "the evidence is not src/FILE.zig:declaration";
        if (!mem.startsWith(u8, word, "src/")) return "the evidence is not src/FILE.zig:declaration";
        const declaration = word[colon + 1 ..];
        const file = for (gate.zig) |file| {
            if (mem.eql(u8, file.path, word["src/".len..colon])) break file;
        } else return try gate.a.print("{s} does not exist", .{word[0..colon]});
        const dot = mem.findScalar(u8, declaration, '.');
        const container: ?[]const u8 = if (dot) |at| declaration[0..at] else null;
        const member = if (dot) |at| declaration[at + 1 ..] else declaration;
        var inside = container == null;
        var it = lines(file.text);
        while (it.next()) |line| {
            if (container) |type_name| {
                if (mem.startsWith(u8, line, "pub const ") and declares(line, type_name)) inside = true;
                if (mem.eql(u8, line, "};")) inside = false;
            }
            if (inside and declares(line, member)) return null;
        }
        return try gate.a.print("{s} declares no public {s}", .{ word[0..colon], declaration });
    }

    /// An entry point has to be called by the Zig API, or be one the API
    /// computes itself, proved by a test. Both directions.
    fn checkSurface(gate: *Gate) !void {
        const a = gate.a;
        var entry_points: Set = .empty;
        for (gate.headers) |header| {
            // Not a `static inline` helper, which C alone can call.
            var exported = mem.splitSequence(u8, header.text, "\nZJOLT_API ");
            _ = exported.first();
            while (exported.next()) |declaration| {
                const end = mem.findScalar(u8, declaration, '(') orelse continue;
                try collectEntryPoints(a, declaration[0 .. end + 1], &entry_points);
            }
        }
        var called: Set = .empty;
        for (gate.zig) |file| {
            if (mem.endsWith(u8, file.path, "_test.zig")) continue;
            var it = lines(file.text);
            while (it.next()) |line| {
                // A declaration is not a use, and neither is prose.
                if (mem.startsWith(u8, trimLeft(line), "pub extern fn")) continue;
                try collectSymbols(a, withoutLineComment(line), &called);
            }
        }
        var native: Set = .empty;
        var fields = try gate.ledger("zig_native.txt");
        while (try fields.next(a)) |row| {
            const at = fields.it.number;
            if (row.len != 3) {
                try gate.fail("zig_native.txt:{d}: not entry point, declaration and test", .{at});
                continue;
            }
            try native.put(a, row[0], {});
            if (!entry_points.contains(row[0])) try gate.fail("zig_native.txt:{d}: {s} is not an entry point", .{ at, row[0] });
            if (called.contains(row[0])) try gate.fail("zig_native.txt:{d}: Zig calls {s}; delete the line", .{ at, row[0] });
            if (try gate.declarationProblem(row[1])) |problem| try gate.fail("zig_native.txt:{d}: {s}", .{ at, problem });
            const quoted = try a.print("test \"{s}\"", .{row[2]});
            const tested = for (gate.zig) |file| {
                if (mem.endsWith(u8, file.path, "_test.zig") and mem.find(u8, file.text, quoted) != null) break true;
            } else false;
            if (!tested) try gate.fail("zig_native.txt:{d}: no {s}", .{ at, quoted });
        }
        for (entry_points.keys()) |name| {
            if (!called.contains(name) and !native.contains(name)) try gate.fail("no Zig code calls {s}", .{name});
        }
    }
};

/// Whether `line` declares `name` publicly.
fn declares(line: []const u8, name: []const u8) bool {
    var text = trimLeft(line);
    if (!mem.startsWith(u8, text, "pub ")) return false;
    text = text["pub ".len..];
    if (mem.startsWith(u8, text, "inline ")) text = text["inline ".len..];
    for ([_][]const u8{ "fn ", "const ", "extern fn " }) |keyword| {
        if (!mem.startsWith(u8, text, keyword)) continue;
        const rest = text[keyword.len..];
        return mem.startsWith(u8, rest, name) and (rest.len == name.len or !isWord(rest[name.len]) or name[name.len - 1] == '"');
    }
    return false;
}

const Span = struct { start: usize, end: usize };

/// The next `zjolt…`, `ZJolt…` or `ZJOLT_…` identifier of `text`. A lower-case
/// one with an underscore is a header's file name.
fn nextSymbol(text: []const u8, from: usize) ?Span {
    var i = from;
    while (i < text.len) {
        if (!isWord(text[i])) {
            i += 1;
            continue;
        }
        var end = i;
        while (end < text.len and isWord(text[end])) end += 1;
        const word = text[i..end];
        const prefixed = mem.startsWith(u8, word, "zjolt") or mem.startsWith(u8, word, "ZJolt") or mem.startsWith(u8, word, "ZJOLT_");
        if (prefixed and !isFileName(word)) return .{ .start = i, .end = end };
        i = end;
    }
    return null;
}

fn isFileName(word: []const u8) bool {
    for (word) |c| {
        if (c == '_') return true;
        if (!std.ascii.isLower(c) and !std.ascii.isDigit(c)) return false;
    }
    return false;
}

fn collectSymbols(a: Allocator, text: []const u8, symbols: *Set) !void {
    var from: usize = 0;
    while (nextSymbol(text, from)) |span| {
        try symbols.put(a, text[span.start..span.end], {});
        from = span.end;
    }
}

//=============================================================================
// Tests
//=============================================================================

const testing = std.testing;

test "a harvest takes public methods and settings fields, and no prose, macro or private member" {
    var arena: std.heap.ArenaAllocator = .init(testing.allocator);
    defer arena.deinit();
    const a = arena.allocator();
    const text =
        \\/* Jacobian (transposed)
        \\   Prose(eq 5) */
        \\void FreeFunction(int inValue);
        \\class JPH_EXPORT DoorSettings
        \\{
        \\public:
        \\  JPH_DECLARE(DoorSettings)
        \\  float mWidth = 1.0f; ///< Width
        \\  void Open() { /* Do nothing */ }
        \\private:
        \\  float mSecret;
        \\  void Hidden();
        \\};
    ;
    var methods: Set = .empty;
    try harvestMethods(a, text, &methods);
    try testing.expectEqual(2, methods.count());
    try testing.expect(methods.contains("FreeFunction") and methods.contains("Open"));
    var fields: Set = .empty;
    try harvestSettings(a, text, &fields);
    try testing.expectEqual(1, fields.count());
    try testing.expect(fields.contains("Width"));
}

test "a name is spelled out by whole words in order" {
    var arena: std.heap.ArenaAllocator = .init(testing.allocator);
    defer arena.deinit();
    const a = arena.allocator();
    const bound: []const []const []const u8 = &.{ try splitWords(a, "zjoltTestAnimation"), try splitWords(a, "zjoltBodyGetLinearVelocity") };
    try testing.expect(isSpelledOut(try splitWords(a, "GetLinearVelocity"), bound));
    try testing.expect(isSpelledOut(try splitWords(a, "GetVelocity"), bound));
    try testing.expect(!isSpelledOut(try splitWords(a, "Tan"), bound));
    try testing.expect(!isSpelledOut(try splitWords(a, "VelocityGet"), bound));
}

test "internal is what upstream marks, hides or never enables" {
    var arena: std.heap.ArenaAllocator = .init(testing.allocator);
    defer arena.deinit();
    const a = arena.allocator();
    const text =
        \\//#define JPH_NEVER
        \\class Thing
        \\{
        \\public:
        \\  void Offered();
        \\  void StepInternal();
        \\  /// Internal use by the solver
        \\  void Marked();
        \\#ifdef JPH_NEVER
        \\  void Scaffold();
        \\#endif
        \\private:
        \\  void Hidden();
        \\};
    ;
    const names = [_][]const u8{ "Offered", "StepInternal", "Marked", "Scaffold", "Hidden" };
    var rows: [names.len]Unbound.Row = undefined;
    for (names, &rows) |name, *row| row.* = .{ .area = "Physics", .name = name };
    const internal = try classify(a, &.{.{ .path = "Physics/Thing.h", .text = text }}, &rows);
    try testing.expect(internal.get("Offered") == null);
    try testing.expectEqualStrings("marked internal upstream: Jolt/Physics/Thing.h (suffix)", internal.get("StepInternal").?);
    try testing.expectEqualStrings("marked internal upstream: Jolt/Physics/Thing.h (declaration)", internal.get("Marked").?);
    try testing.expect(mem.startsWith(u8, internal.get("Scaffold").?, "only declared under JPH_NEVER"));
    try testing.expectEqualStrings("no public declaration", internal.get("Hidden").?);
}

test "evidence has to resolve" {
    var arena: std.heap.ArenaAllocator = .init(testing.allocator);
    defer arena.deinit();
    const a = arena.allocator();
    var discard: Io.Writer.Discarding = .init(&.{});
    var gate: Gate = .{
        .a = a,
        .err = &discard.writer,
        .headers = &.{},
        .zig = &.{.{ .path = "tree.zig", .text = "pub const Split = struct {\n    pub fn assign(x: u32) void {}\n};\npub fn free() void {}\n" }},
        .ledgers = &.{},
        .unbound = &.{},
        .internal = .empty,
    };
    var symbols: Set = .empty;
    try symbols.put(a, "zjoltBodyGetMass", {});
    try testing.expectEqual(null, try gate.evidenceProblem(.BOUND, "GetMass", "zjoltBodyGetMass", symbols));
    try testing.expectEqual(null, try gate.evidenceProblem(.BOUND, "GetMass", "zjoltBodyGet*", symbols));
    try testing.expect(try gate.evidenceProblem(.BOUND, "GetMass", "zjoltBodyGetWeight", symbols) != null);
    try testing.expect(try gate.evidenceProblem(.BOUND, "GetMass", "somewhere", symbols) != null);
    try testing.expectEqual(null, try gate.evidenceProblem(.LANGUAGE, "Square", "std.math and @Vector arithmetic", symbols));
    try testing.expect(try gate.evidenceProblem(.LANGUAGE, "Square", "std.crypto", symbols) != null);
    try testing.expectEqual(null, try gate.evidenceProblem(.ZIG, "Assign", "src/tree.zig:Split.assign", symbols));
    try testing.expectEqual(null, try gate.evidenceProblem(.ZIG, "Free", "src/tree.zig:free", symbols));
    try testing.expect(try gate.evidenceProblem(.ZIG, "Free", "src/tree.zig:Split.free", symbols) != null);
    try testing.expect(try gate.evidenceProblem(.INTERNAL, "Free", "trust me", symbols) != null);
}
