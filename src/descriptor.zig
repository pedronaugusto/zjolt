//! Crossing a Zig options struct to the C descriptor it mirrors, by field
//! NAME rather than by a hand-kept list of assignments.
//!
//! A hand-kept list is the shape of defect this module exists to remove: a
//! field added to the C descriptor and not to the list is not a compile
//! error, it is a setting that silently keeps Jolt's default and that no
//! caller can reach. That happened to six `BodyCreationSettings` fields at
//! once and to two `CharacterVirtualSettings` fields after them.

const std = @import("std");

/// Copies every field of `from` into `out` by name. `skip` names the fields
/// whose TYPE differs across the ABI — a handle behind a wrapper struct, an
/// enum crossed through a converter — which the caller assigns itself.
///
/// Not a memcpy: the two structs may order and pad their fields differently,
/// and only the names are the contract.
pub fn crossByName(out: anytype, from: anytype, comptime skip: []const []const u8) void {
    const From = @TypeOf(from);
    inline for (@typeInfo(From).@"struct".field_names) |name| {
        if (comptime contains(skip, name)) continue;
        @field(out, name) = @field(from, name);
    }
}

/// Every field of the C descriptor `C` is modelled by `Zig`, or a compile
/// error names the one that is not. The direction `crossByName` cannot
/// check on its own: a field only C has is never read, so nothing else
/// would notice it.
pub fn requireModelled(comptime Zig: type, comptime C: type) void {
    comptime {
        for (@typeInfo(C).@"struct".field_names) |name| {
            if (!@hasField(Zig, name)) {
                @compileError(@typeName(Zig) ++ " does not model " ++
                    @typeName(C) ++ "." ++ name);
            }
        }
    }
}

fn contains(comptime haystack: []const []const u8, comptime needle: []const u8) bool {
    for (haystack) |entry| {
        if (std.mem.eql(u8, entry, needle)) return true;
    }
    return false;
}

/// Compile error unless `T` declares at least one of `names` — every
/// optional listener callback is found by `@hasDecl`, which only sees
/// `pub` declarations, so a misspelled or non-`pub` method would
/// otherwise install an all-null vtable and silently never fire.
pub fn requireAnyDecl(comptime T: type, comptime names: []const []const u8) void {
    comptime {
        var found = false;
        for (names) |name| {
            if (@hasDecl(T, name)) found = true;
        }
        if (!found) {
            var list: []const u8 = "";
            for (names) |name| list = list ++ "\n  pub fn " ++ name;
            @compileError(@typeName(T) ++ " declares none of the callbacks this listener" ++
                " looks for, so it would be installed and never called. `@hasDecl` only" ++
                " sees `pub` declarations across files — check that yours are `pub`, and" ++
                " that they are spelled as one of:" ++ list);
        }
    }
}
