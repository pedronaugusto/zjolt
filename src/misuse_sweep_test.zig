//! Mechanical misuse sweep over the whole C boundary.
//!
//! Every `ffi/` entry point must refuse a call before `zjoltInit`, refuse
//! a null pointer, and refuse an out-of-range enum tag — checked here by
//! reflection over every `pub extern fn` in `c.zig`, not a hand-kept
//! list, so a new entry point is covered the moment it is declared.
//!
//! A *returned* wrong answer is reported by name. A *crash* means an
//! entry point dereferenced a null or read a bad enum instead of
//! refusing it — the stack trace names the function missing its guard.
//!
//! Proves the boundary rejects bad input, NOT for the right reason, and
//! NOT full enum-sweep reachability: a null-checked handle argument
//! still blocks reaching the enum past it — see `liveHandleFor`.

const std = @import("std");
const c = @import("c.zig");
const core = c.core;

//=============================================================================
// What the sweep must not call
//
// Every exclusion is a lifecycle function that would change the state
// being measured. Nothing is excluded for being inconvenient, and each one says why — a growing list here is how a sweep quietly stops sweeping.
//=============================================================================

const Excluded = struct {
    name: []const u8,
    why: []const u8,
};

const excluded = [_]Excluded{
    .{
        .name = "zjoltInitWithConfig",
        .why = "brings the library up. It is the one function that must work " ++
            "before init, so NOT_INITIALIZED is the wrong expectation for it, " ++
            "and calling it mid-sweep would invalidate every call after.",
    },
    .{
        .name = "zjoltDeinit",
        .why = "takes the library down, which is the state the second half of " ++
            "the sweep depends on.",
    },
};

fn isExcluded(comptime name: []const u8) bool {
    @setEvalBranchQuota(1_000_000);
    for (excluded) |e| {
        if (std.mem.eql(u8, e.name, name)) return true;
    }
    return false;
}

//=============================================================================
// Building an argument nothing should accept
//=============================================================================

/// `T` as a C caller has it: any pointer may be null, and an enum is its
/// integer. A null `*T` and an unnamed tag are no values of Zig's types: an
/// optimised build may drop everything after a call that passes one, and end
/// the sweep there in a trap.
fn AsC(comptime T: type) type {
    return switch (@typeInfo(T)) {
        .pointer => ?T,
        .@"enum" => |info| info.tag_type,
        else => T,
    };
}

/// The type a C caller calls the entry point `Fn` through. A result stays
/// `Result`, which every one of them names.
fn FnAsC(comptime Fn: type) type {
    const info = @typeInfo(Fn).@"fn";
    comptime var params: [info.param_types.len]type = undefined;
    inline for (info.param_types, &params) |P, *param| param.* = AsC(P.?);
    const Return = info.return_type.?;
    const ReturnAsC = if (Return == core.Result) Return else AsC(Return);
    return @Fn(&params, info.param_attrs[0..params.len], ReturnAsC, info.attrs);
}

/// `m`'s entry point `name`, as a C caller calls it.
fn asC(comptime m: type, comptime name: []const u8) *const FnAsC(@TypeOf(@field(m, name))) {
    return @ptrCast(&@field(m, name));
}

/// Null for every pointer and zero for the rest.
fn hostileArgs(comptime Fn: type) std.meta.ArgsTuple(FnAsC(Fn)) {
    return std.mem.zeroes(std.meta.ArgsTuple(FnAsC(Fn)));
}

/// Whether an entry point takes a pointer at all. One that does not has no
/// null to refuse, so the second sweep has nothing to ask of it.
fn takesPointer(comptime Fn: type) bool {
    inline for (@typeInfo(Fn).@"fn".param_types) |p| {
        const P = p orelse continue;
        const info = @typeInfo(P);
        if (info == .pointer) return true;
        if (info == .optional and @typeInfo(info.optional.child) == .pointer) return true;
    }
    return false;
}

const Counts = struct {
    refused_before_init: usize = 0,
    survived_nulls: usize = 0,
};

//=============================================================================
// What each sweep walks, and the shape all three are written in
//
// `ownedEntryPoints` is the one statement of which declarations a sweep
// visits; each sweep adds only its own predicate on top of it.
//
// Each sweep is one function per module behind a thin driver. An `inline for`
// unrolls into the function containing it, and a compiler's peak memory is
// superlinear in the size of one function: a single loop over `c.modules` cost
// the null sweep about ten times more to compile, more than an ordinary
// machine holds in Debug.
//=============================================================================

/// Every entry point `m` is responsible for: each declaration in it with a C
/// calling convention that no earlier module in `c.modules` already declares,
/// minus the lifecycle exclusions above. A re-export is dropped rather than
/// swept once per module re-exporting it, which would inflate the count each
/// sweep's floor is measured against.
fn ownedEntryPoints(comptime m: type, comptime mi: usize) []const []const u8 {
    @setEvalBranchQuota(1_000_000);
    comptime var names: []const []const u8 = &.{};
    inline for (@typeInfo(m).@"struct".decl_names) |name| {
        const Decl = @TypeOf(@field(m, name));
        if (@typeInfo(Decl) != .@"fn") continue;
        if (@typeInfo(Decl).@"fn".attrs.@"callconv" == .auto) continue;
        if (isExcluded(name)) continue;
        comptime var earlier = false;
        inline for (c.modules, 0..) |other, oi| {
            if (oi < mi and @hasDecl(other, name)) earlier = true;
        }
        if (earlier) continue;
        names = names ++ [_][]const u8{name};
    }
    return names;
}

/// Every result-returning entry point must refuse a call made before init.
///
/// This is what `ZJOLT_ENTER` promises, and until this sweep existed nothing
/// checked that it was actually written at the top of each one. An entry point
/// that forgets it reaches Jolt with no factory registered and no allocator
/// installed.
fn sweepBeforeInit() !usize {
    var refused: usize = 0;
    inline for (c.modules, 0..) |m, mi| refused += try sweepBeforeInitModule(m, mi);
    return refused;
}

fn sweepBeforeInitModule(comptime m: type, comptime mi: usize) !usize {
    @setEvalBranchQuota(1_000_000);
    var refused: usize = 0;

    inline for (comptime ownedEntryPoints(m, mi)) |name| {
        const Decl = @TypeOf(@field(m, name));
        if (@typeInfo(Decl).@"fn".return_type != core.Result) continue;

        const got = @call(.auto, asC(m, name), hostileArgs(Decl));
        if (got != .not_initialized) {
            std.debug.print(
                "\n{s} returned .{s} before zjoltInit; every result-returning " ++
                    "entry point must open with ZJOLT_ENTER and return " ++
                    ".not_initialized\n",
                .{ name, @tagName(got) },
            );
            return error.EntryPointMissingInitGuard;
        }
        refused += 1;
    }

    return refused;
}

/// Every entry point that takes a pointer must survive being given null.
/// Result-returning ones must additionally *say* so, not report success.
/// Void-returning ones can only be observed not to crash — a hand-written `if
/// (x == nullptr) return;`, and this is what notices when one is missing.
fn sweepNulls() !usize {
    var survived: usize = 0;
    inline for (c.modules, 0..) |m, mi| survived += try sweepNullsModule(m, mi);
    return survived;
}

fn sweepNullsModule(comptime m: type, comptime mi: usize) !usize {
    @setEvalBranchQuota(1_000_000);
    var survived: usize = 0;

    inline for (comptime ownedEntryPoints(m, mi)) |name| {
        const Decl = @TypeOf(@field(m, name));
        if (comptime !takesPointer(Decl)) continue;

        const result = @call(.auto, asC(m, name), hostileArgs(Decl));

        if (@TypeOf(result) == core.Result and result == .ok) {
            std.debug.print(
                "\n{s} returned .ok when every pointer it was given was null\n",
                .{name},
            );
            return error.EntryPointAcceptedNull;
        }
        survived += 1;
    }

    return survived;
}

//=============================================================================
// Building an enum value nothing should accept
//
// Reading an unnamed enum tag is UB in C++ — the defect this sweep exists to
// catch. Zero never probes it, being valid on every enum today.
//=============================================================================

/// A tag no enumerator of `E` declares: one past its own highest — computed
/// from `E` itself, not a shared fixed sentinel, so a future enumerator large
/// enough to collide cannot silently defeat this. An enum that names the
/// integer's last value has none past it, and gets the highest it leaves out.
fn outOfRange(comptime E: type) @typeInfo(E).@"enum".tag_type {
    const info = @typeInfo(E).@"enum";
    const last = std.math.maxInt(info.tag_type);
    comptime var tag: comptime_int = 0;
    inline for (info.field_values) |value| tag = @max(tag, value + 1);
    if (tag > last) {
        tag = last;
        inline while (comptime std.mem.findScalar(comptime_int, info.field_values, tag) != null) tag -= 1;
    }
    return tag;
}

/// True when `T` is an `extern struct` with at least one enum field — the
/// shape every settings/desc struct a host populates and hands in by pointer
/// takes in this ABI (`ZJoltCollideShapeSettings.active_edge_mode`,
/// `ZJoltHingeConstraintDesc.space`, and so on). A pointer to anything else —
/// an opaque handle, or a struct with no enum in it — has nothing here worth
/// poisoning.
fn hasEnumField(comptime T: type) bool {
    if (@typeInfo(T) != .@"struct") return false;
    inline for (@typeInfo(T).@"struct".field_types) |F| {
        if (@typeInfo(F) == .@"enum") return true;
    }
    return false;
}

/// The struct type backing storage must be built for, if `P` is a single-object
/// pointer (or optional) to one with an enum field. Null otherwise: a struct
/// with no enum (a plain null already covers it), or a many-pointer
/// like `[*]const T` (its length stays zero, so the array is
/// never indexed regardless of what backs it).
fn structNeedingStorage(comptime P: type) ?type {
    return switch (@typeInfo(P)) {
        .pointer => |ptr| if (ptr.size == .one and hasEnumField(ptr.child)) ptr.child else null,
        .optional => |opt| switch (@typeInfo(opt.child)) {
            .pointer => |ptr| if (ptr.size == .one and hasEnumField(ptr.child)) ptr.child else null,
            else => null,
        },
        else => null,
    };
}

/// Zeroes `out` and puts every enum field out of range, in memory alone: the
/// value is one Zig's `T` cannot hold. The rest stays zero, as a host that
/// zeroes a settings struct leaves it.
fn poison(comptime T: type, out: *T) void {
    @memset(std.mem.asBytes(out), 0);
    const info = @typeInfo(T).@"struct";
    inline for (info.field_names, info.field_types) |name, F| {
        if (@typeInfo(F) == .@"enum") {
            const tag = outOfRange(F);
            @memcpy(std.mem.asBytes(&@field(out, name)), std.mem.asBytes(&tag));
        }
    }
}

/// Whether calling `Fn` through `enumHostileArgs` would put an out-of-range
/// value somewhere the callee can actually read: a top-level enum parameter,
/// or a pointer to a struct with an enum field. A function with neither has
/// nothing here to probe — `sweepNulls` already covers it, and calling it
/// again with the same null/zero arguments would just inflate this sweep's
/// count without testing anything new.
fn takesEnum(comptime Fn: type) bool {
    inline for (@typeInfo(Fn).@"fn".param_types) |p| {
        const P = p orelse continue;
        if (@typeInfo(P) == .@"enum") return true;
        if (structNeedingStorage(P) != null) return true;
    }
    return false;
}

/// A live handle this sweep can hand an entry point instead of null, keyed by
/// pointee TYPE, not by function — a new `*PhysicsSystem` parameter is covered
/// automatically. Just the one handle, deliberately: a live
/// Character/Ragdoll/Constraint/VehicleConstraint needs a fixture this sweep
/// lacks, so an entry point gated on one goes unreached past that gate (same
/// limit `sweepNulls` has). A system alone still reaches most of the surface.
fn liveHandleFor(comptime P: type, system: *core.PhysicsSystem) ?P {
    if (@typeInfo(P) != .pointer) return null;
    const ptr = @typeInfo(P).pointer;
    if (ptr.size != .one or ptr.child != core.PhysicsSystem) return null;
    return @as(P, @ptrCast(system));
}

/// Per-parameter backing storage for one call: a `poison`ed struct for every
/// parameter `structNeedingStorage` needs, and a zero-sized placeholder
/// elsewhere. Positionally keyed to `Fn`'s parameters. `enumHostileArgs`'s
/// pointers into it are valid while the caller's copy lives.
fn StorageFor(comptime Fn: type) type {
    const fields = @typeInfo(std.meta.ArgsTuple(Fn)).@"struct".field_types;
    comptime var types: [fields.len]type = undefined;
    inline for (fields, 0..) |F, i| {
        types[i] = structNeedingStorage(F) orelse u0;
    }
    return @Tuple(&types);
}

fn poisonStorage(comptime Fn: type, storage: *StorageFor(Fn)) void {
    const fields = @typeInfo(std.meta.ArgsTuple(Fn)).@"struct".field_types;
    inline for (fields, 0..) |F, i| {
        if (structNeedingStorage(F)) |S| poison(S, &storage[i]);
    }
}

/// `hostileArgs`, except: an enum parameter gets `outOfRange` instead of zero;
/// a struct-with-enum pointer points at the matching `storage` field instead
/// of null, so the callee's own null check does not block this; and
/// `*PhysicsSystem` gets `system`.
fn enumHostileArgs(
    comptime Fn: type,
    storage: *StorageFor(Fn),
    system: *core.PhysicsSystem,
) std.meta.ArgsTuple(FnAsC(Fn)) {
    var args = hostileArgs(Fn);
    inline for (@typeInfo(std.meta.ArgsTuple(Fn)).@"struct".field_types, 0..) |F, i| {
        if (@typeInfo(F) == .@"enum") {
            args[i] = outOfRange(F);
        } else if (structNeedingStorage(F) != null) {
            args[i] = &storage[i];
        } else if (liveHandleFor(F, system)) |handle| {
            args[i] = handle;
        }
    }
    return args;
}

/// Every entry point taking an enum by value, or a pointer to a struct with an
/// enum field, must survive that enum being out of range. Unlike `sweepNulls`,
/// doesn't require the result differ from `.ok`: a live system can legitimately
/// succeed regardless of the enum's value (e.g. `zjoltBodyAddBatch` on an empty
/// batch, correctly — nothing there for the garbage activation to apply to). A
/// crash is the only failure this sweep can tell apart from correct behaviour.
fn sweepEnumOutOfRange(system: *core.PhysicsSystem) !usize {
    var probed: usize = 0;
    inline for (c.modules, 0..) |m, mi| probed += try sweepEnumOutOfRangeModule(m, mi, system);
    return probed;
}

fn sweepEnumOutOfRangeModule(
    comptime m: type,
    comptime mi: usize,
    system: *core.PhysicsSystem,
) !usize {
    @setEvalBranchQuota(1_000_000);
    var probed: usize = 0;

    inline for (comptime ownedEntryPoints(m, mi)) |name| {
        const Decl = @TypeOf(@field(m, name));
        if (comptime !takesEnum(Decl)) continue;

        var storage: StorageFor(Decl) = undefined;
        poisonStorage(Decl, &storage);
        _ = @call(.auto, asC(m, name), enumHostileArgs(Decl, &storage, system));
        probed += 1;
    }

    return probed;
}

//=============================================================================
// The tests
//=============================================================================

test "every entry point refuses a call made before init" {
    @setEvalBranchQuota(1_000_000);

    // Whatever ran before this must not have left the library up. Deinit is a
    // no-op when it is already down, and refuses while handles are alive —
    // in which case the premise does not hold and there is nothing to measure.
    core.zjoltDeinit();
    if (core.zjoltIsInitialized()) return error.SkipZigTest;

    const refused = try sweepBeforeInit();

    // A floor, not the count: a sweep that matched nothing, or that stopped
    // part way, would otherwise pass silently. It has to sit close under the
    // real count to catch the second of those — far under it, most of the
    // sweep can go missing and still clear the bar. The real count is in the
    // high hundreds; most of the ABI does not return a result at all, but
    // returns the value and refuses by clearing an out-parameter.
    try std.testing.expect(refused >= 700);
}

test "every entry point survives null pointers" {
    @setEvalBranchQuota(1_000_000);

    const allocator = std.testing.allocator;

    var bridged = @import("memory.zig").bridge(allocator);
    var desc: core.InitDesc = .{ .allocator = &bridged };
    try std.testing.expectEqual(core.Result.ok, core.zjoltInitWithConfig(&desc, core.config_id));
    defer core.zjoltDeinit();

    const survived = try sweepNulls();

    // A floor close under the real count, for the reason the sweep above
    // states. Nearly every entry point in the ABI takes a pointer, so this is
    // the widest of the three sweeps.
    try std.testing.expect(survived >= 1300);
}

test "every entry point refuses an out-of-range enum" {
    @setEvalBranchQuota(1_000_000);

    // A live system rather than the raw zjoltInitWithConfig +
    // zjoltPhysicsSystemCreate this file otherwise sticks to: a real
    // broad-phase/object-layer setup is several structs of host callbacks, and
    // World already builds one correctly — reusing it here is less to get wrong
    // than re-deriving it, and this test's only interest in the system is a
    // live, non-null handle to hand to `liveHandleFor`.
    const zjolt = @import("zjolt.zig");
    const World = @import("integration_test.zig").World;

    try zjolt.init(.{ .allocator = std.testing.allocator });
    defer zjolt.deinit();

    var world = try World.init();
    defer world.deinit();

    const probed = try sweepEnumOutOfRange(world.system.handle);

    // A floor close under the real count, same as the two sweeps above. This
    // is the narrowest of the three: most enum parameters are reached (a
    // system handle covers body, batch and soft-body creation, and a settings
    // struct this sweep poisons directly needs no handle at all), but
    // constraints, characters, ragdolls and vehicles are gated behind handles
    // this sweep does not build.
    try std.testing.expect(probed >= 175);
}
