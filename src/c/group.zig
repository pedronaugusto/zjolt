//! ZJolt C declarations for collision group filters.
//!
//! Mirrors `ffi/zjolt_group.h` exactly: a declaration belongs to the module
//! named after the header that declares it, so there is nothing to decide
//! and nothing to drift. `src/c.zig` lists every one of these and is what
//! the ABI cross-check and the misuse sweep walk.

const core = @import("core.zig");

// Re-exported so a caller of this module sees one namespace rather than
// having to know which header a shared primitive came from.
pub const BodyId = core.BodyId;
pub const GroupFilter = core.GroupFilter;
pub const PhysicsSystem = core.PhysicsSystem;
pub const Result = core.Result;

/// `invalid` means "no group": a body carrying it collides with everything.
pub const GroupId = enum(u32) {
    invalid = 0xffff_ffff,
    _,

    pub fn init(index: u32) GroupId {
        return @fromBackingInt(index);
    }
};

/// One part of a group: a limb of a ragdoll, a wheel of a vehicle.
pub const SubGroupId = enum(u32) {
    invalid = 0xffff_ffff,
    _,

    pub fn init(index: u32) SubGroupId {
        return @fromBackingInt(index);
    }
};

/// Past this, Jolt's `(n * (n - 1)) / 2` table sizing overflows 32 bits.
pub const group_filter_max_sub_groups: u32 = 65535;

pub const CollisionGroup = extern struct {
    filter: ?*const GroupFilter = null,
    group_id: GroupId = .invalid,
    sub_group_id: SubGroupId = .invalid,
};

pub const CustomGroupFilter = extern struct {
    can_collide: ?*const fn (
        user: ?*anyopaque,
        group_id1: GroupId,
        sub_group_id1: SubGroupId,
        group_id2: GroupId,
        sub_group_id2: SubGroupId,
    ) callconv(.c) bool = null,
    user: ?*anyopaque = null,
};

pub extern fn zjoltGroupFilterTableCreate(num_sub_groups: u32, out: **GroupFilter) Result;

pub extern fn zjoltGroupFilterCustomCreate(callbacks: *const CustomGroupFilter, out: **GroupFilter) Result;

pub extern fn zjoltGroupFilterAddRef(filter: *const GroupFilter) void;

pub extern fn zjoltGroupFilterRelease(filter: *const GroupFilter) void;

pub extern fn zjoltGroupFilterGetRefCount(filter: *const GroupFilter) u32;

pub extern fn zjoltGroupFilterIsTable(filter: *const GroupFilter) bool;

pub extern fn zjoltGroupFilterGetNumSubGroups(filter: *const GroupFilter) u32;

pub extern fn zjoltGroupFilterTableDisableCollision(filter: *GroupFilter, sub_group1: SubGroupId, sub_group2: SubGroupId) Result;

pub extern fn zjoltGroupFilterTableEnableCollision(filter: *GroupFilter, sub_group1: SubGroupId, sub_group2: SubGroupId) Result;

pub extern fn zjoltGroupFilterTableIsCollisionEnabled(filter: *const GroupFilter, sub_group1: SubGroupId, sub_group2: SubGroupId, out_enabled: *bool) Result;

pub extern fn zjoltBodySetCollisionGroup(system: *PhysicsSystem, body: BodyId, group: ?*const CollisionGroup) void;

pub extern fn zjoltBodyGetCollisionGroup(system: *const PhysicsSystem, body: BodyId, out: *CollisionGroup) void;

pub extern fn zjoltBodyInvalidateContactCache(system: *PhysicsSystem, body: BodyId) void;
