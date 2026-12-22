//! The pointer conversions the C boundary needs and no build checks. A pointer
//! that comes back from C is given its type here and nowhere else, so what has
//! to be true of it is written once, beside the cast.

const std = @import("std");

/// The context a callback was registered with. C hands back the pointer it was
/// given, so `user` is a live `*T` as long as the registration kept its rule.
pub fn context(comptime T: type, user: ?*anyopaque) *T {
    return @ptrCast(@alignCast(user.?));
}

/// `context` for a callback that only reads what it borrowed: the C field is a
/// mutable `void *` whatever the callback does with it.
pub fn borrowed(pointer: anytype) *anyopaque {
    return @ptrCast(@constCast(pointer));
}

/// A handle C returns as `const`, as the mutable one the wrapper holds. The
/// object behind it was created mutable; `const` is C's promise about the call
/// that returned it, not about the object.
pub fn mutable(handle: anytype) *Pointee(@TypeOf(handle)) {
    return @constCast(handle);
}

fn Pointee(comptime Pointer: type) type {
    return @typeInfo(Pointer).pointer.child;
}

/// The `count` elements C says `pointer` has. A null pointer is C's empty
/// array, whatever count comes with it.
pub fn span(pointer: anytype, count: usize) Span(@TypeOf(pointer)) {
    if (@typeInfo(@TypeOf(pointer)) != .optional) return pointer[0..count];
    return if (pointer) |first| first[0..count] else &.{};
}

fn Span(comptime Pointer: type) type {
    const many = switch (@typeInfo(Pointer)) {
        .optional => |optional| @typeInfo(optional.child).pointer,
        else => |info| info.pointer,
    };
    return if (many.attrs.@"const") []const many.child else []many.child;
}

/// `size` bytes at an untyped address.
pub fn bytes(pointer: ?*anyopaque, size: usize) []u8 {
    return span(@as(?[*]u8, @ptrCast(pointer)), size);
}

/// `size` bytes at an untyped address, to read.
pub fn constBytes(pointer: ?*const anyopaque, size: usize) []const u8 {
    return span(@as(?[*]const u8, @ptrCast(pointer)), size);
}

/// `items` as the element type the other side declares for the same memory: a
/// wrapper holding one handle for the handle, the floats of a matrix.
pub fn elements(comptime Element: type, items: anytype) Elements(Element, @TypeOf(items)) {
    const Item = @typeInfo(@TypeOf(items)).pointer.child;
    comptime {
        std.debug.assert(@sizeOf(Item) % @sizeOf(Element) == 0);
        std.debug.assert(@alignOf(Item) >= @alignOf(Element));
    }
    return @ptrCast(items);
}

fn Elements(comptime Element: type, comptime Slice: type) type {
    return if (@typeInfo(Slice).pointer.attrs.@"const") []const Element else []Element;
}
