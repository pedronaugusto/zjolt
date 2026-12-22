//! ZJolt C declarations of a call's result: the enum every fallible entry
//! point returns, its name and the message behind it.
//!
//! Declared by `ffi/zjolt_core.h`; `core.zig` re-exports all three. A module of
//! its own because `../error.zig` turns results into Zig errors and the value
//! types in `math.zig` raise them, below everything else in `core.zig`.

pub const Result = enum(c_int) {
    ok = 0,
    not_initialized = 1,
    already_initialized = 2,
    config_mismatch = 3,
    out_of_memory = 4,
    invalid_argument = 5,
    buffer_too_small = 6,
    shape_invalid = 7,
    bad_format = 8,
    body_not_found = 9,
    unsupported = 10,
    io_error = 11,
    /// A save would have written less than the caller asked for — today, a
    /// whole-system state save made while the system holds characters that
    /// the save was not given.
    state_incomplete = 12,
};

pub extern fn zjoltResultName(result: Result) [*:0]const u8;

pub extern fn zjoltLastError() [*:0]const u8;
