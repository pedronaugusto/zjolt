//! The C++ twins of the bench rows, defined in bench/baseline.cpp.

pub extern fn zjolt_baseline_open(rows: u32) ?*anyopaque;
pub extern fn zjolt_baseline_close(world: *anyopaque) void;
pub extern fn zjolt_baseline_step(world: *anyopaque, dt: f32, times: u64) u32;
pub extern fn zjolt_baseline_raycast(world: *anyopaque, origins: [*]const [3]f32, count: u32, times: u64) u64;
pub extern fn zjolt_baseline_position(world: *anyopaque, times: u64) f32;
pub extern fn zjolt_baseline_rotation(world: *anyopaque, times: u64) f32;
pub extern fn zjolt_baseline_velocity(world: *anyopaque, times: u64) f32;
pub extern fn zjolt_baseline_set_velocity(world: *anyopaque, times: u64) void;
pub extern fn zjolt_baseline_impulse(world: *anyopaque, times: u64) void;
pub extern fn zjolt_baseline_rollback(world: *anyopaque, times: u64) bool;
