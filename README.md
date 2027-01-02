# zjolt

[![CI](https://github.com/pedronaugusto/zjolt/actions/workflows/ci.yml/badge.svg)](https://github.com/pedronaugusto/zjolt/actions/workflows/ci.yml)

zjolt simulates rigid and soft bodies in Zig: collision shapes, joints,
characters, vehicles, ragdolls, cloth and hair, and queries over all of them.
It binds [Jolt Physics](https://github.com/jrouwe/JoltPhysics) 5.7.0, a pinned
dependency built with the patches in `patches/jolt` applied, through a C ABI
(`ffi/zjolt.h`) that a C or C++ host can link on its own.

Requires Zig 0.17.1.

Pre-1.0, so names and shapes can change between minor versions. There are no
compatibility aliases, so there is one spelling of everything.

## Usage

A ball that falls for a second. [`examples/usage.zig`](examples/usage.zig) is
this program: the tests build and run it, and the gate fails when the two
differ.

<!-- BEGIN GENERATED zig build docs -- usage -->
```zig
const std = @import("std");
const zjolt = @import("zjolt");

const Layers = struct { // 0 is what never moves, 1 is what does
    pub fn broadPhaseLayerCount() u32 {
        return 2;
    }
    pub fn broadPhaseLayerFor(layer: zjolt.ObjectLayer) zjolt.BroadPhaseLayer {
        return @intCast(layer);
    }
    pub fn objectCanCollideWithBroadPhase(object: zjolt.ObjectLayer, broad: zjolt.BroadPhaseLayer) bool {
        return object == 1 or broad == 1;
    }
    pub fn objectsCanCollide(a: zjolt.ObjectLayer, b: zjolt.ObjectLayer) bool {
        return a == 1 or b == 1;
    }
};

pub fn main(init: std.process.Init) !void {
    try zjolt.init(.{ .allocator = init.gpa });
    defer zjolt.deinit();
    const jobs = try zjolt.JobSystem.initThreadPool(.{});
    defer jobs.deinit();
    const system = try zjolt.PhysicsSystem.init(.{ .layers = zjolt.layersFromType(Layers) });
    defer system.deinit();
    const shape = try zjolt.Shape.initSphere(0.5, .{});
    defer shape.release();
    const ball = try system.bodies().createAndAdd(.{ .shape = shape, .object_layer = 1, .position = zjolt.rvec3(0, 10, 0) }, .activate);
    for (0..60) |_| _ = try system.step(1.0 / 60.0, 1, jobs);
    var stdout = std.Io.File.stdout().writerStreaming(init.io, &.{});
    try stdout.interface.print("a second later the ball is at y {d:.1}\n", .{system.bodies().getTransform(ball).position.y});
}
```
<!-- END GENERATED -->

`Layers` says which bodies can meet: each body is in an object layer, each
object layer in a broad-phase layer, which is a tree of its own, and Jolt asks
these four functions before it tests a pair. `step` returns which of the
world's limits it ran into, if any; this world is far from all of them.

## Install

```sh
zig fetch --save git+https://github.com/pedronaugusto/zjolt#v0.4.0
```

Import the Zig module:

```zig
const zjolt_dep = b.dependency("zjolt", .{ .target = target, .optimize = optimize });
exe.root_module.addImport("zjolt", zjolt_dep.module("zjolt"));
```

Or link the C library, from Zig or from a C or C++ host:

```zig
exe.root_module.linkLibrary(zjolt_dep.artifact("zjolt"));
```

Jolt is compiled from source by Zig's own clang, so there is no C++ toolchain,
SDK or system library to install; `x86_64-windows-msvc` alone needs the
Microsoft C++ standard library, on a Windows host.

## The API

Every entry point is named after the Jolt method it calls:

    JPH::BodyInterface::GetLinearVelocity   ->  zjoltBodyGetLinearVelocity
    JPH::Shape::GetSubType                  ->  zjoltShapeGetSubType
    JPH::HingeConstraint::SetTargetAngle    ->  zjoltHingeConstraintSetTargetAngle
    JPH::CharacterVirtual::ExtendedUpdate   ->  zjoltCharacterUpdate

The rule is `zjolt` + the type + the method, and `src/abi_test.zig` pairs the
two sides of the ABI by name with no hand-written list, so a name that breaks
it fails the build. Two departures: the interface is dropped where Jolt has
only one, so `BodyInterface`'s methods are `zjoltBody*`; and overloads become
distinct names, with a `Locked` suffix on the form that requires you to
already hold the body lock.

The Zig wrapper drops the prefix and the type, because the receiver supplies
both: `system.bodies().getLinearVelocity(body)`. Anything it does not wrap is
reachable through `zjolt.c`, one namespace per header — `zjolt.c.body`,
`zjolt.c.constraint`, `zjolt.c.query`. [docs/design.md](docs/design.md) has
the rules new surface follows.

## Scope

The scope is Jolt 5.7.0:

| Subsystem | Bound |
|---|---|
| Shapes | The convex primitives (box, sphere, capsule, cylinder, triangle, tapered capsule, tapered cylinder, convex hull), mesh, height field, plane, empty, both compounds, and the decorated shapes (scaled, rotated-translated, offset-centre-of-mass). A mutable compound's children move, are added and are removed at run time. Introspection, mesh and height-field read-back, and binary save and restore for a collision cook. |
| Materials | Per triangle on a mesh and per quad on a height field, resolved into every query hit. |
| The world | Broad-phase and object layers and their filters, the step with a job-system seam, contact and activation listeners, step listeners, and the combine callbacks for friction and restitution. |
| Bodies | Create, destroy, add, remove, motion type, teleport, kinematic move, activate, velocities, forces and impulses, shape swap, user data, collision groups, read/write body locks, and batched add and remove. |
| Queries | Ray casts, shape casts, overlap and point tests, in closest-hit, all-hits and streaming forms, each with broad-phase layer, object layer, body and shape filters. `TransformedShape` runs the same queries against a single placed shape, with no physics system at all. |
| Constraints | All twelve kinds (fixed, point, hinge, slider, distance, cone, swing-twist, six-DOF, gear, rack and pinion, pulley, path), with their motors, limits, springs and run-time state. |
| Characters | `CharacterVirtual` with ground state, stair walking, shape swapping, contact listeners and character-versus-character collision; and the rigid `Character`. |
| Vehicles | Wheeled and tracked, with the drivetrain (engine, transmission, differentials), wheel pose and force read-back, and manual or automatic gears. |
| Ragdolls | Skeletons, poses, settings and instances, driving to a pose kinematically or with motors, and the body ids that map a contact back to a limb. |
| Soft bodies, hair | Both, including the compute-backend seam hair needs. |
| State | Save and restore, whole-system or one body at a time, for rollback, replay and determinism checks. |
| Debug draw | Arrays of lines, triangles and text for the host to render. Jolt's geometry collection behind it is compiled under `-Ddebug_renderer`. |
| Scenes | A whole world described as data, saved and restored. |
| Custom shapes | A Zig host implements Jolt's own shape interface, convex or general, without writing C++. |
| Geometry | GJK and EPA against any two support functions, convex hull building, polygon clipping, triangle indexing, and the AABB tree builder and splitters `MeshShape` is packed from. Usable without a physics system. |
| Triangle collision | Collide or cast a convex shape or a sphere against triangles fed one at a time, with active-edge normals and internal-edge removal. |
| Reflection | Jolt's RTTI over its own registered types, and the ObjectStream text and binary formats, which are compiled under `-Dobject_stream`, on by default. |
| Constraint parts | All fourteen, ported to Zig rather than bound, so a custom constraint's inner loop makes no foreign call. |
| Deterministic maths | Jolt's own trigonometry, matrix inversion and half-float conversions, bit-for-bit, for a build that has to agree with a C++ one. |

Every public name in Jolt's headers either has an entry point of a matching
name or a line in `ci/coverage/` saying what makes it reachable, and every
entry point has a Zig caller; `bay dev check-coverage` fails otherwise.
[docs/design.md](docs/design.md) says what that does and does not prove.

Not bound: Jolt's DX12, Vulkan and Metal compute backends, which need those
SDKs and are not compiled — a host with a device implements
`ZJoltComputeInterface` and passes it to `zjoltComputeSystemCreate`. The CPU
backend is compiled and bound.

## Design

What a caller has to know. The reasoning is in
[docs/design.md](docs/design.md).

- **Callbacks cross as C function pointers, not C++ vtables.** Every Jolt
  interface — the two layer filters, `ContactListener`,
  `BodyActivationListener`, the four query filters — is a function-pointer
  table with a `user` pointer. `zjolt.layersFromType` builds the tables from a
  Zig struct at comptime, `zjolt.layersFromInstance` from a value, so a host
  writes no `callconv(.c)` and no per-ABI variant.
- **Queries stream.** The collector is what the ABI exposes; closest-hit and
  count-then-fill are sinks over the same traversal. `onHit` returns an enum
  rather than an early-out fraction, and it runs with a broad-phase read lock
  held: a failure is stashed, the query stopped, and the error raised once the
  locks are dropped, so a caller writes `try`.
- **The frame loop has its own path.** `getActiveBodies` then `getTransforms`
  reads what moved in two ABI crossings, walking the ids in chunks under
  `BodyLockMultiRead` rather than taking one body lock each. An id whose body
  was destroyed since the step is reported through a count, not a failed
  batch. Bit masks arrive as Zig types: `update_error` is a
  `packed struct(u32)`, degrees of freedom are `.allowed_dofs = .plane_2d`.
- **Preconditions return instead of aborting.** Failure is a returned value
  throughout, and `zjolt.lastError` carries the detail Jolt reports as a
  string. Jolt itself asserts where a library for a service would return, and
  several of those assertions sit on paths an ordinary caller reaches. Those are
  checked first, under the lock the call takes anyway: adding a body that is
  gone is `error.BodyNotFound`, an object layer without a place in the host's
  table `error.InvalidArgument`, destroying what is gone does nothing. A call
  from a callback of a step that would change the system is refused too; do it
  after the step. What is left ends the process with a line on stderr that names
  the assertion. Three are known. A velocity that is not a number is not looked
  for, as no call is made more often. A callback that reads what other jobs of
  the step write at that moment trips one. And `PhysicsSystem::Update` asserts
  that its error mask is empty one line before returning it, which is upstream's
  to judge.
  [docs/design.md](docs/design.md) has the rules.
- **Saved bytes are checked, not trusted.** A saved shape, scene, state or
  groom can come from anywhere: restoring it gives something the simulation
  can use, or `error.BadFormat`. The check is in the patches to Jolt and is
  fuzzed. A refused world state can leave the world part way; restore a good
  one before the next step.
- **Rollback is exact.** Restoring a saved state and stepping the same inputs
  again gives the same bytes, on one thread or several. The save must hold all
  of the state, characters included; a test replays every frame of a match and
  compares whole snapshots. Across processors and platforms that also takes
  `-Dcross_platform_deterministic`, below.
- **Ids are distinct types.** A sub-shape, a character, a collision group and a
  joint index each have their own type, so one cannot be passed for another.
- **The header and the Zig externs are compared by reflection.** A test pairs
  every struct field by name with its offset, every function's parameters,
  every enumerator and every constant. `zjoltAbiLayout()` and
  `ZJOLT_CONFIG_ID` catch a library and a caller compiled with different
  options.

## Allocators

`init(.{ .allocator = gpa })` routes every Jolt allocation through a
`std.mem.Allocator`. It is process-wide, because
[Jolt's own allocator is](https://github.com/jrouwe/JoltPhysics/blob/v5.7.0/Jolt/Core/Memory.h)
— five global function pointers — and a per-system parameter would be one this
package could not honour. A C host passes `malloc`/`free` in a few lines, as
`tests/c_smoke.c` does.

Jolt frees with `free(block)` and `aligned_free(block)`, with no size and no
alignment, while Zig requires both, so `src/memory.zig` stores a header ahead
of each block. Jolt's plain `allocate` takes no alignment argument yet puts
SIMD types in what it returns: the minimum it needs is read from
`zjoltDefaultAllocateAlignment()` rather than assumed to be 16, because on a
32-bit target it is 8. Static and thread-local storage exists before any hook
can be installed and is not covered.

## Limits

Jolt cannot go on without memory. When the allocator has none left, what zjolt
itself makes is `error.OutOfMemory`, but Jolt does not check what it allocates:
a failure inside it is one line to `trace`, and then the process aborts.

A world is stepped by one thread at a time: for a second one `step` is
`error.InvalidArgument`. Other threads may use its bodies meanwhile, and wait
where the step has the locks. A restore of its state has the world to itself.

One `JobSystem` can step several worlds at once, each from its own thread. A
step needs a barrier and its jobs for as long as it runs, and a step that finds
too few left is `error.InvalidArgument` rather than a wait without end. Give the
job system `max_barriers` of at least the number of worlds, and `max_jobs` of at
least 12 + 12 per thread for each collision step of each of them. It is rounded
up to a power of two. The defaults are 8 barriers and 2048 jobs.

## Build options

| Option | Default | Effect |
|---|---|---|
| `-Ddouble_precision` | `false` | World positions become `f64` (`JPH_DOUBLE_PRECISION`), for worlds too large for float precision. Changes the ABI. |
| `-Dobject_layer_bits` | `16` | Width of an object layer, 16 or 32. Changes the ABI. |
| `-Dcross_platform_deterministic` | `false` | The same calls in the same order give the same state, bit for bit, on two processors, at some cost in speed. Without it Jolt uses what the processor has, as a fused multiply-add, and two processors part. What of this is tested is below. |
| `-Denable_asserts` | on in Debug | Keeps Jolt's internal assertions. |
| `-Dsanitize_c` | `false` | Compiles the C and C++ with Zig's undefined-behaviour sanitizer. Off by default so the sanitizer runtime is never forced into a consumer's link; zjolt's own Debug runs turn it on. |
| `-Dsanitize_thread` | `false` | Compiles the C and C++ with ThreadSanitizer, on Linux and macOS. For a program that is itself built with it: with the program alone sanitized, the sanitizer does not see Jolt's atomics and reports races that are none. |
| `-Dshared` | `false` | Builds the C library as a shared object. |
| `-Ddebug_renderer` | `false` | Compiles Jolt's debug-draw geometry collection (`JPH_DEBUG_RENDERER`). |
| `-Dprofile` | `false` | Compiles Jolt's profiler (`JPH_PROFILE_ENABLED`), which instruments every `JPH_PROFILE` scope in Jolt's own source. |
| `-Dcpu_compute` | `true` | Compiles Jolt's CPU compute backend — what the hair solver runs on when the host lends no device. |
| `-Dobject_stream` | `true` | Compiles Jolt's reflective object stream (`JPH_OBJECT_STREAM`) and its text and binary editor format. |
| `-Dtrack_simulation_stats` | `false` | Tracks Jolt's per-body simulation stats (`JPH_TRACK_SIMULATION_STATS`). |
| `-Dtrack_broadphase_stats` | `false` | Tracks Jolt's broad-phase query stats (`JPH_TRACK_BROADPHASE_STATS`). |
| `-Dtrack_narrowphase_stats` | `false` | Tracks Jolt's per-shape-pair narrow-phase timing stats (`JPH_TRACK_NARROWPHASE_STATS`). |
| `-Dexternal_profile` | `false` | Routes Jolt's profile scopes to a host profiler (`JPH_EXTERNAL_PROFILE`) instead of Jolt's own. Mutually exclusive with `-Dprofile`, and wins over it. |

`-Dcross_platform_deterministic` covers what zjolt computes. What the host
computes and hands in has to agree as well: use `zjolt.trig` in place of the C
library's sine, and compile C and C++ of your own with `-ffp-contract=off`, as
zjolt does. The tests step one simulation as built for two x86-64 processors,
with and without a fused multiply-add, and compare the states. ARM has not been
compared with x86-64, nor one platform with another; Jolt does that for its own
releases.

Exactly 2 rows change the ABI — the two marked "Changes the ABI." above — and
each contributes one bit to `ZJOLT_CONFIG_ID`. The symbol names are identical
either way, so a consumer built against a differently configured header links
cleanly and then reads a different set of types than the library writes.
`zjoltInit` compares the two ids and returns `ZJOLT_RESULT_CONFIG_MISMATCH`
first, which is why the header's `zjoltInit` is a `static inline` wrapper
passing the caller's id rather than the library's.

The rest are compile-time scope. Every entry point is declared in every build:
one a flag turns off still exists and returns `ZJOLT_RESULT_UNSUPPORTED`, so a
caller never has to `#ifdef` around a declaration.

There is no `-Dsimd` option: Jolt derives every `JPH_USE_*` from the
compiler's own predefines, so the lever is the Zig target's CPU model. A cross
build resolves to the baseline model and compiles Jolt's AVX2 paths out, a
native build takes the host CPU, and `-Dcpu=x86_64_v3` raises either.
`zjolt.cpuFeatures()` reports the set the library was compiled with.

## Platforms

CI runs the suite on x86_64 Linux, aarch64 macOS and x86_64 Windows, and
compiles aarch64 and musl Linux, x86_64 macOS and aarch64 Windows besides
(`ci/workflow.json`).

## Development

zjolt is developed with [bay](https://github.com/pedronaugusto/bay). `bay dev
test` runs the Zig suite, the C smoke test and the example above, against the
C++ as a consumer builds it and under Zig's undefined-behaviour sanitizer;
`bay dev test-configurations` runs them in every build configuration that
changes the ABI or what is compiled in, or in the ones `-Dconfiguration=`
names; `bay ci` is the gate. [docs/design.md](docs/design.md) says how the
configurations are split over CI jobs.

Every Zig test runs the library through `std.testing.allocator`, which fails on
a leak, and `tests/c_smoke.c` drives the surface through the installed header
alone with a counting `malloc`/`free`. Three reflective sweeps run alongside
them, each finding its list by reflection: one calls every entry point with
nulls, one calls every entry point before `init`, and one hands every enum
parameter a value no enumerator names.

## Contributing

Issues and pull requests are welcome. Four things to know first:

- **A fix to Jolt is a patch in `patches/jolt`**, one concern each, written so
  that it can be offered upstream.
- **Run `bay ci` before pushing.**
- **Comments state a contract, not a narrative**, and `bay dev
  check-comments` fails a pull request over either half of that. A block above one declaration
  is at most six lines, a file header or a block under a `//===---===//` banner
  at most fourteen, and the register is documentation rather than
  conversation. The cap never justifies dropping a fact: units, ownership,
  lifetime, nullability, error conditions and ordering constraints come first.
- **New source files go in the explicit lists in `build.zig`.** There are no
  globs, so nothing starts compiling by accident.

## Licence

MIT, see [LICENSE](LICENSE), which covers this package's own code. Jolt Physics
is MIT, copyright Jorrit Rouwe and contributors.
