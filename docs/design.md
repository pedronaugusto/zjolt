# Design notes

Why the binding has the shape it has. These are the decisions behind the
summaries in `README.md`; a caller needs the summaries, a maintainer needs
these.

## Callbacks cross as C, not as C++

Jolt asks the host questions through abstract C++ classes: which broad-phase
layer an object layer lives in, whether two layers collide, what to do about a
contact. A binding has two ways to carry that across a language boundary.

One is to mirror the C++ vtable into the target language and hand Jolt a
pointer to it. It works, and it makes vtable layout part of your ABI — so the
host ends up writing per-ABI variants of its own callbacks, because the
Microsoft convention returns a small struct through a hidden pointer and the
SysV one does not. That is a real bug class, and it lands in the *consumer's*
code, where it is hardest to notice.

zjolt does the other thing. Every interface is a plain function-pointer table:

```c
typedef struct ZJoltBroadPhaseLayerInterface {
  uint32_t (*num_broad_phase_layers)(void *user);
  ZJoltBroadPhaseLayer (*broad_phase_layer_for_object_layer)(void *user, ZJoltObjectLayer layer);
  const char *(*broad_phase_layer_name)(void *user, ZJoltBroadPhaseLayer layer);
  void *user;
} ZJoltBroadPhaseLayerInterface;
```

The C++ side implements the real `JPH::BroadPhaseLayerInterface` and forwards.
C++ vtable layout stops being ABI, and `zjolt.layersFromType` turns an ordinary
Zig struct into the table at comptime — no `callconv(.c)` in host code, no
branch on the target's ABI, on any platform. `user` is what makes the same
table serve a scheme that is not known until run time: `zjolt.layersFromInstance`
takes a value instead of a type, passes it as each method's first argument, and
is otherwise the same three tables.

The same shape covers `ObjectVsBroadPhaseLayerFilter`, `ObjectLayerPairFilter`,
`ContactListener`, `BodyActivationListener` and the four query filters.

## Queries stream

Jolt finds hits with a *collector* — an object it calls once per hit, as it
finds them. A binding can either surface that or hide it behind "give me all
the hits", and hiding it costs more than it looks: the caller's buffer is not
the expensive part. `AllHitCollisionCollector` accumulates into an unbounded
array, and a `CollideShapeResult` is around a kilobyte, because it embeds two
`StaticArray<Vec3, 32>` faces whether or not faces were asked for. Answering a
count and then a fill that way is two traversals and two copies of every hit.

So the collector is what zjolt exposes, and the other two forms are built on
it:

```zig
var nearby: struct {
    count: usize = 0,
    pub fn onHit(self: *@This(), hit: zjolt.CollideShapeHit) zjolt.HitAction {
        if (hit.penetration_depth > 0.1) self.count += 1;
        return .@"continue";
    }
} = .{};
try system.queries().collideShapeEach(.{ .shape = probe, .position = here }, null, &nearby);
```

Closest-hit and count-then-fill are two more sinks over the same traversal,
so nothing accumulates in any of them and the three cannot drift apart.

The callback returns an **enum**, never a fraction. Jolt's collectors assert
that the early-out fraction only ever decreases, and with assertions compiled
out an increasing one violates a precondition the narrow phase relies on. The
narrowed value is computed from the hit on the C++ side, where it cannot be got
wrong.

`onHit` may fail. It may not fail *into Jolt*: it runs inside the traversal
with a broad-phase read lock held, so the wrapper stashes the error, stops the
query, and raises it once every lock has been dropped. A caller writes `try`.

## The frame loop has its own path

Jolt names bodies by id, and reading one body's transform takes a body lock.
That is the right shape for the occasional query and the wrong shape for what a
renderer does every frame, which is read the transform of every body that
moved — one ABI crossing and one lock per body, thousands of times.

So there is a second path for exactly that:

```zig
var ids: [1024]zjolt.BodyId = undefined;
const awake = try system.getActiveBodies(.rigid_body, &ids);  // what moved
_ = try system.getTransforms(awake, &positions, &rotations);
```

Bit masks arrive as Zig types rather than integers — what a step returns is a
`packed struct(u32)`, and a body's degrees of freedom are
`.allowed_dofs = .plane_2d` rather than an `@enumFromInt` of an OR. Both are
layout-identical to the C enums they mirror; the C header spells them as
enumerators only because C has no better way to name bits.

`getTransforms` walks the ids in chunks under `BodyLockMultiRead`, which
computes one mutex mask for a whole batch. Per-frame read-back becomes two
crossings and a handful of lock acquisitions instead of 2N of each. An id whose
body was destroyed since the step is reported through a count rather than
failing the batch, because that is ordinary rather than exceptional.


## Validation at the boundary

Jolt is a library for a game engine, which means it asserts where a library for
a service would return. Several of those assertions sit on paths an ordinary
caller reaches, and in a build with asserts on they abort the process.

One kind is arithmetic drift. `Mat44::sRotation` asserts its quaternion is
unit length, and a body's rotation reaches it on every step — so a rotation
integrated over a few thousand frames eventually kills the process. Rotations
are renormalised as they cross the boundary; one that cannot be normalised at
all becomes the identity, because a visible failure to rotate is easier to find
than a silent rotation by NaN. Jolt's setters that assert on a static body get
the same treatment: they do nothing rather than abort. So does `max_bodies`
past the range of a Jolt body id, which otherwise asserts much later, while
handing one out.

A second kind is Jolt's own diagnostics. Its default trace function is a stub
whose body is `JPH_ASSERT(false)`, so an application that never installs one
dies the first time Jolt has something to say. zjolt installs a trace thunk
unconditionally and falls back to stderr, so a missing hook costs you a line of
text rather than the process.

One it does *not* work around, because the judgement is upstream's to make:
`PhysicsSystem::Update` asserts that its error mask is empty one line before
returning it. The mask exists so a host can notice it has under-provisioned a
limit and degrade; in a build with asserts on, that condition breaks into the
debugger first. It is documented where it is returned, and the suite reads the
mask by installing an assert hook that declines the breakpoint — which is what
that hook is for.

The last kind is deserialisation, and it is the interesting one. Jolt is otherwise
well-behaved about its own reads — a shape restore tests `IsEOF()` and
`IsFailed()` after every stage. There is one exception.

`Shape::sRestoreFromBinaryState` reads the shape's type from the stream and
passes it straight to a table lookup **before** checking whether that read
succeeded. A byte outside the enum's range is an out-of-bounds index. Handing
`zjoltShapeRestore` a buffer of ordinary text reproduces it.

So a saved shape here is Jolt's payload behind a 32-byte container: a magic
tag, a container version, the library's config id, the Jolt version, the
payload length and a CRC-32. Restore validates all of it before Jolt sees a
byte, which turns four different kinds of wrong input into four different clean
errors:

- not a shape at all → rejected on the tag
- written by a different Jolt, or a different precision setting → rejected on
  the stamp, rather than reinterpreted into a plausible-looking wrong shape
- truncated, or with trailing bytes → rejected on the length
- damaged in storage → rejected on the checksum

Underneath, Jolt's own truncation handling is exercised deliberately rather
than assumed: a test rebuilds the container around *every* truncated prefix of
a real payload, so the parser genuinely runs out of input each time. All of
them are refused.

What this does **not** claim: it is not a defence against a crafted payload
that carries a matching checksum. A shape cache is something your own cook
wrote to local disk, and should be treated that way.


## Build hygiene

- Source lists are explicit, never globs — a re-vendor cannot silently change
  what compiles.
- No `-fno-access-control`. The FFI layer uses only Jolt's public API, so it
  has no reason to defeat C++ access checking and no coupling to Jolt
  internals.
- UBSan is **not** blanket-disabled, and it is **not** forced on consumers
  either. `-Dsanitize_c` is off by default, because Zig's sanitizer emits calls
  into a runtime linked only into a compilation that is itself sanitized — a
  consumer who forgets to forward `optimize` would get a link failure naming
  `__ubsan_handle_shift_out_of_bounds` and nothing they could act on. zjolt's
  own Debug runs pass `-Dsanitize_c=true` explicitly, so real undefined
  behaviour in zjolt's C++ still surfaces.
- Build options are declared once and mirrored into a Zig `options` module, so
  the wrapper cannot disagree with how the C++ was compiled — and
  `zjoltInit` checks the two at run time as well, because Jolt reacts to that
  particular disagreement by calling `std::abort()`. See
  [UPSTREAM.md](../UPSTREAM.md).
- One translation unit per concern on both sides of the boundary.


## The instruction set is the target's, not an option

There is deliberately no `-Dsimd`. Jolt derives every `JPH_USE_*` from the
compiler's own predefines — `__AVX2__`, `__SSE4_2__`, `__F16C__`, `__FMA__`
([`Jolt/Core/Core.h`](../libs/JoltPhysics/Jolt/Core/Core.h)) — so the lever
already exists and it is the Zig target's CPU model. A zjolt option that
defined `JPH_USE_AVX2` without also raising that model would turn on
intrinsics the compiler is not permitted to select; one that raised both
would be a second home for a fact the target already holds.

Which means a CROSS build is a baseline one: `-Dtarget=x86_64-linux-gnu`
resolves to the `x86_64` model, which is SSE2, and Jolt's AVX2 paths are
compiled out of it. A native build takes the host CPU instead, so on a host
that has AVX2 `zjolt.cpuFeatures().avx2` is true with no options at all.
Raise a cross build the way any Zig build does:

```
zig build -Dcpu=x86_64_v3            # AVX2, F16C, FMA, BMI, LZCNT
zig build -Dtarget=x86_64-linux-gnu -Dcpu=x86_64_v2
```

What is not acceptable is that this be invisible, which it was.
`zjolt.cpuFeatures()` (C: `zjoltCpuFeatures`) reports the `JPH_USE_*` set the
LIBRARY was compiled with, read from inside it, one flag per Jolt macro. It
is not part of `ZJOLT_CONFIG_ID`: an instruction set changes speed, never a
layout, so a consumer compiled for a different one still agrees about every
struct and `zjoltInit` has no reason to refuse it.

`JPH_DISABLE_CUSTOM_ALLOCATOR` is not an option either, and that one never
will be: it compiles away the five function pointers
[`Jolt/Core/Memory.h`](../libs/JoltPhysics/Jolt/Core/Memory.h) declares, which
are the whole of `init(.{ .allocator = ... })`. Exposing it would leave that
argument accepted and ignored.

