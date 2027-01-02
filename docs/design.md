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

One kind is a call on something that is not in the state the call needs: an id
whose body is gone, a body added twice, a static one that is moved. With
asserts off such a call writes through a freed pointer. There is one way from
an id to a body that is changed, to the parts and joints of a ragdoll and to the
list of constraints, `ffi/zjolt_access.h`: it takes the locks, gives what the
call needs or says by name why not, and `ci/access.zig` refuses any other. What
the call then does depends on who needs to know:

- A call that makes something, or whose effect the caller would otherwise miss,
  is an error by name: `add` of a body that is gone, `activate` of one that is
  not added, `moveKinematic` of a static one.
- Destroying and removing what is gone, putting it to sleep, and setting a
  property of it do nothing. They are ordinary at the end of a frame.
- A getter answers as its comment says, with zero or the identity.

The check and the call it guards run under one body lock, the one that Jolt's
`BodyInterface` takes for the call anyway. Another thread can therefore destroy
a body at any time between steps, and the call finds it there or gone, never
half of each. What names several bodies, a batch, a joint or a ragdoll, holds
the locks of all of them, and checks all before it changes one.

A callback of a step runs under the locks of its system, and a call from it that
took one would wait for itself. So the thread of a callback is marked: from it a
change is refused, and a read goes without the lock. A call between two steps
pays one comparison with zero for it.

The same is done with an object layer outside the host's table, with the numbers
a body, a shape or a soft body is made of, with a shape that has no mass on a
body that needs one, and with the limits of a system and of a job system. A
body made directly is checked as one restored from a file is.

A second kind is arithmetic drift. `Mat44::sRotation` asserts its quaternion is
unit length, and a body's rotation reaches it on every step — so a rotation
integrated over a few thousand frames eventually kills the process. Rotations
are renormalised as they cross the boundary; one that cannot be normalised at
all becomes the identity, because a visible failure to rotate is easier to find
than a silent rotation by NaN.

A third kind is Jolt's own diagnostics. Its default trace function is a stub
whose body is `JPH_ASSERT(false)`, so an application that never installs one
dies the first time Jolt has something to say. zjolt installs a trace thunk
unconditionally and falls back to stderr, so a missing hook costs you a line of
text rather than the process. The assertion hook has the same fallback: an
assertion that trips with no hook installed prints its text, file and line
before the process ends.

One it does *not* work around, because the judgement is upstream's to make:
`PhysicsSystem::Update` asserts that its error mask is empty one line before
returning it. The mask exists so a host can notice it has under-provisioned a
limit and degrade; in a build with asserts on, that condition breaks into the
debugger first. It is documented where it is returned, and the suite reads the
mask by installing an assert hook that declines the breakpoint — which is what
that hook is for.

## Saved bytes are not trusted

A shape cache, a scene file and a rollback snapshot can all come from another
machine. Jolt checks that a stream did not end early, but not what it said: an
index past the end of an array, a triangle block outside its buffer or a NaN in
a body's position reached the simulation. The series in `patches/jolt` adds
that check where each type is read. What restores is a value the simulation
can use, and anything else is `ZJOLT_RESULT_BAD_FORMAT`. A corrupt length no
longer decides how much memory is allocated either.

Making a shape, a body or a joint asks the same checks, so what was made can be
saved and restored. What changed since, by a setter or by a step that
overflowed, is checked when a scene is saved: it is refused there, and not when
it is loaded. So is a body that was given products of inertia no body can have,
which making it does not look for.

In front of the payload, a buffer form carries a container: a magic tag, a
container version, the library's config id, the Jolt version, the payload
length and a CRC-32 of all that follows it. It names what is wrong with a file
that is not one of ours, is from another build, or was damaged. It is not the
defence: the fuzz targets in `src/fuzz_test.zig` seal every corrupted payload
again, so what they drive is the parser behind it. A stream form has the first
four only.

A refused world state can leave the world part way through the restore, since
Jolt writes bodies as it reads them. Restore a good state before stepping it.

Two readers do trust their input. The debug recorder's playback reads
recordings made by the same tool. The object stream is Jolt's text and binary
editor format for authored assets; it is parsed by Jolt's own reflection, and
what it describes is checked as far as creating it checks it.

## Numbers that overflow

The range that making and restoring allow is what Jolt's broad phase can work
with. It does not keep a step from overflowing, since that takes values together
with the mass, the shape and the time they act for. A body that overflowed reads
NaN from `getPosition` and `getLinearVelocity`, takes no part in queries or
collisions, and leaves the other bodies as they are. Destroy it, or give it a
finite position, rotation and velocity, and it is simulated again. Where
assertions are on, Jolt stops at the NaN unless `assert_failed` returns false.

Measured in a debug build on x86-64, within 60 steps, as examples and not as a
limit: a box of 1 m on a fixed joint anchored 1e4 m away, the same on a point
joint anchored 1e6 m away, and a box of 0.1 m on a hinge 3e4 m away.

## Build hygiene

- Source lists are explicit, never globs — a new pin of Jolt cannot silently
  change what compiles.
- No `-fno-access-control`. The FFI layer uses only Jolt's public API, so it
  has no reason to defeat C++ access checking and no coupling to Jolt
  internals.
- UBSan is **not** blanket-disabled, and it is **not** forced on consumers
  either. `-Dsanitize_c` is off by default, because Zig's sanitizer emits calls
  into a runtime linked only into a compilation that is itself sanitized — a
  consumer who forgets to forward `optimize` would get a link failure naming
  `__ubsan_handle_shift_out_of_bounds` and nothing they could act on. zjolt's
  own suite runs with it on.
- Build options are declared once and mirrored into a Zig `options` module, so
  the wrapper cannot disagree with how the C++ was compiled — and
  `zjoltInit` checks the two at run time as well, because Jolt reacts to that
  particular disagreement by calling `std::abort()`.
- One translation unit per concern on both sides of the boundary.
- The build configurations are jobs of their own in `ci/workflow.json`, and not
  its `configurations`: that would compile Jolt again inside the source checks,
  for a consumer that is only built. The one consumer there now takes 6 min 36 s
  of a job of 7 min 33 s, whose limit is 10 (hosted, from cold, December 2026).
  A job runs the suite, the C smoke test against the installed header, and a Zig
  program against the package's module, each in its configuration. It holds two
  configurations at most: the Linux suite, which compiles Jolt twice, took
  7 min 53 s of the same 10.

## The instruction set is the target's, not an option

There is deliberately no `-Dsimd`. Jolt derives every `JPH_USE_*` from the
compiler's own predefines — `__AVX2__`, `__SSE4_2__`, `__F16C__`, `__FMA__`
(`Jolt/Core/Core.h`) — so the lever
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

It changes results, though, in the last bits: Jolt multiplies and adds in one
rounding where the processor can. `-Dcross_platform_deterministic` takes that
out of Jolt's source, and `-ffp-contract=off` keeps Clang from putting it back.
The flag is on every build, so that only Jolt's source decides where it is done.

`JPH_DISABLE_CUSTOM_ALLOCATOR` is not an option either, and that one never
will be: it compiles away the five function pointers
`Jolt/Core/Memory.h` declares, which
are the whole of `init(.{ .allocator = ... })`. Exposing it would leave that
argument accepted and ignored.

## Jolt is a pinned dependency

`build.zig.zon` pins Jolt by commit and hash. The build applies `patches/jolt`
to it in order; each patch says in its message what it fixes or makes readable,
and stands alone so that it can be offered upstream and dropped when a release
carries it. To
move the pin: rebase the series on the new tag, compare `jolt_sources` in
`build.zig` with the unconditional list in `Jolt/Jolt.cmake`, and run `bay ci`.
The `static_assert`s in `ffi/zjolt_abi.cpp` stop the build when a type, a
constant or an enumerator's value moved, and `bay dev check-coverage` names
every public name that is new.

What the binding still works around, checked against 5.7.0:

- **Jolt does not check its allocations.** What zjolt itself constructs goes
  through a checked helper (`zjolt::New`) and is `OutOfMemory`. Where memory
  runs out inside Jolt there is no way back, so the allocation hook stops the
  process there, with a line to `trace` that says how much was asked for.
- **A character's `mSupportingVolume` defaults to a plane that supports
  everything**, which reports a wall as ground. `zjoltCharacterCreate` places
  it at the bottom of the shape.
- **A soft body divides by its iteration count and indexes its vertices with
  what it is given**, both unchecked. The boundary checks both.
- **The default trace function asserts.** zjolt always installs its own.
- **`PhysicsSystem::Update` asserts on the error mask it returns.** Left as it
  is; see "Validation at the boundary".

## The ABI guard

`src/c/` is written by hand, and neither compiler checks it against `ffi/*.h`.
`src/abi_test.zig` does, by reflection over the translated header: every
struct's fields paired by name with their offsets, every function's
parameters, every enumerator and every constant, each compared by size,
alignment, signedness and int-versus-float. Pairing by name matters: two
adjacent fields of one size can swap places without any offset moving. A
declaration it cannot classify is a compile error, so it cannot quietly cover
less.

It does not compare signedness across an enum, whose underlying type C leaves
to the compiler. That is unobservable while no enumerator is negative, so the
test requires that none is. It also sees every C pointer as `[*c]T`, and
compares the pointee by size and alignment only; `tests/c_smoke.c` drives the
same calls through the header itself.

A guard that has gone vacuous looks like a passing build. `bay dev probe` breaks
each invariant in `ci/probes/` in a copy of the tree, one at a time, and
requires the failure that probe names.

## Coverage of Jolt

`bay dev check-coverage` reads the public names out of the Jolt headers the
build compiles. A name whose words appear in order in an entry point's is
covered. Every other needs a line in `ci/coverage/`: `BOUND` (its effect is
reachable through the entry points named), `EXTENSION` (a C++ virtual,
delivered as a callback), `LANGUAGE` (Zig provides it), `ZIG` (zjolt provides
it without crossing the ABI) or `INTERNAL` (upstream marks it so, which is
recomputed and not believed). It also requires a Zig caller for every entry
point, or a line in `ci/coverage/zig_native.txt` naming the Zig declaration
that replaces it and the test that compares the two.

It matches names, not behaviour, and checks that evidence exists, not that it
is right. It does not see operators, macros or names under four characters.

## Adding to the binding

A subsystem is `ffi/zjolt_<area>.h` and `.cpp`, `src/c/<area>.zig`,
`src/<area>.zig` and its exports in `src/zjolt.zig`. The header is listed in
`public_headers`, the `.cpp` in `zjolt_ffi_sources`, both in `build.zig`; the
umbrella `ffi/zjolt.h` includes the one, and `src/c.zig` lists the module.

- **Names are load-bearing.** Type `Foo` is `ZJoltFoo`, the constant `foo_bar`
  is `ZJOLT_FOO_BAR`, and so is the field `bar` of an enum `Foo`. A name that
  breaks this fails the build.
- **The verb says who owns it.** `zjoltFooDestroy` and `deinit` free an object
  with one owner. `zjoltFooRelease` and `release` drop one reference.
- **An entry point that can fail returns `ZJoltResult`**, opens with
  `ZJOLT_ENTER(outs...)`, checks pointers with `zjolt::Present`, and reports
  through `zjolt::SetError`.
- **The declared surface does not depend on the build options.** What a build
  left out returns `ZJOLT_RESULT_UNSUPPORTED`.
- **A Jolt reference count moves only in `zjolt::Own`, `zjolt::HostRetain` and
  `zjolt::HostRelease`**, which also count live handles, so that
  `zjoltDeinit` can refuse while one is out. A new `JPH::RefTarget` starts at
  zero, not one.
- **Nothing unwinds out of a callback.** Jolt is compiled without exceptions
  and holds locks across them; a Zig error is stored and raised after the call.
- **A subsystem owes one test of what it is for**, and the same scenario in
  `tests/c_smoke.c`.
