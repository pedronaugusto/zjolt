# The ABI guard

How the C header and the Zig externs are held to each other, and how the
guard itself is tested. `README.md` states the counts; this states the
mechanism.


The Zig side hand-writes `extern struct`s mirroring `zjolt.h`. Nothing in
either compiler checks those two declarations still agree — a field reordered
on one side and not the other is silent corruption, not a build error.

A test `@cImport`s `zjolt.h` and compares the two namespaces declaration by
declaration: every struct field paired **by name** with its offset, every
function's parameter count and variadic-ness, every enumerator's value, every
constant. Wherever a type crosses — field, parameter, return value — it is
compared by size, alignment **and scalar identity**: signedness, and
int-versus-float. Two integers of the same width are interchangeable to
`@sizeOf`, so a `uint32_t` declared as `i32` passes a layout comparison and
then reinterprets every value above 2^31. Nothing is listed by hand — the
check discovers what to compare by reflecting over `c.zig`, and a declaration
it cannot classify is a compile error rather than a silent pass, so it cannot
quietly stop covering something. The `@cImport` is test-only; the shipped
module never runs translate-c.

Signedness is the one comparison skipped across an enum, and skipped for a
reason rather than out of tolerance: C leaves an enum's underlying type to the
implementation, and the implementations disagree — clang and gcc pick an
unsigned type when no enumerator is negative, MSVC uses `int`. Comparing it
would fail a correct binding on one toolchain and pass it on another. What
makes skipping it safe is a precondition, and the check asserts the
precondition instead of assuming it: **no enumerator in this ABI may be
negative**, because that is exactly when the implementation's choice becomes
observable.

Pairing fields *by name* is the part that matters. Two same-sized adjacent
fields swapping places leaves the sequence of offsets identical, so a positional
comparison — or a digest folded over offsets alone — passes a swap that
reinterprets both fields.

A check that guards everything else cannot be trusted on its own word: a
refactor that quietly makes it vacuous looks exactly like a passing build. So
`ci/check-abi-drift.sh` applies each kind of deliberate drift one at a time —
that swap, a dropped parameter, a widened parameter, a renumbered enumerator, a
narrowed enum tag, a moved mask bit, a drifted constant, an extern deleted from
the Zig side, a field added to the header alone, a field's signedness flipped, a
negative enumerator, an extern replaced by a Zig helper wearing the same name,
and a module dropped from `src/c.zig`'s list — and asserts each is refused
with a `zjolt ABI drift:` message.

The same script mutates every other guard, since a guard nothing tests is a
guard nobody has checked: the entry-point preamble that turns a call made
before `zjoltInit` into a result rather than a walk through an uninitialised
allocator, the allocator seam, the callback error path that stashes a failure
instead of unwinding across a Jolt callback, the analysis sweep that forces Zig
to look at wrappers nothing calls, the floors that stop a misuse sweep from
quietly covering less of the ABI than it did, the coverage classifier, the
host reference count behind `zjoltLiveHandleCount`, the comment budget, the
mirror between this roster and the hosted one, and the two guards over the
documents —
`ci/check-numbers.sh` and `ci/check-examples.sh`, which are mutated by editing
a document rather than a source. The guards are listed rather than counted:
`ci/check-numbers.sh` reads digits, so a number written in words is a number
nothing checks. Each of those declares
the signal that must appear, so a mutation that fails for an unrelated reason
is reported as a wrong failure rather than counted as the guard doing its job.
None is missed. `README.md` states how many there are, and
`ci/check-numbers.sh` fails the build when that count and the tree drift
apart. It runs under `ci/run.sh --full`.

Its limit: translate-c renders every C pointer as `[*c]T`, so pointee
types are compared only by size and alignment — a `float *` declared as `*i32`
would pass. `tests/c_smoke.c` drives the same scenarios through the header
itself, which is what covers that residue.

That check compares this build's externs against this build's *header*. It says
nothing about whether the *library* was compiled from the same header with the
same macros — and `ZJoltReal` and `ZJoltObjectLayer` change width with those
macros. `zjoltAbiLayout()` reports what the library actually is, and
`zjoltInit` refuses a caller whose `ZJOLT_CONFIG_ID` disagrees.

In the other direction, `static_assert`s in `ffi/zjolt_abi.cpp` fail the
**build** if a vendored Jolt upgrade changes a type, a constant, or an
enumerator's *value*. That last one matters more than it sounds: the
conversions are switches over Jolt's enumerator names, so a renumbering
upstream would compile perfectly and quietly start meaning something else.

