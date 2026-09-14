# How coverage is measured

`README.md` carries the tally. This says how it is computed, and what it does
not say.

`tools/coverage.sh` walks Jolt's own headers and counts what is there;
`ci/check-coverage.sh` fails the build while any name it prints lacks a
verdict, and `ci/check-numbers.sh` fails it while any figure the README states
disagrees with a fresh run. No number is typed by hand.

The ledger is `tools/verdicts_*.txt`, one line per name, keyed by the area it
was found in: `BOUND` (crosses the ABI, or its effect does under another
name), `EXTENSION` (a C++ virtual delivered as a C callback), `LANGUAGE` (Zig
provides it), `ZIG` (zjolt provides it in Zig without crossing the ABI),
`INTERNAL` (upstream marks it internal, or it has no public declaration —
`tools/classify.sh` computes this and nothing else may claim it) and `GAP`,
which fails the build.

## What the tally does not say

- **Matching is by name, not by behaviour.** A name counts as spelled out when
  its camelCase words appear in order inside an entry point's. That is
  deliberately strict in the safe direction — a renamed binding reads as
  unbound and has to earn a ledger line — but a coincidental word match reads
  as covered, and nothing here compares semantics.
- **The evidence is checked for existence, not for correctness.** A `BOUND` or
  `EXTENSION` line must name a symbol that really is in `ffi/*.h`, a `ZIG`
  line must point at a declaration that really is in `src/`, and `INTERNAL` is
  recomputed rather than believed — but none of that proves the binding
  behaves like Jolt's. The tests do that, and they reach far fewer names.
- **The harvest cannot see everything.** A settings field whose default is a
  call carries a paren and is read as a method; operators, macros and
  `JPH_`-prefixed declarations are skipped; so are names under four
  characters. Each exclusion is in `tools/coverage.sh` beside the code that
  applies it.
- **Only `libs/JoltPhysics/Jolt` is counted.** A Jolt directory missing from
  the claimed list fails the build, so the denominator cannot quietly shrink —
  but Jolt's samples and test framework are not counted at all.

