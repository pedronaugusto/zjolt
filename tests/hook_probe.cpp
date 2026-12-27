//===----------------------------------------------------------------------===//
// zjolt — a test-only window onto the two globals Jolt keeps its diagnostic
// hooks in.
//
// The C ABI does not report which trace or assert-failure function is
// installed, and it should not: those are Jolt's globals. A test needs them,
// since "a call that reported failure left the process exactly as it found it"
// is a claim about those two pointers.
//
// Compiled into the Zig test binary only: not part of the library, not an
// installed header, and nothing outside src/*_test.zig may call it.
//===----------------------------------------------------------------------===//

#include <Jolt/Jolt.h>

#include <Jolt/Core/IssueReporting.h>

// Jolt's own list of the races it knows to be harmless, which one source of a
// program built with ThreadSanitizer includes. Empty in any other build.
#include <Jolt/Core/TSANSuppressions.h>

extern "C" {

/// `JPH::Trace` as it stands right now, as an opaque address: a test compares
/// it against the same reading taken earlier, never against a function it can
/// name — zjolt's own thunks have internal linkage.
const void *zjoltTestTraceHook(void) {
  return reinterpret_cast<const void *>(JPH::Trace);
}

/// `JPH::AssertFailed`, same rules. Null in a build without asserts, where
/// Jolt declares no such global and zjolt installs nothing.
const void *zjoltTestAssertFailedHook(void) {
#ifdef JPH_ENABLE_ASSERTS
  return reinterpret_cast<const void *>(JPH::AssertFailed);
#else
  return nullptr;
#endif
}

}  // extern "C"
