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
#include <Jolt/Core/Memory.h>

// Jolt's own list of the races it knows to be harmless, which one source of a
// program built with ThreadSanitizer includes. Empty in any other build.
#include <Jolt/Core/TSANSuppressions.h>

#include <setjmp.h>

#include <csignal>
#include <cstdio>

// The signal is blocked while its handler runs, and stays blocked after a jump
// out of it unless the jump restores the mask: the next abort would then end
// the process without the handler. Windows blocks nothing.
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#define ZJOLT_TEST_SETJMP(env) setjmp(env)
#define ZJOLT_TEST_LONGJMP(env) longjmp(env, 1)
using JumpBuffer = jmp_buf;
#else
#include <unistd.h>
#define ZJOLT_TEST_SETJMP(env) sigsetjmp(env, 1)
#define ZJOLT_TEST_LONGJMP(env) siglongjmp(env, 1)
using JumpBuffer = sigjmp_buf;
#endif

namespace {
JumpBuffer g_before_abort;
extern "C" void ReturnFromAbort(int) { ZJOLT_TEST_LONGJMP(g_before_abort); }
}  // namespace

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

/// Calls the installed `JPH::AssertFailed` as a tripped assertion would, and
/// copies what it writes to stderr into `out`. Returns the length, 0 in a build
/// without asserts or for a hook that does not ask for a breakpoint.
size_t zjoltTestAssertOutput(char *out, size_t capacity) {
#ifdef JPH_ENABLE_ASSERTS
#ifdef _WIN32
  const auto pipe = [](int *ends) { return _pipe(ends, 4096, _O_BINARY); };
  const auto dup = _dup;
  const auto dup2 = _dup2;
  const auto read = _read;
  const auto close = _close;
#endif
  int ends[2];
  if (pipe(ends) != 0) return 0;
  fflush(stderr);
  const int saved = dup(2);
  dup2(ends[1], 2);
  const bool breaks = JPH::AssertFailed("1 == 2", "they differ", "here.cpp", 7);
  fflush(stderr);
  dup2(saved, 2);
  close(saved);
  close(ends[1]);
  const auto length = read(ends[0], out, static_cast<unsigned>(capacity));
  close(ends[0]);
  return breaks && length > 0 ? static_cast<size_t>(length) : 0;
#else
  (void)out;
  (void)capacity;
  return 0;
#endif
}

/// Allocates, grows and allocates aligned as Jolt does, from an allocator that
/// has nothing left. Returns how many of the three stop the process.
int zjoltTestAllocationStops(void) {
  const auto saved = std::signal(SIGABRT, ReturnFromAbort);
  volatile int stops = 0;
  for (volatile int call = 0; call < 3; call = call + 1) {
    if (ZJOLT_TEST_SETJMP(g_before_abort) != 0) {
      stops = stops + 1;
      std::signal(SIGABRT, ReturnFromAbort);
      continue;
    }
    if (call == 0) JPH::Allocate(64);
    if (call == 1) JPH::Reallocate(nullptr, 0, 64);
    if (call == 2) JPH::AlignedAllocate(64, 64);
  }
  std::signal(SIGABRT, saved);
  return stops;
}

}  // extern "C"
