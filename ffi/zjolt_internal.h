//===----------------------------------------------------------------------===//
// zjolt — implementation-private declarations shared by the ffi/*.cpp units.
//
// Not installed and not part of the ABI. Nothing here may appear in zjolt.h.
//===----------------------------------------------------------------------===//

#ifndef ZJOLT_INTERNAL_H_
#define ZJOLT_INTERNAL_H_

#include <Jolt/Jolt.h>

#include <Jolt/Core/JobSystem.h>
#include <Jolt/Core/Memory.h>
#include <Jolt/Core/Mutex.h>
#include <Jolt/Core/StreamIn.h>
#include <Jolt/Core/StreamOut.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyActivationListener.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Character/Character.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/CollisionGroup.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/PhysicsMaterial.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Collision/Shape/SubShapeID.h>
#include <Jolt/Physics/Collision/ShapeFilter.h>
#include <Jolt/Physics/Collision/SimShapeFilter.h>
#include <Jolt/Physics/Constraints/TwoBodyConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/SoftBody/SoftBodyContactListener.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyManifold.h>

#include <cfloat>
#include <cmath>
#include <cstring>
#include <type_traits>
#include <new>
#include <utility>

#ifdef JPH_OBJECT_STREAM
#include <istream>
#include <ostream>
#include <streambuf>
#endif  // JPH_OBJECT_STREAM

#include "zjolt.h"

//===----------------------------------------------------------------------===//
// Opaque handle mapping
//
// Shape and Body are Jolt-owned, wrapped as incomplete tags a pointer
// converts through instead of a dedicated struct. zjolt's own handles are
// structs.
//===----------------------------------------------------------------------===//

namespace zjolt {

inline const JPH::Shape *ToJolt(const ZJoltShape *shape) {
  return reinterpret_cast<const JPH::Shape *>(shape);
}
inline const ZJoltShape *ToC(const JPH::Shape *shape) {
  return reinterpret_cast<const ZJoltShape *>(shape);
}
inline const JPH::PhysicsMaterial *ToJolt(const ZJoltPhysicsMaterial *material) {
  return reinterpret_cast<const JPH::PhysicsMaterial *>(material);
}
inline const ZJoltPhysicsMaterial *ToC(const JPH::PhysicsMaterial *material) {
  return reinterpret_cast<const ZJoltPhysicsMaterial *>(material);
}
inline const JPH::SoftBodySharedSettings *ToJolt(
    const ZJoltSoftBodySharedSettings *settings) {
  return reinterpret_cast<const JPH::SoftBodySharedSettings *>(settings);
}
inline JPH::SoftBodySharedSettings *ToJolt(
    ZJoltSoftBodySharedSettings *settings) {
  return reinterpret_cast<JPH::SoftBodySharedSettings *>(settings);
}
inline ZJoltSoftBodySharedSettings *ToC(
    JPH::SoftBodySharedSettings *settings) {
  return reinterpret_cast<ZJoltSoftBodySharedSettings *>(settings);
}
inline const ZJoltSoftBodySharedSettings *ToC(
    const JPH::SoftBodySharedSettings *settings) {
  return reinterpret_cast<const ZJoltSoftBodySharedSettings *>(settings);
}
inline const JPH::Body *ToJolt(const ZJoltBody *body) {
  return reinterpret_cast<const JPH::Body *>(body);
}
inline JPH::Body *ToJolt(ZJoltBody *body) {
  return reinterpret_cast<JPH::Body *>(body);
}
inline ZJoltBody *ToC(JPH::Body *body) {
  return reinterpret_cast<ZJoltBody *>(body);
}
/// The const-body overload zjoltPhysicsSystemTryGetBodyNoLock needs:
/// BodyLockInterfaceNoLock::TryGetBody hands back a `const Body *`, since the
/// whole point of the no-lock path is that nothing here may assume exclusive
/// access to mutate it.
inline const ZJoltBody *ToC(const JPH::Body *body) {
  return reinterpret_cast<const ZJoltBody *>(body);
}

//===----------------------------------------------------------------------===//
// Allocation
//
// Everything zjolt allocates goes through Jolt's allocator. Types needing
// more than default alignment take the aligned path, chosen at compile time.
//===----------------------------------------------------------------------===//

/// What JPH::Allocate and JPH::AlignedAllocate call, which stop the process
/// where these return null: Jolt does not look at what it gets.
void *AllocateOrNull(size_t size);
void *AlignedAllocateOrNull(size_t size, size_t alignment);

template <typename T>
inline void *AllocateFor() {
  if constexpr (alignof(T) > JPH_DEFAULT_ALLOCATE_ALIGNMENT)
    return AlignedAllocateOrNull(sizeof(T), alignof(T));
  else
    return AllocateOrNull(sizeof(T));
}

template <typename T>
inline void FreeFor(void *block) {
  if constexpr (alignof(T) > JPH_DEFAULT_ALLOCATE_ALIGNMENT)
    JPH::AlignedFree(block);
  else
    JPH::Free(block);
}

/// Allocation-checked replacement for a bare `new`: an object zjolt creates
/// reports ZJOLT_RESULT_OUT_OF_MEMORY, where an allocation inside Jolt stops
/// the process.
template <typename T, typename... Args>
T *New(Args &&...args) {
  void *block = AllocateFor<T>();
  if (block == nullptr) return nullptr;
  return new (block) T(std::forward<Args>(args)...);
}

template <typename T>
void Delete(T *object) {
  if (object == nullptr) return;
  object->~T();
  FreeFor<T>(object);
}

//===----------------------------------------------------------------------===//
// Live-handle accounting
//
// zjoltDeinit restores Jolt's allocator, and a handle freed after that would
// go to an allocator it never came from. Counting what the host still owns is
// what lets deinit refuse instead. The unit is one thing the host must hand
// back: a reference-counted object counts once per reference this ABI gave the
// host, since Jolt's own count also holds what a body or a compound took.
// Handles zjolt counts itself (ZJoltRagdoll, ZJoltSkeletonMapper) move on
// create and on the release that destroys them.
//
// HostRetain and HostRelease below are the only places a Jolt refcount moves
// on the host's behalf; ci/refcounts.zig fails the gate on any other.
//===----------------------------------------------------------------------===//

void HandleCreated();
void HandleDestroyed();

/// One more reference held by the HOST. Null-safe.
///
/// No type constraint of its own: `AddRef` exists on a reference-counted
/// object and on nothing else, so the call below already is the check. Own's
/// is narrower because a fresh object is where getting it wrong is fatal.
template <typename T>
inline void HostRetain(T *object) {
  if (object == nullptr) return;
  object->AddRef();
  HandleCreated();
}

/// One fewer. Null-safe, and the counterpart of every HostRetain and Own.
template <typename T>
inline void HostRelease(T *object) {
  if (object == nullptr) return;
  object->Release();
  HandleDestroyed();
}

/// Hands a freshly constructed reference-counted object to the caller. A
/// fresh `JPH::RefTarget` starts at refcount ZERO, not one: under-count and
/// the next Release wraps to 0xFFFFFFFF; over-count and it never dies.
/// HostRetain is what it calls, so the arithmetic is that one; what differs
/// is the provenance, and `Finish` in zjolt_shape.cpp is a third, which
/// compensates for a JPH::Ref that drops at scope exit.
template <typename T>
[[nodiscard]] inline T *Own(T *fresh) {
  static_assert(std::is_base_of_v<JPH::RefTargetVirtual, T> ||
                    std::is_convertible_v<T *, const JPH::RefTarget<T> *>,
                "Own() is for reference-counted objects; a plain one is Delete()'d");
  HostRetain(fresh);
  return fresh;
}

/// `Release` on a Jolt object routes `delete` through `JPH::Free`, picking
/// the overload by `alignof(T) > __STDCPP_DEFAULT_NEW_ALIGNMENT__`.
/// `AllocateFor<T>` above branches on `JPH_DEFAULT_ALLOCATE_ALIGNMENT` instead.
///
/// Same number today. If they ever disagree, an aligned block reaches the
/// unaligned free and reads a header that is not there, on a live heap.
static_assert(JPH_DEFAULT_ALLOCATE_ALIGNMENT == __STDCPP_DEFAULT_NEW_ALIGNMENT__,
              "Jolt's default allocation alignment no longer matches the one "
              "operator new/delete uses, so AllocateFor<T> and Jolt's own "
              "delete can pick different halves of the allocator");

//===----------------------------------------------------------------------===//
// Errors
//===----------------------------------------------------------------------===//

/// Records detail for zjoltLastError on the calling thread and returns
/// `result`, so a failing path is one `return SetError(...)`.
ZJoltResult SetError(ZJoltResult result, const char *message);

/// Clears this thread's error detail. Called at the head of every entry point
/// that can fail, so a stale message never accompanies a fresh failure.
void ClearError();

/// True once zjoltInit has completed and zjoltDeinit has not run.
bool IsInitialized();

/// Refuses a penetration tolerance Jolt would assert on rather than honour.
///
/// EPA asserts its tolerance is at least FLT_EPSILON; the collide-shape
/// and shape-cast settings structs are the only place a caller sets it.
/// Shared here so every entry point taking either struct owes the same check.
inline ZJoltResult CheckPenetrationTolerance(float tolerance) {
  // Written as an accept rather than a reject, which also rejects a NaN.
  if (tolerance >= FLT_EPSILON) return ZJOLT_RESULT_OK;
  return SetError(
      ZJOLT_RESULT_INVALID_ARGUMENT,
      "penetration_tolerance is below FLT_EPSILON; Jolt asserts on that "
      "rather than honouring it, and a smaller one only buys iterations");
}

//===----------------------------------------------------------------------===//
// Entry-point guards
//
// Every failable entry point clears the thread's error, then out-parameters,
// then refuses if the library is not up. Required args: `Present(a, b, out)`.
//===----------------------------------------------------------------------===//

/// Zeroes one out-parameter, ignoring a NULL. A pointer becomes NULL, a struct
/// becomes all-zero, a scalar becomes 0.
template <typename T>
inline void ClearOut(T *out) {
  if (out != nullptr) *out = T{};
}

/// An out-parameter paired with the value that means "nothing was
/// written", for the cases where that value is not zero.
///
/// One such case today: a body id's empty value is ZJOLT_BODY_ID_INVALID,
/// and 0 is a valid body — zeroing on failure would name whichever body
/// was created first.
template <typename T>
struct EmptyOut {
  T *out;
  T empty;
};

template <typename T>
inline EmptyOut<T> OutIsEmptyAs(T *out, T empty) {
  return EmptyOut<T>{out, empty};
}

template <typename T>
inline void ClearOut(EmptyOut<T> out) {
  if (out.out != nullptr) *out.out = out.empty;
}

/// Steps 1 to 3 above. Pass every out-parameter the entry point writes.
template <typename... Outs>
[[nodiscard]] inline ZJoltResult Enter(Outs... outs) {
  ClearError();
  (ClearOut(outs), ...);
  if (!IsInitialized()) return ZJOLT_RESULT_NOT_INITIALIZED;
  return ZJOLT_RESULT_OK;
}

/// True when every pointer given is non-NULL, so the required arguments of an
/// entry point read as a list rather than as a chain of `|| == nullptr`.
template <typename... Ptrs>
[[nodiscard]] inline bool Present(const Ptrs *...ptrs) {
  return ((ptrs != nullptr) && ...);
}

//===----------------------------------------------------------------------===//
// An enum parameter's bytes, rather than its value.
//
// Reading an enum object holding a value no enumerator names is undefined
// behaviour (UBSan aborts). Taken by reference and copied as raw bytes to avoid
// that load.
//===----------------------------------------------------------------------===//

template <typename E>
int32_t RawEnum(const E &value) {
  static_assert(sizeof(E) == sizeof(int32_t),
                "an enum crossing this ABI must be int-sized: no enumerator is "
                "negative, so every compiler this ABI targets gives it int as "
                "its underlying type, and the byte copy below depends on it.");
  int32_t raw;
  std::memcpy(&raw, &value, sizeof raw);
  return raw;
}

//===----------------------------------------------------------------------===//
// Scalar and vector conversion
//
// Jolt's Vec3 is a 16-byte SIMD register with a padding lane; the ABI's
// is three floats. Every crossing goes through these, in one place.
//===----------------------------------------------------------------------===//

inline JPH::Vec3 ToJolt(const ZJoltVec3 &v) { return JPH::Vec3(v.x, v.y, v.z); }

inline ZJoltVec3 ToC(JPH::Vec3Arg v) {
  return ZJoltVec3{v.GetX(), v.GetY(), v.GetZ()};
}

inline JPH::RVec3 ToJoltR(const ZJoltRVec3 &v) {
  return JPH::RVec3(static_cast<JPH::Real>(v.x), static_cast<JPH::Real>(v.y),
                    static_cast<JPH::Real>(v.z));
}

/// Named apart from ToC(Vec3Arg) rather than overloaded: in a float build
/// JPH::RVec3 and JPH::Vec3 are the SAME type, so the two would collide on
/// return type alone. The asymmetry is upstream's, and hiding it behind an
/// overload set would make this header compile in one configuration only.
inline ZJoltRVec3 ToCR(JPH::RVec3Arg v) {
  return ZJoltRVec3{static_cast<ZJoltReal>(v.GetX()),
                    static_cast<ZJoltReal>(v.GetY()),
                    static_cast<ZJoltReal>(v.GetZ())};
}

inline JPH::Quat ToJolt(const ZJoltQuat &q) {
  return JPH::Quat(q.x, q.y, q.z, q.w);
}

inline ZJoltQuat ToC(JPH::QuatArg q) {
  return ZJoltQuat{q.GetX(), q.GetY(), q.GetZ(), q.GetW()};
}

/// A caller's rotation, made into one Jolt will accept. `Mat44::sRotation`
/// asserts its quaternion is unit length; a merely drifted rotation is
/// renormalised here instead of aborting.
///
/// One that cannot be normalised at all (zero, or carrying a NaN) becomes
/// the identity — a visible failure to rotate, not a silent NaN rotation.
inline JPH::Quat ToJoltRotation(const ZJoltQuat &q) {
  const JPH::Quat rotation = ToJolt(q);
  if (rotation.IsNormalized()) return rotation;
  const float length_sq = rotation.LengthSq();
  if (!std::isfinite(length_sq) || length_sq < 1.0e-12f)
    return JPH::Quat::sIdentity();
  return rotation.Normalized();
}

inline bool IsFinite(float v) { return std::isfinite(v); }

inline bool IsFinite(const ZJoltVec3 &v) {
  return IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);
}

inline bool IsFinite(const ZJoltRVec3 &v) {
  return std::isfinite(static_cast<double>(v.x)) &&
         std::isfinite(static_cast<double>(v.y)) &&
         std::isfinite(static_cast<double>(v.z));
}

/// The scale a call was given for `shape`, or one for NULL. Jolt asserts on a
/// scale that the shape cannot take, and goes on with another.
inline ZJoltResult ReadScale(const JPH::Shape *shape, const ZJoltVec3 *scale,
                             JPH::Vec3 *out) {
  *out = JPH::Vec3::sOne();
  if (scale == nullptr) return ZJOLT_RESULT_OK;
  *out = ToJolt(*scale);
  if (IsFinite(*scale) && shape->IsValidScale(*out)) return ZJOLT_RESULT_OK;
  return SetError(
      ZJOLT_RESULT_INVALID_ARGUMENT,
      "a shape was given a scale it cannot take: a component that is zero or "
      "not finite, or a non-uniform scale on a shape that insists on a uniform "
      "one. zjoltShapeIsValidScale asks the same question ahead of time and "
      "zjoltShapeMakeScaleValid answers with the nearest scale that passes");
}

/// A constraint's configuration. Here rather than in zjolt_constraint.cpp
/// with the other constraint tags, because zjolt_ragdoll.cpp converts one
/// too: a ragdoll part's joint is any TwoBodyConstraintSettings, so both
/// subsystems hand the same handle across and one conversion has to serve
/// both.
inline JPH::ConstraintSettings *ToJolt(ZJoltConstraintSettings *settings) {
  return reinterpret_cast<JPH::ConstraintSettings *>(settings);
}
inline const JPH::ConstraintSettings *ToJolt(
    const ZJoltConstraintSettings *settings) {
  return reinterpret_cast<const JPH::ConstraintSettings *>(settings);
}
inline ZJoltConstraintSettings *ToC(JPH::ConstraintSettings *settings) {
  return reinterpret_cast<ZJoltConstraintSettings *>(settings);
}

/// Bit 31 is the broad phase's own, and `JPH::BodyID` asserts that it is
/// clear. An id that sets it names no body, which is what it becomes here.
inline JPH::BodyID ToJolt(ZJoltBodyId id) {
  return (id & JPH::BodyID::cBroadPhaseBit) != 0 ? JPH::BodyID()
                                                 : JPH::BodyID(id);
}

/// Takes the raw integer rather than the enum -- @see RawEnum. A host can
/// put any bit pattern in an enum parameter; an unknown one is a rigid body,
/// which is what Jolt's own default EBodyType is.
inline JPH::EBodyType ToJoltBodyType(int32_t type) {
  return type == ZJOLT_BODY_TYPE_SOFT_BODY ? JPH::EBodyType::SoftBody
                                           : JPH::EBodyType::RigidBody;
}

inline ZJoltBodyType ToC(JPH::EBodyType type) {
  return type == JPH::EBodyType::SoftBody ? ZJOLT_BODY_TYPE_SOFT_BODY
                                          : ZJOLT_BODY_TYPE_RIGID_BODY;
}

inline ZJoltBodyId ToC(const JPH::BodyID &id) {
  return static_cast<ZJoltBodyId>(id.GetIndexAndSequenceNumber());
}

/// A sub-shape id, built through SetValue rather than the value constructor.
///
/// `JPH::SubShapeID`'s value constructor is private and so is `cEmpty`, and
/// zjolt deliberately does not pass `-fno-access-control`. `SetValue` is the
/// public way in, and it is the only way in from here.
inline JPH::SubShapeID ToJoltSubShapeId(ZJoltSubShapeId id) {
  JPH::SubShapeID result;
  result.SetValue(static_cast<JPH::SubShapeID::Type>(id));
  return result;
}

inline ZJoltSubShapeId ToC(const JPH::SubShapeID &id) {
  return static_cast<ZJoltSubShapeId>(id.GetValue());
}

inline JPH::Color ToJolt(const ZJoltColor &c) {
  return JPH::Color(c.r, c.g, c.b, c.a);
}

inline ZJoltColor ToC(JPH::ColorArg c) {
  return ZJoltColor{c.r, c.g, c.b, c.a};
}

/// `min`/`max` straight across, in both directions. One home: five entry
/// point files cross an AABox, and four of them used to carry their own copy
/// of these two lines.
inline JPH::AABox ToJolt(const ZJoltAABox &box) {
  return JPH::AABox(ToJolt(box.min), ToJolt(box.max));
}

inline ZJoltAABox ToC(const JPH::AABox &box) {
  return ZJoltAABox{ToC(box.mMin), ToC(box.mMax)};
}

inline void WriteVec3(ZJoltVec3 *out, JPH::Vec3Arg v) {
  if (out != nullptr) *out = ToC(v);
}
inline void WriteRVec3(ZJoltRVec3 *out, JPH::RVec3Arg v) {
  if (out != nullptr) *out = ToCR(v);
}
inline void WriteQuat(ZJoltQuat *out, JPH::QuatArg q) {
  if (out != nullptr) *out = ToC(q);
}

/// Jolt's Mat44 is four SIMD columns; the ABI's is sixteen floats in the same
/// column-major order, so the crossing is a transpose-free copy.
inline ZJoltMat44 ToC(JPH::Mat44Arg m) {
  ZJoltMat44 out{};
  for (JPH::uint col = 0; col < 4; ++col) {
    const JPH::Vec4 column = m.GetColumn4(col);
    out.m[4 * col + 0] = column.GetX();
    out.m[4 * col + 1] = column.GetY();
    out.m[4 * col + 2] = column.GetZ();
    out.m[4 * col + 3] = column.GetW();
  }
  return out;
}

/// Named apart from ToC(Mat44Arg): in a float build JPH::RMat44 and
/// JPH::Mat44 are the SAME type, colliding on return type alone.
///
/// The translation column reads through GetTranslation, not GetColumn4(3)
/// (JPH::DMat44 asserts on that); its fourth element is written as 1
/// (every RMat44 crossing this boundary is a rigid transform).
inline ZJoltRMat44 ToCR(JPH::RMat44Arg m) {
  ZJoltRMat44 out{};
  for (JPH::uint col = 0; col < 3; ++col) {
    const JPH::Vec4 column = m.GetColumn4(col);
    out.m[4 * col + 0] = static_cast<ZJoltReal>(column.GetX());
    out.m[4 * col + 1] = static_cast<ZJoltReal>(column.GetY());
    out.m[4 * col + 2] = static_cast<ZJoltReal>(column.GetZ());
    out.m[4 * col + 3] = static_cast<ZJoltReal>(column.GetW());
  }
  const JPH::RVec3 translation = m.GetTranslation();
  out.m[12] = static_cast<ZJoltReal>(translation.GetX());
  out.m[13] = static_cast<ZJoltReal>(translation.GetY());
  out.m[14] = static_cast<ZJoltReal>(translation.GetZ());
  out.m[15] = static_cast<ZJoltReal>(1);
  return out;
}

inline void WriteMat44(ZJoltMat44 *out, JPH::Mat44Arg m) {
  if (out != nullptr) *out = ToC(m);
}
inline void WriteRMat44(ZJoltRMat44 *out, JPH::RMat44Arg m) {
  if (out != nullptr) *out = ToCR(m);
}

/// The other direction of ToC(Mat44Arg): sixteen column-major floats back
/// into Jolt's four SIMD columns. `sLoadFloat4x4` reads four consecutive
/// `Float4`s as four columns, which is exactly this layout — the same
/// reinterpretation `ffi/zjolt_softbody.cpp`'s local `ToJoltMat44` uses for
/// the identical reason, kept here too since zjolt_math.cpp is the other
/// translation unit that needs a Mat44 crossing INTO Jolt rather than out.
inline JPH::Mat44 ToJolt(const ZJoltMat44 &m) {
  return JPH::Mat44::sLoadFloat4x4(reinterpret_cast<const JPH::Float4 *>(m.m));
}

/// The other direction of ToCR(RMat44Arg). Built column by column rather
/// than through sLoadFloat4x4, which reads plain `float`s while
/// ZJoltRMat44's elements are `ZJoltReal` (`double` under -Ddouble_precision).
///
/// The translation column goes through ToJoltR(ZJoltRVec3) rather than a
/// bare cast, keeping one conversion per scalar type.
inline JPH::RMat44 ToJoltR(const ZJoltRMat44 &m) {
  const JPH::Vec4 col0(static_cast<float>(m.m[0]), static_cast<float>(m.m[1]),
                       static_cast<float>(m.m[2]), static_cast<float>(m.m[3]));
  const JPH::Vec4 col1(static_cast<float>(m.m[4]), static_cast<float>(m.m[5]),
                       static_cast<float>(m.m[6]), static_cast<float>(m.m[7]));
  const JPH::Vec4 col2(static_cast<float>(m.m[8]), static_cast<float>(m.m[9]),
                       static_cast<float>(m.m[10]),
                       static_cast<float>(m.m[11]));
  const ZJoltRVec3 translation{m.m[12], m.m[13], m.m[14]};
  return JPH::RMat44(col0, col1, col2, ToJoltR(translation));
}

//===----------------------------------------------------------------------===//
// Query filter adapters
//
// Jolt takes its query filters as abstract classes; the ABI passes plain
// function-pointer tables, forwarded here. NULL means "accept everything".
//===----------------------------------------------------------------------===//

class BroadPhaseLayerFilterAdapter final : public JPH::BroadPhaseLayerFilter {
 public:
  explicit BroadPhaseLayerFilterAdapter(const ZJoltBroadPhaseLayerFilter &f)
      : filter_(f) {}

  bool ShouldCollide(JPH::BroadPhaseLayer inLayer) const override {
    if (filter_.should_collide == nullptr) return true;
    return filter_.should_collide(
        filter_.user, static_cast<ZJoltBroadPhaseLayer>(inLayer.GetValue()));
  }

 private:
  ZJoltBroadPhaseLayerFilter filter_;
};

class ObjectLayerFilterAdapter final : public JPH::ObjectLayerFilter {
 public:
  explicit ObjectLayerFilterAdapter(const ZJoltObjectLayerFilter &f)
      : filter_(f) {}

  bool ShouldCollide(JPH::ObjectLayer inLayer) const override {
    if (filter_.should_collide == nullptr) return true;
    return filter_.should_collide(filter_.user,
                                  static_cast<ZJoltObjectLayer>(inLayer));
  }

 private:
  ZJoltObjectLayerFilter filter_;
};

class BodyFilterAdapter final : public JPH::BodyFilter {
 public:
  explicit BodyFilterAdapter(const ZJoltBodyFilter &f) : filter_(f) {}

  bool ShouldCollide(const JPH::BodyID &inBodyID) const override {
    if (filter_.should_collide == nullptr) return true;
    return filter_.should_collide(filter_.user, ToC(inBodyID));
  }

  bool ShouldCollideLocked(const JPH::Body &inBody) const override {
    if (filter_.should_collide_locked == nullptr) return true;
    return filter_.should_collide_locked(
        filter_.user, reinterpret_cast<const ZJoltBody *>(&inBody));
  }

 private:
  ZJoltBodyFilter filter_;
};

/// The narrowest of the four, and the only one Jolt asks twice: one
/// overload for queries with no shape of their own (a ray, a point), the
/// other for shape-versus-shape — both answered by the same C callback,
/// the empty sub-shape id standing in for the missing source shape.
///
/// `mBodyID2` is Jolt's: the base class carries it, set before every call.
class ShapeFilterAdapter final : public JPH::ShapeFilter {
 public:
  explicit ShapeFilterAdapter(const ZJoltShapeFilter &f) : filter_(f) {}

  bool ShouldCollide(const JPH::Shape *inShape2,
                     const JPH::SubShapeID &inSubShapeIDOfShape2) const override {
    if (filter_.should_collide == nullptr) return true;
    return filter_.should_collide(filter_.user, ToC(mBodyID2), ToC(inShape2),
                                  ToC(inSubShapeIDOfShape2), nullptr,
                                  ZJOLT_SUB_SHAPE_ID_EMPTY);
  }

  bool ShouldCollide(const JPH::Shape *inShape1,
                     const JPH::SubShapeID &inSubShapeIDOfShape1,
                     const JPH::Shape *inShape2,
                     const JPH::SubShapeID &inSubShapeIDOfShape2) const override {
    if (filter_.should_collide == nullptr) return true;
    return filter_.should_collide(filter_.user, ToC(mBodyID2), ToC(inShape2),
                                  ToC(inSubShapeIDOfShape2), ToC(inShape1),
                                  ToC(inSubShapeIDOfShape1));
  }

 private:
  ZJoltShapeFilter filter_;
};

/// The four adapters a query needs, built once from an optional
/// ZJoltQueryFilters and passed to Jolt by reference.
struct QueryFilters {
  explicit QueryFilters(const ZJoltQueryFilters *filters)
      : broad_phase(filters != nullptr ? filters->broad_phase_layer
                                       : ZJoltBroadPhaseLayerFilter{}),
        object_layer(filters != nullptr ? filters->object_layer
                                        : ZJoltObjectLayerFilter{}),
        body(filters != nullptr ? filters->body : ZJoltBodyFilter{}),
        shape(filters != nullptr ? filters->shape : ZJoltShapeFilter{}) {}

  BroadPhaseLayerFilterAdapter broad_phase;
  ObjectLayerFilterAdapter object_layer;
  BodyFilterAdapter body;
  ShapeFilterAdapter shape;
};

/// The two a broad-phase query needs.
///
/// Separate from QueryFilters rather than a subset of it because
/// BroadPhaseQuery has nowhere to put a body filter, and accepting one there
/// would be a filter that silently does nothing.
struct BroadPhaseFilters {
  explicit BroadPhaseFilters(const ZJoltBroadPhaseFilters *filters)
      : broad_phase(filters != nullptr ? filters->broad_phase_layer
                                       : ZJoltBroadPhaseLayerFilter{}),
        object_layer(filters != nullptr ? filters->object_layer
                                        : ZJoltObjectLayerFilter{}) {}

  BroadPhaseLayerFilterAdapter broad_phase;
  ObjectLayerFilterAdapter object_layer;
};

//===----------------------------------------------------------------------===//
// Byte-buffer streams, for shape serialisation
//
// Jolt's own StreamInWrapper/StreamOutWrapper wrap std::istream/ostream,
// dragging in <iostream>. A shape saves to and restores from a flat buffer here
// instead.
//===----------------------------------------------------------------------===//

/// Counts bytes when `buffer` is null, writes them when it is not. That is
/// what makes the size query and the write the same code path, so the two can
/// never disagree about how large a shape is.
class CountingStreamOut final : public JPH::StreamOut {
 public:
  CountingStreamOut(void *buffer, size_t capacity)
      : buffer_(static_cast<JPH::uint8 *>(buffer)), capacity_(capacity) {}

  void WriteBytes(const void *inData, size_t inNumBytes) override {
    if (buffer_ != nullptr) {
      if (written_ + inNumBytes > capacity_) {
        overflowed_ = true;
      } else if (inNumBytes != 0) {
        // Jolt serialises an empty array as WriteBytes(nullptr, 0), and
        // memcpy from a null pointer is undefined even for zero bytes.
        std::memcpy(buffer_ + written_, inData, inNumBytes);
      }
    }
    written_ += inNumBytes;
  }

  bool IsFailed() const override { return overflowed_; }

  size_t Size() const { return written_; }

 private:
  JPH::uint8 *buffer_;
  size_t capacity_;
  size_t written_ = 0;
  bool overflowed_ = false;
};

/// Reads from a borrowed buffer, reporting end-of-file rather than
/// handing back uninitialised bytes.
///
/// Jolt checks IsEOF()/IsFailed() after every read stage, so this only
/// needs to report truncation faithfully; zero-filling past the end keeps
/// an already-read count from looking like garbage before that check.
class ConstStreamIn final : public JPH::StreamIn {
 public:
  ConstStreamIn(const void *data, size_t size)
      : data_(static_cast<const JPH::uint8 *>(data)), size_(size) {}

  void ReadBytes(void *outData, size_t inNumBytes) override {
    JPH::uint8 *out = static_cast<JPH::uint8 *>(outData);
    const size_t available = read_ < size_ ? size_ - read_ : 0;
    const size_t n = inNumBytes < available ? inNumBytes : available;
    if (n != 0) std::memcpy(out, data_ + read_, n);
    if (n < inNumBytes) {
      std::memset(out + n, 0, inNumBytes - n);
      eof_ = true;
    }
    read_ += inNumBytes;
  }

  bool IsEOF() const override { return eof_; }
  bool IsFailed() const override { return false; }

  /// True when the whole buffer was consumed. A shape that restores from a
  /// prefix of the input means the input was not what it claimed to be.
  bool ConsumedAll() const { return !eof_ && read_ == size_; }

 private:
  const JPH::uint8 *data_;
  size_t size_;
  size_t read_ = 0;
  bool eof_ = false;
};

//===----------------------------------------------------------------------===//
// The save/load container
//
// Shared framing (magic tag per pair, version, config id, Jolt version,
// length, CRC-32), validated before Jolt reads a byte. It catches the wrong file and a
// damaged one; what a payload says is checked after it was read, by the
// IsRestoredStateValid functions patches/jolt adds.
//===----------------------------------------------------------------------===//

/// Little-endian on every host, because the bytes are a file format rather
/// than a memory image: a blob written on one machine has to load on another.
inline void WriteLE32(uint8_t *out, uint32_t value) {
  out[0] = static_cast<uint8_t>(value);
  out[1] = static_cast<uint8_t>(value >> 8);
  out[2] = static_cast<uint8_t>(value >> 16);
  out[3] = static_cast<uint8_t>(value >> 24);
}

inline uint32_t ReadLE32(const uint8_t *in) {
  return static_cast<uint32_t>(in[0]) | (static_cast<uint32_t>(in[1]) << 8) |
         (static_cast<uint32_t>(in[2]) << 16) |
         (static_cast<uint32_t>(in[3]) << 24);
}

inline void WriteLE64(uint8_t *out, uint64_t value) {
  WriteLE32(out, static_cast<uint32_t>(value));
  WriteLE32(out + 4, static_cast<uint32_t>(value >> 32));
}

inline uint64_t ReadLE64(const uint8_t *in) {
  return static_cast<uint64_t>(ReadLE32(in)) |
         (static_cast<uint64_t>(ReadLE32(in + 4)) << 32);
}

/// CRC-32, the usual reflected polynomial, eight bytes at a time: a rollback
/// checks a world's whole state on every save and every restore. Table `n`
/// gives what a byte followed by `n` zero bytes adds.
struct Crc32Tables {
  uint32_t of[8][256] = {};

  constexpr Crc32Tables() {
    for (uint32_t byte = 0; byte < 256; ++byte) {
      uint32_t crc = byte;
      for (int bit = 0; bit < 8; ++bit) {
        crc = (crc >> 1) ^ ((crc & 1u) != 0 ? 0xedb88320u : 0u);
      }
      of[0][byte] = crc;
    }
    for (int table = 1; table < 8; ++table) {
      for (int byte = 0; byte < 256; ++byte) {
        const uint32_t before = of[table - 1][byte];
        of[table][byte] = (before >> 8) ^ of[0][before & 0xffu];
      }
    }
  }
};
inline constexpr Crc32Tables kCrc32;

inline uint32_t Crc32(const uint8_t *data, size_t size) {
  const auto &of = kCrc32.of;
  uint32_t crc = 0xffffffffu;
  for (; size >= 8; data += 8, size -= 8) {
    const uint32_t low = crc ^ ReadLE32(data);
    const uint32_t high = ReadLE32(data + 4);
    crc = of[7][low & 0xffu] ^ of[6][(low >> 8) & 0xffu] ^
          of[5][(low >> 16) & 0xffu] ^ of[4][low >> 24] ^
          of[3][high & 0xffu] ^ of[2][(high >> 8) & 0xffu] ^
          of[1][(high >> 16) & 0xffu] ^ of[0][high >> 24];
  }
  for (; size != 0; ++data, --size) {
    crc = (crc >> 8) ^ of[0][(crc ^ *data) & 0xffu];
  }
  return ~crc;
}

/// The Jolt a blob was written against. A cache from a different Jolt would
/// otherwise deserialise into a plausible-looking wrong object.
inline uint32_t JoltVersionStamp() {
  return (static_cast<uint32_t>(JPH_VERSION_MAJOR) << 16) |
         (static_cast<uint32_t>(JPH_VERSION_MINOR) << 8) |
         static_cast<uint32_t>(JPH_VERSION_PATCH);
}

/// Bytes of header every container writes before its site-specific fields:
/// magic at 0, container version at 4, config id at 8, Jolt version at 12,
/// payload length at 16, and at 24 the CRC-32 of every byte that follows it:
/// the pair's own fields and the payload.
constexpr size_t kContainerCommonSize = 28;

/// What one save/load pair's container differs in, and the words it fails in.
///
/// Declare one of these next to the pair that uses it. The three messages are
/// the ones that name the thing being loaded; the checks that read the same
/// either way — version, config id, Jolt version, recorded length — word
/// themselves.
struct ContainerFormat {
  /// This pair's own four bytes. No two pairs may share them: it is the tag,
  /// not the layout, that refuses one pair's blob to another's loader.
  uint8_t magic[4];
  uint32_t version;
  /// Fixed-size fields this pair appends after the common ones, at
  /// `kContainerCommonSize`. Zero-filled on write when the pair has none.
  size_t extra_size;

  /// "too short to be a saved shape"
  const char *too_short;
  /// "not a shape saved by zjoltShapeSave"
  const char *wrong_magic;
  /// "the shape payload failed its checksum"
  const char *bad_checksum;

  constexpr size_t HeaderSize() const {
    return kContainerCommonSize + extra_size;
  }
};

/// Writes the header for a payload already sitting at `bytes + HeaderSize()`.
///
/// `extra` supplies `extra_size` bytes of the pair's own fields, or is null to
/// zero them — which is what a pair with nothing to add wants, since the space
/// is reserved either way.
inline void WriteContainerHeader(const ContainerFormat &format, uint8_t *bytes,
                                 size_t payload_size, const uint8_t *extra) {
  std::memcpy(bytes, format.magic, sizeof(format.magic));
  WriteLE32(bytes + 4, format.version);
  WriteLE32(bytes + 8, static_cast<uint32_t>(ZJOLT_CONFIG_ID));
  WriteLE32(bytes + 12, JoltVersionStamp());
  WriteLE64(bytes + 16, static_cast<uint64_t>(payload_size));
  if (extra == nullptr) {
    std::memset(bytes + kContainerCommonSize, 0, format.extra_size);
  } else {
    std::memcpy(bytes + kContainerCommonSize, extra, format.extra_size);
  }
  WriteLE32(bytes + 24, Crc32(bytes + kContainerCommonSize,
                              format.extra_size + payload_size));
}

/// What a validated container was carrying. Both spans point into the caller's
/// buffer and live exactly as long as it does.
struct ContainerContents {
  const uint8_t *payload;
  size_t payload_size;
  /// `extra_size` bytes of the pair's own fields, to read with ReadLE32.
  const uint8_t *extra;
};

/// Validates the framing and reports what is inside, without letting Jolt
/// see a byte of a blob that failed. Anything wrong is
/// ZJOLT_RESULT_BAD_FORMAT with the detail recorded for zjoltLastError.
///
/// A pair's own fields are handed back rather than judged here: only the
/// pair knows what to check them against, and does so after this returns.
inline ZJoltResult ReadContainer(const ContainerFormat &format,
                                 const void *data, size_t size,
                                 ContainerContents *out) {
  const uint8_t *bytes = static_cast<const uint8_t *>(data);
  const size_t header_size = format.HeaderSize();

  if (size < header_size) {
    return SetError(ZJOLT_RESULT_BAD_FORMAT, format.too_short);
  }
  if (std::memcmp(bytes, format.magic, sizeof(format.magic)) != 0) {
    return SetError(ZJOLT_RESULT_BAD_FORMAT, format.wrong_magic);
  }
  if (ReadLE32(bytes + 4) != format.version) {
    return SetError(ZJOLT_RESULT_BAD_FORMAT,
                    "saved by a different zjolt container version");
  }
  if (ReadLE32(bytes + 8) != static_cast<uint32_t>(ZJOLT_CONFIG_ID)) {
    return SetError(
        ZJOLT_RESULT_BAD_FORMAT,
        "saved by a zjolt built with different layout-affecting settings");
  }
  if (ReadLE32(bytes + 12) != JoltVersionStamp()) {
    return SetError(ZJOLT_RESULT_BAD_FORMAT,
                    "saved against a different Jolt version");
  }

  const uint64_t payload_size = ReadLE64(bytes + 16);
  if (payload_size != static_cast<uint64_t>(size - header_size)) {
    return SetError(ZJOLT_RESULT_BAD_FORMAT,
                    "the recorded payload length does not match the buffer");
  }
  if (ReadLE32(bytes + 24) !=
      Crc32(bytes + kContainerCommonSize, size - kContainerCommonSize)) {
    return SetError(ZJOLT_RESULT_BAD_FORMAT, format.bad_checksum);
  }

  out->payload = bytes + header_size;
  out->payload_size = static_cast<size_t>(payload_size);
  out->extra = bytes + kContainerCommonSize;
  return ZJOLT_RESULT_OK;
}

//===----------------------------------------------------------------------===//
// The host-stream seam
//
// One adapter forwards Jolt's StreamIn/StreamOut/StateRecorder virtuals to a
// ZJoltStream, shared by *Stream entry points and the buffer form of
// SaveState/RestoreState.
//===----------------------------------------------------------------------===//

/// StreamIn, StreamOut and StateRecorder each declare IsFailed with the same
/// signature and are otherwise unrelated, so one override here answers all
/// three regardless of which base a particular call needs — exactly how
/// zjolt_state.cpp's own recorder classes did before this replaced them.
class HostStream final : public JPH::StateRecorder {
 public:
  explicit HostStream(const ZJoltStream &stream) : stream_(stream) {}

  void WriteBytes(const void *inData, size_t inNumBytes) override {
    if (stream_.write != nullptr) {
      stream_.write(stream_.user, inData, inNumBytes);
    } else {
      misused_ = true;
    }
  }

  void ReadBytes(void *outData, size_t inNumBytes) override {
    if (stream_.read != nullptr) {
      stream_.read(stream_.user, outData, inNumBytes);
    } else {
      // A zero-length read may carry a null outData; memset on it is
      // undefined even for zero bytes.
      if (inNumBytes != 0) std::memset(outData, 0, inNumBytes);
      misused_ = true;
    }
  }

  bool IsEOF() const override {
    return stream_.is_eof != nullptr && stream_.is_eof(stream_.user);
  }

  bool IsFailed() const override {
    return misused_ ||
           (stream_.is_failed != nullptr && stream_.is_failed(stream_.user));
  }

 private:
  ZJoltStream stream_;
  bool misused_ = false;
};

/// Whether `stream` is complete enough to write through: `write` is what
/// carries every byte, and `is_failed` is the only way a short write is ever
/// reported back, so neither has a sensible "accept everything" default the
/// way an optional filter callback does. Checked at every *Stream save entry
/// point instead of leaving a missing one to read as "never fails."
inline bool StreamCanWrite(const ZJoltStream *stream) {
  return stream->write != nullptr && stream->is_failed != nullptr;
}

/// Whether `stream` is complete enough to read through: `read` carries every
/// byte, `is_eof` is the only way running out of input is ever reported, and
/// `is_failed` the only way a read error is. Checked at every *Stream restore
/// entry point for the same reason as StreamCanWrite.
inline bool StreamCanRead(const ZJoltStream *stream) {
  return stream->read != nullptr && stream->is_eof != nullptr &&
         stream->is_failed != nullptr;
}

/// The bookkeeping a caller's plain buffer needs to stand in as a
/// ZJoltStream: a write cursor with overflow detection, a read cursor with
/// end-of-file detection, and the byte count a two-call size query reports.
/// Free functions rather than methods, because that is the shape
/// `ZJoltStream::read`/`write`/`is_eof`/`is_failed` themselves declare.
struct MemoryCursor {
  uint8_t *out = nullptr;
  size_t capacity = 0;
  size_t written = 0;
  bool overflowed = false;

  const uint8_t *in = nullptr;
  size_t size = 0;
  size_t consumed = 0;
  bool eof = false;
};

inline void MemoryCursorWrite(void *user, const void *data, size_t n) {
  MemoryCursor *cursor = static_cast<MemoryCursor *>(user);
  if (cursor->out != nullptr) {
    if (cursor->written + n > cursor->capacity) {
      cursor->overflowed = true;
    } else if (n != 0) {
      // Jolt writes an empty array as (nullptr, 0); memcpy from a null
      // pointer is undefined even for zero bytes.
      std::memcpy(cursor->out + cursor->written, data, n);
    }
  }
  cursor->written += n;
}

inline void MemoryCursorRead(void *user, void *data, size_t n) {
  MemoryCursor *cursor = static_cast<MemoryCursor *>(user);
  const size_t available =
      cursor->consumed < cursor->size ? cursor->size - cursor->consumed : 0;
  const size_t taken = n < available ? n : available;
  if (taken != 0) {
    std::memcpy(data, cursor->in + cursor->consumed, taken);
  }
  if (taken < n) {
    std::memset(static_cast<uint8_t *>(data) + taken, 0, n - taken);
    cursor->eof = true;
  }
  cursor->consumed += n;
}

inline bool MemoryCursorIsEof(void *user) {
  return static_cast<const MemoryCursor *>(user)->eof;
}

inline bool MemoryCursorIsFailed(void *user) {
  return static_cast<const MemoryCursor *>(user)->overflowed;
}

/// True once a read cursor has consumed exactly the bytes it was given — a
/// restore that stopped short read something other than what was written.
inline bool MemoryCursorConsumedAll(const MemoryCursor &cursor) {
  return !cursor.eof && cursor.consumed == cursor.size;
}

/// A ZJoltStream view over `cursor`, for a buffer-based entry point to hand
/// `HostStream` in place of a real host stream.
inline ZJoltStream StreamOverMemory(MemoryCursor *cursor) {
  return ZJoltStream{MemoryCursorRead, MemoryCursorWrite, MemoryCursorIsEof,
                     MemoryCursorIsFailed, cursor};
}

/// The small fixed prefix a *Stream save writes ahead of Jolt's own
/// payload: magic tag (4), ZJOLT_CONFIG_ID (4), Jolt version stamp (4) —
/// guards against a mismatched build misreading the payload. No length or CRC-32: a single-pass stream cannot
/// compute either without buffering the whole payload first.
constexpr size_t kStreamHeaderSize = 12;

inline void WriteStreamHeader(JPH::StreamOut &out, const uint8_t magic[4]) {
  uint8_t bytes[kStreamHeaderSize];
  std::memcpy(bytes, magic, 4);
  WriteLE32(bytes + 4, static_cast<uint32_t>(ZJOLT_CONFIG_ID));
  WriteLE32(bytes + 8, JoltVersionStamp());
  out.WriteBytes(bytes, sizeof(bytes));
}

/// Reads and checks WriteStreamHeader's twelve bytes. `wrong_magic` is the
/// message for a stream that is not this pair's kind at all.
inline ZJoltResult ReadStreamHeader(JPH::StreamIn &in, const uint8_t magic[4],
                                    const char *wrong_magic) {
  uint8_t bytes[kStreamHeaderSize];
  in.ReadBytes(bytes, sizeof(bytes));
  if (in.IsFailed()) {
    return SetError(ZJOLT_RESULT_IO_ERROR,
                    "the stream failed while reading its header");
  }
  if (in.IsEOF()) {
    return SetError(ZJOLT_RESULT_BAD_FORMAT,
                    "the stream ended before its header did");
  }
  if (std::memcmp(bytes, magic, 4) != 0) {
    return SetError(ZJOLT_RESULT_BAD_FORMAT, wrong_magic);
  }
  if (ReadLE32(bytes + 4) != static_cast<uint32_t>(ZJOLT_CONFIG_ID)) {
    return SetError(
        ZJOLT_RESULT_BAD_FORMAT,
        "saved by a zjolt built with different layout-affecting settings");
  }
  if (ReadLE32(bytes + 8) != JoltVersionStamp()) {
    return SetError(ZJOLT_RESULT_BAD_FORMAT,
                    "saved against a different Jolt version");
  }
  return ZJOLT_RESULT_OK;
}

#ifdef JPH_OBJECT_STREAM

//===----------------------------------------------------------------------===//
// Bridging a ZJoltStream to std::istream/std::ostream
//
// ObjectStreamIn/Out template over istream&/ostream&, predating Jolt's own
// StreamIn/StreamOut. Single-byte reads only: a buffered underflow could not
// tell truncation from a late arrival.
//===----------------------------------------------------------------------===//

class ZJoltStreamBuf : public std::streambuf {
 public:
  explicit ZJoltStreamBuf(const ZJoltStream &stream) : stream_(stream) {}

  bool Failed() const { return failed_; }

 protected:
  int_type underflow() override {
    if (stream_.read == nullptr) {
      failed_ = true;
      return traits_type::eof();
    }
    stream_.read(stream_.user, &get_byte_, 1);
    const bool failed =
        stream_.is_failed != nullptr && stream_.is_failed(stream_.user);
    const bool eof = stream_.is_eof != nullptr && stream_.is_eof(stream_.user);
    if (failed) failed_ = true;
    if (failed || eof) return traits_type::eof();
    setg(&get_byte_, &get_byte_, &get_byte_ + 1);
    return traits_type::to_int_type(get_byte_);
  }

  std::streamsize xsputn(const char *s, std::streamsize n) override {
    if (stream_.write == nullptr) {
      failed_ = true;
      return 0;
    }
    stream_.write(stream_.user, s, static_cast<size_t>(n));
    if (stream_.is_failed != nullptr && stream_.is_failed(stream_.user)) {
      failed_ = true;
      return 0;
    }
    return n;
  }

  int_type overflow(int_type ch) override {
    if (traits_type::eq_int_type(ch, traits_type::eof()))
      return traits_type::not_eof(ch);
    const char c = traits_type::to_char_type(ch);
    return xsputn(&c, 1) == 1 ? ch : traits_type::eof();
  }

 private:
  ZJoltStream stream_;
  char get_byte_ = 0;
  bool failed_ = false;
};

/// istream over a ZJoltStream. Private inheritance of the buffer, ahead of
/// the public stream base, is what makes the buffer exist before the stream
/// constructor runs and needs it — the usual idiom for pairing a standard
/// stream with a custom streambuf, the same one std::stringstream itself
/// uses internally.
class ObjectStreamIStream final : private ZJoltStreamBuf, public std::istream {
 public:
  explicit ObjectStreamIStream(const ZJoltStream &stream)
      : ZJoltStreamBuf(stream), std::istream(this) {}

  bool StreamFailed() const { return Failed(); }
};

class ObjectStreamOStream final : private ZJoltStreamBuf, public std::ostream {
 public:
  explicit ObjectStreamOStream(const ZJoltStream &stream)
      : ZJoltStreamBuf(stream), std::ostream(this) {}

  bool StreamFailed() const { return Failed(); }
};

#endif  // JPH_OBJECT_STREAM

}  // namespace zjolt

/// Opens a result-returning entry point. Returns FROM THE CALLER when the
/// library is not up, so it must be a macro rather than a plain call.
///
/// Its arguments are the entry point's out-parameters, cleared before the
/// check that can fail. Wrap one in zjolt::OutIsEmptyAs when its empty value
/// is not zero.
#define ZJOLT_ENTER(...)                                          \
  do {                                                            \
    const ZJoltResult zjolt_entered_ = zjolt::Enter(__VA_ARGS__); \
    if (zjolt_entered_ != ZJOLT_RESULT_OK) return zjolt_entered_; \
  } while (false)

//===----------------------------------------------------------------------===//
// Handle types zjolt owns (global namespace — they must match the C tag names)
//===----------------------------------------------------------------------===//

/// A collision group filter this ABI owns — the base the two concrete kinds
/// share, so one C handle type can be either. `is_table` tells them apart,
/// and it is a flag rather than RTTI because zjolt builds Jolt with
/// -fno-rtti: there is no dynamic_cast to ask with, and a downcast that
/// guessed wrong would be silent. Every table entry point checks it and
/// refuses a callback filter by name.
struct ZJoltGroupFilter : public JPH::GroupFilter {
  explicit ZJoltGroupFilter(bool table_kind) : is_table(table_kind) {}

  const bool is_table;
};

/// HOLDS a GroupFilterTable rather than being one: JPH::GroupFilterTable is
/// `final` and keeps its sub-group count private, so returning errors instead
/// of Jolt's out-of-bounds indexing requires tracking that count here.
/// CanCollide forwards exactly: the table compares filter POINTERS, and both
/// bodies point at this wrapper.
struct ZJoltGroupFilterTable final : public ZJoltGroupFilter {
  explicit ZJoltGroupFilterTable(JPH::uint sub_groups)
      : ZJoltGroupFilter(true), table(sub_groups), num_sub_groups(sub_groups) {}

  bool CanCollide(const JPH::CollisionGroup &group1,
                  const JPH::CollisionGroup &group2) const override {
    return table.CanCollide(group1, group2);
  }

  JPH::GroupFilterTable table;
  JPH::uint num_sub_groups;
};

/// Asks the host instead of reading a table, which is Jolt's own arrangement:
/// GroupFilter is an abstract base a game subclasses, and the bit table is
/// only the implementation Jolt ships. The ids go across rather than the
/// filters: a body's filter is reachable from neither side of the C boundary
/// without a downcast this ABI will not make. Group 1 is always the group
/// this filter came from — @see zjolt_group.h for the order Jolt applies.
struct ZJoltGroupFilterCustom final : public ZJoltGroupFilter {
  explicit ZJoltGroupFilterCustom(const ZJoltCustomGroupFilter &cb)
      : ZJoltGroupFilter(false), callbacks(cb) {}

  bool CanCollide(const JPH::CollisionGroup &group1,
                  const JPH::CollisionGroup &group2) const override {
    return callbacks.can_collide(callbacks.user, group1.GetGroupID(),
                                 group1.GetSubGroupID(), group2.GetGroupID(),
                                 group2.GetSubGroupID());
  }

  ZJoltCustomGroupFilter callbacks;
};

namespace zjolt {

/// A body's collision group, made into Jolt's.
///
/// A NULL `group` — and a NULL filter inside one — is the default-constructed
/// CollisionGroup, which already means "no group, no filter". One place rather
/// than one per translation unit: a body desc, a soft-body desc, a ragdoll
/// part and zjoltBodySetCollisionGroup all hand Jolt the same three fields.
inline JPH::CollisionGroup ToJolt(const ZJoltCollisionGroup *group) {
  JPH::CollisionGroup out;
  if (group == nullptr) return out;
  out.SetGroupFilter(group->filter);
  out.SetGroupID(group->group_id);
  out.SetSubGroupID(group->sub_group_id);
  return out;
}

//===----------------------------------------------------------------------===//
// ZJoltBodyDesc <-> JPH::BodyCreationSettings
//
// ONE conversion, not one per translation unit. A plain body, a scene entry
// and a ragdoll part are built from the same desc, and each carried its own
// hand-copied version of this field list before this: six
// BodyCreationSettings fields were unreachable from all three at once, and
// mass_properties_override was dropped by all three while three headers
// documented it. A field added to the desc is now wired in one place or in
// none, and src/body.zig fails to compile when the typed desc and the C one
// stop naming the same fields.
//===----------------------------------------------------------------------===//

/// Takes the raw integer rather than the enum -- @see RawEnum. Every caller
/// reads it straight out of a host-supplied desc, where any bit pattern can
/// arrive; an unknown one is DYNAMIC, Jolt's own default.
inline JPH::EMotionType ToJoltMotionType(int32_t type) {
  switch (type) {
    case ZJOLT_MOTION_TYPE_STATIC:
      return JPH::EMotionType::Static;
    case ZJOLT_MOTION_TYPE_KINEMATIC:
      return JPH::EMotionType::Kinematic;
    case ZJOLT_MOTION_TYPE_DYNAMIC:
      break;
  }
  return JPH::EMotionType::Dynamic;
}

inline ZJoltMotionType ToCMotionType(JPH::EMotionType type) {
  switch (type) {
    case JPH::EMotionType::Static:
      return ZJOLT_MOTION_TYPE_STATIC;
    case JPH::EMotionType::Kinematic:
      return ZJOLT_MOTION_TYPE_KINEMATIC;
    case JPH::EMotionType::Dynamic:
      break;
  }
  return ZJOLT_MOTION_TYPE_DYNAMIC;
}

/// Raw integer in, for the same reason ToJoltMotionType takes one. Jolt has
/// exactly two qualities, so anything but LINEAR_CAST is DISCRETE.
inline JPH::EMotionQuality ToJoltMotionQuality(int32_t quality) {
  return quality == ZJOLT_MOTION_QUALITY_LINEAR_CAST
             ? JPH::EMotionQuality::LinearCast
             : JPH::EMotionQuality::Discrete;
}

inline ZJoltMotionQuality ToCMotionQuality(JPH::EMotionQuality quality) {
  return quality == JPH::EMotionQuality::LinearCast
             ? ZJOLT_MOTION_QUALITY_LINEAR_CAST
             : ZJOLT_MOTION_QUALITY_DISCRETE;
}

/// Row r, column c of the row-major `mp.inertia` becomes Mat44 element (r, c).
/// The fourth row and column stay zero except (3, 3), which Jolt's own
/// MassProperties always carries as 1 (BodyCreationSettings.cpp:202, 209).
inline JPH::MassProperties ToJolt(const ZJoltMassProperties &mp) {
  JPH::MassProperties out;
  out.mMass = mp.mass;
  out.mInertia = JPH::Mat44::sZero();
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      out.mInertia(row, col) = mp.inertia[row * 3 + col];
    }
  }
  out.mInertia(3, 3) = 1.0f;
  return out;
}

/// The exact inverse of ToJolt above: Mat44 element (r, c) becomes row-major
/// element [r * 3 + c]. The fourth row and column are dropped.
inline void WriteMassProperties(ZJoltMassProperties *out,
                                const JPH::MassProperties &mp) {
  out->mass = mp.mMass;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      out->inertia[row * 3 + col] = mp.mInertia.GetColumn4(col)[row];
    }
  }
}

/// Jolt's own construction-time defaults, read out of a default-constructed
/// BodyCreationSettings rather than typed in, so a Jolt upgrade that changes
/// one moves this too. Not all-zero and not all obvious.
inline void BodyDescDefaults(ZJoltBodyDesc *desc) {
  const JPH::BodyCreationSettings defaults;

  *desc = ZJoltBodyDesc{};
  desc->position = ToCR(defaults.mPosition);
  desc->rotation = ToC(defaults.mRotation);
  desc->linear_velocity = ToC(defaults.mLinearVelocity);
  desc->angular_velocity = ToC(defaults.mAngularVelocity);
  desc->shape = nullptr;
  // Not all-zero: "no group" is ZJOLT_GROUP_ID_INVALID, and 0 is a
  // perfectly good group id.
  desc->collision_group.filter = nullptr;
  desc->collision_group.group_id = defaults.mCollisionGroup.GetGroupID();
  desc->collision_group.sub_group_id = defaults.mCollisionGroup.GetSubGroupID();
  desc->user_data = defaults.mUserData;
  desc->object_layer = static_cast<ZJoltObjectLayer>(defaults.mObjectLayer);
  desc->motion_type = ToCMotionType(defaults.mMotionType);
  desc->motion_quality = ToCMotionQuality(defaults.mMotionQuality);
  desc->allowed_dofs = static_cast<uint32_t>(defaults.mAllowedDOFs);
  desc->override_mass_properties =
      ZJOLT_OVERRIDE_MASS_PROPERTIES_CALCULATE_MASS_AND_INERTIA;
  desc->mass = 0.0f;
  WriteMassProperties(&desc->mass_properties_override,
                      defaults.mMassPropertiesOverride);
  desc->allow_dynamic_or_kinematic = defaults.mAllowDynamicOrKinematic;
  desc->is_sensor = defaults.mIsSensor;
  desc->allow_sleeping = defaults.mAllowSleeping;
  desc->enhanced_internal_edge_removal = defaults.mEnhancedInternalEdgeRemoval;
  desc->collide_kinematic_vs_non_dynamic =
      defaults.mCollideKinematicVsNonDynamic;
  desc->use_manifold_reduction = defaults.mUseManifoldReduction;
  desc->apply_gyroscopic_force = defaults.mApplyGyroscopicForce;
  desc->friction = defaults.mFriction;
  desc->restitution = defaults.mRestitution;
  desc->linear_damping = defaults.mLinearDamping;
  desc->angular_damping = defaults.mAngularDamping;
  desc->max_linear_velocity = defaults.mMaxLinearVelocity;
  desc->max_angular_velocity = defaults.mMaxAngularVelocity;
  desc->gravity_factor = defaults.mGravityFactor;
  desc->num_velocity_steps_override =
      static_cast<uint32_t>(defaults.mNumVelocityStepsOverride);
  desc->num_position_steps_override =
      static_cast<uint32_t>(defaults.mNumPositionStepsOverride);
  desc->inertia_multiplier = defaults.mInertiaMultiplier;
}

inline void ToJoltContactSettings(const ZJoltContactSettings &in,
                                  JPH::ContactSettings &out) {
  out.mCombinedFriction = in.combined_friction;
  out.mCombinedRestitution = in.combined_restitution;
  out.mInvMassScale1 = in.inv_mass_scale1;
  out.mInvInertiaScale1 = in.inv_inertia_scale1;
  out.mInvMassScale2 = in.inv_mass_scale2;
  out.mInvInertiaScale2 = in.inv_inertia_scale2;
  out.mIsSensor = in.is_sensor;
  out.mRelativeLinearSurfaceVelocity =
      ToJolt(in.relative_linear_surface_velocity);
  out.mRelativeAngularSurfaceVelocity =
      ToJolt(in.relative_angular_surface_velocity);
}

/// A body desc onto Jolt's settings, shape included. `no_shape` is the whole
/// message for a missing shape, since a plain body, a scene body and a
/// ragdoll part each name themselves. Every failure here is a value the host
/// chose, so all of them report rather than assert. `out_mass` is what the
/// check had to work out, for who makes the body at once; left as it is for a
/// body without a mass.
inline ZJoltResult ToJolt(const ZJoltBodyDesc &desc, const char *no_shape,
                          JPH::BodyCreationSettings *out,
                          JPH::MassProperties *out_mass = nullptr) {
  if (desc.shape == nullptr) {
    return SetError(ZJOLT_RESULT_INVALID_ARGUMENT, no_shape);
  }
  // Jolt stores both as a uint8 on MotionProperties and asserts the range in
  // its setter; an assert is off in a release build, so this refuses instead.
  if (desc.num_velocity_steps_override >= 256 ||
      desc.num_position_steps_override >= 256) {
    return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                    "num_velocity_steps_override and "
                    "num_position_steps_override must be below 256");
  }

  out->mPosition = ToJoltR(desc.position);
  out->mRotation = ToJoltRotation(desc.rotation);
  out->mLinearVelocity = ToJolt(desc.linear_velocity);
  out->mAngularVelocity = ToJolt(desc.angular_velocity);
  out->SetShape(ToJolt(desc.shape));
  out->mCollisionGroup = ToJolt(&desc.collision_group);
  out->mUserData = desc.user_data;
  out->mObjectLayer = static_cast<JPH::ObjectLayer>(desc.object_layer);
  out->mMotionType = ToJoltMotionType(RawEnum(desc.motion_type));
  out->mMotionQuality = ToJoltMotionQuality(RawEnum(desc.motion_quality));
  out->mAllowedDOFs = static_cast<JPH::EAllowedDOFs>(desc.allowed_dofs);
  out->mAllowDynamicOrKinematic = desc.allow_dynamic_or_kinematic;
  out->mIsSensor = desc.is_sensor;
  out->mAllowSleeping = desc.allow_sleeping;
  out->mEnhancedInternalEdgeRemoval = desc.enhanced_internal_edge_removal;
  out->mCollideKinematicVsNonDynamic = desc.collide_kinematic_vs_non_dynamic;
  out->mUseManifoldReduction = desc.use_manifold_reduction;
  out->mApplyGyroscopicForce = desc.apply_gyroscopic_force;
  out->mFriction = desc.friction;
  out->mRestitution = desc.restitution;
  out->mLinearDamping = desc.linear_damping;
  out->mAngularDamping = desc.angular_damping;
  out->mMaxLinearVelocity = desc.max_linear_velocity;
  out->mMaxAngularVelocity = desc.max_angular_velocity;
  out->mGravityFactor = desc.gravity_factor;
  out->mNumVelocityStepsOverride = desc.num_velocity_steps_override;
  out->mNumPositionStepsOverride = desc.num_position_steps_override;
  out->mInertiaMultiplier = desc.inertia_multiplier;

  switch (RawEnum(desc.override_mass_properties)) {
    case ZJOLT_OVERRIDE_MASS_PROPERTIES_CALCULATE_INERTIA:
      if (!(desc.mass > 0.0f)) {
        return SetError(
            ZJOLT_RESULT_INVALID_ARGUMENT,
            "override_mass_properties asks for an explicit mass, so mass must "
            "be positive");
      }
      out->mOverrideMassProperties =
          JPH::EOverrideMassProperties::CalculateInertia;
      // The tensor half goes unread in this mode, but carrying it rather
      // than dropping it keeps the desc a faithful record of itself: what
      // WriteBodyDesc reads back out is what was put in.
      out->mMassPropertiesOverride = ToJolt(desc.mass_properties_override);
      out->mMassPropertiesOverride.mMass = desc.mass;
      break;
    case ZJOLT_OVERRIDE_MASS_PROPERTIES_MASS_AND_INERTIA_PROVIDED:
      if (!(desc.mass_properties_override.mass > 0.0f)) {
        return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                        "override_mass_properties provides the tensor "
                        "outright, so mass_properties_override.mass must be "
                        "positive");
      }
      out->mOverrideMassProperties =
          JPH::EOverrideMassProperties::MassAndInertiaProvided;
      out->mMassPropertiesOverride = ToJolt(desc.mass_properties_override);
      break;
    default:
      out->mOverrideMassProperties =
          JPH::EOverrideMassProperties::CalculateMassAndInertia;
      out->mMassPropertiesOverride = ToJolt(desc.mass_properties_override);
      break;
  }
  // The check that a body read back from a saved scene gets too.
  if (!out->IsRestoredStateValid(out_mass)) {
    return SetError(
        ZJOLT_RESULT_INVALID_ARGUMENT,
        "the body has a number that is not finite or not in range, a velocity "
        "above its own maximum, or a shape without a mass: a mesh, a height "
        "field or a plane that can move needs override_mass_properties");
  }
  return ZJOLT_RESULT_OK;
}

/// Refuses a shape from which a body cannot take its mass. Jolt asserts that
/// there is one, and goes on to divide by it.
inline ZJoltResult CheckHasMass(const JPH::Shape &shape) {
  const float mass = shape.GetMassProperties().mMass;
  if (mass > 0.0f && std::isfinite(mass)) return ZJOLT_RESULT_OK;
  return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                  "the shape has no mass of its own, as a mesh, a height field "
                  "and a plane have none, and the body takes its mass from it");
}

/// The check Jolt's own SetVertexRadius meant to make.
inline ZJoltResult VertexRadiusIsValid(float vertex_radius) {
  if (vertex_radius >= 0.0f) return ZJOLT_RESULT_OK;
  return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                         "vertex_radius must be >= 0; it is how far vertices "
                         "are held OFF a surface, not a signed offset");
}

inline ZJoltResult NumIterationsIsValid(uint32_t num_iterations) {
  if (num_iterations != 0) return ZJOLT_RESULT_OK;
  return SetError(
      ZJOLT_RESULT_INVALID_ARGUMENT,
      "num_iterations must be at least 1: Jolt divides the step's delta time "
      "by it to size a sub-step, so zero makes every sub-step infinite");
}

/// As the body's, for a soft body: `no_settings` is the whole message for
/// missing shared settings.
inline ZJoltResult ToJolt(const ZJoltSoftBodyDesc &desc,
                          const char *no_settings,
                          JPH::SoftBodyCreationSettings *out) {
  if (desc.shared_settings == nullptr) {
    return SetError(ZJOLT_RESULT_INVALID_ARGUMENT, no_settings);
  }

  // Both of these reach a Jolt that does not check them: Initialize forwards
  // the radius to SetVertexRadius, whose assert reads the value it is about
  // to overwrite rather than this one, and the iteration count becomes a
  // divisor. @see zjoltSoftBodySetVertexRadius, ZJoltSoftBodyDesc.
  const ZJoltResult radius_ok = VertexRadiusIsValid(desc.vertex_radius);
  if (radius_ok != ZJOLT_RESULT_OK) return radius_ok;
  const ZJoltResult iterations_ok = NumIterationsIsValid(desc.num_iterations);
  if (iterations_ok != ZJOLT_RESULT_OK) return iterations_ok;

  out->mSettings = ToJolt(desc.shared_settings);
  out->mCollisionGroup = ToJolt(&desc.collision_group);
  out->mPosition = ToJoltR(desc.position);
  out->mRotation = ToJoltRotation(desc.rotation);
  out->mUserData = desc.user_data;
  out->mObjectLayer = static_cast<JPH::ObjectLayer>(desc.object_layer);
  out->mNumIterations = desc.num_iterations;
  out->mLinearDamping = desc.linear_damping;
  out->mMaxLinearVelocity = desc.max_linear_velocity;
  out->mRestitution = desc.restitution;
  out->mFriction = desc.friction;
  out->mPressure = desc.pressure;
  out->mGravityFactor = desc.gravity_factor;
  out->mVertexRadius = desc.vertex_radius;
  out->mUpdatePosition = desc.update_position;
  out->mMakeRotationIdentity = desc.make_rotation_identity;
  out->mAllowSleeping = desc.allow_sleeping;
  out->mFacesDoubleSided = desc.faces_double_sided;
  // The check that a soft body read back from a saved scene gets too.
  if (!out->IsRestoredStateValid()) {
    return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                    "the soft body has a number that is not finite or not in "
                    "range, such as more than 1024 iterations");
  }
  return ZJOLT_RESULT_OK;
}

/// Refuses shared settings that the simulation cannot run on. Asked where a
/// soft body is made, since until then the host may still add to them.
inline ZJoltResult CheckSimulable(const JPH::SoftBodySharedSettings &settings) {
  if (!settings.IsRestoredStateValid(settings.mMaterials.size())) {
    return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                    "the shared settings have no vertex, a number that is not "
                    "finite, or a face or constraint of a vertex that is not "
                    "there");
  }
  if (!settings.IsOptimized()) {
    return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                    "the shared settings were not optimized after the last "
                    "constraint was added: @see "
                    "zjoltSoftBodySharedSettingsOptimize");
  }
  return ZJOLT_RESULT_OK;
}

/// The shape a BodyCreationSettings holds, or null -- without building one.
///
/// GetShape() alone is unsafe here: if the settings carry unbuilt shape
/// SETTINGS instead of a shape, it builds into a temporary and returns a
/// pointer that dies with it. Nothing this ABI creates or restores is ever
/// in that state, so this never takes that path.
inline const JPH::Shape *ShapeOf(const JPH::BodyCreationSettings &settings) {
  if (settings.GetShapeSettings() != nullptr) return nullptr;
  return settings.GetShape();
}

/// Jolt's settings back into a desc: the exact inverse of ToJolt above, field
/// for field. `out->shape` is BORROWED -- no reference is taken.
inline void WriteBodyDesc(ZJoltBodyDesc *out,
                          const JPH::BodyCreationSettings &settings) {
  *out = ZJoltBodyDesc{};
  out->position = ToCR(settings.mPosition);
  out->rotation = ToC(settings.mRotation);
  out->linear_velocity = ToC(settings.mLinearVelocity);
  out->angular_velocity = ToC(settings.mAngularVelocity);
  out->shape = ToC(ShapeOf(settings));
  // The downcast is sound for the same reason zjoltBodyGetCollisionGroup's
  // is: the only filter that can reach this ABI came out of
  // zjoltGroupFilterTableCreate. A restored scene never carries one at all.
  out->collision_group.filter = static_cast<const ZJoltGroupFilter *>(
      settings.mCollisionGroup.GetGroupFilter());
  out->collision_group.group_id = settings.mCollisionGroup.GetGroupID();
  out->collision_group.sub_group_id = settings.mCollisionGroup.GetSubGroupID();
  out->user_data = settings.mUserData;
  out->object_layer = static_cast<ZJoltObjectLayer>(settings.mObjectLayer);
  out->motion_type = ToCMotionType(settings.mMotionType);
  out->motion_quality = ToCMotionQuality(settings.mMotionQuality);
  out->allowed_dofs = static_cast<uint32_t>(settings.mAllowedDOFs);
  out->allow_dynamic_or_kinematic = settings.mAllowDynamicOrKinematic;
  out->is_sensor = settings.mIsSensor;
  out->allow_sleeping = settings.mAllowSleeping;
  out->enhanced_internal_edge_removal = settings.mEnhancedInternalEdgeRemoval;
  out->collide_kinematic_vs_non_dynamic =
      settings.mCollideKinematicVsNonDynamic;
  out->use_manifold_reduction = settings.mUseManifoldReduction;
  out->apply_gyroscopic_force = settings.mApplyGyroscopicForce;
  out->friction = settings.mFriction;
  out->restitution = settings.mRestitution;
  out->linear_damping = settings.mLinearDamping;
  out->angular_damping = settings.mAngularDamping;
  out->max_linear_velocity = settings.mMaxLinearVelocity;
  out->max_angular_velocity = settings.mMaxAngularVelocity;
  out->gravity_factor = settings.mGravityFactor;
  out->num_velocity_steps_override =
      static_cast<uint32_t>(settings.mNumVelocityStepsOverride);
  out->num_position_steps_override =
      static_cast<uint32_t>(settings.mNumPositionStepsOverride);
  out->inertia_multiplier = settings.mInertiaMultiplier;

  WriteMassProperties(&out->mass_properties_override,
                      settings.mMassPropertiesOverride);
  switch (settings.mOverrideMassProperties) {
    case JPH::EOverrideMassProperties::CalculateInertia:
      out->override_mass_properties =
          ZJOLT_OVERRIDE_MASS_PROPERTIES_CALCULATE_INERTIA;
      out->mass = settings.mMassPropertiesOverride.mMass;
      break;
    case JPH::EOverrideMassProperties::MassAndInertiaProvided:
      out->override_mass_properties =
          ZJOLT_OVERRIDE_MASS_PROPERTIES_MASS_AND_INERTIA_PROVIDED;
      out->mass = 0.0f;
      break;
    case JPH::EOverrideMassProperties::CalculateMassAndInertia:
      break;
  }
}

}  // namespace zjolt

/// Which concrete JPH::JobSystem a ZJoltJobSystem wraps.
///
/// Only exists so that zjoltJobSystemSetNumThreads can refuse a job system
/// that has no thread count of its own to resize, rather than reinterpreting
/// a JobSystemSingleThreaded or a host adapter as a JobSystemThreadPool and
/// corrupting whatever actually sits at that address.
enum class ZJoltJobSystemKind : uint8_t {
  ThreadPool,
  SingleThreaded,
  Host,
};

/// Wraps whichever JPH::JobSystem implementation the host asked for.
///
/// The indirection is the seam: a host scheduler is the third subclass,
/// reached through zjoltJobSystemCreateHost, and neither this struct nor any
/// call that takes a ZJoltJobSystem* changed shape to add it.
struct ZJoltJobSystem {
  JPH::JobSystem *impl;
  void (*destroy)(JPH::JobSystem *impl);
  ZJoltJobSystemKind kind;

  /// What it can hold at once. A kind that has no such limit says UINT32_MAX.
  uint32_t max_jobs = UINT32_MAX;
  uint32_t max_barriers = UINT32_MAX;
  /// What the steps that run now took of it, under `mutex`. Jolt waits for
  /// ever on a job system that is out of jobs, and writes through a null
  /// pointer on one that is out of barriers, so a step asks here first.
  uint32_t jobs_taken = 0;
  uint32_t barriers_taken = 0;
  JPH::Mutex mutex;
};

/// Forwards Jolt's three broad-phase questions to the host's C callbacks.
class ZJoltBroadPhaseLayerInterfaceAdapter final
    : public JPH::BroadPhaseLayerInterface {
 public:
  explicit ZJoltBroadPhaseLayerInterfaceAdapter(
      const ZJoltBroadPhaseLayerInterface &iface)
      : iface_(iface) {}

  JPH::uint GetNumBroadPhaseLayers() const override {
    return iface_.num_broad_phase_layers(iface_.user);
  }

  JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer inLayer) const override {
    return JPH::BroadPhaseLayer(iface_.broad_phase_layer_for_object_layer(
        iface_.user, static_cast<ZJoltObjectLayer>(inLayer)));
  }

#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
  const char *GetBroadPhaseLayerName(JPH::BroadPhaseLayer inLayer) const override {
    if (iface_.broad_phase_layer_name == nullptr) return "layer";
    const char *name = iface_.broad_phase_layer_name(
        iface_.user, static_cast<ZJoltBroadPhaseLayer>(inLayer.GetValue()));
    return name != nullptr ? name : "layer";
  }
#endif

  /// What zjoltPhysicsSystemGetBroadPhaseLayerInterface hands back.
  const ZJoltBroadPhaseLayerInterface &Raw() const { return iface_; }

 private:
  ZJoltBroadPhaseLayerInterface iface_;
};

class ZJoltObjectVsBroadPhaseLayerFilterAdapter final
    : public JPH::ObjectVsBroadPhaseLayerFilter {
 public:
  explicit ZJoltObjectVsBroadPhaseLayerFilterAdapter(
      const ZJoltObjectVsBroadPhaseLayerFilter &filter)
      : filter_(filter) {}

  bool ShouldCollide(JPH::ObjectLayer inLayer1,
                     JPH::BroadPhaseLayer inLayer2) const override {
    if (filter_.should_collide == nullptr) return true;
    return filter_.should_collide(
        filter_.user, static_cast<ZJoltObjectLayer>(inLayer1),
        static_cast<ZJoltBroadPhaseLayer>(inLayer2.GetValue()));
  }

  /// What zjoltPhysicsSystemGetObjectVsBroadPhaseLayerFilter hands back.
  const ZJoltObjectVsBroadPhaseLayerFilter &Raw() const { return filter_; }

 private:
  ZJoltObjectVsBroadPhaseLayerFilter filter_;
};

class ZJoltObjectLayerPairFilterAdapter final
    : public JPH::ObjectLayerPairFilter {
 public:
  explicit ZJoltObjectLayerPairFilterAdapter(
      const ZJoltObjectLayerPairFilter &filter)
      : filter_(filter) {}

  bool ShouldCollide(JPH::ObjectLayer inLayer1,
                     JPH::ObjectLayer inLayer2) const override {
    if (filter_.should_collide == nullptr) return true;
    return filter_.should_collide(filter_.user,
                                  static_cast<ZJoltObjectLayer>(inLayer1),
                                  static_cast<ZJoltObjectLayer>(inLayer2));
  }

  /// What zjoltPhysicsSystemGetObjectLayerPairFilter hands back.
  const ZJoltObjectLayerPairFilter &Raw() const { return filter_; }

 private:
  ZJoltObjectLayerPairFilter filter_;
};

/// Projects Jolt's contact callbacks into plain data and forwards them.
class ZJoltContactListenerAdapter final : public JPH::ContactListener {
 public:
  explicit ZJoltContactListenerAdapter(const ZJoltContactListener &listener)
      : listener_(listener) {}

  JPH::ValidateResult OnContactValidate(
      const JPH::Body &inBody1, const JPH::Body &inBody2,
      JPH::RVec3Arg inBaseOffset,
      const JPH::CollideShapeResult &inCollisionResult) override;

  void OnContactAdded(const JPH::Body &inBody1, const JPH::Body &inBody2,
                      const JPH::ContactManifold &inManifold,
                      JPH::ContactSettings &ioSettings) override;

  void OnContactPersisted(const JPH::Body &inBody1, const JPH::Body &inBody2,
                          const JPH::ContactManifold &inManifold,
                          JPH::ContactSettings &ioSettings) override;

  void OnContactRemoved(const JPH::SubShapeIDPair &inSubShapePair) override;

  /// What zjoltPhysicsSystemGetContactListener hands back.
  const ZJoltContactListener &Raw() const { return listener_; }

 private:
  ZJoltContactListener listener_;
};

class ZJoltBodyActivationListenerAdapter final
    : public JPH::BodyActivationListener {
 public:
  explicit ZJoltBodyActivationListenerAdapter(
      const ZJoltBodyActivationListener &listener)
      : listener_(listener) {}

  void OnBodyActivated(const JPH::BodyID &inBodyID,
                       JPH::uint64 inBodyUserData) override {
    if (listener_.on_body_activated != nullptr)
      listener_.on_body_activated(listener_.user, zjolt::ToC(inBodyID),
                                  inBodyUserData);
  }

  void OnBodyDeactivated(const JPH::BodyID &inBodyID,
                         JPH::uint64 inBodyUserData) override {
    if (listener_.on_body_deactivated != nullptr)
      listener_.on_body_deactivated(listener_.user, zjolt::ToC(inBodyID),
                                    inBodyUserData);
  }

  /// What zjoltPhysicsSystemGetBodyActivationListener hands back.
  const ZJoltBodyActivationListener &Raw() const { return listener_; }

 private:
  ZJoltBodyActivationListener listener_;
};

/// Projects Jolt's soft-body contact callbacks into plain data.
///
/// Separate from ZJoltContactListenerAdapter: Jolt keeps the two listeners
/// in separate slots and never calls one for the other's collisions.
/// Methods are in zjolt_softbody.cpp, with the manifold projection they share.
class ZJoltSoftBodyContactListenerAdapter final
    : public JPH::SoftBodyContactListener {
 public:
  explicit ZJoltSoftBodyContactListenerAdapter(
      const ZJoltSoftBodyContactListener &listener)
      : listener_(listener) {}

  JPH::SoftBodyValidateResult OnSoftBodyContactValidate(
      const JPH::Body &inSoftBody, const JPH::Body &inOtherBody,
      JPH::SoftBodyContactSettings &ioSettings) override;

  void OnSoftBodyContactAdded(const JPH::Body &inSoftBody,
                              const JPH::SoftBodyManifold &inManifold) override;

  /// What zjoltPhysicsSystemGetSoftBodyContactListener hands back.
  const ZJoltSoftBodyContactListener &Raw() const { return listener_; }

 private:
  ZJoltSoftBodyContactListener listener_;
};

/// Forwards Jolt's per-shape-pair simulation filter to the host's callback.
///
/// Declared here rather than built inline in zjolt_system.cpp for the same
/// reason as ZJoltContactListenerAdapter: PhysicsSystem::SetSimShapeFilter
/// stores a raw pointer, not a copy, and it must outlive every call
/// PhysicsSystem::Update makes into it during the step.
class ZJoltSimShapeFilterAdapter final : public JPH::SimShapeFilter {
 public:
  explicit ZJoltSimShapeFilterAdapter(const ZJoltSimShapeFilter &filter)
      : filter_(filter) {}

  bool ShouldCollide(const JPH::Body &inBody1, const JPH::Shape *inShape1,
                     const JPH::SubShapeID &inSubShapeIDOfShape1,
                     const JPH::Body &inBody2, const JPH::Shape *inShape2,
                     const JPH::SubShapeID &inSubShapeIDOfShape2) const override {
    if (filter_.should_collide == nullptr) return true;
    return filter_.should_collide(
        filter_.user, zjolt::ToC(inBody1.GetID()), zjolt::ToC(inShape1),
        zjolt::ToC(inSubShapeIDOfShape1), zjolt::ToC(inBody2.GetID()),
        zjolt::ToC(inShape2), zjolt::ToC(inSubShapeIDOfShape2));
  }

  /// What zjoltPhysicsSystemGetSimShapeFilter hands back.
  const ZJoltSimShapeFilter &Raw() const { return filter_; }

 private:
  ZJoltSimShapeFilter filter_;
};

/// A body detached from its id by zjoltBodyUnassignId(s) -- see the note
/// in zjolt_body.h. Defined here since zjolt_batch.cpp constructs one too.
///
/// `body` is a fully independent Jolt object here: freeing it does not
/// touch `owner`'s body table. `owner` is kept only to check a handle is
/// handed back to the system it came from.
struct ZJoltUnassignedBody {
  JPH::Body *body = nullptr;
  ZJoltPhysicsSystem *owner = nullptr;
};

/// Defined below; a system holds the characters created against it.
struct ZJoltCharacter;
struct ZJoltRigidCharacter;

/// One world.
///
/// The layer adapters live here, by value, because PhysicsSystem::Init stores
/// references to them for the lifetime of the system. Owning them alongside
/// the system is what makes the C API's "the structs are copied, you need not
/// keep them alive" promise true.
struct ZJoltPhysicsSystem {
  JPH::PhysicsSystem system;

  /// The step's scratch allocator. Always the base class: which concrete type
  /// actually sits here depends on ZJoltPhysicsSystemDesc::temp_allocator_kind,
  /// so destroying it correctly, or reading its stats back, goes through
  /// `destroy_temp_allocator` / `temp_allocator_kind` rather than a fixed
  /// static_cast. Defined in zjolt_system.cpp.
  JPH::TempAllocator *temp_allocator = nullptr;
  void (*destroy_temp_allocator)(JPH::TempAllocator *) = nullptr;
  ZJoltTempAllocatorKind temp_allocator_kind = ZJOLT_TEMP_ALLOCATOR_KIND_MALLOC_FALLBACK;

  ZJoltBroadPhaseLayerInterfaceAdapter broad_phase_layers;
  ZJoltObjectVsBroadPhaseLayerFilterAdapter object_vs_broad_phase_filter;
  ZJoltObjectLayerPairFilterAdapter object_layer_pair_filter;

  /// Null until a listener is installed; owned when not.
  ZJoltContactListenerAdapter *contact_listener = nullptr;
  ZJoltBodyActivationListenerAdapter *activation_listener = nullptr;
  ZJoltSoftBodyContactListenerAdapter *soft_body_contact_listener = nullptr;

  /// Null until zjoltPhysicsSystemSetSimShapeFilter installs one; owned when
  /// not, for the same reason contact_listener is: PhysicsSystem keeps only a
  /// raw pointer, so the pointee has to outlive it.
  ZJoltSimShapeFilterAdapter *sim_shape_filter = nullptr;

  /// Step listeners still attached, owned. Jolt keeps its own list and asserts
  /// on a double add or a stranger's remove, so this is the list that answers
  /// "is this handle mine" before Jolt is asked. Defined in zjolt_system.cpp.
  JPH::Array<ZJoltStepListener *> step_listeners;

  /// Batches prepared but neither finalized nor aborted, owned. Each one holds
  /// bodies that Jolt has marked as belonging to a broad-phase layer without
  /// having put them in the tree, so destroying the system has to unwind them.
  /// Defined in zjolt_batch.cpp.
  JPH::Array<ZJoltBodyAddBatch *> pending_batches;

  /// The pending batch that each body is staged in, by the body's index, or
  /// null. Written under `batch_mutex`, which is taken before a body's lock
  /// and never while one is held.
  struct Staged {
    Staged() = default;
    Staged(const Staged &other) : batch(other.batch.load()) {}
    std::atomic<ZJoltBodyAddBatch *> batch{nullptr};
  };
  JPH::Array<Staged> staged;
  JPH::Mutex batch_mutex;

  /// What the step that runs now runs on, null when none does.
  std::atomic<const JPH::JobSystem *> stepping_on{nullptr};

  /// Whether a soft body was ever created here. A step then takes more jobs.
  std::atomic<bool> has_soft_bodies{false};

  /// Every character created against this system and not yet destroyed,
  /// borrowed. Neither kind is saved by JPH::PhysicsSystem::SaveState, so
  /// zjoltPhysicsSystemSaveState reads these lists to refuse a save it was
  /// not handed them for. Maintained in zjolt_character.cpp.
  JPH::Array<ZJoltCharacter *> characters;
  JPH::Array<ZJoltRigidCharacter *> rigid_characters;

  /// Whether Update has ever run on this system.
  ///
  /// `WereBodiesInContact` reads the contact cache's back buffer, which
  /// `ManifoldCache::Find` asserts is finalised — not true until the first
  /// step ends. Asking before then answers "no", not an abort.
  bool has_stepped = false;

  /// Index into the combine-callback slot table in zjolt_system.cpp, or -1
  /// when this system has never installed one. Jolt's combine hook is a bare
  /// function pointer with no user parameter, and the slot is what carries the
  /// host's.
  int combine_slot = -1;

  /// Jolt's own combine functions, captured at creation.
  ///
  /// Clearing a combine callback must put something back:
  /// `SetCombineFriction(nullptr)` is not it — the solver calls the pointer
  /// unconditionally. Spelled out rather than named via
  /// `ContactConstraintManager::CombineFunction`, avoiding that include.
  using CombineFunction = float (*)(const JPH::Body &, const JPH::SubShapeID &,
                                    const JPH::Body &, const JPH::SubShapeID &);
  CombineFunction default_combine_friction = nullptr;
  CombineFunction default_combine_restitution = nullptr;

  ZJoltPhysicsSystem(const ZJoltPhysicsSystemDesc &desc)
      : broad_phase_layers(desc.broad_phase_layers),
        object_vs_broad_phase_filter(desc.object_vs_broad_phase_filter),
        object_layer_pair_filter(desc.object_layer_pair_filter) {}
};

namespace zjolt {

//===----------------------------------------------------------------------===//
// What a call needs of the body it names
//
// Jolt checks a body id in some of its calls and only asserts it in the rest:
// a stale id, a body added twice or one activated outside the simulation is a
// write through a freed or null pointer where assertions are off. Every call
// that takes a body id, one or many, asks here, and acts under the same lock.
//===----------------------------------------------------------------------===//

enum class Require {
  /// A live body, added or not.
  Live,
  /// A live body in the simulation: ready to be removed or woken.
  LiveAndAdded,
  /// A live body outside the simulation and staged in no batch: ready to be
  /// added.
  LiveAndNotAdded,
};

/// Whether a batch that is prepared, and neither finalized nor aborted, holds
/// this body.
inline bool IsStaged(const ZJoltPhysicsSystem *system, const JPH::Body &body) {
  return system->staged[body.GetID().GetIndex()].batch.load() != nullptr;
}

inline bool Satisfies(const ZJoltPhysicsSystem *system, const JPH::Body *body,
                      Require require) {
  if (body == nullptr) return false;
  switch (require) {
    case Require::LiveAndNotAdded:
      return !body->IsInBroadPhase() && !IsStaged(system, *body);
    case Require::LiveAndAdded:
      return body->IsInBroadPhase();
    case Require::Live:
      break;
  }
  return true;
}

/// The error for a body that does not satisfy `require`; `body` is null for an
/// id that names none.
inline ZJoltResult RefuseBody(const ZJoltPhysicsSystem *system,
                              const JPH::Body *body, Require require) {
  if (body == nullptr) {
    return SetError(ZJOLT_RESULT_BODY_NOT_FOUND,
                    "body id does not name a live body in this system");
  }
  return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                  require == Require::LiveAndAdded
                      ? "the body is not added to the system"
                  : IsStaged(system, *body)
                      ? "the body is in a batch that is prepared and neither "
                        "finalized nor aborted"
                      : "the body is already added to the system");
}

/// One body under its own lock, if it is what the call needs. `Lock` is
/// JPH::BodyLockRead or JPH::BodyLockWrite. What the caller then does through
/// `GetBodyInterfaceNoLock` happens under the lock the check was made under.
template <typename Lock>
class CheckedBody {
 public:
  CheckedBody(const ZJoltPhysicsSystem *system, ZJoltBodyId id,
              Require require = Require::Live)
      : system_(system),
        lock_(system->system.GetBodyLockInterface(), ToJolt(id)),
        require_(require),
        held_(Satisfies(system, Found(), require)) {}

  explicit operator bool() const { return held_; }
  auto &operator*() const { return lock_.GetBody(); }
  auto *operator->() const { return &lock_.GetBody(); }

  /// Why this is not the body the call needs.
  ZJoltResult Refusal() const {
    return RefuseBody(system_, Found(), require_);
  }

 private:
  const JPH::Body *Found() const {
    return lock_.Succeeded() ? &lock_.GetBody() : nullptr;
  }

  const ZJoltPhysicsSystem *system_;
  Lock lock_;
  Require require_;
  bool held_;
};

using ReadBody = CheckedBody<JPH::BodyLockRead>;
using WriteBody = CheckedBody<JPH::BodyLockWrite>;

//===----------------------------------------------------------------------===//
// Object layers
//===----------------------------------------------------------------------===//

/// Refuses an object layer that the host's own table places in no tree of the
/// broad phase. Jolt indexes its trees with what the table answers, unchecked.
/// Every call that gives a body a layer asks here.
inline ZJoltResult CheckObjectLayer(const ZJoltPhysicsSystem *system,
                                    JPH::ObjectLayer layer) {
  const ZJoltBroadPhaseLayerInterfaceAdapter &table =
      system->broad_phase_layers;
  if (layer != JPH::cObjectLayerInvalid &&
      table.GetBroadPhaseLayer(layer).GetValue() <
          table.GetNumBroadPhaseLayers()) {
    return ZJOLT_RESULT_OK;
  }
  return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                  "the object layer is not one that broad_phase_layers places "
                  "in a broad-phase layer below num_broad_phase_layers");
}

/// Refuses an id that no body can be given. JPH::BodyID's constructor asserts
/// that the bit of the broad phase is clear, so every call that takes an id to
/// give a body asks here before it makes one.
inline ZJoltResult CheckIdToGive(ZJoltBodyId id) {
  if (id == JPH::BodyID::cInvalidBodyID) {
    return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                    "id: ZJOLT_BODY_ID_INVALID does not name a body");
  }
  if ((id & JPH::BodyID::cBroadPhaseBit) != 0) {
    return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                    "id: bit 31 is reserved for the broad phase and cannot be "
                    "set in a custom body id");
  }
  return ZJOLT_RESULT_OK;
}

/// Why Jolt did not give a body an id that CheckIdToGive let through.
inline ZJoltResult IdTaken() {
  return SetError(
      ZJOLT_RESULT_INVALID_ARGUMENT,
      "id: already names a live body, or its index is beyond max_bodies");
}

/// What a push does to the sleep of the body it lands on: an impulse wakes one
/// that sleeps, a force also restarts the clock of one that is awake.
enum class Wake { IfAsleep, RestartSleepTimer };

/// Wakes a body that was pushed, under its write lock. One that is not added
/// keeps the push and stays as it is: Jolt would put it on the list of active
/// bodies all the same, and step a body the broad phase does not know.
inline void WakePushed(ZJoltPhysicsSystem *system, const JPH::Body &body,
                       Wake wake) {
  if (!body.IsInBroadPhase()) return;
  if (wake == Wake::IfAsleep && body.IsActive()) return;
  system->system.GetBodyInterfaceNoLock().ActivateBody(body.GetID());
}

/// Forces and impulses: `push(body)` on a live dynamic body, nothing for any
/// other, as Jolt's own calls.
template <typename Push>
void PushBody(ZJoltPhysicsSystem *system, ZJoltBodyId id, Wake wake,
              Push push) {
  const WriteBody found(system, id);
  if (!found || !found->IsDynamic()) return;
  push(*found);
  WakePushed(system, *found, wake);
}

}  // namespace zjolt

namespace zjolt {

/// Aborts and frees every batch still staged on `system`.
///
/// Defined in zjolt_batch.cpp, called from zjoltPhysicsSystemDestroy, and
/// declared here because those are different translation units. A batch that
/// outlived its system would leave bodies marked as being in a broad-phase
/// layer they were never inserted into.
void AbortPendingBatches(ZJoltPhysicsSystem *system);

/// Takes a body out of the batch it is staged in, if there is one; the rest of
/// the batch stays. Before every destroy and unassign, and never with a body
/// lock held.
void Unstage(ZJoltPhysicsSystem *system, const JPH::BodyID &id);

}  // namespace zjolt

namespace zjolt {

/// The plane below which a contact may count as ground, for a character of
/// the given shape: one inner radius above the shape's lowest point (for
/// a capsule or sphere, the centre of its bottom cap). Shared by both
/// character kinds, so swapping one for the other keeps "on the ground"
/// meaning the same thing.
inline JPH::Plane SupportingVolumeFor(const JPH::Shape *shape,
                                      JPH::Vec3Arg up_hint) {
  const JPH::Vec3 up = up_hint.NormalizedOr(JPH::Vec3::sAxisY());
  const JPH::AABox local_bounds = shape->GetLocalBounds();
  const float lowest = up.Dot(local_bounds.mMin);
  return JPH::Plane(up, -(lowest + shape->GetInnerRadius()));
}

}  // namespace zjolt

struct ZJoltCharacterVsCharacterCollision;

/// A character controller, plus the system it queries against. `owner` is
/// null once that system has been destroyed.
struct ZJoltCharacter {
  JPH::Ref<JPH::CharacterVirtual> impl;
  ZJoltPhysicsSystem *owner;
  /// The collision object it asks, and each that it was added to. Jolt keeps
  /// plain pointers both ways, so whichever goes first is taken out of the
  /// other: @see zjoltCharacterDestroy.
  ZJoltCharacterVsCharacterCollision *asks = nullptr;
  JPH::Array<ZJoltCharacterVsCharacterCollision *> listed_in;
};

/// Jolt's rigid-body-backed character, plus the system its body lives in.
/// Beside ZJoltCharacter rather than inside zjolt_character.cpp because
/// zjolt_state.cpp saves and restores both kinds.
struct ZJoltRigidCharacter {
  JPH::Ref<JPH::Character> impl;
  ZJoltPhysicsSystem *owner;
};

namespace zjolt {

/// Clears `system` out of every character still registered against it, and
/// empties both registries. Called by zjoltPhysicsSystemDestroy; defined in
/// zjolt_character.cpp. A character that outlives its system is already a
/// misuse, and this is what keeps it from becoming a write through a freed
/// pointer when the character is destroyed afterwards.
void ForgetCharacters(ZJoltPhysicsSystem *system);

}  // namespace zjolt

#endif  // ZJOLT_INTERNAL_H_
