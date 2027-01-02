//===----------------------------------------------------------------------===//
// zjolt — the one way into the bodies and the constraints of a system.
//
// Not installed and not part of the ABI. Every call that reads or changes a
// body, or puts a constraint in the world, goes through a class of this file:
// it takes the lock, says by name why the body cannot be had, and holds what it
// checked until the call is done. ci/access.zig refuses any other way.
//
// Locks are taken in this order: bodies, a batch, then the lists of a system.
//===----------------------------------------------------------------------===//

#ifndef ZJOLT_ACCESS_H_
#define ZJOLT_ACCESS_H_

#include "zjolt_internal.h"

#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Body/BodyLockMulti.h>
#include <Jolt/Physics/Constraints/TwoBodyConstraint.h>
#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>

#include <mutex>

namespace zjolt {

//===----------------------------------------------------------------------===//
// Calls from a callback
//
// A step holds the lock of every body, and the lists of bodies, constraints and
// step listeners, until it ends. A call that takes one of them from a callback
// of that step would wait for itself: a change is refused, a read goes without
// the lock, as the step holds it for the callback.
//===----------------------------------------------------------------------===//

/// The part of InCallback that knows on which thread it is asked.
bool CalledFromCallback(const ZJoltPhysicsSystem *system);

/// Whether this thread is in a callback of a step of `system`, or of its
/// activation listener.
inline bool InCallback(const ZJoltPhysicsSystem *system) {
  return system->in_callbacks.load(std::memory_order_relaxed) != 0 &&
         CalledFromCallback(system);
}

/// Refuses what cannot be done from a callback.
inline ZJoltResult RefuseCallback(const ZJoltPhysicsSystem *system) {
  if (!InCallback(system)) return ZJOLT_RESULT_OK;
  return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                  "called from a callback of a step of this system, which "
                  "holds the locks that the call takes: do it after the step");
}

/// Whether this thread is in a callback of the activation listener of `system`,
/// which alone holds the lock of the list of active bodies.
bool HoldsActiveBodies(const ZJoltPhysicsSystem *system);

/// Marks this thread as one that calls back from `system` for as long as it
/// lives.
class CallbackScope {
 public:
  CallbackScope(ZJoltPhysicsSystem *system, bool holds_active_bodies);
  ~CallbackScope();
  CallbackScope(const CallbackScope &) = delete;
  CallbackScope &operator=(const CallbackScope &) = delete;

 private:
  friend bool CalledFromCallback(const ZJoltPhysicsSystem *system);
  friend bool HoldsActiveBodies(const ZJoltPhysicsSystem *system);

  ZJoltPhysicsSystem *system_;
  bool holds_active_bodies_;
  /// A callback of one system may change another, which calls back in turn.
  const CallbackScope *outer_;
};

/// Marks this thread as one that runs jobs of `job_system`, or of none.
void SetJobSystemOfThread(const JPH::JobSystem *job_system);

/// Whether this thread is in a job, or in a callback, of any system.
bool InJobOrCallback();

/// The turn of a step or of a restore. No two of them run on a system at the
/// same time: each writes what no lock guards, and would free or move what the
/// other works on.
class Turn {
 public:
  /// `job_system` is what a step runs on, null for a restore.
  explicit Turn(ZJoltPhysicsSystem *system,
                const JPH::JobSystem *job_system = nullptr)
      : system_(system), has_(!system->in_turn.exchange(true)) {
    if (has_) system->stepping_on = job_system;
  }
  ~Turn() {
    if (!has_) return;
    system_->stepping_on = nullptr;
    system_->in_turn = false;
  }
  Turn(const Turn &) = delete;
  Turn &operator=(const Turn &) = delete;

  explicit operator bool() const { return has_; }

  /// Why there is no turn.
  ZJoltResult Refusal() const {
    return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                    "a step or a restore of this system is running already");
  }

 private:
  ZJoltPhysicsSystem *system_;
  bool has_;
};

//===----------------------------------------------------------------------===//
// Bodies in a batch
//
// A prepared batch has a tree built of its bodies, which reads where they are
// and in which layer. Both calls below are made under the write lock of `body`.
//===----------------------------------------------------------------------===//

inline bool IsStaged(const ZJoltPhysicsSystem *system, const JPH::Body &body) {
  return system->staged[body.GetID().GetIndex()] != nullptr;
}

/// Drops the tree of the batch that holds `body`, before the body gets another
/// place, shape or layer. Finalize builds it again.
void DropTree(ZJoltPhysicsSystem *system, const JPH::Body &body);
inline void DropTreeOf(ZJoltPhysicsSystem *system, const JPH::Body &body) {
  if (IsStaged(system, body)) DropTree(system, body);
}

/// Takes `body` out of the batch that holds it, if one does, before the body is
/// gone. The rest of the batch stays.
inline void TakeOutOfBatch(ZJoltPhysicsSystem *system, const JPH::Body &body) {
  DropTreeOf(system, body);
  system->staged[body.GetID().GetIndex()] = nullptr;
}

/// Builds the tree of bodies that will be added together, and sorts `ids`. The
/// state points into them.
inline JPH::BodyInterface::AddState BuildTree(ZJoltPhysicsSystem *system,
                                              JPH::Array<JPH::BodyID> &ids) {
  return system->system.GetBodyInterfaceNoLock().AddBodiesPrepare(
      ids.data(), static_cast<int>(ids.size()));
}
/// Undoes BuildTree. Every body it was built for is still live.
inline void AbortTree(ZJoltPhysicsSystem *system, JPH::Array<JPH::BodyID> &ids,
                      JPH::BodyInterface::AddState state) {
  system->system.GetBodyInterfaceNoLock().AddBodiesAbort(
      ids.data(), static_cast<int>(ids.size()), state);
}

/// Drops the trees of every batch of `system`, before a restore moves the
/// bodies. It has the system to itself, so no batch is being prepared and no
/// other thread drops a tree.
void DropPendingTrees(ZJoltPhysicsSystem *system);

/// Aborts and frees every batch still staged on `system`, for its destruction.
void AbortPendingBatches(ZJoltPhysicsSystem *system);

//===----------------------------------------------------------------------===//
// What a call needs of the body it names
//
// Jolt checks a body id in some of its calls and only asserts it in the rest: a
// stale id, a body added twice or one activated outside the simulation is a
// write through a freed or null pointer where assertions are off.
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
/// id that names none, and for every id in a callback.
inline ZJoltResult RefuseBody(const ZJoltPhysicsSystem *system,
                              const JPH::Body *body, Require require) {
  if (body == nullptr) {
    const ZJoltResult callback = RefuseCallback(system);
    if (callback != ZJOLT_RESULT_OK) return callback;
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

//===----------------------------------------------------------------------===//
// Making bodies
//===----------------------------------------------------------------------===//

/// Jolt's two calls each for a rigid and for a soft body.
inline JPH::Body *Make(JPH::BodyInterface &iface,
                       const JPH::BodyCreationSettings &settings,
                       const ZJoltBodyId *id) {
  return id == nullptr ? iface.CreateBody(settings)
                       : iface.CreateBodyWithID(ToJolt(*id), settings);
}
inline JPH::Body *Make(JPH::BodyInterface &iface,
                       const JPH::SoftBodyCreationSettings &settings,
                       const ZJoltBodyId *id) {
  return id == nullptr ? iface.CreateSoftBody(settings)
                       : iface.CreateSoftBodyWithID(ToJolt(*id), settings);
}

/// Makes a rigid or a soft body, with `id` unless that is null.
template <typename Settings>
ZJoltResult CreateBody(ZJoltPhysicsSystem *system, const Settings &settings,
                       const ZJoltBodyId *id, ZJoltBodyId *out) {
  const ZJoltResult callback = RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;
  const JPH::Body *body =
      Make(system->system.GetBodyInterface(), settings, id);
  if (body != nullptr) {
    *out = ToC(body->GetID());
    return ZJOLT_RESULT_OK;
  }
  if (id != nullptr) return IdTaken();
  return SetError(ZJOLT_RESULT_OUT_OF_MEMORY,
                  "the system is already holding max_bodies bodies");
}

/// Adds a body that the same call has just made.
inline void AddCreated(ZJoltPhysicsSystem *system, ZJoltBodyId id,
                       JPH::EActivation activation) {
  system->system.GetBodyInterface().AddBody(ToJolt(id), activation);
}

/// Gives a body without an id the one that CheckIdToGive let through.
inline ZJoltResult AssignId(ZJoltPhysicsSystem *system, JPH::Body *body,
                            ZJoltBodyId id) {
  const ZJoltResult callback = RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;
  if (!system->system.GetBodyInterface().AssignBodyID(body, ToJolt(id)))
    return IdTaken();
  return ZJOLT_RESULT_OK;
}

inline void DestroyWithoutId(ZJoltPhysicsSystem *system, JPH::Body *body) {
  system->system.GetBodyInterface().DestroyBodyWithoutID(body);
}

//===----------------------------------------------------------------------===//
// Reading bodies
//===----------------------------------------------------------------------===//

/// The locks for a call that reads.
inline const JPH::BodyLockInterface &ReadLocks(
    const ZJoltPhysicsSystem *system) {
  if (InCallback(system)) return system->system.GetBodyLockInterfaceNoLock();
  return system->system.GetBodyLockInterface();
}

/// Jolt's calls that read one body by its id and have an answer for one that is
/// gone.
inline const JPH::BodyInterface &Reads(const ZJoltPhysicsSystem *system) {
  if (InCallback(system)) return system->system.GetBodyInterfaceNoLock();
  return system->system.GetBodyInterface();
}

inline const JPH::NarrowPhaseQuery &Queries(const ZJoltPhysicsSystem *system) {
  if (InCallback(system)) return system->system.GetNarrowPhaseQueryNoLock();
  return system->system.GetNarrowPhaseQuery();
}

/// One body under its read lock, if it is what the call needs.
class ReadBody {
 public:
  ReadBody(const ZJoltPhysicsSystem *system, ZJoltBodyId id)
      : system_(system), lock_(ReadLocks(system), ToJolt(id)) {}

  explicit operator bool() const { return lock_.Succeeded(); }
  const JPH::Body &operator*() const { return lock_.GetBody(); }
  const JPH::Body *operator->() const { return &lock_.GetBody(); }

  /// Why there is no such body.
  ZJoltResult Refusal() const {
    return RefuseBody(system_, nullptr, Require::Live);
  }

 private:
  const ZJoltPhysicsSystem *system_;
  JPH::BodyLockRead lock_;
};

/// A body for who holds the locks already, as every callback of a step does.
/// Null when the id names none.
inline JPH::Body *BodyInStep(const JPH::PhysicsSystem &system, ZJoltBodyId id) {
  return system.GetBodyLockInterfaceNoLock().TryGetBody(ToJolt(id));
}

/// The locks that a host takes and lets go by itself, for which it gets the
/// bodies: null in a callback, where the step holds them all.
inline const JPH::BodyLockInterface *HostLocks(
    const ZJoltPhysicsSystem *system) {
  if (RefuseCallback(system) != ZJOLT_RESULT_OK) return nullptr;
  return &system->system.GetBodyLockInterface();
}

//===----------------------------------------------------------------------===//
// Changing bodies
//===----------------------------------------------------------------------===//

/// One body under its write lock, if it is what the call needs. The body itself
/// is for what the broad phase does not know of it: velocity, friction, mass.
/// Place, shape, layer and the simulation go through `Interface`.
class WriteBody {
 public:
  WriteBody(ZJoltPhysicsSystem *system, ZJoltBodyId id,
            Require require = Require::Live)
      : WriteBody(system, id, require, InCallback(system)) {}

  explicit operator bool() const { return held_; }
  JPH::Body &operator*() const { return lock_.GetBody(); }
  JPH::Body *operator->() const { return &lock_.GetBody(); }

  /// Why this is not the body the call needs.
  ZJoltResult Refusal() const {
    return RefuseBody(system_, Found(), require_);
  }

  /// Jolt's calls that change a body by its id.
  JPH::BodyInterface &Interface() const {
    DropTreeOf(system_, lock_.GetBody());
    return system_->system.GetBodyInterfaceNoLock();
  }

  /// Makes the body what `settings` describe, which needs motion properties if
  /// they do. It is not in the world.
  void ApplySettings(const JPH::BodyCreationSettings &settings) const {
    DropTreeOf(system_, lock_.GetBody());
    lock_.GetBody().ApplyBodyCreationSettings(settings,
                                              system_->broad_phase_layers);
  }

  /// Takes the body out of the simulation and out of its batch, and destroys
  /// it.
  void Destroy() const {
    const JPH::BodyID id = TakeOut();
    system_->system.GetBodyInterfaceNoLock().DestroyBody(id);
  }

  /// As Destroy, but hands the body out without an id.
  JPH::Body *Unassign() const {
    const JPH::BodyID id = TakeOut();
    return system_->system.GetBodyInterfaceNoLock().UnassignBodyID(id);
  }

 private:
  WriteBody(ZJoltPhysicsSystem *system, ZJoltBodyId id, Require require,
            bool callback)
      : system_(system),
        lock_(callback ? static_cast<const JPH::BodyLockInterface &>(
                             system->system.GetBodyLockInterfaceNoLock())
                       : system->system.GetBodyLockInterface(),
              callback ? JPH::BodyID() : ToJolt(id)),
        require_(require),
        held_(Satisfies(system, Found(), require)) {}

  const JPH::Body *Found() const {
    return lock_.Succeeded() ? &lock_.GetBody() : nullptr;
  }

  JPH::BodyID TakeOut() const {
    const JPH::BodyID id = lock_.GetBody().GetID();
    TakeOutOfBatch(system_, lock_.GetBody());
    // Nothing to do for a body that is not added.
    system_->system.GetBodyInterfaceNoLock().RemoveBody(id);
    return id;
  }

  ZJoltPhysicsSystem *system_;
  JPH::BodyLockWrite lock_;
  Require require_;
  bool held_;
};

/// Changes one body by a call of Jolt's interface; nothing for one that is
/// gone.
template <typename Call>
void ChangeBody(ZJoltPhysicsSystem *system, ZJoltBodyId id, Call call) {
  if (system == nullptr) return;
  const WriteBody found(system, id);
  if (!found) {
    (void)RefuseCallback(system);
    return;
  }
  call(found.Interface(), found->GetID());
}

/// Several bodies under one write lock. Keeps the pointer to the ids, which
/// stay where they are for as long as this lives. A caller that holds the locks
/// already says so with `lock` false.
class WriteBodies {
 public:
  WriteBodies(ZJoltPhysicsSystem *system, const JPH::BodyID *ids, int count,
              bool lock = true)
      : WriteBodies(system, ids, count, lock, lock && InCallback(system)) {}

  int count() const { return count_; }

  /// The body at `index`, null when its id names none.
  JPH::Body *operator[](int index) const {
    return callback_ ? nullptr : lock_.GetBody(index);
  }

  /// The error for the first body that is not what the call needs, if any.
  ZJoltResult Check(Require require) const {
    if (callback_) return RefuseCallback(system_);
    for (int i = 0; i < count_; ++i) {
      if (!Satisfies(system_, (*this)[i], require))
        return RefuseBody(system_, (*this)[i], require);
    }
    return ZJOLT_RESULT_OK;
  }

  /// The ids of those that are what the call needs.
  JPH::Array<JPH::BodyID> Those(Require require) const {
    JPH::Array<JPH::BodyID> ids;
    ids.reserve(static_cast<size_t>(count_));
    for (int i = 0; i < count_; ++i) {
      if (Satisfies(system_, (*this)[i], require))
        ids.push_back((*this)[i]->GetID());
    }
    return ids;
  }

  /// Jolt's calls that change a body by its id.
  JPH::BodyInterface &Interface() const {
    for (int i = 0; i < count_; ++i)
      if ((*this)[i] != nullptr) DropTreeOf(system_, *(*this)[i]);
    return system_->system.GetBodyInterfaceNoLock();
  }

  /// Takes those that are alive out of the simulation.
  void Remove() const {
    JPH::Array<JPH::BodyID> ids = Those(Require::LiveAndAdded);
    system_->system.GetBodyInterfaceNoLock().RemoveBodies(
        ids.data(), static_cast<int>(ids.size()));
  }

  /// Destroys those that are alive, out of the simulation and out of their
  /// batches first. No id may be there twice.
  void Destroy() const {
    for (int i = 0; i < count_; ++i)
      if ((*this)[i] != nullptr) TakeOutOfBatch(system_, *(*this)[i]);
    Remove();
    const JPH::Array<JPH::BodyID> ids = Those(Require::Live);
    system_->system.GetBodyInterfaceNoLock().DestroyBodies(
        ids.data(), static_cast<int>(ids.size()));
  }

  /// As Destroy for the one at `index`, which is alive, but hands the body out
  /// without an id.
  JPH::Body *Unassign(int index) const {
    const JPH::BodyID id = (*this)[index]->GetID();
    TakeOutOfBatch(system_, *(*this)[index]);
    system_->system.GetBodyInterfaceNoLock().RemoveBody(id);
    return system_->system.GetBodyInterfaceNoLock().UnassignBodyID(id);
  }

 private:
  WriteBodies(ZJoltPhysicsSystem *system, const JPH::BodyID *ids, int count,
              bool lock, bool callback)
      : system_(system),
        count_(count),
        callback_(callback),
        lock_(lock && !callback
                  ? static_cast<const JPH::BodyLockInterface &>(
                        system->system.GetBodyLockInterface())
                  : system->system.GetBodyLockInterfaceNoLock(),
              ids, count) {}

  ZJoltPhysicsSystem *system_;
  int count_;
  bool callback_;
  JPH::BodyLockMultiWrite lock_;
};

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
  if (!found) {
    (void)RefuseCallback(system);
    return;
  }
  if (!found->IsDynamic()) return;
  push(*found);
  WakePushed(system, *found, wake);
}

//===----------------------------------------------------------------------===//
// Constraints in the world
//===----------------------------------------------------------------------===//

/// Puts all of them in the world, or none when one is in it already. The
/// bodies of each are checked and locked by the caller.
ZJoltResult AddConstraints(ZJoltPhysicsSystem *system,
                           JPH::Constraint *const *constraints, int count);

/// Takes one out of the world. An error when it is not in it.
ZJoltResult RemoveConstraint(ZJoltPhysicsSystem *system,
                             JPH::Constraint *constraint);

/// A vehicle is a constraint and a listener of every step, and is both from its
/// making to its end.
void AddVehicle(ZJoltPhysicsSystem *system, JPH::VehicleConstraint *vehicle);
ZJoltResult RemoveVehicle(ZJoltPhysicsSystem *system,
                          JPH::VehicleConstraint *vehicle);

/// Both bodies of a constraint under one write lock.
class JointBodies {
 public:
  JointBodies(ZJoltPhysicsSystem *system,
              const JPH::TwoBodyConstraint *constraint)
      : system_(system),
        constraint_(constraint),
        ids_{constraint->GetBody1()->GetID(), constraint->GetBody2()->GetID()},
        bodies_(system, ids_, 2) {}

  /// Refuses a body that is not what the call needs, was destroyed since the
  /// constraint was made, or lives in another system. The island builder takes
  /// its index for one of its own, out of bounds and silent without asserts.
  ZJoltResult Check(Require require) const;

  void Activate() const { bodies_.Interface().ActivateConstraint(constraint_); }

 private:
  ZJoltPhysicsSystem *system_;
  const JPH::TwoBodyConstraint *constraint_;
  JPH::BodyID ids_[2];
  WriteBodies bodies_;
};

class RagdollParts;

}  // namespace zjolt

//===----------------------------------------------------------------------===//
// Ragdolls
//===----------------------------------------------------------------------===//

/// A ragdoll and the system its bodies live in. What is fixed for its life can
/// be read here; its bodies, and Jolt's calls on them, are reached through
/// RagdollParts.
///
/// `refs` counts the HANDLE's references, not JPH::RefTarget's: two concurrent
/// Release calls must resolve race-free, which RefTarget's own count cannot.
struct ZJoltRagdoll {
 public:
  ZJoltRagdoll(JPH::Ref<JPH::Ragdoll> ragdoll, ZJoltPhysicsSystem *system)
      : impl(std::move(ragdoll)), owner(system) {}

  const JPH::Array<JPH::BodyID> &Ids() const { return impl->GetBodyIDs(); }
  const JPH::RagdollSettings *Settings() const {
    return impl->GetRagdollSettings();
  }
  uint32_t JointCount() const {
    return static_cast<uint32_t>(impl->GetConstraintCount());
  }
  JPH::TwoBodyConstraint *Joint(uint32_t index) const {
    return impl->GetConstraint(static_cast<int>(index));
  }

  /// Mutable for the same reason JPH::RefTarget's own count is: AddRef and
  /// Release take a `const ZJoltRagdoll *`, because holding a reference to a
  /// ragdoll is not modifying it.
  mutable std::atomic<uint32_t> refs{1};

 private:
  friend class zjolt::RagdollParts;

  JPH::Ref<JPH::Ragdoll> impl;
  ZJoltPhysicsSystem *owner;
};

namespace zjolt {

/// Makes the bodies and the joints of a ragdoll, and adds none of them.
/// `settings` are checked by the caller.
ZJoltResult CreateRagdoll(const JPH::RagdollSettings &settings,
                          ZJoltPhysicsSystem *system,
                          JPH::CollisionGroup::GroupID group,
                          uint64_t user_data, ZJoltRagdoll **out);

/// Every body of a ragdoll under one write lock. A caller that holds the locks
/// already says so with `lock` false.
class RagdollParts {
 public:
  RagdollParts(const ZJoltRagdoll *ragdoll, bool lock)
      : ragdoll_(ragdoll),
        bodies_(ragdoll->owner, ragdoll->Ids().data(),
                static_cast<int>(ragdoll->Ids().size()), lock) {}

  /// For a call that only reads, which a callback may make as well.
  static RagdollParts Reading(const ZJoltRagdoll *ragdoll, bool lock) {
    return RagdollParts(ragdoll, lock && !InCallback(ragdoll->owner));
  }

  int count() const { return bodies_.count(); }

  /// The body of a part, null when it was destroyed by its id.
  JPH::Body *operator[](int index) const { return bodies_[index]; }

  /// The error for the first part that is not what the call needs, if any.
  ZJoltResult Check(Require require) const { return bodies_.Check(require); }

  /// Jolt's own calls, once Check has passed. Each is to be given false for
  /// its `inLockBodies`.
  JPH::Ragdoll *operator->() const {
    bodies_.Interface();
    return ragdoll_->impl.GetPtr();
  }

  /// Wakes the part at `index` after a push.
  void WakePushed(int index, Wake wake) const {
    zjolt::WakePushed(ragdoll_->owner, *bodies_[index], wake);
  }

  /// Puts the parts and the joints in the world, or nothing when one of them
  /// is in it already.
  ZJoltResult Add(JPH::EActivation activation) const;

  /// Takes out of the world what of the ragdoll is in it, joints first.
  ZJoltResult TakeOut() const;

  /// Destroys the parts that are left, which ~Ragdoll then finds gone.
  void Destroy() const { bodies_.Destroy(); }

 private:
  const ZJoltRagdoll *ragdoll_;
  WriteBodies bodies_;
};

}  // namespace zjolt

#endif  // ZJOLT_ACCESS_H_
