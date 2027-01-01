//===----------------------------------------------------------------------===//
// zjolt — many bodies at once.
//
// Jolt's batch insert sorts the whole set by broad-phase layer and builds
// the subtree in one pass — the reason to use it at all.
//
// Jolt's batch calls also trust arguments more than single-body ones do:
// BodyInterface::AddBody takes a body lock and no-ops on failure, but
// BodyManager::ActivateBodies/DestroyBodies skip only the ALL-ONES invalid
// id, then dereference `mBodies[index]` directly — a stale id whose slot
// was recycled hits an assert, a freed slot hits a freelist-tagged
// pointer. Every entry point here checks the ids and acts on them under one
// lock, and either refuses the batch or drops the id, per the header.
//===----------------------------------------------------------------------===//

#include "zjolt_internal.h"

#include <Jolt/Core/QuickSort.h>
#include <Jolt/Physics/Body/BodyLockMulti.h>

//===----------------------------------------------------------------------===//
// The staged batch
//
// Global namespace, since the C header names it as an opaque handle and the tag
// has to match. Owns the id array on purpose: Jolt's AddState holds POINTERS
// INTO the array it was given, so the array must stay put between prepare and
// finalize — owning a copy here lets the caller's array be a temporary.
//===----------------------------------------------------------------------===//

struct ZJoltBodyAddBatch {
  JPH::Array<JPH::BodyID> ids;
  /// The subtree of `ids`. Null for no ids, and after Unstage took a body out:
  /// finalize then builds it again for those that are left.
  JPH::BodyInterface::AddState state = nullptr;
  ZJoltPhysicsSystem *owner = nullptr;
};

namespace {

/// The bodies a batch call names, write-locked together from the check to the
/// end of the call that acts on them, which therefore goes through
/// GetBodyInterfaceNoLock.
class LockedBodies {
 public:
  LockedBodies(ZJoltPhysicsSystem *system, const ZJoltBodyId *bodies,
               uint32_t count)
      : system_(system),
        ids_(Copy(bodies, count)),
        lock_(system->system.GetBodyLockInterface(), ids_.data(),
              static_cast<int>(count)) {}

  /// `strict` sets what an id that fails means: refuse the whole batch, or
  /// leave it out. Refuse when a partial result is worse than none (half a
  /// level inserted into the broad phase); leave out when the caller's list is
  /// simply older than the world, e.g. ids collected last frame.
  ZJoltResult Check(zjolt::Require require, bool strict,
                    JPH::Array<JPH::BodyID> &out) const {
    out.clear();
    out.reserve(ids_.size());
    for (size_t i = 0; i < ids_.size(); ++i) {
      const JPH::Body *body = lock_.GetBody(static_cast<int>(i));
      if (zjolt::Satisfies(system_, body, require))
        out.push_back(ids_[i]);
      else if (strict)
        return zjolt::RefuseBody(system_, body, require);
    }
    return ZJOLT_RESULT_OK;
  }

  /// Whether the id at `index` of the batch names a body.
  bool IsLive(uint32_t index) const {
    return lock_.GetBody(static_cast<int>(index)) != nullptr;
  }

 private:
  static JPH::Array<JPH::BodyID> Copy(const ZJoltBodyId *bodies,
                                      uint32_t count) {
    JPH::Array<JPH::BodyID> ids;
    ids.reserve(count);
    for (uint32_t i = 0; i < count; ++i) ids.push_back(zjolt::ToJolt(bodies[i]));
    return ids;
  }

  ZJoltPhysicsSystem *system_;
  const JPH::Array<JPH::BodyID> ids_;
  const JPH::BodyLockMultiWrite lock_;
};

/// Refuses a batch that names the same body twice.
///
/// Jolt does not catch it: each id passes its own check before any is acted
/// on, and the second copy is then added, removed or destroyed again. Sorts
/// `ids`, which Jolt does too.
ZJoltResult RefuseDuplicates(JPH::Array<JPH::BodyID> &ids) {
  if (ids.size() < 2) return ZJOLT_RESULT_OK;
  JPH::QuickSort(ids.begin(), ids.end());
  for (size_t i = 1; i < ids.size(); ++i) {
    if (ids[i] == ids[i - 1]) {
      return zjolt::SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                             "the batch names the same body twice");
    }
  }
  return ZJOLT_RESULT_OK;
}

// Takes the raw integer, not the enum — see zjolt::RawEnum in
// zjolt_internal.h.
JPH::EActivation ToJoltActivation(int32_t activation) {
  return activation == ZJOLT_ACTIVATION_DONT_ACTIVATE
             ? JPH::EActivation::DontActivate
             : JPH::EActivation::Activate;
}

void ForgetBatch(ZJoltPhysicsSystem *system, ZJoltBodyAddBatch *batch) {
  for (size_t i = 0; i < system->pending_batches.size(); ++i) {
    if (system->pending_batches[i] != batch) continue;
    system->pending_batches.erase(system->pending_batches.begin() +
                                  static_cast<ptrdiff_t>(i));
    return;
  }
}

/// ZJOLT_RESULT_OK when `batch` was prepared on `system` and is still
/// outstanding. Under `batch_mutex`, as everything that reads the list.
ZJoltResult CheckOwned(const ZJoltPhysicsSystem *system,
                       const ZJoltBodyAddBatch *batch) {
  for (const ZJoltBodyAddBatch *pending : system->pending_batches)
    if (pending == batch) return ZJOLT_RESULT_OK;
  return zjolt::SetError(
      ZJOLT_RESULT_INVALID_ARGUMENT,
      "that batch was not prepared on this physics system, or has already "
      "been finalized or aborted");
}

/// Builds the subtree of a batch's ids, which Jolt also sorts here.
void BuildState(ZJoltPhysicsSystem *system, ZJoltBodyAddBatch *batch) {
  if (batch->ids.empty()) return;
  batch->state = system->system.GetBodyInterface().AddBodiesPrepare(
      batch->ids.data(), static_cast<int>(batch->ids.size()));
}

/// Undoes BuildState. The bodies it was built for have to be live.
void DropState(ZJoltPhysicsSystem *system, ZJoltBodyAddBatch *batch) {
  if (batch->state == nullptr) return;
  system->system.GetBodyInterface().AddBodiesAbort(
      batch->ids.data(), static_cast<int>(batch->ids.size()), batch->state);
  batch->state = nullptr;
}

/// Ends the staging of every body that is still in `batch`, and the batch.
void EndBatch(ZJoltPhysicsSystem *system, ZJoltBodyAddBatch *batch) {
  for (const JPH::BodyID &id : batch->ids) {
    ZJoltBodyAddBatch *expected = batch;
    system->staged[id.GetIndex()].batch.compare_exchange_strong(expected,
                                                                nullptr);
  }
  zjolt::Delete(batch);
}

/// The shared body of zjoltBodyAddBatchFinalize, reached from there and from
/// zjoltBodyAddBatch. Takes the raw integer rather than ZJoltActivation:
/// zjoltBodyAddBatch has already converted its own copy with zjolt::RawEnum,
/// and passing the enum itself onward here — even from one entry point to
/// another — would be exactly the load zjolt::RawEnum exists to avoid.
ZJoltResult FinalizeBatch(ZJoltPhysicsSystem *system, ZJoltBodyAddBatch *batch,
                          int32_t raw_activation) {
  if (!zjolt::Present(system, batch)) return ZJOLT_RESULT_INVALID_ARGUMENT;
  const std::lock_guard<JPH::Mutex> staging(system->batch_mutex);
  const ZJoltResult owned = CheckOwned(system, batch);
  if (owned != ZJOLT_RESULT_OK) return owned;

  if (batch->state == nullptr) {
    JPH::Array<JPH::BodyID> left;
    for (const JPH::BodyID &id : batch->ids)
      if (system->staged[id.GetIndex()].batch.load() == batch)
        left.push_back(id);
    batch->ids.swap(left);
    BuildState(system, batch);
  }
  if (!batch->ids.empty()) {
    system->system.GetBodyInterface().AddBodiesFinalize(
        batch->ids.data(), static_cast<int>(batch->ids.size()), batch->state,
        ToJoltActivation(raw_activation));
  }

  ForgetBatch(system, batch);
  EndBatch(system, batch);
  return ZJOLT_RESULT_OK;
}

}  // namespace

namespace zjolt {

void AbortPendingBatches(ZJoltPhysicsSystem *system) {
  for (ZJoltBodyAddBatch *batch : system->pending_batches) {
    DropState(system, batch);
    EndBatch(system, batch);
  }
  system->pending_batches.clear();
}

void Unstage(ZJoltPhysicsSystem *system, const JPH::BodyID &id) {
  const uint32_t index = id.GetIndex();
  if (index >= system->staged.size()) return;
  std::atomic<ZJoltBodyAddBatch *> &staged = system->staged[index].batch;
  if (staged.load() == nullptr) return;

  const std::lock_guard<JPH::Mutex> staging(system->batch_mutex);
  ZJoltBodyAddBatch *batch = staged.load();
  // The slot may be that of a later body than the one this id named.
  if (batch == nullptr || !ReadBody(system, ToC(id))) return;
  DropState(system, batch);
  staged.store(nullptr);
}

}  // namespace zjolt

extern "C" {

//===----------------------------------------------------------------------===//
// Batch insert
//===----------------------------------------------------------------------===//

ZJoltResult zjoltBodyAddBatchPrepare(ZJoltPhysicsSystem *system,
                                     const ZJoltBodyId *bodies, uint32_t count,
                                     ZJoltBodyAddBatch **out) {
  ZJOLT_ENTER(out);
  if (!zjolt::Present(system, out)) return ZJOLT_RESULT_INVALID_ARGUMENT;
  if (count != 0 && !zjolt::Present(bodies))
    return ZJOLT_RESULT_INVALID_ARGUMENT;

  ZJoltBodyAddBatch *batch = zjolt::New<ZJoltBodyAddBatch>();
  if (batch == nullptr) return ZJOLT_RESULT_OUT_OF_MEMORY;
  batch->owner = system;

  const std::lock_guard<JPH::Mutex> staging(system->batch_mutex);
  {
    const LockedBodies locked(system, bodies, count);
    ZJoltResult result = locked.Check(zjolt::Require::LiveAndNotAdded,
                                      /*strict=*/true, batch->ids);
    if (result == ZJOLT_RESULT_OK) result = RefuseDuplicates(batch->ids);
    if (result != ZJOLT_RESULT_OK) {
      zjolt::Delete(batch);
      return result;
    }
    for (const JPH::BodyID &id : batch->ids)
      system->staged[id.GetIndex()].batch.store(batch);
  }
  BuildState(system, batch);

  system->pending_batches.push_back(batch);
  *out = batch;
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltBodyAddBatchFinalize(ZJoltPhysicsSystem *system,
                                      ZJoltBodyAddBatch *batch,
                                      ZJoltActivation activation) {
  ZJOLT_ENTER();
  // Converted here, at the entry point that receives it from the host — see
  // zjolt::RawEnum in zjolt_internal.h.
  return FinalizeBatch(system, batch, zjolt::RawEnum(activation));
}

ZJoltResult zjoltBodyAddBatchAbort(ZJoltPhysicsSystem *system,
                                   ZJoltBodyAddBatch *batch) {
  ZJOLT_ENTER();
  if (!zjolt::Present(system, batch)) return ZJOLT_RESULT_INVALID_ARGUMENT;
  const std::lock_guard<JPH::Mutex> staging(system->batch_mutex);
  const ZJoltResult owned = CheckOwned(system, batch);
  if (owned != ZJOLT_RESULT_OK) return owned;

  DropState(system, batch);
  ForgetBatch(system, batch);
  EndBatch(system, batch);
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltBodyAddBatch(ZJoltPhysicsSystem *system,
                              const ZJoltBodyId *bodies, uint32_t count,
                              ZJoltActivation activation) {
  // Converted here, at the entry point that receives it from the host — see
  // zjolt::RawEnum in zjolt_internal.h. Forwarding the enum itself to
  // FinalizeBatch, even from one entry point to another, would be exactly the
  // load this exists to avoid.
  const int32_t raw_activation = zjolt::RawEnum(activation);
  ZJoltBodyAddBatch *batch = nullptr;
  const ZJoltResult prepared =
      zjoltBodyAddBatchPrepare(system, bodies, count, &batch);
  if (prepared != ZJOLT_RESULT_OK) return prepared;
  return FinalizeBatch(system, batch, raw_activation);
}

//===----------------------------------------------------------------------===//
// Batch remove and destroy
//===----------------------------------------------------------------------===//

ZJoltResult zjoltBodyRemoveBatch(ZJoltPhysicsSystem *system,
                                 const ZJoltBodyId *bodies, uint32_t count) {
  ZJOLT_ENTER();
  if (!zjolt::Present(system)) return ZJOLT_RESULT_INVALID_ARGUMENT;
  if (count != 0 && !zjolt::Present(bodies))
    return ZJOLT_RESULT_INVALID_ARGUMENT;

  // Jolt shuffles the array it is given; this one is ours, so the caller's is
  // untouched and may have been a temporary.
  const LockedBodies locked(system, bodies, count);
  JPH::Array<JPH::BodyID> ids;
  ZJoltResult checked =
      locked.Check(zjolt::Require::LiveAndAdded, /*strict=*/true, ids);
  if (checked == ZJOLT_RESULT_OK) checked = RefuseDuplicates(ids);
  if (checked != ZJOLT_RESULT_OK) return checked;

  system->system.GetBodyInterfaceNoLock().RemoveBodies(
      ids.data(), static_cast<int>(ids.size()));
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltBodyDestroyBatch(ZJoltPhysicsSystem *system,
                                  const ZJoltBodyId *bodies, uint32_t count) {
  ZJOLT_ENTER();
  if (!zjolt::Present(system)) return ZJOLT_RESULT_INVALID_ARGUMENT;
  if (count != 0 && !zjolt::Present(bodies))
    return ZJOLT_RESULT_INVALID_ARGUMENT;

  for (uint32_t i = 0; i < count; ++i)
    zjolt::Unstage(system, zjolt::ToJolt(bodies[i]));

  // Ids that no longer name a body are dropped rather than refused: a list
  // built last frame outliving one of its bodies is ordinary, and a destroy
  // that refuses the whole set over it would leave the rest alive.
  const LockedBodies locked(system, bodies, count);
  JPH::Array<JPH::BodyID> live;
  locked.Check(zjolt::Require::Live, /*strict=*/false, live);
  const ZJoltResult duplicated = RefuseDuplicates(live);
  if (duplicated != ZJOLT_RESULT_OK) return duplicated;

  // BodyManager::RemoveBodyInternal asserts the body is out of the broad phase
  // and inactive, so anything still added has to be removed first. Splitting
  // the set is cheaper than removing them one at a time.
  JPH::Array<JPH::BodyID> added;
  locked.Check(zjolt::Require::LiveAndAdded, /*strict=*/false, added);
  JPH::BodyInterface &iface = system->system.GetBodyInterfaceNoLock();
  iface.RemoveBodies(added.data(), static_cast<int>(added.size()));
  iface.DestroyBodies(live.data(), static_cast<int>(live.size()));
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltBodyUnassignIds(ZJoltPhysicsSystem *system,
                                 const ZJoltBodyId *bodies, uint32_t count,
                                 ZJoltUnassignedBody **out_bodies) {
  ZJOLT_ENTER();
  if (!zjolt::Present(system)) return ZJOLT_RESULT_INVALID_ARGUMENT;
  if (count != 0 && !zjolt::Present(bodies, out_bodies))
    return ZJOLT_RESULT_INVALID_ARGUMENT;
  for (uint32_t i = 0; i < count; ++i) out_bodies[i] = nullptr;
  if (count == 0) return ZJOLT_RESULT_OK;

  for (uint32_t i = 0; i < count; ++i)
    zjolt::Unstage(system, zjolt::ToJolt(bodies[i]));

  const LockedBodies locked(system, bodies, count);
  JPH::Array<JPH::BodyID> live;
  locked.Check(zjolt::Require::Live, /*strict=*/false, live);
  const ZJoltResult duplicated = RefuseDuplicates(live);
  if (duplicated != ZJOLT_RESULT_OK) return duplicated;

  // Every handle before the first body: a body without an id has no other
  // owner than its handle, so there is no way back from half of them.
  for (uint32_t i = 0; i < count; ++i) {
    if (!locked.IsLive(i)) continue;
    out_bodies[i] = zjolt::New<ZJoltUnassignedBody>();
    if (out_bodies[i] != nullptr) continue;
    for (uint32_t made = 0; made < i; ++made) {
      zjolt::Delete(out_bodies[made]);
      out_bodies[made] = nullptr;
    }
    return ZJOLT_RESULT_OUT_OF_MEMORY;
  }

  JPH::BodyInterface &iface = system->system.GetBodyInterfaceNoLock();
  for (uint32_t i = 0; i < count; ++i) {
    if (out_bodies[i] == nullptr) continue;
    const JPH::BodyID id = zjolt::ToJolt(bodies[i]);
    iface.RemoveBody(id);  // nothing to do for a body that is not added
    out_bodies[i]->body = iface.UnassignBodyID(id);
    out_bodies[i]->owner = system;
    zjolt::HandleCreated();
  }
  return ZJOLT_RESULT_OK;
}

//===----------------------------------------------------------------------===//
// Batch activate
//===----------------------------------------------------------------------===//

ZJoltResult zjoltBodyActivateBatch(ZJoltPhysicsSystem *system,
                                   const ZJoltBodyId *bodies, uint32_t count) {
  ZJOLT_ENTER();
  if (!zjolt::Present(system)) return ZJOLT_RESULT_INVALID_ARGUMENT;
  if (count != 0 && !zjolt::Present(bodies))
    return ZJOLT_RESULT_INVALID_ARGUMENT;

  const LockedBodies locked(system, bodies, count);
  JPH::Array<JPH::BodyID> ids;
  locked.Check(zjolt::Require::LiveAndAdded, /*strict=*/false, ids);
  system->system.GetBodyInterfaceNoLock().ActivateBodies(
      ids.data(), static_cast<int>(ids.size()));
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltBodyDeactivateBatch(ZJoltPhysicsSystem *system,
                                     const ZJoltBodyId *bodies,
                                     uint32_t count) {
  ZJOLT_ENTER();
  if (!zjolt::Present(system)) return ZJOLT_RESULT_INVALID_ARGUMENT;
  if (count != 0 && !zjolt::Present(bodies))
    return ZJOLT_RESULT_INVALID_ARGUMENT;

  const LockedBodies locked(system, bodies, count);
  JPH::Array<JPH::BodyID> ids;
  locked.Check(zjolt::Require::LiveAndAdded, /*strict=*/false, ids);
  system->system.GetBodyInterfaceNoLock().DeactivateBodies(
      ids.data(), static_cast<int>(ids.size()));
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltBodyActivateInBox(ZJoltPhysicsSystem *system,
                                   const ZJoltAABox *box,
                                   const ZJoltBroadPhaseFilters *filters) {
  ZJOLT_ENTER();
  if (!zjolt::Present(system, box)) return ZJOLT_RESULT_INVALID_ARGUMENT;

  const zjolt::BroadPhaseFilters adapters(filters);
  const JPH::AABox bounds(zjolt::ToJolt(box->min), zjolt::ToJolt(box->max));
  system->system.GetBodyInterface().ActivateBodiesInAABox(
      bounds, adapters.broad_phase, adapters.object_layer);
  return ZJOLT_RESULT_OK;
}

}  // extern "C"
