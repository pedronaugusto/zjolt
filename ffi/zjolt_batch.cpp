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

#include "zjolt_access.h"

#include <Jolt/Core/QuickSort.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>

#include <mutex>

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
  /// The tree of `ids`. Null for no ids, and after a body of it was destroyed
  /// or changed: finalize then builds it again for those that are left.
  JPH::BodyInterface::AddState state = nullptr;
  /// Held while the tree is built and while it is dropped. Building takes long
  /// and holds no lock of a body, so only who changes a body of this batch
  /// waits for it.
  JPH::Mutex tree_mutex;
};

namespace {

/// The bodies a batch call names, write-locked together from the check to the
/// end of the call that acts on them.
class LockedBodies {
 public:
  LockedBodies(ZJoltPhysicsSystem *system, const ZJoltBodyId *bodies,
               uint32_t count)
      : ids_(Copy(bodies, count)),
        bodies_(system, ids_.data(), static_cast<int>(count)) {}

  const zjolt::WriteBodies &operator*() const { return bodies_; }
  const zjolt::WriteBodies *operator->() const { return &bodies_; }

 private:
  static JPH::Array<JPH::BodyID> Copy(const ZJoltBodyId *bodies,
                                      uint32_t count) {
    JPH::Array<JPH::BodyID> ids;
    ids.reserve(count);
    for (uint32_t i = 0; i < count; ++i) ids.push_back(zjolt::ToJolt(bodies[i]));
    return ids;
  }

  const JPH::Array<JPH::BodyID> ids_;
  const zjolt::WriteBodies bodies_;
};

/// Refuses a batch that names the same body twice.
///
/// Jolt does not catch it: each id passes its own check before any is acted
/// on, and the second copy is then added, removed or destroyed again. Ids that
/// name no body are left out: they are dropped, not acted on.
ZJoltResult RefuseDuplicates(const LockedBodies &bodies) {
  JPH::Array<JPH::BodyID> ids = bodies->Those(zjolt::Require::Live);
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

/// Takes `batch` off the list of pending ones, which makes it the caller's: an
/// error when it was not prepared on `system` or is no longer outstanding.
ZJoltResult Claim(ZJoltPhysicsSystem *system, ZJoltBodyAddBatch *batch) {
  const ZJoltResult callback = zjolt::RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;
  const std::lock_guard<JPH::Mutex> lock(system->pending_mutex);
  JPH::Array<ZJoltBodyAddBatch *> &pending = system->pending_batches;
  for (size_t i = 0; i < pending.size(); ++i) {
    if (pending[i] != batch) continue;
    pending.erase(pending.begin() + static_cast<ptrdiff_t>(i));
    return ZJOLT_RESULT_OK;
  }
  return zjolt::SetError(
      ZJOLT_RESULT_INVALID_ARGUMENT,
      "that batch was not prepared on this physics system, or has already "
      "been finalized or aborted");
}

/// Every body of the tree is still live: one is taken out of its batch, and the
/// tree dropped with that, before it goes.
void UndoTree(ZJoltPhysicsSystem *system, ZJoltBodyAddBatch *batch) {
  if (batch->state == nullptr) return;
  zjolt::AbortTree(system, batch->ids, batch->state);
  batch->state = nullptr;
}

/// Ends a batch that was claimed: all of its bodies that are left go in the
/// world together, or none. Nobody changes one of them meanwhile, so nobody has
/// `tree_mutex` either.
void EndBatch(ZJoltPhysicsSystem *system, ZJoltBodyAddBatch *batch,
              bool finalize, JPH::EActivation activation) {
  {
    const JPH::Array<JPH::BodyID> named = batch->ids;
    const zjolt::WriteBodies bodies(system, named.data(),
                                    static_cast<int>(named.size()));
    JPH::Array<JPH::BodyID> left;
    for (const JPH::BodyID &id : named) {
      ZJoltBodyAddBatch *&staged = system->staged[id.GetIndex()];
      if (staged != batch) continue;
      staged = nullptr;
      left.push_back(id);
    }
    if (!finalize) {
      UndoTree(system, batch);
    } else if (!left.empty()) {
      if (batch->state == nullptr) {
        batch->ids.swap(left);
        batch->state = zjolt::BuildTree(system, batch->ids);
      }
      // No body is staged any more, so Interface drops no tree.
      bodies.Interface().AddBodiesFinalize(
          batch->ids.data(), static_cast<int>(batch->ids.size()), batch->state,
          activation);
    }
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
  const ZJoltResult claimed = Claim(system, batch);
  if (claimed != ZJOLT_RESULT_OK) return claimed;
  EndBatch(system, batch, /*finalize=*/true, ToJoltActivation(raw_activation));
  return ZJOLT_RESULT_OK;
}

}  // namespace

namespace zjolt {

void AbortPendingBatches(ZJoltPhysicsSystem *system) {
  while (!system->pending_batches.empty()) {
    ZJoltBodyAddBatch *batch = system->pending_batches.back();
    system->pending_batches.pop_back();
    EndBatch(system, batch, /*finalize=*/false, JPH::EActivation::DontActivate);
  }
}

void DropPendingTrees(ZJoltPhysicsSystem *system) {
  const std::lock_guard<JPH::Mutex> lock(system->pending_mutex);
  for (ZJoltBodyAddBatch *batch : system->pending_batches)
    UndoTree(system, batch);
}

void DropTree(ZJoltPhysicsSystem *system, const JPH::Body &body) {
  ZJoltBodyAddBatch *batch = system->staged[body.GetID().GetIndex()];
  const std::lock_guard<JPH::Mutex> tree(batch->tree_mutex);
  UndoTree(system, batch);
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

  // From the first body that is staged until the tree is there.
  std::unique_lock<JPH::Mutex> tree(batch->tree_mutex, std::defer_lock);
  {
    const LockedBodies locked(system, bodies, count);
    ZJoltResult result = locked->Check(zjolt::Require::LiveAndNotAdded);
    if (result == ZJOLT_RESULT_OK) result = RefuseDuplicates(locked);
    if (result != ZJOLT_RESULT_OK) {
      zjolt::Delete(batch);
      return result;
    }
    tree.lock();
    batch->ids = locked->Those(zjolt::Require::Live);
    for (const JPH::BodyID &id : batch->ids)
      system->staged[id.GetIndex()] = batch;
  }
  if (!batch->ids.empty()) batch->state = zjolt::BuildTree(system, batch->ids);
  tree.unlock();

  const std::lock_guard<JPH::Mutex> lock(system->pending_mutex);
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
  const ZJoltResult claimed = Claim(system, batch);
  if (claimed != ZJOLT_RESULT_OK) return claimed;
  EndBatch(system, batch, /*finalize=*/false, JPH::EActivation::DontActivate);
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

  const LockedBodies locked(system, bodies, count);
  ZJoltResult checked = locked->Check(zjolt::Require::LiveAndAdded);
  if (checked == ZJOLT_RESULT_OK) checked = RefuseDuplicates(locked);
  if (checked != ZJOLT_RESULT_OK) return checked;
  locked->Remove();
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltBodyDestroyBatch(ZJoltPhysicsSystem *system,
                                  const ZJoltBodyId *bodies, uint32_t count) {
  ZJOLT_ENTER();
  if (!zjolt::Present(system)) return ZJOLT_RESULT_INVALID_ARGUMENT;
  if (count != 0 && !zjolt::Present(bodies))
    return ZJOLT_RESULT_INVALID_ARGUMENT;

  const ZJoltResult callback = zjolt::RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;

  // Ids that no longer name a body are dropped rather than refused: a list
  // built last frame outliving one of its bodies is ordinary, and a destroy
  // that refuses the whole set over it would leave the rest alive.
  const LockedBodies locked(system, bodies, count);
  const ZJoltResult duplicated = RefuseDuplicates(locked);
  if (duplicated != ZJOLT_RESULT_OK) return duplicated;
  locked->Destroy();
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

  const ZJoltResult callback = zjolt::RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;

  const LockedBodies locked(system, bodies, count);
  const ZJoltResult duplicated = RefuseDuplicates(locked);
  if (duplicated != ZJOLT_RESULT_OK) return duplicated;

  // Every handle before the first body: a body without an id has no other
  // owner than its handle, so there is no way back from half of them.
  for (uint32_t i = 0; i < count; ++i) {
    if ((*locked)[static_cast<int>(i)] == nullptr) continue;
    out_bodies[i] = zjolt::New<ZJoltUnassignedBody>();
    if (out_bodies[i] != nullptr) continue;
    for (uint32_t made = 0; made < i; ++made) {
      zjolt::Delete(out_bodies[made]);
      out_bodies[made] = nullptr;
    }
    return ZJOLT_RESULT_OUT_OF_MEMORY;
  }

  for (uint32_t i = 0; i < count; ++i) {
    if (out_bodies[i] == nullptr) continue;
    out_bodies[i]->body = locked->Unassign(static_cast<int>(i));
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

  const ZJoltResult callback = zjolt::RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;
  const LockedBodies locked(system, bodies, count);
  const JPH::Array<JPH::BodyID> ids =
      locked->Those(zjolt::Require::LiveAndAdded);
  locked->Interface().ActivateBodies(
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

  const ZJoltResult callback = zjolt::RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;
  const LockedBodies locked(system, bodies, count);
  const JPH::Array<JPH::BodyID> ids =
      locked->Those(zjolt::Require::LiveAndAdded);
  locked->Interface().DeactivateBodies(
      ids.data(), static_cast<int>(ids.size()));
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltBodyActivateInBox(ZJoltPhysicsSystem *system,
                                   const ZJoltAABox *box,
                                   const ZJoltBroadPhaseFilters *filters) {
  ZJOLT_ENTER();
  if (!zjolt::Present(system, box)) return ZJOLT_RESULT_INVALID_ARGUMENT;

  const ZJoltResult callback = zjolt::RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;

  const zjolt::BroadPhaseFilters adapters(filters);
  const JPH::AABox bounds(zjolt::ToJolt(box->min), zjolt::ToJolt(box->max));
  JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> hits;
  system->system.GetBroadPhaseQuery().CollideAABox(
      bounds, hits, adapters.broad_phase, adapters.object_layer);

  // Some of them may be gone by the time the lock is there.
  const zjolt::WriteBodies bodies(system, hits.mHits.data(),
                                  static_cast<int>(hits.mHits.size()));
  const JPH::Array<JPH::BodyID> ids =
      bodies.Those(zjolt::Require::LiveAndAdded);
  bodies.Interface().ActivateBodies(ids.data(), static_cast<int>(ids.size()));
  return ZJOLT_RESULT_OK;
}

}  // extern "C"
