//===----------------------------------------------------------------------===//
// zjolt — calls from a callback, and constraints that come and go.
//===----------------------------------------------------------------------===//

#include "zjolt_access.h"

#include <utility>

namespace zjolt {

//===----------------------------------------------------------------------===//
// Calls from a callback
//===----------------------------------------------------------------------===//

namespace {

/// The callbacks this thread is in, innermost first.
thread_local const CallbackScope *t_callbacks = nullptr;
/// What this thread runs jobs of.
thread_local const JPH::JobSystem *t_job_system = nullptr;

}  // namespace

CallbackScope::CallbackScope(ZJoltPhysicsSystem *system,
                             bool holds_active_bodies)
    : system_(system),
      holds_active_bodies_(holds_active_bodies),
      outer_(t_callbacks) {
  t_callbacks = this;
  system->in_callbacks.fetch_add(1, std::memory_order_relaxed);
}

CallbackScope::~CallbackScope() {
  system_->in_callbacks.fetch_sub(1, std::memory_order_relaxed);
  t_callbacks = outer_;
}

void SetJobSystemOfThread(const JPH::JobSystem *job_system) {
  t_job_system = job_system;
}

bool InJobOrCallback() {
  return t_job_system != nullptr || t_callbacks != nullptr;
}

bool CalledFromCallback(const ZJoltPhysicsSystem *system) {
  for (const CallbackScope *scope = t_callbacks; scope != nullptr;
       scope = scope->outer_) {
    if (scope->system_ == system) return true;
  }
  return t_job_system != nullptr &&
         t_job_system == system->stepping_on.load(std::memory_order_relaxed);
}

bool HoldsActiveBodies(const ZJoltPhysicsSystem *system) {
  for (const CallbackScope *scope = t_callbacks; scope != nullptr;
       scope = scope->outer_) {
    if (scope->system_ == system && scope->holds_active_bodies_) return true;
  }
  return false;
}

//===----------------------------------------------------------------------===//
// Constraints in the world
//===----------------------------------------------------------------------===//

ZJoltResult AddConstraints(ZJoltPhysicsSystem *system,
                           JPH::Constraint *const *constraints, int count) {
  const ZJoltResult callback = RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;
  const std::lock_guard<JPH::Mutex> lock(system->constraints_mutex);
  // ConstraintManager::Add asserts that the constraint is in no list, and
  // without asserts it overwrites the index that says where it is.
  for (int i = 0; i < count; ++i) {
    if (!system->system.IsConstraintAdded(constraints[i])) continue;
    return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                    "constraint is already added to this system");
  }
  system->system.AddConstraints(const_cast<JPH::Constraint **>(constraints),
                                count);
  return ZJOLT_RESULT_OK;
}

ZJoltResult RemoveConstraint(ZJoltPhysicsSystem *system,
                             JPH::Constraint *constraint) {
  const ZJoltResult callback = RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;
  const std::lock_guard<JPH::Mutex> lock(system->constraints_mutex);
  if (!system->system.IsConstraintAdded(constraint)) {
    return SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                    "constraint is not added to this system");
  }
  system->system.RemoveConstraint(constraint);
  return ZJOLT_RESULT_OK;
}

void AddVehicle(ZJoltPhysicsSystem *system, JPH::VehicleConstraint *vehicle) {
  system->system.AddConstraint(vehicle);
  system->system.AddStepListener(vehicle);
}

ZJoltResult RemoveVehicle(ZJoltPhysicsSystem *system,
                          JPH::VehicleConstraint *vehicle) {
  const ZJoltResult callback = RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;
  system->system.RemoveStepListener(vehicle);
  system->system.RemoveConstraint(vehicle);
  return ZJOLT_RESULT_OK;
}

ZJoltResult JointBodies::Check(Require require) const {
  const ZJoltResult callback = RefuseCallback(system_);
  if (callback != ZJOLT_RESULT_OK) return callback;
  const JPH::Body *joined[2] = {constraint_->GetBody1(),
                                constraint_->GetBody2()};
  for (int i = 0; i < 2; ++i) {
    // The world is a body of every system.
    if (joined[i] == &JPH::Body::sFixedToWorld) continue;
    if (joined[i]->GetID().IsInvalid()) {
      return SetError(ZJOLT_RESULT_BODY_NOT_FOUND,
                      "a body of the constraint was destroyed");
    }
    if (bodies_[i] != joined[i]) {
      return SetError(
          ZJOLT_RESULT_INVALID_ARGUMENT,
          "the constraint's bodies do not belong to this physics system");
    }
    if (!Satisfies(system_, bodies_[i], require))
      return RefuseBody(system_, bodies_[i], require);
  }
  return ZJOLT_RESULT_OK;
}

//===----------------------------------------------------------------------===//
// Ragdolls
//===----------------------------------------------------------------------===//

ZJoltResult CreateRagdoll(const JPH::RagdollSettings &settings,
                          ZJoltPhysicsSystem *system,
                          JPH::CollisionGroup::GroupID group,
                          uint64_t user_data, ZJoltRagdoll **out) {
  const ZJoltResult callback = RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;
  // Held from here, so failing to allocate the handle destroys the bodies that
  // are just made. None of them is added yet, which is the one state ~Ragdoll
  // can clean up on its own.
  JPH::Ref<JPH::Ragdoll> made =
      settings.CreateRagdoll(group, user_data, &system->system);
  if (made == nullptr) {
    return SetError(ZJOLT_RESULT_OUT_OF_MEMORY,
                    "the physics system has run out of bodies");
  }
  *out = New<ZJoltRagdoll>(std::move(made), system);
  if (*out == nullptr) {
    return SetError(ZJOLT_RESULT_OUT_OF_MEMORY,
                    "could not allocate a ragdoll handle");
  }
  // The reference that the caller gets is `refs`, which starts at one.
  HandleCreated();
  return ZJOLT_RESULT_OK;
}

ZJoltResult RagdollParts::Add(JPH::EActivation activation) const {
  const ZJoltResult checked = Check(Require::LiveAndNotAdded);
  if (checked != ZJOLT_RESULT_OK) return checked;
  JPH::Array<JPH::Constraint *> joints;
  joints.reserve(ragdoll_->JointCount());
  for (uint32_t i = 0; i < ragdoll_->JointCount(); ++i)
    joints.push_back(ragdoll_->Joint(i));
  const ZJoltResult joined = AddConstraints(ragdoll_->owner, joints.data(),
                                            static_cast<int>(joints.size()));
  if (joined != ZJOLT_RESULT_OK) return joined;

  // A copy, as Jolt shuffles it.
  JPH::Array<JPH::BodyID> ids = ragdoll_->Ids();
  const int count = static_cast<int>(ids.size());
  if (count == 0) return ZJOLT_RESULT_OK;
  JPH::BodyInterface &iface = bodies_.Interface();
  const JPH::BodyInterface::AddState state =
      iface.AddBodiesPrepare(ids.data(), count);
  iface.AddBodiesFinalize(ids.data(), count, state, activation);
  return ZJOLT_RESULT_OK;
}

ZJoltResult RagdollParts::TakeOut() const {
  ZJoltPhysicsSystem *system = ragdoll_->owner;
  const ZJoltResult callback = RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;
  {
    const std::lock_guard<JPH::Mutex> lock(system->constraints_mutex);
    for (uint32_t i = 0; i < ragdoll_->JointCount(); ++i) {
      if (system->system.IsConstraintAdded(ragdoll_->Joint(i)))
        system->system.RemoveConstraint(ragdoll_->Joint(i));
    }
  }
  bodies_.Remove();
  return ZJOLT_RESULT_OK;
}

}  // namespace zjolt
