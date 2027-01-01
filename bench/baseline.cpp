// The work of each bench row, written in C++ against Jolt directly: the number
// the binding's own row is read against. The world is built exactly as
// bench/binding.zig builds its own, on the same allocator, which zjolt's init
// installed and registered Jolt's types with.
#include <Jolt/Jolt.h>

#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/StateRecorderImpl.h>

#include <cstdint>

namespace {

constexpr JPH::ObjectLayer kStatic = 0;
constexpr JPH::ObjectLayer kMoving = 1;

class BroadPhaseLayers final : public JPH::BroadPhaseLayerInterface {
 public:
  JPH::uint GetNumBroadPhaseLayers() const override { return 2; }
  JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override {
    return JPH::BroadPhaseLayer(static_cast<JPH::BroadPhaseLayer::Type>(layer));
  }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
  const char *GetBroadPhaseLayerName(JPH::BroadPhaseLayer) const override { return "bench"; }
#endif
};

class ObjectVsBroadPhase final : public JPH::ObjectVsBroadPhaseLayerFilter {
 public:
  bool ShouldCollide(JPH::ObjectLayer object, JPH::BroadPhaseLayer broad) const override {
    return object == kMoving || broad == JPH::BroadPhaseLayer(kMoving);
  }
};

class ObjectPairs final : public JPH::ObjectLayerPairFilter {
 public:
  bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override {
    return a == kMoving || b == kMoving;
  }
};

struct World {
  JPH_OVERRIDE_NEW_DELETE

  BroadPhaseLayers layers;
  ObjectVsBroadPhase object_vs_broad;
  ObjectPairs pairs;
  JPH::JobSystemSingleThreaded jobs{JPH::cMaxPhysicsJobs};
  JPH::TempAllocatorImplWithMallocFallback temp{10 * 1024 * 1024};
  JPH::PhysicsSystem system;
  JPH::BodyIDVector boxes;
};

}  // namespace

extern "C" {

void *zjolt_baseline_open(uint32_t rows) {
  World *world = new World;
  world->system.Init(1024, 0, 65536, 65536, world->layers, world->object_vs_broad, world->pairs);
  JPH::BodyInterface &bodies = world->system.GetBodyInterface();
  const JPH::RefConst<JPH::Shape> floor = new JPH::BoxShape(JPH::Vec3(200.0f, 0.5f, 200.0f), 0.05f);
  bodies.CreateAndAddBody(JPH::BodyCreationSettings(floor, JPH::RVec3(0, -0.5f, 0), JPH::Quat::sIdentity(),
                                                    JPH::EMotionType::Static, kStatic),
                          JPH::EActivation::DontActivate);
  const JPH::RefConst<JPH::Shape> box = new JPH::BoxShape(JPH::Vec3::sReplicate(0.5f), 0.05f);
  for (uint32_t row = 0; row < rows; ++row) {
    for (uint32_t column = 0; column < rows - row; ++column) {
      const JPH::RVec3 at(float(column) * 1.05f + float(row) * 0.525f, 0.55f + float(row) * 1.05f, 0);
      world->boxes.push_back(bodies.CreateAndAddBody(
          JPH::BodyCreationSettings(box, at, JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, kMoving),
          JPH::EActivation::Activate));
    }
  }
  world->system.OptimizeBroadPhase();
  return world;
}

void zjolt_baseline_close(void *handle) { delete static_cast<World *>(handle); }

uint32_t zjolt_baseline_step(void *handle, float dt, uint64_t times) {
  World *world = static_cast<World *>(handle);
  uint32_t errors = 0;
  for (uint64_t i = 0; i < times; ++i) {
    errors |= static_cast<uint32_t>(world->system.Update(dt, 1, &world->temp, &world->jobs));
  }
  return errors;
}

uint64_t zjolt_baseline_raycast(void *handle, const float (*origins)[3], uint32_t count, uint64_t times) {
  const World *world = static_cast<const World *>(handle);
  uint64_t hits = 0;
  for (uint64_t i = 0; i < times; ++i) {
    const float *at = origins[i % count];
    const JPH::RRayCast ray(JPH::RVec3(at[0], at[1], at[2]), JPH::Vec3(0, -100.0f, 0));
    JPH::RayCastResult hit;
    hits += world->system.GetNarrowPhaseQuery().CastRay(ray, hit) ? 1 : 0;
  }
  return hits;
}

float zjolt_baseline_position(void *handle, uint64_t times) {
  const World *world = static_cast<const World *>(handle);
  const JPH::BodyInterface &bodies = world->system.GetBodyInterface();
  float sum = 0;
  for (uint64_t i = 0; i < times; ++i) {
    sum += float(bodies.GetPosition(world->boxes[size_t(i % world->boxes.size())]).GetY());
  }
  return sum;
}

float zjolt_baseline_rotation(void *handle, uint64_t times) {
  const World *world = static_cast<const World *>(handle);
  const JPH::BodyInterface &bodies = world->system.GetBodyInterface();
  float sum = 0;
  for (uint64_t i = 0; i < times; ++i) {
    sum += bodies.GetRotation(world->boxes[size_t(i % world->boxes.size())]).GetW();
  }
  return sum;
}

float zjolt_baseline_velocity(void *handle, uint64_t times) {
  const World *world = static_cast<const World *>(handle);
  const JPH::BodyInterface &bodies = world->system.GetBodyInterface();
  float sum = 0;
  for (uint64_t i = 0; i < times; ++i) {
    sum += bodies.GetLinearVelocity(world->boxes[size_t(i % world->boxes.size())]).GetY();
  }
  return sum;
}

void zjolt_baseline_set_velocity(void *handle, uint64_t times) {
  World *world = static_cast<World *>(handle);
  JPH::BodyInterface &bodies = world->system.GetBodyInterface();
  for (uint64_t i = 0; i < times; ++i) {
    bodies.SetLinearVelocity(world->boxes[size_t(i % world->boxes.size())],
                             JPH::Vec3(0, i % 2 == 0 ? 1.0f : -1.0f, 0));
  }
}

void zjolt_baseline_impulse(void *handle, uint64_t times) {
  World *world = static_cast<World *>(handle);
  JPH::BodyInterface &bodies = world->system.GetBodyInterface();
  for (uint64_t i = 0; i < times; ++i) {
    bodies.AddImpulse(world->boxes[size_t(i % world->boxes.size())],
                      JPH::Vec3(0, i % 2 == 0 ? 1.0f : -1.0f, 0));
  }
}

bool zjolt_baseline_rollback(void *handle, uint64_t times) {
  World *world = static_cast<World *>(handle);
  bool good = true;
  for (uint64_t i = 0; i < times; ++i) {
    JPH::StateRecorderImpl recorder;
    world->system.SaveState(recorder);
    recorder.Rewind();
    good = world->system.RestoreState(recorder) && good;
  }
  return good;
}

}  // extern "C"
