//===----------------------------------------------------------------------===//
// zjolt — a whole world, described rather than simulated.
//
// A few conversions are repeated here rather than shared: field mappings from
// zjolt_body.cpp and zjolt_softbody.cpp, handle casts from
// zjolt_constraint.cpp and zjolt_softbody.cpp.
//
// The container around the serialised payload is the one zjolt_shape.cpp and
// zjolt_state.cpp write, field for field, with its own magic tag, so a shape
// buffer handed to a scene restore is refused on the tag, never parsed.
//===----------------------------------------------------------------------===//

#include "zjolt_access.h"
#include "zjolt_scene.h"

#include <Jolt/Core/UnorderedSet.h>
#include <Jolt/ObjectStream/ObjectStreamIn.h>
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Constraints/TwoBodyConstraint.h>
#include <Jolt/Physics/PhysicsScene.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>

//===----------------------------------------------------------------------===//
// Opaque handle mapping
//
// A scene is Jolt-constructed and reference-counted, so it is a
// reinterpret_cast tag onto JPH::PhysicsScene exactly as ZJoltShape is onto
// JPH::Shape (zjolt_internal.h) — never completed or dereferenced as the tag,
// every use going back through the Jolt type first.
//===----------------------------------------------------------------------===//

namespace zjolt {

inline JPH::PhysicsScene *ToJolt(ZJoltScene *scene) {
  return reinterpret_cast<JPH::PhysicsScene *>(scene);
}
inline const JPH::PhysicsScene *ToJolt(const ZJoltScene *scene) {
  return reinterpret_cast<const JPH::PhysicsScene *>(scene);
}
inline ZJoltScene *ToC(JPH::PhysicsScene *scene) {
  return reinterpret_cast<ZJoltScene *>(scene);
}

/// Identical to zjolt_constraint.cpp's, for the reason zjolt_vehicle.cpp
/// gives for keeping its own copy: the tag is never completed or
/// dereferenced as itself, so duplicating one reinterpret_cast is a smaller
/// change than promoting it to a shared header.
inline const JPH::Constraint *ToJolt(const ZJoltConstraint *constraint) {
  return reinterpret_cast<const JPH::Constraint *>(constraint);
}

}  // namespace zjolt

/// The two spellings of "no body" have to be the same number, because this ABI
/// hands the caller's value straight to Jolt and reads Jolt's straight back.
static_assert(ZJOLT_SCENE_BODY_WORLD == JPH::PhysicsScene::cFixedToWorld,
              "ZJOLT_SCENE_BODY_WORLD no longer matches Jolt's cFixedToWorld");

namespace {

//===----------------------------------------------------------------------===//
// Descriptor conversion
//
// A desc becomes Jolt's settings through zjolt::ToJolt in zjolt_internal.h,
// shared with the calls that put the same desc straight into a system.
//===----------------------------------------------------------------------===//

void ReadSoftBodyCreationSettings(const JPH::SoftBodyCreationSettings &settings,
                                  ZJoltSoftBodyDesc *out) {
  *out = ZJoltSoftBodyDesc{};
  out->shared_settings = zjolt::ToC(settings.mSettings.GetPtr());
  out->collision_group.filter = static_cast<const ZJoltGroupFilter *>(
      settings.mCollisionGroup.GetGroupFilter());
  out->collision_group.group_id = settings.mCollisionGroup.GetGroupID();
  out->collision_group.sub_group_id = settings.mCollisionGroup.GetSubGroupID();
  out->position = zjolt::ToCR(settings.mPosition);
  out->rotation = zjolt::ToC(settings.mRotation);
  out->user_data = settings.mUserData;
  out->object_layer = static_cast<ZJoltObjectLayer>(settings.mObjectLayer);
  out->num_iterations = settings.mNumIterations;
  out->linear_damping = settings.mLinearDamping;
  out->max_linear_velocity = settings.mMaxLinearVelocity;
  out->restitution = settings.mRestitution;
  out->friction = settings.mFriction;
  out->pressure = settings.mPressure;
  out->gravity_factor = settings.mGravityFactor;
  out->vertex_radius = settings.mVertexRadius;
  out->update_position = settings.mUpdatePosition;
  out->make_rotation_identity = settings.mMakeRotationIdentity;
  out->allow_sleeping = settings.mAllowSleeping;
  out->faces_double_sided = settings.mFacesDoubleSided;
}

//===----------------------------------------------------------------------===//
// The preconditions Jolt leaves to an assert
//
// zjoltSceneAdd* and zjoltSceneRestore refuse the same things at the door. What
// gets here comes from a system, from Jolt's object stream, or was changed
// through the handles a scene shares with the host.
//===----------------------------------------------------------------------===//

/// Refuses what a restore would refuse, such as a body that a step left at NaN.
/// SaveBinaryState and CreateBodies also dereference what is null here.
ZJoltResult CheckContents(const JPH::PhysicsScene &scene) {
  for (const JPH::BodyCreationSettings &body : scene.GetBodies()) {
    if (zjolt::ShapeOf(body) == nullptr) {
      return zjolt::SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                             "a body in this scene has no shape");
    }
    if (!body.IsRestoredStateValid()) {
      return zjolt::SetError(
          ZJOLT_RESULT_INVALID_ARGUMENT,
          "a body in this scene has a number that is not finite or not in "
          "range");
    }
  }
  for (const JPH::SoftBodyCreationSettings &body : scene.GetSoftBodies()) {
    if (!body.IsRestoredStateValid()) {
      return zjolt::SetError(
          ZJOLT_RESULT_INVALID_ARGUMENT,
          "a soft body in this scene has no shared settings, or a number that "
          "is not finite or not in range");
    }
    const ZJoltResult simulable = zjolt::CheckSimulable(*body.mSettings);
    if (simulable != ZJOLT_RESULT_OK) return simulable;
  }
  for (const JPH::PhysicsScene::ConnectedConstraint &cc :
       scene.GetConstraints()) {
    if (cc.mSettings == nullptr || !cc.mSettings->IsRestoredStateValid()) {
      return zjolt::SetError(
          ZJOLT_RESULT_INVALID_ARGUMENT,
          "a constraint in this scene has no settings, or a number that is not "
          "finite or not in range");
    }
  }
  return ZJOLT_RESULT_OK;
}

/// What a save writes and a restore takes back.
ZJoltResult ValidateSavable(const JPH::PhysicsScene &scene) {
  const ZJoltResult contents = CheckContents(scene);
  if (contents != ZJOLT_RESULT_OK) return contents;

  JPH::Shape::VisitedShapes seen;
  for (const JPH::BodyCreationSettings &body : scene.GetBodies()) {
    const ZJoltResult shape =
        zjolt::CheckSavable(*zjolt::ShapeOf(body), seen);
    if (shape != ZJOLT_RESULT_OK) return shape;
  }
  return ZJOLT_RESULT_OK;
}

/// What CreateBodies needs on top of that: the body index each constraint end
/// names — `body_ids[cc.mBody1]` (PhysicsScene.cpp:103) indexes an array whose
/// bounds Jolt only asserts, and BodyInterface::CreateConstraint asserts that
/// the two ends are not the same body and that at least one of them is real
/// (BodyInterface.cpp:277,278).
ZJoltResult ValidateInstantiable(const JPH::PhysicsScene &scene) {
  const ZJoltResult contents = CheckContents(scene);
  if (contents != ZJOLT_RESULT_OK) return contents;

  const uint32_t num_bodies = static_cast<uint32_t>(scene.GetNumBodies());
  for (const JPH::PhysicsScene::ConnectedConstraint &cc :
       scene.GetConstraints()) {
    if (cc.mBody1 == cc.mBody2) {
      return zjolt::SetError(
          ZJOLT_RESULT_INVALID_ARGUMENT,
          "a constraint in this scene joins a body to itself, or joins the "
          "world to the world");
    }
    if ((cc.mBody1 != JPH::PhysicsScene::cFixedToWorld &&
         cc.mBody1 >= num_bodies) ||
        (cc.mBody2 != JPH::PhysicsScene::cFixedToWorld &&
         cc.mBody2 >= num_bodies)) {
      return zjolt::SetError(
          ZJOLT_RESULT_INVALID_ARGUMENT,
          "a constraint in this scene names a body index the scene does not "
          "have");
    }
  }
  return ZJOLT_RESULT_OK;
}

//===----------------------------------------------------------------------===//
// The container
//
// The shared framing in zjolt_internal.h, with this subsystem's own magic tag:
// a scene buffer handed to zjoltShapeRestore, or the reverse, is refused on the
// tag rather than parsed into something plausible and wrong.
//===----------------------------------------------------------------------===//

/// The shared container from zjolt_internal.h, with this subsystem's own tag
/// and four reserved bytes it does not yet use.
constexpr zjolt::ContainerFormat kContainer = {
    /*magic=*/{'Z', 'J', 'S', 'C'},
    /*version=*/2,
    /*extra_size=*/4,
    /*too_short=*/"too short to be a saved scene",
    /*wrong_magic=*/"not a scene saved by zjoltSceneSave",
    /*bad_checksum=*/"the scene payload failed its checksum",
};

constexpr size_t kHeaderSize = kContainer.HeaderSize();

}  // namespace

extern "C" {

//===----------------------------------------------------------------------===//
// Lifetime
//===----------------------------------------------------------------------===//

ZJoltResult zjoltSceneCreate(ZJoltScene **out) {
  ZJOLT_ENTER(out);
  if (!zjolt::Present(out)) return ZJOLT_RESULT_INVALID_ARGUMENT;

  JPH::PhysicsScene *fresh = zjolt::New<JPH::PhysicsScene>();
  if (fresh == nullptr) {
    return zjolt::SetError(ZJOLT_RESULT_OUT_OF_MEMORY,
                           "could not allocate a scene");
  }
  *out = zjolt::ToC(zjolt::Own(fresh));
  return ZJOLT_RESULT_OK;
}

void zjoltSceneAddRef(const ZJoltScene *scene) {
  if (scene == nullptr) return;
  zjolt::HostRetain(zjolt::ToJolt(scene));
}

void zjoltSceneRelease(const ZJoltScene *scene) {
  if (scene == nullptr) return;
  zjolt::HostRelease(zjolt::ToJolt(scene));
}

uint32_t zjoltSceneGetRefCount(const ZJoltScene *scene) {
  if (scene == nullptr) return 0;
  return static_cast<uint32_t>(zjolt::ToJolt(scene)->GetRefCount());
}

//===----------------------------------------------------------------------===//
// Filling one in
//===----------------------------------------------------------------------===//

ZJoltResult zjoltSceneAddBody(ZJoltScene *scene, const ZJoltBodyDesc *desc,
                              uint32_t *out_index) {
  ZJOLT_ENTER(zjolt::OutIsEmptyAs(out_index, ZJOLT_SCENE_BODY_WORLD));
  if (!zjolt::Present(scene, desc, out_index))
    return ZJOLT_RESULT_INVALID_ARGUMENT;

  JPH::BodyCreationSettings settings;
  const ZJoltResult built =
      zjolt::ToJolt(*desc, "a body in a scene needs a shape", &settings);
  if (built != ZJOLT_RESULT_OK) return built;

  JPH::PhysicsScene *jolt = zjolt::ToJolt(scene);
  jolt->AddBody(settings);
  *out_index = static_cast<uint32_t>(jolt->GetNumBodies() - 1);
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltSceneAddSoftBody(ZJoltScene *scene,
                                  const ZJoltSoftBodyDesc *desc,
                                  uint32_t *out_index) {
  ZJOLT_ENTER(zjolt::OutIsEmptyAs(out_index, ZJOLT_SCENE_BODY_WORLD));
  if (!zjolt::Present(scene, desc, out_index))
    return ZJOLT_RESULT_INVALID_ARGUMENT;

  JPH::SoftBodyCreationSettings settings;
  const ZJoltResult built = zjolt::ToJolt(
      *desc, "a soft body in a scene needs shared settings", &settings);
  if (built != ZJOLT_RESULT_OK) return built;

  JPH::PhysicsScene *jolt = zjolt::ToJolt(scene);
  jolt->AddSoftBody(settings);
  *out_index = static_cast<uint32_t>(jolt->GetNumSoftBodies() - 1);
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltSceneAddConstraint(ZJoltScene *scene,
                                    const ZJoltConstraint *constraint,
                                    uint32_t body1, uint32_t body2) {
  ZJOLT_ENTER();
  if (!zjolt::Present(scene, constraint))
    return ZJOLT_RESULT_INVALID_ARGUMENT;

  const JPH::Constraint *jolt_constraint = zjolt::ToJolt(constraint);
  if (jolt_constraint->GetType() != JPH::EConstraintType::TwoBodyConstraint) {
    return zjolt::SetError(
        ZJOLT_RESULT_UNSUPPORTED,
        "a scene holds joints between two bodies; this constraint is not one "
        "(a vehicle constraint is the one this ABI creates that is not)");
  }

  const ZJoltResult described = zjolt::CheckDescribed(*jolt_constraint);
  if (described != ZJOLT_RESULT_OK) return described;

  // BodyInterface::CreateConstraint asserts on both of these when the scene is
  // instantiated (BodyInterface.cpp:277,278), long after the mistake was made.
  if (body1 == body2) {
    return zjolt::SetError(
        ZJOLT_RESULT_INVALID_ARGUMENT,
        body1 == ZJOLT_SCENE_BODY_WORLD
            ? "a constraint cannot fix the world to the world"
            : "a constraint cannot join a body to itself");
  }

  JPH::PhysicsScene *jolt = zjolt::ToJolt(scene);
  const uint32_t num_bodies = static_cast<uint32_t>(jolt->GetNumBodies());
  if ((body1 != ZJOLT_SCENE_BODY_WORLD && body1 >= num_bodies) ||
      (body2 != ZJOLT_SCENE_BODY_WORLD && body2 >= num_bodies)) {
    return zjolt::SetError(
        ZJOLT_RESULT_INVALID_ARGUMENT,
        "a constraint names a body index this scene does not have yet; add "
        "the bodies before the constraints that join them");
  }

  JPH::Ref<JPH::ConstraintSettings> settings =
      jolt_constraint->GetConstraintSettings();
  if (settings == nullptr) {
    return zjolt::SetError(ZJOLT_RESULT_OUT_OF_MEMORY,
                           "could not build settings for this constraint");
  }

  // The scene takes its own reference on assignment, so the local one dropping
  // at scope exit leaves the count where it belongs.
  jolt->AddConstraint(JPH::StaticCast<JPH::TwoBodyConstraintSettings>(settings),
                      body1, body2);
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltSceneFromPhysicsSystem(ZJoltScene *scene,
                                        const ZJoltPhysicsSystem *system) {
  ZJOLT_ENTER();
  if (!zjolt::Present(scene, system)) return ZJOLT_RESULT_INVALID_ARGUMENT;

  const ZJoltResult callback = zjolt::RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;

  const JPH::PhysicsSystem &jolt_system = system->system;

  // Jolt looks every constraint's two bodies up in a map it built from the
  // system's body list and asserts when one is missing (PhysicsScene.cpp:254),
  // then reads the end() iterator anyway in a build without asserts. The whole
  // system is checked first so that a refusal leaves `scene` untouched.
  JPH::BodyIDVector body_ids;
  jolt_system.GetBodies(body_ids);
  JPH::UnorderedSet<JPH::BodyID> present;
  present.reserve(body_ids.size());
  for (const JPH::BodyID &id : body_ids) present.insert(id);

  const JPH::Constraints constraints = jolt_system.GetConstraints();
  for (const JPH::Constraint *c : constraints) {
    if (c->GetType() != JPH::EConstraintType::TwoBodyConstraint) continue;
    const ZJoltResult described = zjolt::CheckDescribed(*c);
    if (described != ZJOLT_RESULT_OK) return described;
    const JPH::TwoBodyConstraint *tbc =
        static_cast<const JPH::TwoBodyConstraint *>(c);
    const auto held = [&](const JPH::Body *body) {
      return body == &JPH::Body::sFixedToWorld ||
             present.find(body->GetID()) != present.end();
    };
    if (!held(tbc->GetBody1()) || !held(tbc->GetBody2())) {
      return zjolt::SetError(
          ZJOLT_RESULT_BODY_NOT_FOUND,
          "a constraint in this system is attached to a body the system no "
          "longer holds, so there is no index to record it against");
    }
  }

  zjolt::ToJolt(scene)->FromPhysicsSystem(&jolt_system);
  return ZJOLT_RESULT_OK;
}

//===----------------------------------------------------------------------===//
// Reading one back
//===----------------------------------------------------------------------===//

uint32_t zjoltSceneGetNumBodies(const ZJoltScene *scene) {
  if (scene == nullptr) return 0;
  return static_cast<uint32_t>(zjolt::ToJolt(scene)->GetNumBodies());
}

uint32_t zjoltSceneGetNumSoftBodies(const ZJoltScene *scene) {
  if (scene == nullptr) return 0;
  return static_cast<uint32_t>(zjolt::ToJolt(scene)->GetNumSoftBodies());
}

uint32_t zjoltSceneGetNumConstraints(const ZJoltScene *scene) {
  if (scene == nullptr) return 0;
  return static_cast<uint32_t>(zjolt::ToJolt(scene)->GetNumConstraints());
}

ZJoltResult zjoltSceneGetBody(const ZJoltScene *scene, uint32_t index,
                              ZJoltBodyDesc *out) {
  ZJOLT_ENTER(out);
  if (!zjolt::Present(scene, out)) return ZJOLT_RESULT_INVALID_ARGUMENT;

  const JPH::PhysicsScene *jolt = zjolt::ToJolt(scene);
  if (index >= jolt->GetNumBodies()) {
    return zjolt::SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                           "index is past the last body in this scene");
  }
  zjolt::WriteBodyDesc(out, jolt->GetBodies()[index]);
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltSceneGetSoftBody(const ZJoltScene *scene, uint32_t index,
                                  ZJoltSoftBodyDesc *out) {
  ZJOLT_ENTER(out);
  if (!zjolt::Present(scene, out)) return ZJOLT_RESULT_INVALID_ARGUMENT;

  const JPH::PhysicsScene *jolt = zjolt::ToJolt(scene);
  if (index >= jolt->GetNumSoftBodies()) {
    return zjolt::SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                           "index is past the last soft body in this scene");
  }
  ReadSoftBodyCreationSettings(jolt->GetSoftBodies()[index], out);
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltSceneGetConstraint(const ZJoltScene *scene, uint32_t index,
                                    ZJoltSceneConstraint *out) {
  ZJOLT_ENTER(out);
  if (!zjolt::Present(scene, out)) return ZJOLT_RESULT_INVALID_ARGUMENT;

  const JPH::PhysicsScene *jolt = zjolt::ToJolt(scene);
  if (index >= jolt->GetNumConstraints()) {
    return zjolt::SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                           "index is past the last constraint in this scene");
  }

  const JPH::PhysicsScene::ConnectedConstraint &cc =
      jolt->GetConstraints()[index];
  out->body1 = cc.mBody1;
  out->body2 = cc.mBody2;
  if (cc.mSettings == nullptr) {
    // Only a hand-made buffer gets here, and reporting zeroes for a joint that
    // carries nothing is more useful than refusing to report the indices.
    return ZJOLT_RESULT_OK;
  }
  out->user_data = cc.mSettings->mUserData;
  out->priority = cc.mSettings->mConstraintPriority;
  out->num_velocity_steps_override =
      static_cast<uint32_t>(cc.mSettings->mNumVelocityStepsOverride);
  out->num_position_steps_override =
      static_cast<uint32_t>(cc.mSettings->mNumPositionStepsOverride);
  out->enabled = cc.mSettings->mEnabled;
  return ZJOLT_RESULT_OK;
}

//===----------------------------------------------------------------------===//
// Turning one into a world
//===----------------------------------------------------------------------===//

ZJoltResult zjoltSceneCreateBodies(const ZJoltScene *scene,
                                   ZJoltPhysicsSystem *system) {
  ZJOLT_ENTER();
  if (!zjolt::Present(scene, system)) return ZJOLT_RESULT_INVALID_ARGUMENT;

  const ZJoltResult callback = zjolt::RefuseCallback(system);
  if (callback != ZJOLT_RESULT_OK) return callback;

  const JPH::PhysicsScene *jolt = zjolt::ToJolt(scene);
  const ZJoltResult valid = ValidateInstantiable(*jolt);
  if (valid != ZJOLT_RESULT_OK) return valid;

  for (const JPH::BodyCreationSettings &body : jolt->GetBodies()) {
    const ZJoltResult checked =
        zjolt::CheckObjectLayer(system, body.mObjectLayer);
    if (checked != ZJOLT_RESULT_OK) return checked;
  }
  for (const JPH::SoftBodyCreationSettings &body : jolt->GetSoftBodies()) {
    const ZJoltResult checked =
        zjolt::CheckObjectLayer(system, body.mObjectLayer);
    if (checked != ZJOLT_RESULT_OK) return checked;
    const ZJoltResult simulable = zjolt::CheckSimulable(*body.mSettings);
    if (simulable != ZJOLT_RESULT_OK) return simulable;
  }

  if (jolt->GetNumSoftBodies() > 0) system->has_soft_bodies.store(true);
  if (!jolt->CreateBodies(&system->system)) {
    return zjolt::SetError(
        ZJOLT_RESULT_OUT_OF_MEMORY,
        "the system ran out of body slots part way through the scene; the "
        "bodies created before that are still in it and no constraint was "
        "created at all");
  }
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltSceneFixInvalidScales(ZJoltScene *scene) {
  ZJOLT_ENTER();
  if (!zjolt::Present(scene)) return ZJOLT_RESULT_INVALID_ARGUMENT;

  JPH::PhysicsScene *jolt = zjolt::ToJolt(scene);

  // FixInvalidScales dereferences every body's shape without checking it
  // (PhysicsScene.cpp:52).
  for (const JPH::BodyCreationSettings &body : jolt->GetBodies()) {
    if (zjolt::ShapeOf(body) == nullptr) {
      return zjolt::SetError(
          ZJOLT_RESULT_INVALID_ARGUMENT,
          "a body in this scene has no shape, so there is no scale to fix");
    }
  }

  if (!jolt->FixInvalidScales()) {
    return zjolt::SetError(
        ZJOLT_RESULT_SHAPE_INVALID,
        "at least one shape in this scene could not be rescaled to unit "
        "scale; the ones that could be were");
  }
  return ZJOLT_RESULT_OK;
}

//===----------------------------------------------------------------------===//
// Serialisation
//===----------------------------------------------------------------------===//

ZJoltResult zjoltSceneSave(const ZJoltScene *scene, void *buffer,
                           size_t capacity, size_t *out_size) {
  ZJOLT_ENTER(out_size);
  if (!zjolt::Present(scene, out_size)) return ZJOLT_RESULT_INVALID_ARGUMENT;

  const JPH::PhysicsScene *jolt = zjolt::ToJolt(scene);
  const ZJoltResult valid = ValidateSavable(*jolt);
  if (valid != ZJOLT_RESULT_OK) return valid;

  uint8_t *bytes = static_cast<uint8_t *>(buffer);

  // A buffer that cannot even hold the header is counted, not written into:
  // `bytes + kHeaderSize` would otherwise form a pointer past the end of the
  // caller's allocation, which is undefined before anything is stored through
  // it.
  const bool count_only = bytes == nullptr || capacity < kHeaderSize;

  // Counting and writing are the same traversal, so the size a query reports
  // and the size a write consumes cannot drift apart.
  zjolt::CountingStreamOut stream(count_only ? nullptr : bytes + kHeaderSize,
                                  count_only ? 0 : capacity - kHeaderSize);
  jolt->SaveBinaryState(stream, /*inSaveShapes=*/true,
                        /*inSaveGroupFilter=*/false);

  const size_t payload_size = stream.Size();
  *out_size = kHeaderSize + payload_size;
  if (bytes == nullptr) return ZJOLT_RESULT_OK;
  if (count_only || capacity < *out_size || stream.IsFailed())
    return ZJOLT_RESULT_BUFFER_TOO_SMALL;

  zjolt::WriteContainerHeader(kContainer, bytes, payload_size,
                              /*extra=*/nullptr);
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltSceneRestore(const void *data, size_t size,
                              ZJoltScene **out) {
  ZJOLT_ENTER(out);
  if (!zjolt::Present(out)) return ZJOLT_RESULT_INVALID_ARGUMENT;
  if (data == nullptr || size == 0) {
    return zjolt::SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                           "no data to restore a scene from");
  }

  zjolt::ContainerContents contents;
  const ZJoltResult framed =
      zjolt::ReadContainer(kContainer, data, size, &contents);
  if (framed != ZJOLT_RESULT_OK) return framed;

  zjolt::ConstStreamIn stream(contents.payload, contents.payload_size);
  JPH::PhysicsScene::PhysicsSceneResult result =
      JPH::PhysicsScene::sRestoreFromBinaryState(stream);

  if (result.HasError()) {
    return zjolt::SetError(ZJOLT_RESULT_BAD_FORMAT, result.GetError().c_str());
  }
  if (!result.IsValid() || stream.IsEOF()) {
    return zjolt::SetError(ZJOLT_RESULT_BAD_FORMAT,
                           "the scene data ended before the scene did");
  }
  if (!stream.ConsumedAll()) {
    return zjolt::SetError(ZJOLT_RESULT_BAD_FORMAT,
                           "trailing bytes after the scene");
  }

  // `result` holds the only reference and drops it at scope exit, so this is
  // the same AddRef-once compensation Finish() makes in zjolt_shape.cpp --
  // NOT zjolt::Own's, which answers for a count that starts at zero.
  JPH::PhysicsScene *restored = result.Get();
  zjolt::HostRetain(restored);
  *out = zjolt::ToC(restored);
  return ZJOLT_RESULT_OK;
}

//===----------------------------------------------------------------------===//
// The stream form
//
// Jolt's own payload behind the twelve-byte header
// zjolt::WriteStreamHeader/ReadStreamHeader write, not zjoltSceneSave's 32-byte
// container (@see ZJoltStream in zjolt_core.h). Restoring a shape here goes
// through the same Shape::sRestoreFromBinaryState path as
// zjoltShapeRestoreStream, with the same checks on what was read.
//===----------------------------------------------------------------------===//

namespace {
constexpr uint8_t kStreamMagic[4] = {'Z', 'S', 'S', 'C'};
}  // namespace

ZJoltResult zjoltSceneSaveStream(const ZJoltScene *scene,
                                 const ZJoltStream *stream) {
  ZJOLT_ENTER();
  if (!zjolt::Present(scene, stream)) return ZJOLT_RESULT_INVALID_ARGUMENT;
  if (!zjolt::StreamCanWrite(stream)) {
    return zjolt::SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                           "stream needs write and is_failed to save through");
  }

  const JPH::PhysicsScene *jolt = zjolt::ToJolt(scene);
  const ZJoltResult valid = ValidateSavable(*jolt);
  if (valid != ZJOLT_RESULT_OK) return valid;

  zjolt::HostStream host(*stream);
  zjolt::WriteStreamHeader(host, kStreamMagic);
  jolt->SaveBinaryState(host, /*inSaveShapes=*/true, /*inSaveGroupFilter=*/false);

  if (host.IsFailed()) {
    return zjolt::SetError(ZJOLT_RESULT_IO_ERROR,
                           "the stream failed while writing the scene");
  }
  return ZJOLT_RESULT_OK;
}

ZJoltResult zjoltSceneRestoreStream(const ZJoltStream *stream,
                                    ZJoltScene **out) {
  ZJOLT_ENTER(out);
  if (!zjolt::Present(stream, out)) return ZJOLT_RESULT_INVALID_ARGUMENT;
  if (!zjolt::StreamCanRead(stream)) {
    return zjolt::SetError(
        ZJOLT_RESULT_INVALID_ARGUMENT,
        "stream needs read, is_eof and is_failed to restore through");
  }

  zjolt::HostStream host(*stream);
  const ZJoltResult header = zjolt::ReadStreamHeader(
      host, kStreamMagic, "not a scene saved by zjoltSceneSaveStream");
  if (header != ZJOLT_RESULT_OK) return header;

  JPH::PhysicsScene::PhysicsSceneResult result =
      JPH::PhysicsScene::sRestoreFromBinaryState(host);

  if (result.HasError()) {
    return zjolt::SetError(ZJOLT_RESULT_BAD_FORMAT, result.GetError().c_str());
  }
  if (host.IsFailed()) {
    return zjolt::SetError(ZJOLT_RESULT_IO_ERROR,
                           "the stream failed while reading the scene");
  }
  if (!result.IsValid() || host.IsEOF()) {
    return zjolt::SetError(ZJOLT_RESULT_BAD_FORMAT,
                           "the stream ended before the scene did");
  }

  JPH::PhysicsScene *restored = result.Get();
  zjolt::HostRetain(restored);
  *out = zjolt::ToC(restored);
  return ZJOLT_RESULT_OK;
}

//===----------------------------------------------------------------------===//
// Jolt's own object stream
//===----------------------------------------------------------------------===//

ZJoltResult zjoltSceneSaveObjectStream(const ZJoltScene *scene,
                                       ZJoltObjectStreamFormat format,
                                       const ZJoltStream *stream) {
  ZJOLT_ENTER();
  // Converted here, at the entry point that receives it from the host — see
  // zjolt::RawEnum in zjolt_internal.h.
  const int32_t raw_format = zjolt::RawEnum(format);
  if (!zjolt::Present(scene, stream)) return ZJOLT_RESULT_INVALID_ARGUMENT;
  if (!zjolt::StreamCanWrite(stream)) {
    return zjolt::SetError(ZJOLT_RESULT_INVALID_ARGUMENT,
                           "stream needs write and is_failed to save through");
  }
#ifdef JPH_OBJECT_STREAM
  const JPH::PhysicsScene *jolt = zjolt::ToJolt(scene);
  const ZJoltResult valid = ValidateSavable(*jolt);
  if (valid != ZJOLT_RESULT_OK) return valid;

  zjolt::ObjectStreamOStream out(*stream);
  const JPH::ObjectStream::EStreamType type =
      raw_format == ZJOLT_OBJECT_STREAM_FORMAT_TEXT
          ? JPH::ObjectStream::EStreamType::Text
          : JPH::ObjectStream::EStreamType::Binary;
  const bool ok = JPH::ObjectStreamOut::sWriteObject(out, type, *jolt);

  if (out.StreamFailed()) {
    return zjolt::SetError(ZJOLT_RESULT_IO_ERROR,
                           "the stream failed while writing the scene");
  }
  if (!ok) {
    return zjolt::SetError(
        ZJOLT_RESULT_BAD_FORMAT,
        "Jolt's object stream could not write this scene");
  }
  return ZJOLT_RESULT_OK;
#else
  return ZJOLT_RESULT_UNSUPPORTED;
#endif
}

ZJoltResult zjoltSceneRestoreObjectStream(const ZJoltStream *stream,
                                          ZJoltScene **out) {
  ZJOLT_ENTER(out);
  if (!zjolt::Present(stream, out)) return ZJOLT_RESULT_INVALID_ARGUMENT;
  if (!zjolt::StreamCanRead(stream)) {
    return zjolt::SetError(
        ZJOLT_RESULT_INVALID_ARGUMENT,
        "stream needs read, is_eof and is_failed to restore through");
  }
#ifdef JPH_OBJECT_STREAM
  zjolt::ObjectStreamIStream in(*stream);
  JPH::PhysicsScene *scene = nullptr;
  const bool ok = JPH::ObjectStreamIn::sReadObject(in, scene);

  if (in.StreamFailed()) {
    delete scene;
    return zjolt::SetError(ZJOLT_RESULT_IO_ERROR,
                           "the stream failed while reading the scene");
  }
  if (!ok || scene == nullptr) {
    delete scene;
    return zjolt::SetError(
        ZJOLT_RESULT_BAD_FORMAT,
        "not a scene Jolt's object stream can read");
  }

  // sReadObject's raw-pointer overload hands back a freshly constructed
  // object nobody has referenced yet -- refcount zero, the arithmetic
  // zjolt::Own answers for, NOT the AddRef-once compensation
  // zjoltSceneRestore makes for a Ref<> that is about to drop its own
  // reference at scope exit. There is no such Ref<> here.
  *out = zjolt::ToC(zjolt::Own(scene));
  return ZJOLT_RESULT_OK;
#else
  return ZJOLT_RESULT_UNSUPPORTED;
#endif
}

}  // extern "C"
