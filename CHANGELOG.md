# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project
adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html); before
1.0 the minor is the breaking one. An entry names what changed at the C ABI, at
the Zig API or in what the build guarantees.

## [Unreleased]

## [0.4.0] - 2027-01-02

### Breaking

- `BodyInterface.add`, `BodyInterface.activate`, `RigidCharacter.activate`,
  `RigidCharacter.addToPhysicsSystem`, `Ragdoll.activate` and
  `Ragdoll.addToPhysicsSystem` return an error: write `try` before them. A body
  that is gone is `error.BodyNotFound`; one that is added twice, or activated
  before it is added, is `error.InvalidArgument`. In C,
  `c.body.zjoltBodyAdd`, `c.body.zjoltBodyActivate`,
  `c.character.zjoltRigidCharacterActivate`,
  `c.character.zjoltRigidCharacterAddToPhysicsSystem`,
  `c.ragdoll.zjoltRagdollActivate` and
  `c.ragdoll.zjoltRagdollAddToPhysicsSystem` return a `ZJoltResult`.
- `BodyInterface.moveKinematic` and `BodyInterface.setMotionType` return an
  error: write `try`. Moving a static body, or for a time that is not above
  zero, is `error.InvalidArgument`. So is a motion for a body that can never
  move; make it with `allow_dynamic_or_kinematic`. In C,
  `c.body.zjoltBodyMoveKinematic` and `c.body.zjoltBodySetMotionType` return a
  `ZJoltResult`.
- `BodyInterface.setObjectLayer` and `RigidCharacter.setLayer` return an error:
  write `try`. An object layer that the host's table gives no broad-phase layer
  is `error.InvalidArgument`, here and where a body, a soft body, a character, a
  ragdoll or the bodies of a scene are made. In C,
  `c.body.zjoltBodySetObjectLayer` and `c.character.zjoltRigidCharacterSetLayer`
  return a `ZJoltResult`.
- `BodyInterface.setShape` and `BodyInterface.notifyShapeChanged` return an
  error: write `try`. A shape without a mass, as a mesh, a height field and a
  plane are, is `error.InvalidArgument` when the body is to take its mass from
  it. In C, `c.body.zjoltBodySetShape` and `c.body.zjoltBodyNotifyShapeChanged`
  return a `ZJoltResult`.
- A dynamic or kinematic body of a shape without a mass is refused. Give
  `override_mass_properties` and `mass`, or make it static. A descriptor with a
  number the simulation cannot use, as a NaN or a velocity above the body's own
  maximum, is refused too, as one restored from a file always was.
- A soft body is refused when its settings have no vertex, or when `optimize`
  was not called after the last constraint. Call it once at the end.
- `Ragdoll.driveToPoseUsingMotors` and
  `Ragdoll.driveToPoseUsingMotorsWithVelocity` take `lock_bodies` as their last
  argument, as every other call on a ragdoll does: write `true`, or `false` in a
  step listener. They lock the bodies they wake. In C,
  `c.ragdoll.zjoltRagdollDriveToPoseUsingMotors` and
  `c.ragdoll.zjoltRagdollDriveToPoseUsingMotorsWithVelocity` do.
- `Ragdoll.setGroupId` returns an error: write `try`. In C,
  `c.ragdoll.zjoltRagdollSetGroupId` returns a `ZJoltResult`.
- A ragdoll is not driven to a pose in a time that is not above zero, with a
  part that is static, with motors when a joint is neither a swing-twist nor a
  hinge, or with motors before
  `RagdollSettings.calculateBodyIndexToConstraintIndex`: each is
  `error.InvalidArgument`.
- A call from a callback of a step that changes the system of that step is
  `error.InvalidArgument`, or does nothing where it returns no error. It waited
  for ever, or changed what the step was working on. Note what is to be done,
  and do it after `step`. `PhysicsSystem.lockRead` and its like give no body
  there; `PhysicsSystem.tryGetBodyNoLock` does.
- `PhysicsSystem.step` is `error.InvalidArgument` while another thread steps the
  same system. Step it from one thread at a time. So are `State.restore` and
  `State.restoreStream` during a step, and a step during a restore: restore
  between two steps.
- `RagdollSettings.createRagdoll` takes a `GroupId`, as the rest of the package
  does: write `.init(1)` for `1`. So does
  `c.ragdoll.zjoltRagdollSettingsCreateRagdoll`; in C nothing changes.
- `Character.setCharacterVsCharacterCollision` takes the
  `CharacterVsCharacterCollision` itself: write `collision` for
  `collision.handle`, and `collider.collision()` for the handle of a
  `CharacterVsCharacterCollider`.
  `c.character.zjoltCharacterVsCharacterCollisionRemove` takes a character that
  is not `const`.
- `StepListener.attach` refuses a listener that is attached. Make one listener
  for each time it is to be called, or `detach` it first.
- `JobSystem.initThreadPool` and `JobSystem.initSingleThreaded` refuse a
  `max_jobs` that no step fits in, and a step that does not get its jobs and a
  barrier is `error.InvalidArgument`. Every collision step takes jobs of its own
  until the last one is done. Give `max_barriers` of at least the number of
  worlds that step at the same time; the README says how many jobs they take.
- `PhysicsSystem.init` refuses a `temp_allocator_size` of 4 GiB or more, which
  was cut to 32 bits, and a `max_body_pairs` above Jolt's limit.
- `Character.init` is an error when its inner body cannot be made: the id is
  taken, the world is full, or the shape has no mass.
- `State.restoreBodyState` refuses a body that is not added. Add it first.
- A shape, a compound's child and a height sample with a number that is not
  finite is `error.InvalidArgument`. So is a scale that `Shape.isValidScale`
  refuses, in `Shape.initScaled`, in a query and in `TransformedShape.init`:
  `Shape.makeScaleValid` has the nearest that is taken. A compound cannot be
  given a child that is the compound itself, or that holds it.
- What could be saved and not restored is refused when it is made, or when it is
  saved. A size, a position or a joint's anchor beyond 1e12, two axes of a joint
  that are not at a right angle to within 0.001, a limit of a slider, a six-DOF
  joint or a motor that is infinite, and a friction of a joint below zero are
  `error.InvalidArgument`: write `std.math.floatMax(f32)` for no limit.
  `Scene.addConstraint`, `Scene.captureFrom` and
  `Constraint.constraintSettings` are `error.Unsupported` for a path and a
  custom constraint. `Scene.save` is an error for a world with a body at NaN.
- Saved shapes, scenes, states and grooms of an earlier version are refused. The
  checksum now covers the whole of what follows it, where a damaged mask or flag
  of a state passed. Save them again.

### Added

- At the root: `MultiLock`, `SimulationStats`, `StateCharacters`,
  `contactBody1`, `contactBody2`, `contactValidateFace1`,
  `contactValidateFace2`, `simCollideEarlyOutFraction`,
  `simCollidePositiveEarlyOutFraction`, `simCollideShouldEarlyOut`,
  `resetSimCollideEarlyOutFraction`, `updateSimCollideEarlyOutFraction` and
  `forceSimCollideEarlyOut`.
- `CharacterVsCharacterCollider.collision`.

### Fixed

- `-Dcross_platform_deterministic` holds between a processor with a fused
  multiply-add and one without, where the same pile ended in two states: Clang
  fused what Jolt keeps apart. No build lets it any more, so on a processor that
  has the instruction a simulation may step on otherwise than in 0.3.0, with the
  option or without it. Record replays and expected positions again. Two x86-64
  processors are compared; ARM is not.
- `SwingTwistConstraintPart` takes its sines from Jolt, as the C++ it follows
  does, and not from the C library, which differs between platforms.
- A call with the id of a body that is gone no longer reaches the body that has
  its slot now, and none of them writes through a freed pointer. Destroying and
  removing what is gone, and setting a property of it, do nothing.
- A force, an impulse or a velocity on a body that is not added yet is kept
  until it is, without waking it. A joint does nothing while one of its bodies
  is out of the simulation.
- What only a rigid or a moving body can do no longer crashes on a soft or a
  static one: it does nothing, or is an error where the call has one.
- A ragdoll part takes every field of its `BodyDesc`. Several were dropped.
- Several threads may prepare batches at the same time, as the docs say. A
  staged body can be changed and destroyed, also while another thread prepares
  it, and a batch that names a body twice is refused and changes nothing.
- `Batch.unassignIds` that fails leaves every body with its id, where it lost
  them.
- A second `init`, which is refused, no longer replaces the allocator of the
  first.
- A wheeled vehicle without a differential, the default, steps in a build with
  assertions.
- More worlds on one job system than it has barriers for are an error, where
  they could wait for ever.
- A host's job system may run a job where it is queued, as its description says,
  also when it runs several at once: the job waits for the one that queued it,
  and the thread that steps runs it. It ran in the middle of the other, which an
  assertion of Jolt stops.
- A `max_jobs` that is not a power of two is rounded up to one. Jolt mixed the
  jobs of such a job system up.
- A character that is destroyed leaves the collision lists it is in, and a list
  that is destroyed leaves its characters.
- A rigid character can be destroyed while it is added, and it and a ragdoll
  after one of their bodies was destroyed by its id. Every other call on them
  says then that the body is gone, where several read a freed one.
- A ragdoll is not added while one of its joints is in the world, which put the
  joint in twice.
- A joint whose body is destroyed stays in the world and does nothing, where the
  next step read the freed body. Adding or waking it is `error.BodyNotFound`, as
  is `Scene.captureFrom` of a world that has one.
- `StepListener.detach` of a listener that is attached to another system leaves
  it attached.
- An assertion that trips with no `assert_failed` hook prints itself, its file
  and its line to stderr before the process ends.
- Memory that runs out inside Jolt stops the process with a line to `trace`,
  where most failures were a write through null.
- Adding and removing a constraint takes constant time. With 8000 of them each
  took 73 us. Jolt no longer copies its list of them at every one that is added.
- The mass of a new body is computed once, and not once more to check it.
- The sine and cosine of an angle from 2^23 radians stay within one, where they
  grew up to infinity; such an angle counts as zero. A joint anchored very far
  from its body turned the body by one, and it ended at NaN.
- A body that overflowed to NaN no longer hides healthy ones from queries and
  collisions, in any build. Of a row of 16 boxes with the first at NaN, a ray
  missed two others. Where assertions are on and `assert_failed` lets those on a
  NaN pass, building the broad phase aborted too. Put back to finite numbers, the
  body is found and collides again.
- A scene that was saved can be loaded. One with a body that only turns, as a
  turret or a door is when its `allowed_dofs` have no translation, was refused
  when it was restored, and so were the joints and shapes that are refused when
  they are made now.
- A fraction of a path from 2^31 is clamped or wrapped like any other. A looping
  path read outside its points with one.
- A body that only turns is refused when its inertia is given as zero, which
  left it nothing to move along and stopped at an assertion.

### Changed

- aegis 0.7.0, shakedown 0.11.2, retrofit 0.3.0 and preflight 0.29.0.

## [0.3.0] - 2026-12-27

### Breaking

- Zig 0.17.1 is required.
- Jolt is 5.7.0, from 5.6.0. Saved shapes, scenes, states and grooms of an
  earlier build are refused, as with every change of Jolt.
  `PhysicsSettings.deterministic_simulation` is gone.
  `Queries.estimateCollisionResponse` takes a `ContactSettings` where it took a
  friction and a restitution, and `CollisionEstimationResult` has one
  `friction_impulse` vector where it had `CollisionEstimationResult.tangent1`,
  `CollisionEstimationResult.tangent2`,
  `CollisionEstimationResult.friction_impulse1` and
  `CollisionEstimationResult.friction_impulse2`.
- The fields after the removed ones have moved, so a C program has to be
  rebuilt against the new header:
  `CollisionEstimationResult.angular_friction_impulse`,
  `CollisionEstimationResult.num_contact_impulses`,
  `CollisionEstimationResult.contact_impulses`,
  `PhysicsSettings.constraint_warm_start`,
  `PhysicsSettings.use_body_pair_contact_cache`,
  `PhysicsSettings.use_manifold_reduction`,
  `PhysicsSettings.use_large_island_splitter`,
  `PhysicsSettings.allow_sleeping`, `PhysicsSettings.check_active_edges`,
  `c.query.CollisionEstimationResult.angular_friction_impulse`,
  `c.query.CollisionEstimationResult.num_contact_impulses`,
  `c.query.CollisionEstimationResult.contact_impulses`,
  `c.system.PhysicsSettings.constraint_warm_start`,
  `c.system.PhysicsSettings.use_body_pair_contact_cache`,
  `c.system.PhysicsSettings.use_manifold_reduction`,
  `c.system.PhysicsSettings.use_large_island_splitter`,
  `c.system.PhysicsSettings.allow_sleeping`,
  `c.system.PhysicsSettings.check_active_edges`.
- Ids are distinct types, enums over `u32`, so one kind cannot be passed for
  another; `GroupId.init(7)` and its like make one from a number. The "none"
  values are members: `SubShapeId.empty` for `sub_shape_id_empty` and
  `empty_sub_shape_id`, `CharacterId.invalid` for `invalid_character_id`,
  `GroupId.invalid` and `SubGroupId.invalid` for `collision_group_invalid`. In
  C they are typedefs, and `ZJOLT_GROUP_ID_INVALID` and
  `ZJOLT_SUB_GROUP_ID_INVALID` replace `ZJOLT_COLLISION_GROUP_INVALID`.
- `SubShapeId` is in `BodyInterface.getMaterial`, `CastConvexVsTriangles.cast`,
  `CastSphereVsTriangles.cast`, `Character.groundSubShapeId`,
  `CharacterBase.groundSubShapeId`, `CharacterCollisionHit.sub_shape_id`,
  `CharacterContact.sub_shape_id_b`, `CollideConvexVsTriangles.collide`,
  `CollideConvexVsTriangles.init`, `CollidePointHit.sub_shape_id`,
  `CollideShapeHit.sub_shape_id`, `CollideSphereVsTriangles.collide`,
  `CollideSphereVsTriangles.init`, `CombineInfo.sub_shape_id1`,
  `CombineInfo.sub_shape_id2`, `ContactManifold.sub_shape_id1`,
  `ContactManifold.sub_shape_id2`, `ContactValidateInfo.sub_shape_id1`,
  `ContactValidateInfo.sub_shape_id2`, `CustomShapeCallbacks.cast_ray_closest`,
  `CustomShapeCallbacks.collide_point`, `CustomShapeCallbacks.get_material`,
  `CustomShapeCallbacks.sub_shape_user_data`,
  `CustomShapeCallbacks.supporting_face`,
  `CustomShapeCallbacks.surface_normal`, `CustomShapeChild.sub_shape_id`,
  `CustomShapeRayHit.sub_shape_id`, `QueryShapeFilter.should_collide`,
  `RayCastHit.sub_shape_id`, `RigidCharacter.groundSubShapeId`,
  `Shape.heightFieldProjectOntoSurface`,
  `Shape.heightFieldSubShapeCoordinates`, `Shape.isSubShapeIDValid`,
  `Shape.leafShape`, `Shape.material`, `Shape.meshMaterialIndex`,
  `Shape.meshTriangleUserData`, `Shape.subShapeIDFromIndex`,
  `Shape.subShapeIndexFromID`, `Shape.supportingFace`, `Shape.surfaceNormal`,
  `ShapeCastHit.sub_shape_id`, `SimCollideHit.sub_shape_id1`,
  `SimCollideHit.sub_shape_id2`, `SimShapeFilter.should_collide`,
  `SubShapeIdPair.sub_shape_id1`, `SubShapeIdPair.sub_shape_id2`,
  `TransformedShape.material`, `TransformedShape.subShapeUserData`,
  `TransformedShape.supportingFace`,
  `TransformedShape.worldSpaceSurfaceNormal`,
  `VehicleCombineFrictionCallback.combine`,
  `VehicleConstraint.wheelContactSubShapeId`,
  `VehicleGroundContact.sub_shape_id`, `SubShapeIdCreator.id`,
  `getSoftBodyFaceIndex`, `popSubShapeId`.
- `CharacterId` is in `Character.hasCollidedWithCharacter`, `Character.id`,
  `CharacterCollisionHit.character_id`, `CharacterContact.character_id_b`,
  `RigidCharacter.id`.
- `GroupId` and `SubGroupId` are in `CollisionGroup.group_id`,
  `Ragdoll.setGroupId`, `CollisionGroup.sub_group_id`,
  `GroupFilter.disableCollision`, `GroupFilter.enableCollision`,
  `GroupFilter.isCollisionEnabled`, `GroupFilter.CustomCallbacks.can_collide`.
- `AnimatedJointIndex` is in `SkeletalAnimation.addAnimatedJoint`,
  `SkeletalAnimation.addKeyframe`, `SkeletalAnimation.animatedJointName`,
  `SkeletalAnimation.keyframe`, `SkeletalAnimation.keyframeCount`, and
  `SkeletonMapperChainIndex` in `SkeletonMapper.chainJointCounts`,
  `SkeletonMapper.chainJointIndex1`, `SkeletonMapper.chainJointIndex2`.
- `State.Characters.characters` and `State.Characters.rigid` are slices of
  pointers to const.
- `Shape.subShapeTransformedShape` is `TransformedShape.initSubShape`, and its
  options, `Shape.SubShapeTransformedShapeOptions`,
  `Shape.SubShapeTransformedShapeOptions.position`,
  `Shape.SubShapeTransformedShapeOptions.rotation`,
  `Shape.SubShapeTransformedShapeOptions.scale`, are that function's.
- Two integers side by side that could be swapped are named or typed:
  `Constraint.buildIslands`, `SplitMasks.assignSplit` and
  `SplitMasks.assignToNonParallelSplit` take `ActiveBody`;
  `SkeletonMapper.Unmapped` has `joint` and `parent` for
  `SkeletonMapper.Unmapped.joint_index` and
  `SkeletonMapper.Unmapped.parent_joint_index`;
  `ConvexHullBuilder.determineMaxError` returns `face` and `point` as
  optionals.
- `reflect.profiler_enabled` no longer follows `-Dtrack_broadphase_stats`.
- `options.package_version` is `options.zjolt_version`, so that it is
  never the same file as another package's options, which one build refuses.
- The same changes in the raw bindings under `c`:
  `c.body.CollisionGroup.group_id`, `c.body.CollisionGroup.sub_group_id`,
  `c.body.SubShapeId`, `c.body.zjoltBodyGetMaterial`,
  `c.character.CastCharacterFn`,
  `c.character.CharacterCollisionHit.character_id`,
  `c.character.CharacterCollisionHit.sub_shape_id`,
  `c.character.CharacterContact.character_id_b`,
  `c.character.CharacterContact.sub_shape_id_b`,
  `c.character.CharacterContactListenerCallbacks.on_adjust_body_velocity`,
  `c.character.CharacterContactListenerCallbacks.on_character_contact_added`,
  `c.character.CharacterContactListenerCallbacks.on_character_contact_persisted`,
  `c.character.CharacterContactListenerCallbacks.on_character_contact_removed`,
  `c.character.CharacterContactListenerCallbacks.on_character_contact_solve`,
  `c.character.CharacterContactListenerCallbacks.on_character_contact_validate`,
  `c.character.CharacterContactListenerCallbacks.on_contact_added`,
  `c.character.CharacterContactListenerCallbacks.on_contact_persisted`,
  `c.character.CharacterContactListenerCallbacks.on_contact_removed`,
  `c.character.CharacterContactListenerCallbacks.on_contact_solve`,
  `c.character.CharacterContactListenerCallbacks.on_contact_validate`,
  `c.character.CharacterId`,
  `c.character.CharacterVsCharacterCollisionCallbacks.cast_character`,
  `c.character.CharacterVsCharacterCollisionCallbacks.collide_character`,
  `c.character.CollideCharacterFn`, `c.character.SubShapeId`,
  `c.character.character_id_invalid`,
  `c.character.zjoltCharacterGetGroundSubShapeId`,
  `c.character.zjoltCharacterGetId`,
  `c.character.zjoltCharacterHasCollidedWithCharacter`,
  `c.character.zjoltRigidCharacterGetGroundSubShapeId`,
  `c.character.zjoltRigidCharacterGetId`,
  `c.collision.ShapeFilter.should_collide`, `c.collision.SubShapeId`,
  `c.collision.zjoltCastConvexVsTrianglesCast`,
  `c.collision.zjoltCastSphereVsTrianglesCast`,
  `c.collision.zjoltCollideConvexVsTrianglesCollide`,
  `c.collision.zjoltCollideConvexVsTrianglesCreate`,
  `c.collision.zjoltCollideSphereVsTrianglesCollide`,
  `c.collision.zjoltCollideSphereVsTrianglesCreate`, `c.core.ShapeStats`,
  `c.core.ShapeStats.num_triangles`, `c.core.ShapeStats.size_bytes`,
  `c.core.SubShapeId`, `c.core.sub_shape_id_empty`, `c.core.zjoltLastError`,
  `c.core.zjoltResultName`, `c.customshape.CustomShapeChild.sub_shape_id`,
  `c.customshape.CustomShapeRayHit.sub_shape_id`,
  `c.customshape.ShapeCallbacks.cast_ray_closest`,
  `c.customshape.ShapeCallbacks.collide_point`,
  `c.customshape.ShapeCallbacks.get_material`,
  `c.customshape.ShapeCallbacks.sub_shape_user_data`,
  `c.customshape.ShapeCallbacks.supporting_face`,
  `c.customshape.ShapeCallbacks.surface_normal`, `c.customshape.SubShapeId`,
  `c.group.CollisionGroup.group_id`, `c.group.CollisionGroup.sub_group_id`,
  `c.group.CustomGroupFilter.can_collide`, `c.group.collision_group_invalid`,
  `c.group.zjoltGroupFilterTableDisableCollision`,
  `c.group.zjoltGroupFilterTableEnableCollision`,
  `c.group.zjoltGroupFilterTableIsCollisionEnabled`,
  `c.query.CollidePointHit.sub_shape_id`,
  `c.query.CollideShapeHit.sub_shape_id`, `c.query.CollisionEstimationResult`,
  `c.query.CollisionEstimationResult.friction_impulse1`,
  `c.query.CollisionEstimationResult.friction_impulse2`,
  `c.query.CollisionEstimationResult.tangent1`,
  `c.query.CollisionEstimationResult.tangent2`,
  `c.query.RayCastHit.sub_shape_id`, `c.query.ShapeCastHit.sub_shape_id`,
  `c.query.ShapeFilter.should_collide`, `c.query.SubShapeId`,
  `c.query.sub_shape_id_empty`, `c.query.zjoltEstimateCollisionResponse`,
  `c.ragdoll.SkeletonMapperUnmapped`,
  `c.ragdoll.SkeletonMapperUnmapped.joint_index`,
  `c.ragdoll.SkeletonMapperUnmapped.parent_joint_index`,
  `c.ragdoll.zjoltRagdollSetGroupId`,
  `c.ragdoll.zjoltSkeletalAnimationAddAnimatedJoint`,
  `c.ragdoll.zjoltSkeletalAnimationAddKeyframe`,
  `c.ragdoll.zjoltSkeletalAnimationGetAnimatedJointName`,
  `c.ragdoll.zjoltSkeletalAnimationGetKeyframe`,
  `c.ragdoll.zjoltSkeletalAnimationGetKeyframeCount`,
  `c.ragdoll.zjoltSkeletonMapperGetChainJointCounts`,
  `c.ragdoll.zjoltSkeletonMapperGetChainJointIndex1`,
  `c.ragdoll.zjoltSkeletonMapperGetChainJointIndex2`, `c.shape.SubShapeId`,
  `c.shape.sub_shape_id_empty`, `c.shape.zjoltShapeGetLeafShape`,
  `c.shape.zjoltShapeGetMaterial`, `c.shape.zjoltShapeGetSubShapeIDFromIndex`,
  `c.shape.zjoltShapeGetSubShapeIndexFromID`,
  `c.shape.zjoltShapeGetSubShapeTransformedShape`,
  `c.shape.zjoltShapeGetSupportingFace`, `c.shape.zjoltShapeGetSurfaceNormal`,
  `c.shape.zjoltShapeHeightFieldGetSubShapeCoordinates`,
  `c.shape.zjoltShapeHeightFieldProjectOntoSurface`,
  `c.shape.zjoltShapeIsSubShapeIDValid`,
  `c.shape.zjoltShapeMeshGetMaterialIndex`,
  `c.shape.zjoltShapeMeshGetTriangleUserData`,
  `c.shape.zjoltSubShapeIdCreatorGetID`, `c.shape.zjoltSubShapeIdPopID`,
  `c.softbody.CollisionGroup.group_id`,
  `c.softbody.CollisionGroup.sub_group_id`, `c.softbody.SubShapeId`,
  `c.softbody.zjoltSoftBodyGetFaceIndex`, `c.system.CombineInfo.sub_shape_id1`,
  `c.system.CombineInfo.sub_shape_id2`,
  `c.system.ContactManifold.sub_shape_id1`,
  `c.system.ContactManifold.sub_shape_id2`,
  `c.system.ContactValidateInfo.sub_shape_id1`,
  `c.system.ContactValidateInfo.sub_shape_id2`,
  `c.system.PhysicsSettings.deterministic_simulation`,
  `c.system.SimCollideHit.sub_shape_id1`,
  `c.system.SimCollideHit.sub_shape_id2`,
  `c.system.SimShapeFilter.should_collide`, `c.system.SubShapeId`,
  `c.system.SubShapeIdPair.sub_shape_id1`,
  `c.system.SubShapeIdPair.sub_shape_id2`,
  `c.transformed.CollidePointHit.sub_shape_id`,
  `c.transformed.CollideShapeHit.sub_shape_id`,
  `c.transformed.RayCastHit.sub_shape_id`,
  `c.transformed.ShapeCastHit.sub_shape_id`,
  `c.transformed.ShapeFilter.should_collide`, `c.transformed.SubShapeId`,
  `c.transformed.zjoltTransformedShapeGetMaterial`,
  `c.transformed.zjoltTransformedShapeGetSubShapeUserData`,
  `c.transformed.zjoltTransformedShapeGetSupportingFace`,
  `c.transformed.zjoltTransformedShapeGetWorldSpaceSurfaceNormal`,
  `c.vehicle.SubShapeId`, `c.vehicle.VehicleCombineFrictionCallback.combine`,
  `c.vehicle.VehicleGroundContact.sub_shape_id`,
  `c.vehicle.zjoltVehicleConstraintGetWheelContactSubShapeId`.

### Added

- `getSkinnedSoftBodyVertices` (`zjoltSoftBodyGetSkinnedVertices`): where a
  soft body's skinned vertices were put, with their normals.
- A mutable compound can have one child. Jolt 5.7 sizes its sub-shape id
  correctly on ARM, which 5.6 did not.
- `-Dsanitize_thread` compiles the C and C++ with ThreadSanitizer, for a
  program that is built with it. zjolt's own tests run so.
- A doc comment on every public name of the package.
- A bench of the step, a ray cast, a transform read and a rollback against the
  same work written in C++ against Jolt.

### Fixed

- Bytes that restore are checked. A crafted or damaged shape, scene, world or
  character state, constraint, soft body, animation or groom whose checksum
  matched could index past the end of an array, loop without end, allocate
  what a corrupt length asked for, or start the simulation from a NaN. Each is
  `error.BadFormat` now, by patches to Jolt that its own readers run.
- `SoftBodySharedSettings.restoreBinaryState` gave a body one material however
  many its faces named, an out-of-bounds read at the first contact. The list
  is as long as the faces need, each the default material.
- `StreamBufferReader` and `StreamRewindableBuffer` stay at the end of
  their bytes when read past it. A second such read indexed out of bounds.
- A step on a busy machine no longer stops at "No jobs available!". When the
  thread pool's workers got no time, jobs that were already done used up the
  pool. Without asserts the step waited until a worker ran.
- `-Dtrack_broadphase_stats` compiles without Jolt's profiler, and no longer
  turns it on.

### Changed

- The checksum of a saved buffer is computed eight bytes at a time, not one bit
  at a time. It was most of the time a rollback took.
- Jolt is a dependency pinned by hash, with the patches in `patches/jolt`
  applied by the build, where it was a copy in the package.
- Jolt compiles a part at a time, each from one source that includes the
  part's files, so the C library builds in less time. Its code is in sections,
  so a program still links only what it calls.

## [0.2.1] - 2026-09-04

### Fixed

- `zjoltInitWithConfig` reported out of memory with its own hooks still
  installed. It points `JPH::Trace` at zjolt's trace thunk — and, when the
  caller supplies an assert hook, `JPH::AssertFailed` at the assert thunk —
  before it allocates Jolt's type factory, and the failure there gave back
  only Jolt's allocator. A call that reported FAILED therefore left a thunk
  armed on Jolt's globals, still reading the `hooks_user` a caller is free to
  release the moment init says it never came up; the host allocator table was
  left recorded beside an allocator seam pointing back at Jolt's own; and a
  retry made it permanent, because the next successful init recorded that
  thunk as the trace function to restore, so `zjoltDeinit` reinstalled zjolt's
  thunk and Jolt never got its default back. The failure path and
  `zjoltDeinit` now share one rollback and so cannot drift apart. Held by a
  test that reaches the path with an allocator that refuses everything.

## [0.2.0] - 2026-09-02

### C ABI — added

- `zjoltBodySetApplyGyroscopicForce`, `zjoltBodySetCollideKinematicVsNonDynamic`
  and `zjoltBodySetEnhancedInternalEdgeRemoval`. The first two had getters and
  no setter, so they could only ever return Jolt's default.
- `zjoltBodySetNumVelocityStepsOverride` / `zjoltBodyGetNumVelocityStepsOverride`
  and the position-steps pair.
- `zjoltShapeHeightFieldGetMaterials` and `zjoltShapeHeightFieldSetMaterials`.
  A height field's quad materials could be set once at creation and never read
  or changed, while `HeightFieldShape` supports both — a crater could be dug
  into terrain but never scorched.
- `zjoltPhysicsSystemGetConstraints`, the enumeration behind
  `zjoltPhysicsSystemGetNumConstraints`. `PhysicsSystem::GetConstraints` had
  no crossing at all, so the count was the only thing a caller could learn
  about a system's joints.
- `zjoltVehicleConstraintSetEngineDesc` and
  `zjoltVehicleConstraintSetTransmissionDesc`: the writable half of the two
  getters. Without them `zjoltVehicleConstraintEngineClampRPM` had no reachable
  purpose.
- `zjoltRagdollSettingsSetPartConstraint` / `GetPartConstraint`,
  `zjoltRagdollSettingsAddAdditionalConstraint`,
  `zjoltRagdollSettingsGetNumAdditionalConstraints` and
  `GetAdditionalConstraint`. A ragdoll part's joint could only ever be the
  swing-twist `ZJoltRagdollConstraintDesc` describes, and
  `RagdollSettings::mAdditionalConstraints` — the field that joins two parts
  that are not parent and child — had no crossing at all.
- `zjoltRagdollSetLinearAndAngularVelocity`, `zjoltRagdollSetLinearVelocity`,
  `zjoltRagdollAddLinearVelocity` and `zjoltRagdollAddImpulse`. Moving a whole
  ragdoll meant walking its body ids and calling the body interface per part.
- `zjoltSoftBodySharedSettingsOptimizeWithRemap` and
  `zjoltSoftBodySharedSettingsGetRemapCounts`. `Optimize` reorders every
  constraint list, and Jolt's `OptimizationResults` — the seven index maps
  that say where each one went — was discarded, so any index a caller had
  recorded named a different constraint afterwards with nothing to say so.
- `zjoltSoftBodySharedSettingsSaveBinaryState` / `RestoreBinaryState` and
  `SaveWithMaterials` / `RestoreWithMaterials`. A soft body's topology could
  only be saved inside a whole scene.
- `zjoltSkeletonPoseGetJointMatrices` and `zjoltSkeletonPoseSetJointMatrices`.
  The model-space matrices were computed and consumed inside the ABI and never
  readable, so a pose produced outside Jolt had no way in and a pose Jolt
  computed had no way out.
- `zjoltCpuFeatures` and the `ZJoltCpuFeature` flags, one per Jolt
  `JPH_USE_*` macro. Which instruction set Jolt's vector paths were compiled
  for was unknowable from outside the library, and a default Zig target
  resolves to a baseline CPU model, so a build could be running the SSE2
  paths with nothing able to say so.
- `zjoltGroupFilterCustomCreate`, `zjoltGroupFilterIsTable` and the
  `ZJoltCustomGroupFilter` callback. `JPH::GroupFilter` is an abstract base a
  game subclasses and `GroupFilterTable` is the one implementation Jolt ships;
  only the table crossed, so a collision rule that is not a bit table — a team
  id, a hit mask, state the host keeps elsewhere — had no crossing at all.
  The three `zjoltGroupFilterTable*` entry points refuse a callback filter
  with a message naming the entry point that made it, and
  `zjoltGroupFilterGetNumSubGroups` reports 0 for one.

- `zjoltSkeletonAddJointWithParentName` and
  `zjoltSkeletonCalculateParentJointIndices`, the second `Skeleton::AddJoint`
  overload and the pass that resolves what it records. Only the indexed form
  crossed, so a host importing a skeleton whose file stores parents BY NAME
  had to resolve them itself, and `CalculateParentJointIndices` reached the
  ABI through nothing at all.
- `ZJOLT_MAX_FACE_VERTICES`, Jolt's own cap on a contact face
  (`CollideShapeResult::Face` is `StaticArray<Vec3, 32>`).
- `zjoltSimCollideCollectorGetEarlyOutFraction`,
  `GetPositiveEarlyOutFraction`, `ResetEarlyOutFraction`,
  `UpdateEarlyOutFraction`, `ForceEarlyOut` and `ShouldEarlyOut`. A
  `ZJoltSimCollideFn` is handed the one `JPH::CollisionCollector` that crosses
  this ABI and could only add hits to it: the float every collision routine
  reads to skip work it cannot beat was unreachable, so a hook could not say
  "I already have a contact this deep" before delegating to
  `zjoltSimCollideDefault`. `Update` refuses a value that widens rather than
  narrows -- Jolt asserts on that -- and `Reset` is the entry point for a seed
  that goes either way.

### C ABI — changed

- `zjoltPhysicsSystemStep` takes a `const ZJoltTempAllocator *` before the job
  system, as `PhysicsSystem::Update` does. NULL keeps the allocator the system
  was created with; anything else serves that one step, so a host can hand the
  simulation a frame arena it resets afterwards. Both are per-call arguments
  in Jolt, and this ABI passed one per call and bound the other at creation.
- `ZJoltCollideShapeHit` and `ZJoltShapeCastHit` carry `face_on_1`,
  `face_on_1_count`, `face_on_2` and `face_on_2_count`. `collect_faces_mode`
  was settable on every overlap and cast, cost the work on every hit, and had
  nowhere to deliver a face; the header said as much. The callback forms
  deliver one now, borrowed for the callback; the forms that outlive Jolt's
  result force NO_FACES rather than pay for a face they must discard.
- `ZJOLT_CONSTRAINT_SUB_TYPE_OTHER` is replaced by
  `ZJOLT_CONSTRAINT_SUB_TYPE_NONE` (0, a NULL handle),
  `ZJOLT_CONSTRAINT_SUB_TYPE_VEHICLE` (14) and
  `ZJOLT_CONSTRAINT_SUB_TYPE_USER_DEFINED` (15). Zero stood for both "not a
  constraint" and "a kind this ABI does not name", so a vehicle -- which this
  library builds -- was indistinguishable from nothing at all. Values 1..13
  are untouched.
- `zjoltShapeCreateMesh` and `zjoltShapeCreateHeightField` build from
  `ZJoltMeshShapeDesc` and `ZJoltHeightFieldShapeDesc`, passed by const
  pointer and initialised by `zjoltMeshShapeDescInit` /
  `zjoltHeightFieldShapeDescInit` — the pattern `ZJoltBodyDesc` set. The two
  had grown to 12- and 14-parameter positional calls, where two transposed
  counts still compile and misread every argument after them; a desc names
  every field at its call site and gives the defaults one home. The height
  field's `offset` and `scale` cross by value in the desc, and a zeroed desc
  is not a default one: the init functions write the defaults zero cannot
  spell. `materials_capacity` (Jolt's `mMaterialsCapacity`) is a field of
  the height-field desc; without it the material list a repaint grows is
  reallocated under any query running in parallel.
- `zjoltShapeHeightFieldSetHeights` takes
  `active_edge_cos_threshold_angle` before `heights` and `stride`:
  everything steering the repaint — the block, then how its edges rebuild —
  precedes the samples it consumes.
- `zjoltPhysicsSystemGetNumActiveBodies`, `zjoltPhysicsSystemGetActiveBodies`
  and `zjoltPhysicsSystemGetActiveBodiesUnsafe` take a `ZJoltBodyType`. All
  three passed `JPH::EBodyType::RigidBody` unconditionally, so a system's soft
  bodies were unreachable through every active-body query this ABI had.

- `ZJoltCharacterDesc` gained `min_time_remaining` and
  `inner_body_id_override`. `CharacterVirtualSettings` has both; without the
  first the solver's early-out could not be tuned, and without the second a
  character's inner body took a generated id, so a rebuilt world handed the
  same character a different one — the thing a replay compares against.
- `ZJoltBodyDesc` gained six fields, in Jolt's own order:
  `apply_gyroscopic_force`, `collide_kinematic_vs_non_dynamic`,
  `use_manifold_reduction`, `enhanced_internal_edge_removal`,
  `num_velocity_steps_override`, `num_position_steps_override`. Together with
  `mass_properties_override`, which every path silently dropped, seven
  `BodyCreationSettings` settings were unreachable through this ABI.
- `ZJoltShapeFilter.should_collide` takes `const ZJoltShape *shape` and
  `const ZJoltShape *query_shape` beside the two sub-shape ids, mirroring
  `ZJoltSimShapeFilter`, which already carried both. The filter was handed a
  body id and two opaque ids, so it could not decide on the shape's own type,
  user data or material — the questions a SHAPE filter exists to answer, as
  opposed to the body filter one level above it. `query_shape` is NULL for a
  query with no shape of its own: a ray, a point.
- `zjoltShapeCreateSphere` and its siblings are unchanged; `BINDING.md`'s
  walk-through, which described a three-parameter version of it, is now a
  verbatim excerpt checked by `ci/check-examples.sh`.

### Zig API

- `BodyDesc` carries the same six new fields, and crosses to the C descriptor
  by field NAME rather than by a hand-kept list. A field on one side and not
  the other is now a compile error in both directions.
- `BodyInterface` gained `setApplyGyroscopicForce`,
  `setCollideKinematicVsNonDynamic`, `setEnhancedInternalEdgeRemoval`, and the
  two step-override pairs.
- `VehicleConstraint` gained `setEngineDesc` and `setTransmissionDesc`.
- `Shape.heightFieldMaterials` and `Shape.heightFieldSetMaterials`, and
  `HeightFieldOptions.materials_capacity`.
- `PhysicsSystem.numActiveBodies`, `countActiveBodies`, `getActiveBodies` and
  `getActiveBodiesUnsafe` take a `BodyType`, mirroring the C change.
- `Character.Options` carries `min_time_remaining` and
  `inner_body_id_override`. Both `Character.Options` and
  `RigidCharacter.Options` now cross to their C descriptor by field NAME, the
  way `BodyDesc` already did; the shared `descriptor.zig` is the one home for
  that rule, and a field on one side and not the other is a compile error.
- `zjolt.system.simCollideEarlyOutFraction`,
  `simCollidePositiveEarlyOutFraction`, `resetSimCollideEarlyOutFraction`,
  `updateSimCollideEarlyOutFraction`, `forceSimCollideEarlyOut` and
  `simCollideShouldEarlyOut`, beside `addSimCollideHit` and
  `simCollideDefault` -- the collector a `collide` hook is given is steerable
  now, not just addable to.
- `zjolt.constraintList` fills a caller's buffer with every constraint in a
  system, each holding a reference of its own.
- `RagdollSettings.setPartConstraint`, `partConstraint`,
  `addAdditionalConstraint`, `additionalConstraintCount` and
  `additionalConstraint`, the last returning a `RagdollAdditionalConstraint`.
  Settings that are not a two-body kind are refused with
  `error.InvalidArgument` rather than cast.
- `Ragdoll.setLinearAndAngularVelocity`, `setLinearVelocity`,
  `addLinearVelocity` and `addImpulse`.
- `SoftBodySharedSettings.optimizeWithRemap`, `remapCounts`,
  `saveBinaryState`, `restoreBinaryState`, `saveWithMaterials` and
  `restoreWithMaterials`.
- `SkeletonPose.getJointMatrices` and `setJointMatrices`.
- `zjolt.cpuFeatures()` returns a `CpuFeatures` flag struct. A test holds it
  to Jolt's own implication order — AVX2 arrives with AVX, SSE4_2, SSE4_1,
  F16C, LZCNT, TZCNT and FMADD — so a report that had come loose from the
  macros Jolt compiled with fails the build.
- `GroupFilter.initCustom` takes a `can_collide` callback and `isTable` says
  which kind a filter is. The three table methods return
  `error.InvalidArgument` on a callback filter rather than casting it.
- A `QueryFilters.shape` callback receives both shape pointers, mirroring the
  C change; `zjolt.Shape{ .handle = ... }` reads either with the ordinary
  shape accessors for the duration of the call.
- `layersFromInstance` builds the same three layer tables from a live value
  rather than from a type, so a layer scheme read from data at run time is
  expressible. `layersFromType` is unchanged; both now reject a type missing
  one of the four required declarations with a `@compileError` naming it.

### Fixed

- `-Ddebug_renderer=true` did not compile. `PolyhedronSubmergedVolumeCalculator`
  takes a world origin as one more constructor parameter under
  `JPH_DEBUG_RENDERER`, and `ffi/zjolt_shape.cpp` passed the six it takes
  without it, so the whole library failed to build in a configuration the
  hosted workflow declares. It is passed as Jolt's own
  `JPH_IF_DEBUG_RENDERER(, ...)` now, zero being the origin this ABI carries.
  With the option on, ten tests that only run when Jolt collects debug-draw
  geometry execute for the first time: 500 of 503 rather than 490.
- `zjoltLiveHandleCount` counted no reference-counted object, so a shape,
  material, group filter, skeleton, animation, scene, path, soft body
  settings or job the host never released left the count at zero and
  `zjoltDeinit` tore the library down anyway -- and destroying that handle
  afterwards freed it through an allocator it was never allocated from.
  Every reference this ABI hands out is counted now, at one home
  (`zjolt::HostRetain` / `zjolt::HostRelease`), which is also the fix for
  `zjoltConstraintSettingsAddRef`: it moved Jolt's count and not this one
  while its `Release` moved both, so an AddRef/Release pair drove the total
  NEGATIVE, and a negative total reads as "nothing outstanding". A ragdoll
  and a skeleton mapper keep their own count and so keep moving on create
  and on the release that destroys them; `ci/check-refcounts.sh` is what now
  refuses a bare `AddRef` or `Release` in `ffi/`, and a pair whose two ends
  do not account the same way.
- Reading a `ZJoltBodyType` a host filled in was undefined behaviour. The
  three active-body entry points loaded the parameter as an enum, which
  aborts under UBSan for any value no enumerator names;
  `zjolt::ToJoltBodyType` takes the raw integer, as every other enum
  conversion in this ABI already did. `ci/run.sh`'s sanitizer arm was red.
- A hit filled into a caller's buffer carried stack garbage in any field the
  projector did not write: `HitStream::AddHit` left its hit
  default-initialised. It is value-initialised now.
- `hostStream` panicked on a zero-length read or write. An empty
  `JPH::Array`'s `data()` is NULL, and Jolt writes one per empty constraint
  list, so saving soft body shared settings through a host stream aborted in
  safe Zig before reaching the first field.
- The buffer-backed streams called `memcpy`/`memset` on the same zero-length
  writes: `CountingStreamOut::WriteBytes`, `MemoryCursorWrite` and
  `HostStream::ReadBytes`'s missing-callback path all passed Jolt's
  `(nullptr, 0)` straight through, which is undefined behaviour even at zero
  bytes — glibc's nonnull annotations abort on it. Saving a shape that
  serialises any empty array — a baked hair groom, a constraint-free soft
  body — crashed on Linux Debug. All three skip the zero-size case now;
  `ConstStreamIn::ReadBytes` and `MemoryCursorRead` already guarded it.

- `Skeleton.addJointWithParentName` and `Skeleton.calculateParentJointIndices`.
- `PhysicsSystem.stepWithTempAllocator`; `step` is it with no override.
- `CollideShapeHit.faceOn1`/`faceOn2` and the same pair on `ShapeCastHit`,
  each an empty slice when the query asked for no face or the form cannot
  carry one.
- `err.filled(buffer, count)` turns a two-call query's buffer and returned
  count into a slice, refusing a count larger than the buffer instead of
  slicing past it. Forty-five call sites did the slice by hand and trusted a
  number that had crossed the ABI.

### Zig API — allocation

- `Character.activeContactCount` and `Character.activeContacts(out)` read the
  active contact list without allocating. `getActiveContacts(allocator)` is
  now the convenience built on them rather than the only way to ask.

### Performance

- The Jolt allocator bridge asks the backing allocator to grow a block in
  place before falling back to allocate-copy-free. Every `reallocate` used to
  move the whole block, and Jolt reallocates its body list, its contact cache
  and every temporary collector.
- Value math is computed in Zig over `@Vector(4, f32)` instead of crossing the
  ABI once per operation: `Vec3.lerp`, `RVec3.lerp`, `Quat.multiply`,
  `conjugate`, `inverse`, `dot`, `isNormalized`, `normalize`, `lerp`,
  `rotateVector`, and `Mat44.multiply`, `transformPoint`, `transformDirection`
  and `inverseRotationTranslation`. A quaternion product measured 1.80–1.84
  ns/op through the entry point and 0.77–0.79 ns/op computed in Zig, four runs,
  ReleaseFast, x86_64-windows-gnu, 4096 independent operand pairs per pass so
  neither arm is a dependency chain. The C entry points are unchanged and every
  one is still exported; `src/vec_test.zig` compares the two answers.
- `Quat.rotateVector` computes in Zig only for a quaternion clearly inside the
  length tolerance and hands anything near the line to the C entry point, so a
  refusal is still the library's, with the library's message.

### Documentation, and what now holds it

- `ci/check-numbers.sh` recomputes every count a document states and fails when
  one disagrees with the tree. Four were wrong.
- `ci/check-examples.sh` proves every code example in `BINDING.md` is a
  verbatim excerpt of the file it names. All four panels of its walk-through
  were stale.
- `ci/counts.sh` is the single home for every count formula; the three scripts
  that quote one now source it instead of recomputing it.
- The README's quick start is now two verbatim excerpts of
  `tests/consumer/src/main.zig`, the file that is built through
  `b.dependency` and run. `ci/check-examples.sh` reads README.md as well as
  BINDING.md and holds them character for character; the two had drifted,
  and the README's version was compiled by nothing.
- `tools/unbound_*.txt` is renamed `tools/verdicts_*.txt`. Most of its rows
  record a `BOUND` verdict, so the old name described a minority of it. The
  tally is in the README, where `ci/check-numbers.sh` recomputes it; a
  second copy here would be a second fact free to disagree, and had.
- `ci/check-coverage.sh` strips comments before deciding whether Zig calls an
  entry point. A doc comment that merely NAMED one counted as calling it, so
  prose could satisfy the rule that nothing is stranded.
- `tools/zig_native.txt` records every entry point the Zig API computes rather
  than calls, with the declaration that computes it and the test that proves
  the two agree; `ci/check-coverage.sh` holds all four parts.
- `tools/coverage.sh` harvests the public data members of Jolt's `*Settings`
  types as well as its methods, and matches them against the declarator names
  in `ffi/*.h`. A settings object is the whole public API of several
  subsystems and reaches no method, so every one of those fields sat outside
  the coverage claim. `tools/jolt_access.awk` learned the same rule, so
  `INTERNAL` stays recomputed rather than asserted for a field.
- The README's completeness claim states the recomputed figures — public
  names, how many an entry point spells out, and the tally per verdict — with
  the blind spots of the count beside them. `ci/check-numbers.sh` gates every
  one, and checks that the two halves still add to the whole.
- `zjoltVehicleConstraintGetGearRatio` was documented as returning the gear
  ratio times the differential ratio. It returns the gear ratio alone.

- `ci/check-headers.sh` proves every header reachable by `#include` from an
  installed header is installed too. The step it replaces compared includes
  against a grep for `ffi/` PATHS, so it called the generated `zjolt_config.h`
  missing on a correct tree, counted `ffi/zjolt_internal.h` installed because
  build.zig names it in a comment, and matched `ffi/zjolt.h` -- the umbrella --
  on neither side. `ci/run.sh` and the hosted workflow call the one script.
- `ci/check-comments.sh` gained a third rule: nothing that dates itself to a
  day, a machine or one run. Rules 2 and 3 now cover build.zig, the CI and
  tool scripts, the consumer and C smoke tests, and every document, not only
  the declaration files.
- `ci/run.sh --full` runs the suite and the C ABI test on the MSVC ABI when it
  is invoked on Windows. The hosted workflow already did; the local mirror of
  it did not, so the second ABI a Windows host has was never built there.

- The README's worked example of what a `BOUND` verdict means is read back
  against `tools/verdicts_*.txt` by `ci/check-numbers.sh`: the upstream name
  it quotes must have a row, that row must say `BOUND`, and its evidence must
  name the entry point the sentence credits. The example it used to carry had
  lost its row to an entry point of its own, so the rule was being taught from
  a line no file held. The guards `ci/check-abi-drift.sh` mutates are listed
  rather than counted for the same reason: the count was written in words,
  which that gate states it cannot read, and it had gone stale.
- `ci/check-comments.sh` spends its two budgets in CHARACTERS at an 80-column
  width rather than in newlines. Six lines was six lines whether they held
  forty characters or four hundred, so an unwrapped paragraph -- 303 of them
  on one line, in one case -- cost the same as a one-line note. A `//===` or
  `//---` banner is recognised wherever it is indented, which it had not been
  inside a Zig struct; and the 137 comment lines in `ffi/` past 80 columns are
  wrapped, that being the width those files are formatted to.
- `ci/check-abi-drift.sh` takes both of its document anchors from
  `ci/counts.sh`. One was a written-out entry-point count that the tree had
  moved past, so the mutation reported ANCHOR STALE and the guard it aimed at
  went unproven. Its entry-point-preamble mutation now names an entry point
  `tests/c_smoke.c` does not call before init, so the reflective sweep is the
  guard that answers rather than the C test that runs first.

- The three misuse sweeps hold floors of 700, 1300 and 175 probes, against 25,
  100 and 100. The real counts are 776 result-returning, 1422 pointer-taking
  and 192 enum-taking entry points, so most of a sweep could have disappeared
  without tripping one, and a sweep that quietly stops matching has no other
  output to notice. A 32nd mutation in `ci/check-abi-drift.sh` narrows the
  predicate deciding which entry points take a pointer and asserts the null
  sweep's floor is what fails; nothing had proved a floor could fire at all.
- `ci/check-abi-drift.sh` applies each mutation with a program written to a
  file and opened with `newline=''` at both ends. Reading it from stdin left
  `python3 - <file>` ambiguous wherever `python3` dispatches on a shebang —
  handed `tools/coverage.sh` to mutate, it ran that instead and the mutation
  was reported as a stale anchor — and the line-ending translation rewrote
  every file a mutation touched, which turned the ledger-example mutation
  into a failure for a reason it never aimed at. Both were verdicts about the
  tree drawn from a detail of the host.

- `ci/check-mirror.sh` compares the build-option combinations `ci/run.sh`
  executes against those `.github/workflows/ci.yml` executes, and refuses a
  difference. The header of `ci/run.sh` promised the two matched, nothing held
  the promise, and the workflow was a configuration ahead — which is how the
  debug-renderer break above survived. `ci/run.sh --full` also builds that
  configuration now, and mutation 33 of `ci/check-abi-drift.sh` proves the new
  guard fires.

### Build

- `src/abi_test.zig` refuses any extern fn, callback typedef or callback
  field whose f32/f64 parameter follows more than 6 integer-class
  parameters (pointers, ints, enums, bools). Zig 0.16.0's self-hosted
  x86-64 backend — the default for a consumer's Debug build targeting
  x86_64-linux — miscompiles the CALLER of such a signature, loading the
  float from the wrong register and shifting later argument slots; measured
  2026-09-01 by disassembling minimal reproductions. Exactly 6 is safe and
  7 is not, and the conservative bound also covers the aarch64 backend's
  larger register file. The desc redesign above removed the three
  signatures over the bound; this is what keeps the class from returning.
- The three misuse sweeps are one function per module behind a thin driver
  rather than one function looping over every module, and which declarations
  a sweep visits has one home instead of a copy of the filter in each of the
  three. An `inline for` unrolls into the function that contains it, so each
  sweep had been a single function body holding a probe for every entry point
  in the ABI, and a compiler's peak memory is superlinear in one function's
  size: compiling the Debug test binary peaked at 25G of resident memory,
  which no hosted runner has, so the Debug steps of the workflow and the
  mutations that build on them could not run there at all. The same compile
  peaks at 882M split per module, with the same 503 tests.
- `build.zig` writes and installs `zjolt_config.h`, carrying the two options
  that change the ABI and `ZJOLT_SHARED`; `zjolt_core.h` includes it when it
  is there. Zig propagates include paths and libraries across a link but never
  -D flags, so a C or C++ host had to repeat `-Ddouble_precision` and
  `-Dobject_layer_bits` by hand and got `ZJOLT_RESULT_CONFIG_MISMATCH` at
  init, or a lost `__declspec(dllimport)`, when it did not. A consumer reading
  `ffi/` straight out of the tree still gets the header defaults, and
  `zjoltInit` still refuses a mismatch.
- `tests/consumer` forwards both ABI options, and `ci/run.sh` runs it a second
  time with `-Ddouble_precision`. Its C half now compares the library's
  reported layout against its own `sizeof(ZJoltReal)`, `sizeof(ZJoltObjectLayer)`
  and `ZJOLT_CONFIG_ID`, which is what makes that second run a test rather
  than a repetition.
- No `-Dsimd` option, stated in the README and in `build.zig` where someone
  would look for one: Jolt derives every `JPH_USE_*` from the compiler's own
  predefines, so `-Dcpu=` already is the lever and a second one could
  disagree with it. `JPH_DISABLE_CUSTOM_ALLOCATOR` is refused for a different
  reason — it compiles away the five function pointers that ARE
  `init(.{ .allocator = ... })`.

- The hosted workflow runs `-Ddebug_renderer=true` for both the Zig suite and
  the C ABI test. The option was declared and never built there.
- `ci/run.sh --full` and the hosted workflow build `tests/consumer` on the
  MSVC ABI, and the workflow also runs it with `-Ddouble_precision`. Resolving
  the installed headers from a dependent build is the one code path neither
  the in-repo suite nor the C smoke test walks, and it had been proved on one
  Windows ABI and one configuration only.
