# Articulations: mimic joints and fixed tendon joints accept a locked axis, and the solver then uses an invalid dof index

## Summary

A mimic joint couples one axis of each of two joints, and a fixed tendon joint acts on one axis of its link's joint. If that axis is locked it has no dof, but release builds accept it without an error: `createMimicJoint()` and `createTendonJoint()` do not check, `setMotion()` can lock the axis later, and `setCoefficient()` can move a tendon joint to a locked axis, even in a scene. The solver then turns the axis into a dof index without a check, and gets either 255 (the axis was never unlocked) or an old index that may now belong to another joint. The mimic joint writes out of range on the stack, and the tendon reads out of range on the heap. The results change from run to run, and some runs end in NaN.

Also, `setCoefficient()` does not store the new axis: `getCoefficient()` keeps reporting the old one, and adding the articulation to a scene again brings the old axis back.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

Both joints start turning at 1 rad/s, without gravity; the grey chain behind has no mimic joint. Watch joint 2:

- Row 1, a mimic joint on joint 1's locked eSWING1. Left (PhysX 5.9.0): there is nothing to couple, yet joint 2 stays near 0. Right (with the fix): `addArticulation()` refuses the articulation with an error.
- Row 2, a valid mimic joint; then, out of the scene, `setMotion()` locks joint 1's axis, and the articulation is added back. Left: joint 2 never moves, because the locked axis kept its old dof index, which is now joint 2's own. Right: adding it back is refused with an error.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. The current `main` (`da950a3`) behaves the same.

## Cause

Line numbers are at `517a0073`.

- `configureJointDofs()` writes the `invDofIds` entries of the unlocked axes only (`physx/source/lowleveldynamics/include/DyFeatherstoneArticulationJointData.h:70-90`). A locked axis keeps `0xff` from the constructor (`physx/source/lowleveldynamics/include/DyArticulationJointCore.h:135`), or the index it had when the articulation was last added to a scene (the stale entry of #506).
- The mimic joint uses that entry as an index (`physx/source/lowleveldynamics/src/DyArticulationMimicJoint.cpp:213-214`), into small arrays on the stack (`jointImpulseA[dofA]`, 306-319) and into the joint positions (290). So does the fixed tendon setup (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:2762-2767`, `2958-2961`), which then reads the world motion matrix and the joint position at that index (2779, 2787, 2967, 2975, 4810).
- Only debug and checked builds check anything: `PxScene::addArticulation()` refuses a mimic joint on a locked axis there (`physx/source/physx/src/NpScene.cpp:1039-1047`), but articulations added through an aggregate skip that (`physx/source/physx/src/NpAggregate.cpp:200`, `436`), and tendons only have an assert, compiled in debug builds.
- `setCoefficient()` passes the new axis to the simulation but does not write it into the tendon joint's core (`physx/source/physx/src/NpArticulationTendon.cpp:609-615`), which `getCoefficient()` and a later `addArticulation()` read.

## Fix

A suggestion (8 files, +76 / -16 lines): the axes are checked where the articulation enters a scene, which is where the solver starts to use them, so they can be set in any order before that.

- `PxScene::addArticulation()`, `PxScene::addAggregate()` and `PxAggregate::addArticulation()` (on an aggregate already in a scene) refuse an articulation, with an error and in every build, if a mimic joint or a tendon joint below the root acts on a locked axis, or if such a tendon joint is on a link without a joint (the root link). This replaces the checked-build check for mimic joints.
- In a scene, `setCoefficient()` refuses a locked axis, because the new axis takes effect at once. It now also stores the axis, so `getCoefficient()` and a later `addArticulation()` see it.
- Removing an articulation now clears the pointers that its tendon joints and attachments keep to the deleted tendon simulation objects (see below).
- In checked builds, `createTendonJoint()` checks that the link has a joint before it calls through it.
- The header documentation states the requirements.

Valid configurations behave as before, except that `setCoefficient()` now keeps the axis it sets.

Two related crashes, each shown by its own check program below:

- Changing a tendon joint's axis now takes removing the articulation, `setCoefficient()`, and adding it back. With PhysX 5.9.0, the removal deletes the tendons' simulation objects, but each tendon joint and attachment keeps a pointer to them, and their setters write through it (`NpArticulationTendon.cpp:612-615`; for attachments 117-118, 147-148, 175-176, 202-203). With a test allocator that fills freed memory with 0xDD, such a `setCoefficient()` crashes with PhysX 5.9.0 and returns normally with the fix.
- A tendon joint below the root, on the root link: PhysX 5.9.0 accepts it in release builds and crashes in the first `simulate()` (`DyFeatherstoneArticulation.cpp:2950-2961`); checked builds crash already in `createTendonJoint()` (`NpArticulationTendon.cpp:751`). With the fix, release builds refuse the articulation, and checked builds refuse the tendon joint.

<details>
<summary>The two check programs and their output</summary>

First check: a tendon element's setter after `removeArticulation()`, with a test allocator.

```cpp
// Does a tendon element's setter use the tendon's simulation object after the articulation was removed from the scene? The allocator
// fills every freed block with 0xDD and keeps it (never returns it), so a later use of a freed object reads 0xDD...: pointers taken from
// it are invalid and the process crashes, instead of silently writing into memory that may have been reused.
// Usage: <program> in-scene|removed [attachment] (the setter call happens in the scene, or after removeArticulation(); with "attachment"
// it is a spatial tendon attachment's setCoefficient() instead of the fixed tendon joint's). Prints "survived" when the call returns.
#include "PxPhysicsAPI.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
using namespace physx;

class PoisoningAllocator : public PxAllocatorCallback
{
public:
    void* allocate(size_t size, const char*, const char*, int) override
    {
        // 16 bytes in front hold the size; the block stays 16-byte aligned
        char* p = static_cast<char*>(_aligned_malloc(size + 16, 16));
        *reinterpret_cast<size_t*>(p) = size;
        return p + 16;
    }
    void deallocate(void* ptr) override
    {
        if (!ptr)
            return;
        char* p = static_cast<char*>(ptr) - 16;
        memset(ptr, 0xDD, *reinterpret_cast<size_t*>(p));   // kept, never freed
    }
};
static PoisoningAllocator gAllocator;
static PxDefaultErrorCallback gErrors;

int main(int argc, char** argv)
{
    if (argc < 2)
        return 1;
    const bool removed = !strcmp(argv[1], "removed");
    const bool attachment = argc > 2 && !strcmp(argv[2], "attachment");
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    PxPhysics* physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    PxSceneDesc desc(physics->getTolerancesScale());
    PxDefaultCpuDispatcher* dispatcher = PxDefaultCpuDispatcherCreate(0);
    desc.cpuDispatcher = dispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    PxScene* scene = physics->createScene(desc);
    PxMaterial* mat = physics->createMaterial(0.5f, 0.5f, 0.0f);

    PxArticulationReducedCoordinate* art = physics->createArticulationReducedCoordinate();
    art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    PxArticulationLink* links[3] = { NULL, NULL, NULL };
    for (int i = 0; i < 3; ++i)
    {
        links[i] = art->createLink(i ? links[i - 1] : NULL, PxTransform(PxVec3(0.0f, 3.0f - 0.5f * i, 0.0f)));
        PxRigidActorExt::createExclusiveShape(*links[i], PxBoxGeometry(0.05f, 0.25f, 0.05f), *mat);
        PxRigidBodyExt::setMassAndUpdateInertia(*links[i], 1.0f);
        if (i)
        {
            PxArticulationJointReducedCoordinate* j = links[i]->getInboundJoint();
            j->setJointType(PxArticulationJointType::eREVOLUTE);
            j->setMotion(PxArticulationAxis::eTWIST, PxArticulationMotion::eFREE);
            j->setParentPose(PxTransform(PxVec3(0.0f, -0.25f, 0.0f)));
            j->setChildPose(PxTransform(PxVec3(0.0f, 0.25f, 0.0f)));
        }
    }
    PxArticulationFixedTendon* tendon = art->createFixedTendon();
    PxArticulationTendonJoint* rootJoint = tendon->createTendonJoint(NULL, PxArticulationAxis::eTWIST, 1.0f, 1.0f, links[1]);
    PxArticulationTendonJoint* tendonJoint = tendon->createTendonJoint(rootJoint, PxArticulationAxis::eTWIST, 1.0f, 1.0f, links[2]);
    PxArticulationSpatialTendon* spatial = art->createSpatialTendon();
    PxArticulationAttachment* rootAttachment = spatial->createAttachment(NULL, 1.0f, PxVec3(0.0f), links[0]);
    PxArticulationAttachment* leafAttachment = spatial->createAttachment(rootAttachment, 1.0f, PxVec3(0.0f), links[2]);
    scene->addArticulation(*art);
    scene->simulate(0.02f);
    scene->fetchResults(true);
    if (removed)
        scene->removeArticulation(*art);
    printf("calling %s setCoefficient() %s\n", attachment ? "the attachment's" : "the tendon joint's", removed ? "after removeArticulation()" : "in the scene");
    fflush(stdout);
    if (attachment)
        leafAttachment->setCoefficient(2.0f);
    else
        tendonJoint->setCoefficient(PxArticulationAxis::eTWIST, 2.0f, 0.5f);
    printf("survived\n");
    return 0;
}
```

```
PhysX 5.9.0, arguments: in-scene
  calling the tendon joint's setCoefficient() in the scene
  survived
  exit code 0
PhysX 5.9.0, arguments: in-scene attachment
  calling the attachment's setCoefficient() in the scene
  survived
  exit code 0
PhysX 5.9.0, arguments: removed
  calling the tendon joint's setCoefficient() after removeArticulation()
  exit code 0xC0000005 (access violation)
PhysX 5.9.0, arguments: removed attachment
  calling the attachment's setCoefficient() after removeArticulation()
  exit code 0xC0000005 (access violation)
With the fix, arguments: in-scene
  calling the tendon joint's setCoefficient() in the scene
  survived
  exit code 0
With the fix, arguments: in-scene attachment
  calling the attachment's setCoefficient() in the scene
  survived
  exit code 0
With the fix, arguments: removed
  calling the tendon joint's setCoefficient() after removeArticulation()
  survived
  exit code 0
With the fix, arguments: removed attachment
  calling the attachment's setCoefficient() after removeArticulation()
  survived
  exit code 0
```

Second check: a tendon joint below the root on the root link, built against the release libraries and against the checked libraries (for the checked libraries the program was compiled with `PX_CHECKED=1` and `PX_SUPPORT_PVD=1`).

```cpp
// A fixed tendon joint below the tendon's root on the articulation's root link, which has no inbound joint. Release builds accept it in
// createTendonJoint(), whose check of the link is compiled in checked builds only. Prints what createTendonJoint() and addArticulation()
// return, and "survived" when the first simulate() returns.
#include "PxPhysicsAPI.h"
#include <cstdio>
using namespace physx;

static PxDefaultAllocator gAllocator;
struct PrintingErrorCallback : PxErrorCallback
{
    void reportError(PxErrorCode::Enum code, const char* message, const char*, int) override
    {
        printf("PhysX error %d: %s\n", int(code), message);
    }
};
static PrintingErrorCallback gErrors;

int main()
{
    setvbuf(stdout, NULL, _IONBF, 0);
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    PxPhysics* physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    PxDefaultCpuDispatcher* dispatcher = PxDefaultCpuDispatcherCreate(0);
    PxSceneDesc desc(physics->getTolerancesScale());
    desc.gravity = PxVec3(0.0f, -9.81f, 0.0f);
    desc.cpuDispatcher = dispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    PxScene* scene = physics->createScene(desc);
    PxArticulationReducedCoordinate* art = physics->createArticulationReducedCoordinate();
    art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    PxArticulationLink* root = art->createLink(NULL, PxTransform(PxIdentity));
    PxArticulationLink* link = art->createLink(root, PxTransform(PxVec3(0.0f, -0.5f, 0.0f)));
    PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
    joint->setJointType(PxArticulationJointType::eREVOLUTE);
    joint->setMotion(PxArticulationAxis::eTWIST, PxArticulationMotion::eFREE);
    joint->setParentPose(PxTransform(PxIdentity));
    joint->setChildPose(PxTransform(PxVec3(0.0f, 0.5f, 0.0f)));
    PxArticulationFixedTendon* tendon = art->createFixedTendon();
    PxArticulationTendonJoint* tendonRoot = tendon->createTendonJoint(NULL, PxArticulationAxis::eTWIST, 1.0f, 1.0f, link);
    PxArticulationTendonJoint* onRootLink = tendon->createTendonJoint(tendonRoot, PxArticulationAxis::eTWIST, 1.0f, 1.0f, root);
    printf("createTendonJoint() below the tendon's root, on the root link: %s\n", onRootLink ? "created" : "NULL");
    const bool added = scene->addArticulation(*art);
    printf("addArticulation(): %s\n", added ? "true" : "false");
    if (added)
    {
        printf("simulate()\n");
        scene->simulate(1.0f / 60.0f);
        scene->fetchResults(true);
        printf("survived\n");
    }
    scene->release();
    dispatcher->release();
    physics->release();
    foundation->release();
    return 0;
}
```

```
PhysX 5.9.0, release build
  createTendonJoint() below the tendon's root, on the root link: created
  addArticulation(): true
  simulate()
  exit code 0xC0000005 (access violation)
With the fix, release build
  createTendonJoint() below the tendon's root, on the root link: created
  PhysX error 8: PxScene::addArticulation(): a mimic joint or a fixed tendon joint acts on an axis that is locked in its joint, or a fixed tendon joint is on a link without an inbound joint. Call will be ignored.
  addArticulation(): false
  exit code 0
PhysX 5.9.0, checked build
  exit code 0xC0000005 (access violation)
With the fix, checked build
  PhysX error 4: PxArticulationFixedTendon::createTendonJoint :: Error: Link referenced by parent tendon joint must be the parent of the child link!
  createTendonJoint() below the tendon's root, on the root link: NULL
  addArticulation(): true
  simulate()
  survived
  exit code 0
```

</details>

```diff
diff --git a/physx/include/PxArticulationReducedCoordinate.h b/physx/include/PxArticulationReducedCoordinate.h
index a4d7149d8..b7b411b3c 100644
--- a/physx/include/PxArticulationReducedCoordinate.h
+++ b/physx/include/PxArticulationReducedCoordinate.h
@@ -1391,6 +1391,8 @@ namespace physx
 		\note A damping ratio less than 1.0 is not recommended.
 		\note If dampingRatio is less than or equal to zero and naturalFrequency greater than zero, the mimic joint will behave as a hard constraint.  
 		If dampingRatio is greater than zero and naturalFrequency less than or equal to zero, the mimic joint will also behave as a hard constraint.  
+		\note axisA of jointA and axisB of jointB must not be locked (PxArticulationMotion::eLOCKED) when the articulation is added to a scene:
+		PxScene::addArticulation() fails otherwise.
 		*/
 		virtual		PxArticulationMimicJoint*		createMimicJoint(
 				const PxArticulationJointReducedCoordinate& jointA, PxArticulationAxis::Enum axisA, 
diff --git a/physx/include/PxArticulationTendon.h b/physx/include/PxArticulationTendon.h
index bef9c5a93..da5bc5b15 100644
--- a/physx/include/PxArticulationTendon.h
+++ b/physx/include/PxArticulationTendon.h
@@ -230,6 +230,9 @@ namespace physx
 		\note RecipCoefficient is commonly expected to be 1/coefficient, but it can be set to different values to tune behavior; for example, zero can be used to
 		have a joint axis only participate in the length computation of the tendon, but not have any tendon force applied to it.
 
+		\note Except for the root tendon joint, the axis must not be locked (PxArticulationMotion::eLOCKED) in the link's inbound joint. While the
+		articulation is in a scene, the call is ignored with an error otherwise; out of a scene, PxScene::addArticulation() checks it.
+
 		\note This method should not be used after the direct GPU API has been enabled and initialized. See #PxDirectGPUAPI for the details.
 
 		\see getCoefficient()
@@ -526,7 +529,10 @@ namespace physx
 		\return The newly-created tendon joint if creation was successful, otherwise a null pointer.
 
 		\note
-		- The axis motion must not be configured as PxArticulationMotion::eLOCKED.
+		- The axis motion must not be configured as PxArticulationMotion::eLOCKED when the articulation is added to a scene: PxScene::addArticulation()
+		fails otherwise. The axis of the root tendon joint (parent is NULL) is not used and not checked.
+		- Except for the root tendon joint, the link must have an inbound joint when the articulation is added to a scene: PxScene::addArticulation()
+		fails otherwise.
 		- The axis cannot be part of a fixed joint, i.e. joint configured as PxArticulationJointType::eFIX.
 
 		\see PxArticulationTendonJoint PxArticulationAxis
diff --git a/physx/include/PxScene.h b/physx/include/PxScene.h
index 46bb84a92..bfcd08d77 100644
--- a/physx/include/PxScene.h
+++ b/physx/include/PxScene.h
@@ -297,6 +297,10 @@ class PxScene : public PxSceneSQSystem
 
 	\note If the articulation is already assigned to a scene (see #PxArticulationReducedCoordinate::getScene), the call is ignored and an error is issued.
 
+	\note The call also fails with an error if a mimic joint, or a fixed tendon joint below its tendon's root, acts on an axis that is locked
+	(PxArticulationMotion::eLOCKED) in its joint, or if such a tendon joint is on a link without an inbound joint. PxScene::addAggregate() and
+	PxAggregate::addArticulation() check the articulations of an aggregate in the same way.
+
 	\param[in] articulation The articulation to add to the scene.
 	\return True if success
 
diff --git a/physx/source/physx/src/NpAggregate.cpp b/physx/source/physx/src/NpAggregate.cpp
index 0d1bf4fad..6cadf3dc9 100644
--- a/physx/source/physx/src/NpAggregate.cpp
+++ b/physx/source/physx/src/NpAggregate.cpp
@@ -412,6 +412,10 @@ bool NpAggregate::addArticulation(PxArticulationReducedCoordinate& art)
 			return outputError<PxErrorCode::eDEBUG_WARNING>(__LINE__, "PxAggregate: cannot add articulation to aggregate, all links must have a default environment ID.");
 	}
 
+	// in a scene the articulation enters it below; otherwise PxScene::addAggregate() checks it
+	if(npScene && !impl->mimicJointAndTendonAxesUnlocked())
+		return outputError<PxErrorCode::eINVALID_OPERATION>(__LINE__, "PxAggregate::addArticulation(): a mimic joint or a fixed tendon joint acts on an axis that is locked in its joint, or a fixed tendon joint is on a link without an inbound joint. Call will be ignored.");
+
 	NP_CHECK_SCENE_CORRUPTION_AND_RETURN_VAL(npScene, false)
 
 	impl->setAggregate(this);
diff --git a/physx/source/physx/src/NpArticulationReducedCoordinate.cpp b/physx/source/physx/src/NpArticulationReducedCoordinate.cpp
index f0313b3cc..6545ed97f 100644
--- a/physx/source/physx/src/NpArticulationReducedCoordinate.cpp
+++ b/physx/source/physx/src/NpArticulationReducedCoordinate.cpp
@@ -695,6 +695,33 @@ NpArticulationFixedTendon* NpArticulationReducedCoordinate::getFixedTendon(const
 	return mFixedTendons[index];
 }
 
+// A mimic joint, and a fixed tendon joint below its tendon's root, act on one axis of a joint. The solver looks the dof of that axis up
+// through the joint's invDofIds, which only covers the axes that are not locked. A tendon joint's joint is its link's inbound joint,
+// which the solver reads without a check.
+bool NpArticulationReducedCoordinate::mimicJointAndTendonAxesUnlocked() const
+{
+	for(PxU32 i = 0; i < mMimicJoints.size(); i++)
+	{
+		NpArticulationMimicJoint& mimicJoint = *mMimicJoints[i];
+		if(mimicJoint.getJointA().getMotion(mimicJoint.getAxisA()) == PxArticulationMotion::eLOCKED || mimicJoint.getJointB().getMotion(mimicJoint.getAxisB()) == PxArticulationMotion::eLOCKED)
+			return false;
+	}
+	for(PxU32 i = 0; i < mFixedTendons.size(); i++)
+	{
+		const NpArticulationTendonJointArray& tendonJoints = mFixedTendons[i]->getTendonJoints();
+		for(PxU32 j = 0; j < tendonJoints.size(); j++)
+		{
+			NpArticulationTendonJoint& tendonJoint = *tendonJoints[j];
+			if(!tendonJoint.getParent())
+				continue;	// the root's axis is not used
+			const PxArticulationJointReducedCoordinate* joint = tendonJoint.getLink()->getInboundJoint();
+			if(!joint || joint->getMotion(tendonJoint.getCore().axis) == PxArticulationMotion::eLOCKED)
+				return false;
+		}
+	}
+	return true;
+}
+
 void NpArticulationReducedCoordinate::updateKinematicInternal(PxArticulationKinematicFlags flags)
 {
 	PX_ASSERT(getNpScene());
diff --git a/physx/source/physx/src/NpArticulationReducedCoordinate.h b/physx/source/physx/src/NpArticulationReducedCoordinate.h
index 6b8393a8e..f76d7f105 100644
--- a/physx/source/physx/src/NpArticulationReducedCoordinate.h
+++ b/physx/source/physx/src/NpArticulationReducedCoordinate.h
@@ -156,6 +156,10 @@ namespace physx
 		PX_FORCE_INLINE	PxArray<NpArticulationFixedTendon*>&	getFixedTendons() { return mFixedTendons; }
 		PX_FORCE_INLINE	PxArray<NpArticulationMimicJoint*>&		getMimicJoints() { return mMimicJoints; }
 
+		// false if a mimic joint, or a fixed tendon joint below its tendon's root, acts on an axis that is locked in its joint, or if such a
+		// tendon joint is on a link without an inbound joint
+		bool											mimicJointAndTendonAxesUnlocked() const;
+
 		//---------------------------------------------------------------------------------
 		// Miscellaneous
 		//---------------------------------------------------------------------------------
diff --git a/physx/source/physx/src/NpArticulationTendon.cpp b/physx/source/physx/src/NpArticulationTendon.cpp
index 02693f63b..9ddc210e1 100644
--- a/physx/source/physx/src/NpArticulationTendon.cpp
+++ b/physx/source/physx/src/NpArticulationTendon.cpp
@@ -606,13 +606,14 @@ void NpArticulationTendonJoint::setCoefficient(const PxArticulationAxis::Enum ax
 		PxGetFoundation().error(PxErrorCode::eINVALID_OPERATION, PX_FL, "PxArticulationTendonJoint::setCoefficient(): it is illegal to call this method if PxSceneFlag::eENABLE_DIRECT_GPU_API is enabled!");
 	}
 	
-	mCore.coefficient = coefficient;
-	mCore.recipCoefficient = recipCoefficient;
-
-	if (mCore.mTendonSim)
+	// In a scene the axis takes effect at once; out of a scene, adding the articulation checks it (the root's axis is not used).
+	if(npScene && mParent && mLink->getInboundJoint()->getMotion(axis) == PxArticulationMotion::eLOCKED)
 	{
-		mCore.mTendonSim->setTendonJointCoefficient(mCore, axis, coefficient, recipCoefficient);
+		PxGetFoundation().error(PxErrorCode::eINVALID_OPERATION, PX_FL, "PxArticulationTendonJoint::setCoefficient(): the axis is locked in the link's inbound joint. Call will be ignored.");
+		return;
 	}
+
+	mCore.setCoefficient(axis, coefficient, recipCoefficient);	// stores the axis too, which getCoefficient() and a later addArticulation() read
 }
 
 void NpArticulationTendonJoint::getCoefficient(PxArticulationAxis::Enum& axis, PxReal& coefficient, PxReal& recipCoefficient) const
@@ -748,7 +749,7 @@ PxArticulationTendonJoint* NpArticulationFixedTendon::createTendonJoint(PxArticu
 	{
 		PX_CHECK_AND_RETURN_NULL(parent->getTendon() == this, "PxArticulationFixedTendon::createTendonJoint: Parent tendon joint from another tendon provided. Need valid parent from same tendon.");
 		PX_CHECK_AND_RETURN_NULL(parent->getLink() != link, "PxArticulationFixedTendon::createTendonJoint :: Error: Parent link and child link are the same link!");
-		PX_CHECK_AND_RETURN_NULL(parent->getLink()== (&link->getInboundJoint()->getParentArticulationLink()), "PxArticulationFixedTendon::createTendonJoint :: Error: Link referenced by parent tendon joint must be the parent of the child link!");
+		PX_CHECK_AND_RETURN_NULL(link->getInboundJoint() && parent->getLink()== (&link->getInboundJoint()->getParentArticulationLink()), "PxArticulationFixedTendon::createTendonJoint :: Error: Link referenced by parent tendon joint must be the parent of the child link!");
 	}
 #endif
 
diff --git a/physx/source/physx/src/NpScene.cpp b/physx/source/physx/src/NpScene.cpp
index 84efd9d8b..7f336e2b1 100644
--- a/physx/source/physx/src/NpScene.cpp
+++ b/physx/source/physx/src/NpScene.cpp
@@ -1036,15 +1036,6 @@ bool NpScene::addArticulation(PxArticulationReducedCoordinate& articulation)
 	{
 		PX_CHECK_AND_RETURN_VAL(npa.getSpatialTendon(i)->getNbAttachments() > 0u, "PxScene::addArticulation: Articulations with empty spatial tendons may not be added to a scene.", false)
 	}
-	for(PxU32 i = 0u; i < articulation.getNbMimicJoints(); i++)
-	{
-		PxArticulationMimicJoint* mimicJoint = NULL;
-		articulation.getMimicJoints(&mimicJoint, 1, i);
-		if(mimicJoint->getJointA().getMotion(mimicJoint->getAxisA()) == PxArticulationMotion::eLOCKED || mimicJoint->getJointB().getMotion(mimicJoint->getAxisB()) == PxArticulationMotion::eLOCKED)
-		{
-			PX_CHECK_AND_RETURN_VAL(false, "PxScene::addArticulation: Mimic joints must couple non-locked joints.", false)
-		}
-	}
 #endif
 
 	PX_CHECK_SCENE_API_WRITE_FORBIDDEN_AND_RETURN_VAL(this, "PxScene::addArticulation() not allowed while simulation is running. Call will be ignored.", false);
@@ -1060,6 +1051,9 @@ bool NpScene::addArticulation(PxArticulationReducedCoordinate& articulation)
 	if(npa.getNpScene())
 		return outputError<PxErrorCode::eINVALID_OPERATION>(__LINE__, "PxScene::addArticulation(): Articulation already assigned to a scene. Call will be ignored!");
 
+	if(!npa.mimicJointAndTendonAxesUnlocked())
+		return outputError<PxErrorCode::eINVALID_OPERATION>(__LINE__, "PxScene::addArticulation(): a mimic joint or a fixed tendon joint acts on an axis that is locked in its joint, or a fixed tendon joint is on a link without an inbound joint. Call will be ignored.");
+
 	NP_CHECK_CORRUPTION_AND_RETURN_VAL(false)
 
 	bool ret = addArticulationInternal(articulation);
@@ -1921,6 +1915,11 @@ void NpScene::removeArticulationTendons(PxArticulationReducedCoordinate& articul
 		NpArticulationSpatialTendon* tendon = npaRC->getSpatialTendon(i);
 
 		npaRC->removeSpatialTendonInternal(tendon);
+
+		// The tendon's simulation object is deleted: its attachments must not reach it through their setters any more.
+		NpArticulationAttachmentArray& attachments = tendon->getAttachments();
+		for(PxU32 j = 0; j < attachments.size(); j++)
+			attachments[j]->getCore().mTendonSim = NULL;
 	}
 
 	//Remove fixed tendons
@@ -1930,6 +1929,11 @@ void NpScene::removeArticulationTendons(PxArticulationReducedCoordinate& articul
 	{
 		NpArticulationFixedTendon* tendon = npaRC->getFixedTendon(i);
 		npaRC->removeFixedTendonInternal(tendon);
+
+		// The same for the tendon joints (PxArticulationTendonJoint::setCoefficient()).
+		NpArticulationTendonJointArray& tendonJoints = tendon->getTendonJoints();
+		for(PxU32 j = 0; j < tendonJoints.size(); j++)
+			tendonJoints[j]->getCore().mTendonSim = NULL;
 	}
 }
 
@@ -2004,6 +2008,14 @@ bool NpScene::addAggregate(PxAggregate& aggregate)
 	if(np.getNpScene())
 		return outputError<PxErrorCode::eINVALID_OPERATION>(__LINE__, "PxScene::addAggregate(): Aggregate already assigned to a scene. Call will be ignored!");
 
+	// the articulations of the aggregate enter the scene with it (NpAggregate::addToScene())
+	for(PxU32 i = 0; i < np.getCurrentSizeFast(); i++)
+	{
+		PxArticulationLink* link = np.getActorFast(i)->is<PxArticulationLink>();
+		if(link && !link->getInboundJoint() && !static_cast<NpArticulationReducedCoordinate&>(link->getArticulation()).mimicJointAndTendonAxesUnlocked())
+			return outputError<PxErrorCode::eINVALID_OPERATION>(__LINE__, "PxScene::addAggregate(): in an articulation of the aggregate, a mimic joint or a fixed tendon joint acts on an axis that is locked in its joint, or a fixed tendon joint is on a link without an inbound joint. Call will be ignored.");
+	}
+
 	scAddAggregate(np);
 
 	np.addToScene(*this);
```

## Reproduction

The program below runs each case for 60 steps and prints what was set up, the angles of two joint axes at the end, and whether everything stayed finite.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| a mimic joint on a locked axis | simulated without an error; joint 2 held near 0, NaN in some runs | refused with an error |
| a tendon joint on a locked axis | simulated without an error; in most runs as if there were no tendon, NaN in some | refused with an error |
| a tendon joint moved to a locked axis in the scene | accepted; in most runs the tendon stops acting, NaN in some | refused with an error |
| a tendon joint moved to another free axis, then removed and added back | the old axis comes back | the new axis is kept |
| a mimic joint whose axis is locked out of the scene | joint 2 never moves | refused with an error |
| a tendon joint created on a locked axis that is unlocked before adding | works | the same |
| the first case in an aggregate | accepted | refused |

The first three cases read memory outside the joint's arrays, so their output changes from run to run. In 100 runs, each in its own process, they ended in NaN 2, 7 and 11 times with PhysX 5.9.0, and 1, 22 and 29 times on `main`; these counts change from batch to batch. With the fix, every case gave the same output in every run.

Output with PhysX 5.9.0 (one run):

```
control
  no mimic joint, no tendon; 0 PhysX error(s)
  after 60 steps: joint 1 1.6577 rad, joint 2 -0.2213 rad  => all finite after 60 steps
mimic-locked
  createMimicJoint() on joint 1's eSWING1 (locked) and joint 2's eTWIST returned a mimic joint; 0 PhysX error(s)
  after 60 steps: joint 1 1.5756 rad, joint 2 -0.0003 rad  => all finite after 60 steps
tendon-control
  createTendonJoint() on joint 2's eTWIST returned a tendon joint; 0 PhysX error(s)
  after 60 steps: joint 1 1.5758 rad, joint 2 0.0001 rad  => all finite after 60 steps
tendon-locked
  createTendonJoint() on joint 2's eSWING1 (locked) returned a tendon joint; 0 PhysX error(s)
  after 60 steps: joint 1 1.6577 rad, joint 2 -0.2213 rad  => all finite after 60 steps
tendon-axis-changed
  in the scene, setCoefficient() to joint 2's eSWING1 (locked); getCoefficient() then reports eTWIST; 0 PhysX error(s)
  after 60 steps: joint 1 1.6366 rad, joint 2 -0.1631 rad  => all finite after 60 steps
tendon-axis-moved
  in the scene, setCoefficient() to joint 2's eSWING1; getCoefficient() then reports eTWIST; removed from the scene and added back; 0 PhysX error(s)
  after 60 steps: joint 2 eTWIST 0.0011 rad, joint 2 eSWING1 1.2002 rad  => all finite after 60 steps
mimic-locked-later
  a mimic joint on two unlocked axes; out of the scene, joint 1's eTWIST was locked; added back; 0 PhysX error(s)
  after 60 steps: joint 1 locked, joint 2 0.0000 rad  => all finite after 60 steps
unlocked-later
  createTendonJoint() on joint 2's eSWING1 (locked) returned a tendon joint; then joint 2 made spherical, eSWING1 unlocked; 0 PhysX error(s)
  after 60 steps: joint 2 eTWIST -0.2213 rad, joint 2 eSWING1 -0.0000 rad  => all finite after 60 steps
aggregate
  addAggregate() with a box and the articulation of mimic-locked returned true; 1 rigid dynamic actor(s) in the scene
  PxAggregate::addArticulation() on an aggregate in the scene returned true; 3 actor(s) in that aggregate
  => addAggregate() accepted, PxAggregate::addArticulation() accepted
```

Output with the fix:

```
control
  no mimic joint, no tendon; 0 PhysX error(s)
  after 60 steps: joint 1 1.6577 rad, joint 2 -0.2213 rad  => all finite after 60 steps
mimic-locked
  PhysX error 8: PxScene::addArticulation(): a mimic joint or a fixed tendon joint acts on an axis that is locked in its joint, or a fixed tendon joint is on a link without an inbound joint. Call will be ignored.
  createMimicJoint() on joint 1's eSWING1 (locked) and joint 2's eTWIST returned a mimic joint; 1 PhysX error(s)
  => not simulated: addArticulation() returned false
tendon-control
  createTendonJoint() on joint 2's eTWIST returned a tendon joint; 0 PhysX error(s)
  after 60 steps: joint 1 1.5758 rad, joint 2 0.0001 rad  => all finite after 60 steps
tendon-locked
  PhysX error 8: PxScene::addArticulation(): a mimic joint or a fixed tendon joint acts on an axis that is locked in its joint, or a fixed tendon joint is on a link without an inbound joint. Call will be ignored.
  createTendonJoint() on joint 2's eSWING1 (locked) returned a tendon joint; 1 PhysX error(s)
  => not simulated: addArticulation() returned false
tendon-axis-changed
  PhysX error 8: PxArticulationTendonJoint::setCoefficient(): the axis is locked in the link's inbound joint. Call will be ignored.
  in the scene, setCoefficient() to joint 2's eSWING1 (locked); getCoefficient() then reports eTWIST; 1 PhysX error(s)
  after 60 steps: joint 1 1.5758 rad, joint 2 0.0001 rad  => all finite after 60 steps
tendon-axis-moved
  in the scene, setCoefficient() to joint 2's eSWING1; getCoefficient() then reports eSWING1; removed from the scene and added back; 0 PhysX error(s)
  after 60 steps: joint 2 eTWIST -0.2213 rad, joint 2 eSWING1 -0.0000 rad  => all finite after 60 steps
mimic-locked-later
  PhysX error 8: PxScene::addArticulation(): a mimic joint or a fixed tendon joint acts on an axis that is locked in its joint, or a fixed tendon joint is on a link without an inbound joint. Call will be ignored.
  a mimic joint on two unlocked axes; out of the scene, joint 1's eTWIST was locked; added back; 1 PhysX error(s)
  => not simulated: addArticulation() returned false
unlocked-later
  createTendonJoint() on joint 2's eSWING1 (locked) returned a tendon joint; then joint 2 made spherical, eSWING1 unlocked; 0 PhysX error(s)
  after 60 steps: joint 2 eTWIST -0.2213 rad, joint 2 eSWING1 -0.0000 rad  => all finite after 60 steps
aggregate
  PhysX error 8: PxScene::addAggregate(): in an articulation of the aggregate, a mimic joint or a fixed tendon joint acts on an axis that is locked in its joint, or a fixed tendon joint is on a link without an inbound joint. Call will be ignored.
  addAggregate() with a box and the articulation of mimic-locked returned false; 0 rigid dynamic actor(s) in the scene
  PhysX error 8: PxAggregate::addArticulation(): a mimic joint or a fixed tendon joint acts on an axis that is locked in its joint, or a fixed tendon joint is on a link without an inbound joint. Call will be ignored.
  PxAggregate::addArticulation() on an aggregate in the scene returned false; 0 actor(s) in that aggregate
  => addAggregate() refused, PxAggregate::addArticulation() refused
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`). Arguments select cases by name; without arguments all cases run.

<details>
<summary>Source</summary>

```cpp
// A mimic joint or a fixed tendon joint on an axis without a degree of freedom.
// A locked axis has no dof. Its entry in the joint's invDofIds table is still 0xff if the axis was never unlocked, or the dof index it had
// when the articulation was last added to a scene (configureJointDofs() writes only the axes that are not locked). The solver uses the entry
// as a dof index without a check.
// The cases (arguments: the names of the cases to run; default: all):
//   control                no mimic joint and no tendon
//   mimic-locked           createMimicJoint() on a locked axis
//   tendon-control         a fixed tendon with a tendon joint on joint 2's eTWIST, which is not locked
//   tendon-locked          the same tendon with the tendon joint on a locked axis
//   tendon-axis-changed    the tendon of tendon-control; while the articulation is in the scene, setCoefficient() moves the tendon joint to a
//                          locked axis
//   tendon-axis-moved      joint 2 spherical with eTWIST and eSWING1 unlocked; in the scene, setCoefficient() moves the tendon joint from eTWIST
//                          to eSWING1, then the articulation is removed from the scene and added back
//   mimic-locked-later     a mimic joint on two unlocked axes; the articulation leaves the scene, setMotion() locks one of them, it comes back
//   unlocked-later         a tendon joint created on joint 2's locked eSWING1; then joint 2 becomes spherical with eSWING1 unlocked, and the
//                          articulation is added
//   aggregate              the articulation of mimic-locked in an aggregate with a rigid box, added with addAggregate(); and added to an
//                          aggregate that is already in the scene
// The articulation: fixed base, no gravity, no damping, no joint friction; two revolute joints about x (eTWIST unlocked, every other axis locked),
// every dof started at 1 rad/s; 60 steps of 0.02 s. The tendons have a stiffness of 10. Each case prints what was set up, and the angles of
// two joint axes after the 60 steps.
#include "PxPhysicsAPI.h"
#include <cstdio>
#include <cstring>
using namespace physx;

static PxDefaultAllocator gAllocator;
struct PrintingErrorCallback : PxErrorCallback
{
    int count = 0;
    void reportError(PxErrorCode::Enum code, const char* message, const char*, int) override
    {
        ++count;
        printf("  PhysX error %d: %s\n", int(code), message);
    }
};
static PrintingErrorCallback gErrors;

static PxArticulationLink* addLink(PxArticulationReducedCoordinate* art, PxArticulationLink* parent, const PxVec3& pos, PxMaterial& mat)
{
    PxArticulationLink* link = art->createLink(parent, PxTransform(pos));
    PxRigidActorExt::createExclusiveShape(*link, PxBoxGeometry(0.05f, 0.25f, 0.05f), mat);
    PxRigidBodyExt::setMassAndUpdateInertia(*link, 1.0f);
    link->setLinearDamping(0.0f);
    link->setAngularDamping(0.0f);
    if (parent)
    {
        PxArticulationJointReducedCoordinate* j = link->getInboundJoint();
        j->setJointType(PxArticulationJointType::eREVOLUTE);   // about x
        j->setMotion(PxArticulationAxis::eTWIST, PxArticulationMotion::eFREE);
        j->setFrictionCoefficient(0.0f);   // the deprecated joint friction coefficient defaults to 0.05; 0 turns joint friction off
        j->setParentPose(PxTransform(PxVec3(0.0f, -0.25f, 0.0f)));
        j->setChildPose(PxTransform(PxVec3(0.0f, 0.25f, 0.0f)));
    }
    return link;
}

struct Chain
{
    PxArticulationReducedCoordinate* art;
    PxArticulationLink* l1;
    PxArticulationLink* l2;
    PxArticulationJointReducedCoordinate* j1;
    PxArticulationJointReducedCoordinate* j2;
};

// the root and two links hanging from it, joints 1 and 2 revolute about x
static Chain createChain(PxPhysics& physics, PxMaterial& mat)
{
    Chain c;
    c.art = physics.createArticulationReducedCoordinate();
    c.art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    c.art->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, true);
    c.art->setSleepThreshold(0.0f);   // never asleep: in some cases the joints do not move
    PxArticulationLink* root = addLink(c.art, NULL, PxVec3(0.0f, 3.0f, 0.0f), mat);
    c.l1 = addLink(c.art, root, PxVec3(0.0f, 2.5f, 0.0f), mat);
    c.l2 = addLink(c.art, c.l1, PxVec3(0.0f, 2.0f, 0.0f), mat);
    c.j1 = c.l1->getInboundJoint();
    c.j2 = c.l2->getInboundJoint();
    return c;
}

// the position or speed of a joint axis, or "locked"
// "joint 1 1.6577 rad", or "joint 1 locked"
static void printAxis(const char* name, PxArticulationJointReducedCoordinate* joint, PxArticulationAxis::Enum axis)
{
    if (joint->getMotion(axis) == PxArticulationMotion::eLOCKED)
        printf("%s locked", name);
    else
        printf("%s %.4f rad", name, joint->getJointPosition(axis));
}

static const char* axisName(PxArticulationAxis::Enum axis)
{
    return axis == PxArticulationAxis::eTWIST ? "eTWIST" : axis == PxArticulationAxis::eSWING1 ? "eSWING1" : "another axis";
}

// a fixed tendon rooted at link 1 with a tendon joint on link 2's axis
static PxArticulationTendonJoint* addTendon(const Chain& c, PxArticulationAxis::Enum axis)
{
    PxArticulationFixedTendon* tendon = c.art->createFixedTendon();
    tendon->setStiffness(10.0f);
    PxArticulationTendonJoint* rootJoint = tendon->createTendonJoint(NULL, PxArticulationAxis::eTWIST, 1.0f, 1.0f, c.l1);   // the root's axis is not used
    return tendon->createTendonJoint(rootJoint, axis, 1.0f, 1.0f, c.l2);
}

static PxScene* createScene(PxPhysics& physics, PxDefaultCpuDispatcher* dispatcher)
{
    PxSceneDesc desc(physics.getTolerancesScale());
    desc.gravity = PxVec3(0.0f);
    desc.cpuDispatcher = dispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    return physics.createScene(desc);
}

static void run(PxPhysics& physics, const char* name)
{
    printf("%s\n", name);
    PxDefaultCpuDispatcher* dispatcher = PxDefaultCpuDispatcherCreate(0);
    PxScene* scene = createScene(physics, dispatcher);
    PxMaterial* mat = physics.createMaterial(0.5f, 0.5f, 0.0f);
    const Chain c = createChain(physics, *mat);
    // the two joint axes printed
    PxArticulationJointReducedCoordinate* shown[2] = { c.j1, c.j2 };
    PxArticulationAxis::Enum shownAxis[2] = { PxArticulationAxis::eTWIST, PxArticulationAxis::eTWIST };
    const char* shownName[2] = { "joint 1", "joint 2" };

    const int errorsBefore = gErrors.count;
    char setup[200] = "no mimic joint, no tendon";
    PxArticulationTendonJoint* tendonJoint = NULL;
    if (!strcmp(name, "mimic-locked"))
        snprintf(setup, sizeof(setup), "createMimicJoint() on joint 1's eSWING1 (locked) and joint 2's eTWIST returned %s",
            c.art->createMimicJoint(*c.j1, PxArticulationAxis::eSWING1, *c.j2, PxArticulationAxis::eTWIST, 1.0f, 0.0f) ? "a mimic joint" : "NULL");
    else if (!strcmp(name, "unlocked-later"))
    {
        tendonJoint = addTendon(c, PxArticulationAxis::eSWING1);
        c.j2->setJointType(PxArticulationJointType::eSPHERICAL);
        c.j2->setMotion(PxArticulationAxis::eSWING1, PxArticulationMotion::eFREE);
        snprintf(setup, sizeof(setup), "createTendonJoint() on joint 2's eSWING1 (locked) returned %s; then joint 2 made spherical, eSWING1 unlocked",
            tendonJoint ? "a tendon joint" : "NULL");
        shown[0] = c.j2;
        shownAxis[1] = PxArticulationAxis::eSWING1;
        shownName[0] = "joint 2 eTWIST";
        shownName[1] = "joint 2 eSWING1";
    }
    else if (!strncmp(name, "tendon-", 7))
    {
        if (!strcmp(name, "tendon-axis-moved"))
        {
            c.j2->setJointType(PxArticulationJointType::eSPHERICAL);
            c.j2->setMotion(PxArticulationAxis::eSWING1, PxArticulationMotion::eFREE);
            shown[0] = c.j2;
            shownAxis[1] = PxArticulationAxis::eSWING1;
            shownName[0] = "joint 2 eTWIST";
            shownName[1] = "joint 2 eSWING1";
        }
        const PxArticulationAxis::Enum axis = !strcmp(name, "tendon-locked") ? PxArticulationAxis::eSWING1 : PxArticulationAxis::eTWIST;
        tendonJoint = addTendon(c, axis);
        snprintf(setup, sizeof(setup), "createTendonJoint() on joint 2's %s%s returned %s", axisName(axis), axis == PxArticulationAxis::eSWING1 ? " (locked)" : "",
            tendonJoint ? "a tendon joint" : "NULL");
    }
    else if (!strcmp(name, "mimic-locked-later"))
        c.art->createMimicJoint(*c.j1, PxArticulationAxis::eTWIST, *c.j2, PxArticulationAxis::eTWIST, 1.0f, 0.0f);   // both axes unlocked
    bool added = scene->addArticulation(*c.art);
    if (added && (!strcmp(name, "tendon-axis-changed") || !strcmp(name, "tendon-axis-moved")))
    {
        tendonJoint->setCoefficient(PxArticulationAxis::eSWING1, 1.0f, 1.0f);   // locked in j2 for tendon-axis-changed, unlocked for tendon-axis-moved
        PxArticulationAxis::Enum axis;
        PxReal coefficient, recipCoefficient;
        tendonJoint->getCoefficient(axis, coefficient, recipCoefficient);
        const bool moved = !strcmp(name, "tendon-axis-moved");
        if (moved)
        {
            scene->removeArticulation(*c.art);
            added = scene->addArticulation(*c.art);
        }
        snprintf(setup, sizeof(setup), "in the scene, setCoefficient() to joint 2's eSWING1%s; getCoefficient() then reports %s%s", moved ? "" : " (locked)", axisName(axis),
            moved ? "; removed from the scene and added back" : "");
    }
    else if (added && !strcmp(name, "mimic-locked-later"))
    {
        scene->removeArticulation(*c.art);
        c.j1->setMotion(PxArticulationAxis::eTWIST, PxArticulationMotion::eLOCKED);   // the axis the mimic joint couples
        snprintf(setup, sizeof(setup), "a mimic joint on two unlocked axes; out of the scene, joint 1's eTWIST %s locked; added back",
            c.j1->getMotion(PxArticulationAxis::eTWIST) == PxArticulationMotion::eLOCKED ? "was" : "was not");
        added = scene->addArticulation(*c.art);
    }
    printf("  %s; %d PhysX error(s)\n", setup, gErrors.count - errorsBefore);

    PxArticulationCache* cache = added ? c.art->createCache() : NULL;
    if (!cache)
        printf("  => not simulated: addArticulation() returned false\n");
    else
    {
        c.art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::eVELOCITY);
        for (PxU32 i = 0; i < c.art->getDofs(); ++i)
            cache->jointVelocity[i] = 1.0f;
        c.art->applyCache(*cache, PxArticulationCacheFlag::eVELOCITY);

        bool allFinite = true;
        for (int step = 1; step <= 60; ++step)
        {
            scene->simulate(0.02f);
            scene->fetchResults(true);
            c.art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY);
            for (PxU32 i = 0; i < c.art->getDofs(); ++i)
                allFinite = allFinite && PxIsFinite(cache->jointPosition[i]) && PxIsFinite(cache->jointVelocity[i]);
        }
        printf("  after 60 steps: ");
        printAxis(shownName[0], shown[0], shownAxis[0]);
        printf(", ");
        printAxis(shownName[1], shown[1], shownAxis[1]);
        printf("  => %s after 60 steps\n", allFinite ? "all finite" : "NOT finite");
        cache->release();
    }
    scene->release();
    dispatcher->release();
}

static void runAggregate(PxPhysics& physics)
{
    printf("aggregate\n");
    PxDefaultCpuDispatcher* dispatcher = PxDefaultCpuDispatcherCreate(0);
    PxScene* scene = createScene(physics, dispatcher);
    PxMaterial* mat = physics.createMaterial(0.5f, 0.5f, 0.0f);
    const PxAggregateFilterHint hint = PxGetAggregateFilterHint(PxAggregateType::eGENERIC, false);

    // an aggregate with a rigid box and the articulation of mimic-locked, then added to the scene
    const Chain a = createChain(physics, *mat);
    a.art->createMimicJoint(*a.j1, PxArticulationAxis::eSWING1, *a.j2, PxArticulationAxis::eTWIST, 1.0f, 0.0f);
    PxAggregate* first = physics.createAggregate(8, 8, hint);
    first->addActor(*PxCreateDynamic(physics, PxTransform(PxVec3(2.0f, 0.0f, 0.0f)), PxBoxGeometry(0.1f, 0.1f, 0.1f), *mat, 1.0f));
    first->addArticulation(*a.art);
    const bool firstAdded = scene->addAggregate(*first);
    printf("  addAggregate() with a box and the articulation of mimic-locked returned %s; %u rigid dynamic actor(s) in the scene\n",
        firstAdded ? "true" : "false", scene->getNbActors(PxActorTypeFlag::eRIGID_DYNAMIC));

    // an empty aggregate in the scene, then the same kind of articulation added to it
    const Chain b = createChain(physics, *mat);
    b.art->createMimicJoint(*b.j1, PxArticulationAxis::eSWING1, *b.j2, PxArticulationAxis::eTWIST, 1.0f, 0.0f);
    PxAggregate* second = physics.createAggregate(8, 8, hint);
    scene->addAggregate(*second);
    const bool secondAdded = second->addArticulation(*b.art);
    printf("  PxAggregate::addArticulation() on an aggregate in the scene returned %s; %u actor(s) in that aggregate\n", secondAdded ? "true" : "false",
        second->getNbActors());
    printf("  => addAggregate() %s, PxAggregate::addArticulation() %s\n", firstAdded ? "accepted" : "refused", secondAdded ? "accepted" : "refused");
    scene->release();
    dispatcher->release();
}

int main(int argc, char** argv)
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    PxPhysics* physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    const char* cases[] = { "control", "mimic-locked", "tendon-control", "tendon-locked", "tendon-axis-changed", "tendon-axis-moved", "mimic-locked-later",
        "unlocked-later", "aggregate" };
    for (const char* name : cases)
    {
        bool wanted = argc < 2;
        for (int i = 1; i < argc; ++i)
            wanted = wanted || !strcmp(argv[i], name);
        if (!wanted)
            continue;
        if (!strcmp(name, "aggregate"))
            runAggregate(*physics);
        else
            run(*physics, name);
    }
    physics->release();
    foundation->release();
    return 0;
}
```

</details>

## Notes

- We confirmed the mimic joint's indices with a temporary `printf` (not part of the fix): 255 in the first mimic case, and joint 2's own dof in the second.
- The GPU code looks the dof up the same way (`physx/source/gpuarticulation/src/CUDA/internalConstraints2.cu:641-642`, `1056`, `2420`). The fix covers what reaches the GPU through the API, but not the direct GPU API, whose tendon data carries an axis that is written without a check (`physx/include/PxArticulationTendonData.h:90`). We build and test the CPU library only.
