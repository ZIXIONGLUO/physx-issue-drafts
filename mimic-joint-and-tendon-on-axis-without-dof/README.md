# Articulations: mimic joints and fixed tendon joints accept a locked axis, and the solver then uses an invalid dof index

## Summary

A mimic joint couples one axis of each of two joints. A fixed tendon joint below the tendon's root acts on one axis of its link's inbound joint. In both cases the CPU solver turns the axis into a dof index through the joint's `invDofIds` table and uses that index without a check.

A locked axis has no dof, and `configureJointDofs()` writes the `invDofIds` entries of the axes that are not locked only:

- If the axis was never unlocked, its entry is still `0xff` from the joint core's constructor. The solver then uses index 255, counted from the joint's first dof. The mimic joint writes into a local `PxReal[3]` and reads local arrays on the stack, and reads the articulation's joint positions on the heap. The tendon reads the articulation's joint positions and world motion matrix on the heap.
- If the axis was unlocked when the articulation was last added to a scene, its entry keeps the dof index it had then (the stale entry of #506), which can now belong to another joint.

In release and profile builds nothing prevents this, and no error is reported:

- `createMimicJoint()` and `createTendonJoint()` do not look at the axis's motion, and `setMotion()` locks an axis that a mimic joint or a tendon joint uses.
- `PxArticulationTendonJoint::setCoefficient()` moves a tendon joint to another axis without a check, also while the articulation is in a scene, where the new axis takes effect at once.

Debug and checked builds refuse to add an articulation whose mimic joint couples a locked axis (`NpScene.cpp:1039-1047`, under `#if PX_CHECKED`). That check is in `PxScene::addArticulation()` only: an articulation added through an aggregate goes to `addArticulationInternal()` directly (`NpAggregate.cpp:200` and `436`). There is no such check for tendon joints; the tendon setup has a `PX_ASSERT` on the axis's motion, which only debug builds compile in (`PX_ENABLE_ASSERTS` follows `PX_DEBUG`, `PxPreprocessor.h:247-253`).

Separately, `setCoefficient()` does not store the new axis in the tendon joint's core. The simulation gets the new axis, but `getCoefficient()` keeps reporting the old one, and when the articulation is added to a scene again, the tendon joint is built from the core's axis.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

The animation shows the mimic-locked and mimic-locked-later cases of the reproduction program below. It is drawn from the link poses at every step of one run, recorded by a separate program with the same setup. Fixed base, no gravity, no damping, no joint friction; both revolute joints start at 1 rad/s.

- Row 1: `createMimicJoint()` on the locked eSWING1 axis of joint 1. Left (PhysX 5.9.0): the mimic joint is created and simulated without an error. There is nothing it could couple, yet joint 2 stays near 0 the whole time. The grey chain behind it is the same articulation without the mimic joint. Right (with the fix): `PxScene::addArticulation()` reports an error and returns false, so nothing is simulated.
- Row 2: a valid mimic joint (twist of joint 1 with twist of joint 2), then `setMotion()` locks the twist of joint 1 while the articulation is out of the scene, and it is added back. Left: joint 2 starts at 1 rad/s and nothing else acts on it, yet it never moves. The locked axis kept its old dof index 0, which is now joint 2's own dof, so the mimic joint couples joint 2 with itself. Right: adding the articulation back reports an error and returns false.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28, release configuration. The current `main` (`da950a3`) has the same code and behaves the same way (counts below).

## Cause

Line numbers are at `517a0073`.

`configureJointDofs()` writes `invDofIds` for the axes that are not locked only (`physx/source/lowleveldynamics/include/DyFeatherstoneArticulationJointData.h:70-90`). A locked axis keeps `0xff` from the constructor (`DyArticulationJointCore.h:135`) or its previous index:

```cpp
for (PxU8 i = 0; i < DY_MAX_DOF; ++i)
{
    if (joint->motion[i] != PxArticulationMotion::eLOCKED)
    {
        joint->invDofIds[i] = nbDof;
        joint->dofIds[nbDof] = i;
        ...
```

The mimic joint uses the entry as an index (`physx/source/lowleveldynamics/src/DyArticulationMimicJoint.cpp`):

```cpp
// setupMimicJointInternal(), lines 213-214
const PxU32 dofA = artData.getLink(linkA).inboundJoint->invDofIds[mimicJointCore.axisA];
const PxU32 dofB = artData.getLink(linkB).inboundJoint->invDofIds[mimicJointCore.axisB];

// computeMimicJointSelfResponse(), lines 58-59
const PxReal testJointImpulses[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
const PxReal* testJointImpulse = testJointImpulses[dof];

// solveInternalMimicJointConstraints(), lines 290, 297-301, 306-319
const PxReal qA = jointPositions[jointOffsetA + dofA];
PxReal jointDofSpeedsA[3] = {0, 0, 0};
qADot = jointDofSpeedsA[dofA];
PxReal jointImpulseA[3] = {0, 0, 0};
jointImpulseA[dofA] = jointDofImpA;
```

So does the fixed tendon setup (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:2762-2767`; the same lookup at 2958-2961), which then reads the world motion matrix at that index (2779, 2787, 2967, 2975) and the joint position while it solves the tendon (4810):

```cpp
PX_ASSERT(joint.motion[tendonJointAxis] != PxArticulationMotion::eLOCKED);

//Cm::SpatialVector cImpulse;
PxU32 dofIndex = joint.invDofIds[tendonJointAxis];

tendonJoint.startJointOffset = PxTo16(jointDatum.jointOffset + dofIndex);
```

`createMimicJoint()` (`NpArticulationReducedCoordinate.cpp`), `createTendonJoint()` and `PxArticulationTendonJoint::setCoefficient()` (`NpArticulationTendon.cpp`) do not check the axis's motion, and `setMotion()` (`NpArticulationJointReducedCoordinate.cpp`) does not check whether a mimic joint or a tendon joint uses the axis.

`setCoefficient()` writes the coefficients into the core and passes the axis to the simulation only (`NpArticulationTendon.cpp:609-615`):

```cpp
mCore.coefficient = coefficient;
mCore.recipCoefficient = recipCoefficient;

if (mCore.mTendonSim)
{
    mCore.mTendonSim->setTendonJointCoefficient(mCore, axis, coefficient, recipCoefficient);
}
```

`getCoefficient()` reads the core (`NpArticulationTendon.cpp:626`), and so does the simulation when it adds the tendon joint (`ScArticulationTendonSim.cpp:303`). `Sc::ArticulationTendonJointCore::setCoefficient()` stores all three and passes them on (`ScArticulationTendonJointCore.cpp:34-44`), but nothing calls it.

## Fix

A suggestion (8 files, +76 / -16 lines). The axes are checked where the articulation enters a scene, which is where the solver starts to use them, so they can be set in any order before that.

- `NpArticulationReducedCoordinate::mimicJointAndTendonAxesUnlocked()` returns false if a mimic joint, or a fixed tendon joint below its tendon's root, acts on an axis that is locked in its joint, or if such a tendon joint is on a link without an inbound joint. The solver reads that joint without a check: for a tendon joint right below the root at `DyFeatherstoneArticulation.cpp:2950-2961` (2952 is an assert, compiled in debug builds only), for the ones further down at 2758. With PhysX 5.9.0, a release build accepts such a tendon joint on the root link and crashes in the first `simulate()` (second check below). The root tendon joint's axis is not used by the solver and is not checked.
- `createTendonJoint()` checks in checked builds that the link's parent is the parent tendon joint's link (`NpArticulationTendon.cpp:746-753`), but calls through the link's inbound joint for that (751), and `getInboundJoint()` returns NULL for the root link: with PhysX 5.9.0 a checked build crashes there. The fix checks the inbound joint first, so a checked build refuses such a tendon joint with that check's own error when it is created.
- `PxScene::addArticulation()` reports an error and returns false in that case, in every build. This replaces the checked-build check for mimic joints, whose error changes from eINVALID_PARAMETER to eINVALID_OPERATION with a new text. `PxScene::addAggregate()` does the same for the articulations of the aggregate, and `PxAggregate::addArticulation()` for an articulation added to an aggregate that is already in a scene; both check before they change anything. `PxScene::addCollection()` adds articulations and aggregates through `addArticulation()` and `addAggregate()` (`NpScene.cpp:2209`, `2215`), but ignores what they return.
- While the articulation is in a scene, `PxArticulationTendonJoint::setCoefficient()` refuses a locked axis below the root with an error, because the new axis takes effect at once. In every case it now stores the axis through `Sc::ArticulationTendonJointCore::setCoefficient()`, so `getCoefficient()` and a later `addArticulation()` see it.
- The header documentation states the requirement. The documentation of `createTendonJoint()` said that no tendon joint's axis may be locked; it now says that the root's axis is not checked.
- When an articulation leaves a scene, `NpScene::removeArticulationTendons()` clears the pointer to the deleted tendon simulation object in every fixed tendon joint and every spatial tendon attachment (see below).

Apart from `setCoefficient()` now keeping the axis it sets, valid configurations behave as before. A configuration that the solver could not handle, which release builds used to simulate with out-of-range indices, now fails to enter the scene.

The redesign makes the axes settable in any order out of a scene, so changing a tendon joint's axis after the articulation was in a scene means `removeArticulation()`, `setCoefficient()`, `addArticulation()`. That path hits a separate problem in PhysX 5.9.0. Removing an articulation deletes its tendons' simulation objects (`ScScene.cpp:1792-1796`, and 1779-1783 for spatial tendons), whose destructors clear only the tendon core's pointer (`ScArticulationTendonSim.cpp:216-219`, and 52-55 for spatial tendons). Every tendon joint and attachment keeps its own pointer (set at `ScArticulationTendonSim.cpp:312` and `167`), and their setters call through it when it is not NULL: `PxArticulationTendonJoint::setCoefficient()` (`NpArticulationTendon.cpp:612-615`), and `setRestLength()`, `setLimitParameters()`, `setRelativeOffset()` and `setCoefficient()` of `PxArticulationAttachment` (117-118, 147-148, 175-176, 202-203). They then write into the deleted object. We checked this with a test allocator that fills every freed block with 0xDD and keeps it: a tendon joint's or an attachment's `setCoefficient()` after `removeArticulation()` crashes with PhysX 5.9.0 and returns normally with the fix; in the scene both return normally in both builds (first check below).

<details>
<summary>Two checks with their own programs (not part of the fix)</summary>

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

Second check: a fixed tendon joint below the tendon's root on the root link, built against the release libraries and against the checked libraries (for the checked libraries the program was compiled with `PX_CHECKED=1` and `PX_SUPPORT_PVD=1`).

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

The program (full source below) builds a three-link articulation: fixed base, no gravity, no damping, no joint friction, two revolute joints about X (twist unlocked, every other axis locked), every dof started at 1 rad/s. The articulation cases run 60 steps of 0.02 s and print two joint axes every 10 steps. The tendons have a stiffness of 10.

- **control**: no mimic joint and no tendon.
- **mimic-locked**: `createMimicJoint(joint 1 eSWING1, joint 2 eTWIST)`. eSWING1 of joint 1 is locked and was never unlocked, so its entry is `0xff`.
- **tendon-control**: a fixed tendon rooted at link 1, with a tendon joint on joint 2's eTWIST, which is not locked: the tendon holds joint 2 near 0.
- **tendon-locked**: the same tendon with the tendon joint on joint 2's eSWING1, which is locked and was never unlocked.
- **tendon-axis-changed**: the tendon of tendon-control. While the articulation is in the scene, `setCoefficient()` moves the tendon joint to eSWING1 (locked).
- **tendon-axis-moved**: joint 2 is spherical with eTWIST and eSWING1 unlocked, and the tendon joint is on eTWIST. While the articulation is in the scene, `setCoefficient()` moves it to eSWING1; then the articulation is removed from the scene and added back. The program prints joint 2's two axes.
- **mimic-locked-later**: a valid mimic joint (eTWIST of both joints). The articulation is removed from the scene, `setMotion(joint 1 eTWIST, eLOCKED)` is called, and it is added back.
- **unlocked-later**: a tendon joint created on joint 2's eSWING1 while it is locked; then joint 2 is made spherical with eSWING1 unlocked, and the articulation is added. This order works in both builds.
- **aggregate**: the articulation of mimic-locked in an aggregate with a rigid box, added with `addAggregate()`; and the same kind of articulation added to an aggregate that is already in the scene.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| mimic-locked | simulated, no error; joint 2 stays near 0 (control: +0.18 rad at step 10, -0.22 rad at step 60) | `addArticulation()` reports an error and returns false |
| tendon-locked | simulated, no error; in the run below the same motion as control: the tendon has no effect | `addArticulation()` reports an error and returns false |
| tendon-axis-changed | accepted, no error; `getCoefficient()` still reports eTWIST; in the run below the same motion as control: the tendon no longer acts | `setCoefficient()` refused with an error; the tendon keeps holding joint 2 as in tendon-control |
| tendon-axis-moved | `getCoefficient()` reports eTWIST; after the articulation is added back, the tendon holds eTWIST and eSWING1 turns freely | `getCoefficient()` reports eSWING1; the tendon holds eSWING1 and eTWIST turns freely |
| mimic-locked-later | `setMotion()` applied, no error; joint 2, started at 1 rad/s, never moves | `setMotion()` applied; adding the articulation back reports an error and returns false |
| unlocked-later | added; the tendon holds eSWING1 | the same |
| aggregate | both accepted without an error | both refused with an error; the scene and the aggregate stay empty |

The cases mimic-locked, tendon-locked and tendon-axis-changed read memory outside the joint's arrays (mimic-locked-later reads joint 2's dof, inside them), so what they print can change from run to run. We ran the program 100 times on each build, each run in its own process with all cases in it, and counted per case how many different outputs there were and how the case ended. The counts change from batch to batch. Run alone (the case name as the argument), tendon-locked and tendon-axis-changed each printed the same numbers as control in 40 of 40 runs with PhysX 5.9.0: the tendon silently has no effect.

```
PhysX 5.9.0
control:               1 different output(s) in 100 runs; all finite after 60 steps in 100
mimic-locked:          2 different output(s) in 100 runs; all finite after 60 steps in 97, NOT finite after 60 steps in 3
tendon-control:        1 different output(s) in 100 runs; all finite after 60 steps in 100
tendon-locked:         6 different output(s) in 100 runs; all finite after 60 steps in 89, NOT finite after 60 steps in 11
tendon-axis-changed:   9 different output(s) in 100 runs; all finite after 60 steps in 96, NOT finite after 60 steps in 4
tendon-axis-moved:     1 different output(s) in 100 runs; all finite after 60 steps in 100
mimic-locked-later:    1 different output(s) in 100 runs; all finite after 60 steps in 100
unlocked-later:        1 different output(s) in 100 runs; all finite after 60 steps in 100
aggregate:             1 different output(s) in 100 runs; addAggregate() accepted, PxAggregate::addArticulation() accepted in 100

main (da950a3)
control:               1 different output(s) in 100 runs; all finite after 60 steps in 100
mimic-locked:          1 different output(s) in 100 runs; all finite after 60 steps in 100
tendon-control:        1 different output(s) in 100 runs; all finite after 60 steps in 100
tendon-locked:         12 different output(s) in 100 runs; all finite after 60 steps in 75, NOT finite after 60 steps in 25
tendon-axis-changed:   3 different output(s) in 100 runs; all finite after 60 steps in 68, NOT finite after 60 steps in 32
tendon-axis-moved:     1 different output(s) in 100 runs; all finite after 60 steps in 100
mimic-locked-later:    1 different output(s) in 100 runs; all finite after 60 steps in 100
unlocked-later:        1 different output(s) in 100 runs; all finite after 60 steps in 100
aggregate:             1 different output(s) in 100 runs; addAggregate() accepted, PxAggregate::addArticulation() accepted in 100

With the fix
control:               1 different output(s) in 100 runs; all finite after 60 steps in 100
mimic-locked:          1 different output(s) in 100 runs; not simulated: addArticulation() returned false in 100
tendon-control:        1 different output(s) in 100 runs; all finite after 60 steps in 100
tendon-locked:         1 different output(s) in 100 runs; not simulated: addArticulation() returned false in 100
tendon-axis-changed:   1 different output(s) in 100 runs; all finite after 60 steps in 100
tendon-axis-moved:     1 different output(s) in 100 runs; all finite after 60 steps in 100
mimic-locked-later:    1 different output(s) in 100 runs; not simulated: addArticulation() returned false in 100
unlocked-later:        1 different output(s) in 100 runs; all finite after 60 steps in 100
aggregate:             1 different output(s) in 100 runs; addAggregate() refused, PxAggregate::addArticulation() refused in 100
```

The control and tendon-control cases print the same with all three builds:

```
control
  setup: no mimic joint or tendon; 0 PhysX error(s)
  step      joint 1 (rad)      joint 2 (rad)      joint 1 (rad/s)      joint 2 (rad/s)
    10             0.2058             0.1838               1.0761               0.7842
    20             0.4399             0.2850               1.2554               0.2522
    30             0.7120             0.2685               1.4430              -0.3543
    40             1.0175             0.1394               1.5860              -0.8505
    50             1.3412            -0.0537               1.6245              -0.9870
    60             1.6577            -0.2213               1.5316              -0.6580
  => all finite after 60 steps

tendon-control
  setup: createTendonJoint(on l2, eTWIST) returned a tendon joint; 0 PhysX error(s)
  step      joint 1 (rad)      joint 2 (rad)      joint 1 (rad/s)      joint 2 (rad/s)
    10             0.2674            -0.0154               1.3525              -0.1255
    20             0.5241             0.0038               1.3486              -0.1130
    30             0.7875             0.0013               1.2988               0.0460
    40             1.0508            -0.0009               1.3117               0.0049
    50             1.3132             0.0000               1.3156              -0.0078
    60             1.5758             0.0001               1.3128               0.0012
  => all finite after 60 steps
```

<details>
<summary>Output with PhysX 5.9.0 (one run)</summary>

```
mimic-locked
  setup: createMimicJoint(j1 eSWING1 (locked), j2 eTWIST) returned a mimic joint; 0 PhysX error(s)
  step      joint 1 (rad)      joint 2 (rad)      joint 1 (rad/s)      joint 2 (rad/s)
    10             0.2627            -0.0002               1.3161              -0.0099
    20             0.5253            -0.0002               1.3155              -0.0081
    30             0.7878            -0.0001               1.3147              -0.0055
    40             1.0504            -0.0002               1.3154              -0.0077
    50             1.3130            -0.0002               1.3160              -0.0097
    60             1.5756            -0.0003               1.3163              -0.0105
  => all finite after 60 steps

tendon-locked
  setup: createTendonJoint(on l2, eSWING1 (locked)) returned a tendon joint; 0 PhysX error(s)
  step      joint 1 (rad)      joint 2 (rad)      joint 1 (rad/s)      joint 2 (rad/s)
    10             0.2058             0.1838               1.0761               0.7842
    20             0.4399             0.2850               1.2554               0.2522
    30             0.7120             0.2685               1.4430              -0.3543
    40             1.0175             0.1394               1.5860              -0.8505
    50             1.3412            -0.0537               1.6245              -0.9870
    60             1.6577            -0.2213               1.5316              -0.6580
  => all finite after 60 steps

tendon-axis-changed
  setup: in the scene, setCoefficient(eSWING1 (locked)); getCoefficient() reports eTWIST; 0 PhysX error(s)
  step      joint 1 (rad)      joint 2 (rad)      joint 1 (rad/s)      joint 2 (rad/s)
    10             0.2058             0.1838               1.0761               0.7842
    20             0.4399             0.2850               1.2554               0.2522
    30             0.7120             0.2685               1.4430              -0.3543
    40             1.0175             0.1394               1.5860              -0.8505
    50             1.3412            -0.0537               1.6245              -0.9870
    60             1.6577            -0.2213               1.5316              -0.6580
  => all finite after 60 steps

tendon-axis-moved
  setup: in the scene, setCoefficient(eSWING1); getCoefficient() reports eTWIST; removed from the scene and added back; 0 PhysX error(s)
  step    j2 eTWIST (rad)   j2 eSWING1 (rad)    j2 eTWIST (rad/s)   j2 eSWING1 (rad/s)
    10            -0.0154             0.2002              -0.1436               1.0067
    20             0.0075             0.4008              -0.0456               0.9978
    30            -0.0035             0.6012               0.0485               1.0043
    40             0.0032             0.8012              -0.0012               0.9963
    50            -0.0016             1.0008               0.0049               0.9992
    60             0.0011             1.2002               0.0362               0.9927
  => all finite after 60 steps

mimic-locked-later
  setup: setMotion(j1 eTWIST, eLOCKED) was applied; added back to the scene; 0 PhysX error(s)
  step      joint 1 (rad)      joint 2 (rad)      joint 1 (rad/s)      joint 2 (rad/s)
    10             locked             0.0000               locked               0.0000
    20             locked             0.0000               locked               0.0000
    30             locked             0.0000               locked               0.0000
    40             locked             0.0000               locked               0.0000
    50             locked             0.0000               locked               0.0000
    60             locked             0.0000               locked               0.0000
  => all finite after 60 steps

unlocked-later
  setup: createTendonJoint(on l2, eSWING1 (locked)) returned a tendon joint; then j2 spherical, eSWING1 unlocked; 0 PhysX error(s)
  step    j2 eTWIST (rad)   j2 eSWING1 (rad)    j2 eTWIST (rad/s)   j2 eSWING1 (rad/s)
    10             0.1837            -0.0000               0.7842              -0.0020
    20             0.2850             0.0000               0.2521              -0.0000
    30             0.2684            -0.0000              -0.3543               0.0000
    40             0.1394            -0.0000              -0.8504               0.0001
    50            -0.0537            -0.0000              -0.9869               0.0001
    60            -0.2213            -0.0000              -0.6579               0.0001
  => all finite after 60 steps

aggregate
  addAggregate() with a box and that articulation returned true; the scene has 1 rigid dynamic actor(s)
  PxAggregate::addArticulation() on an aggregate in the scene returned true; the aggregate has 3 actor(s)
  => addAggregate() accepted, PxAggregate::addArticulation() accepted
```

</details>

<details>
<summary>Output with the fix</summary>

```
mimic-locked
  PhysX error 8: PxScene::addArticulation(): a mimic joint or a fixed tendon joint acts on an axis that is locked in its joint, or a fixed tendon joint is on a link without an inbound joint. Call will be ignored.
  setup: createMimicJoint(j1 eSWING1 (locked), j2 eTWIST) returned a mimic joint; 1 PhysX error(s)
  => not simulated: addArticulation() returned false

tendon-locked
  PhysX error 8: PxScene::addArticulation(): a mimic joint or a fixed tendon joint acts on an axis that is locked in its joint, or a fixed tendon joint is on a link without an inbound joint. Call will be ignored.
  setup: createTendonJoint(on l2, eSWING1 (locked)) returned a tendon joint; 1 PhysX error(s)
  => not simulated: addArticulation() returned false

tendon-axis-changed
  PhysX error 8: PxArticulationTendonJoint::setCoefficient(): the axis is locked in the link's inbound joint. Call will be ignored.
  setup: in the scene, setCoefficient(eSWING1 (locked)); getCoefficient() reports eTWIST; 1 PhysX error(s)
  step      joint 1 (rad)      joint 2 (rad)      joint 1 (rad/s)      joint 2 (rad/s)
    10             0.2674            -0.0154               1.3525              -0.1255
    20             0.5241             0.0038               1.3486              -0.1130
    30             0.7875             0.0013               1.2988               0.0460
    40             1.0508            -0.0009               1.3117               0.0049
    50             1.3132             0.0000               1.3156              -0.0078
    60             1.5758             0.0001               1.3128               0.0012
  => all finite after 60 steps

tendon-axis-moved
  setup: in the scene, setCoefficient(eSWING1); getCoefficient() reports eSWING1; removed from the scene and added back; 0 PhysX error(s)
  step    j2 eTWIST (rad)   j2 eSWING1 (rad)    j2 eTWIST (rad/s)   j2 eSWING1 (rad/s)
    10             0.1837            -0.0000               0.7842              -0.0020
    20             0.2850             0.0000               0.2521              -0.0000
    30             0.2684            -0.0000              -0.3543               0.0000
    40             0.1394            -0.0000              -0.8504               0.0001
    50            -0.0537            -0.0000              -0.9869               0.0001
    60            -0.2213            -0.0000              -0.6579               0.0001
  => all finite after 60 steps

mimic-locked-later
  PhysX error 8: PxScene::addArticulation(): a mimic joint or a fixed tendon joint acts on an axis that is locked in its joint, or a fixed tendon joint is on a link without an inbound joint. Call will be ignored.
  setup: setMotion(j1 eTWIST, eLOCKED) was applied; added back to the scene; 1 PhysX error(s)
  => not simulated: addArticulation() returned false

unlocked-later
  setup: createTendonJoint(on l2, eSWING1 (locked)) returned a tendon joint; then j2 spherical, eSWING1 unlocked; 0 PhysX error(s)
  step    j2 eTWIST (rad)   j2 eSWING1 (rad)    j2 eTWIST (rad/s)   j2 eSWING1 (rad/s)
    10             0.1837            -0.0000               0.7842              -0.0020
    20             0.2850             0.0000               0.2521              -0.0000
    30             0.2684            -0.0000              -0.3543               0.0000
    40             0.1394            -0.0000              -0.8504               0.0001
    50            -0.0537            -0.0000              -0.9869               0.0001
    60            -0.2213            -0.0000              -0.6579               0.0001
  => all finite after 60 steps

aggregate
  PhysX error 8: PxScene::addAggregate(): in an articulation of the aggregate, a mimic joint or a fixed tendon joint acts on an axis that is locked in its joint, or a fixed tendon joint is on a link without an inbound joint. Call will be ignored.
  addAggregate() with a box and that articulation returned false; the scene has 0 rigid dynamic actor(s)
  PhysX error 8: PxAggregate::addArticulation(): a mimic joint or a fixed tendon joint acts on an axis that is locked in its joint, or a fixed tendon joint is on a link without an inbound joint. Call will be ignored.
  PxAggregate::addArticulation() on an aggregate in the scene returned false; the aggregate has 0 actor(s)
  => addAggregate() refused, PxAggregate::addArticulation() refused
```

</details>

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
// every dof started at 1 rad/s. 60 steps of 0.02 s; two joint axes are printed every 10 steps. The tendons have a stiffness of 10.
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
static void printAxis(PxArticulationJointReducedCoordinate* joint, PxArticulationAxis::Enum axis, bool speed, int width)
{
    if (joint->getMotion(axis) == PxArticulationMotion::eLOCKED)
        printf("   %*s", width, "locked");
    else
        printf("   %*.4f", width, speed ? joint->getJointVelocity(axis) : joint->getJointPosition(axis));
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
    char setup[200] = "no mimic joint or tendon";
    PxArticulationTendonJoint* tendonJoint = NULL;
    if (!strcmp(name, "mimic-locked"))
        snprintf(setup, sizeof(setup), "createMimicJoint(j1 eSWING1 (locked), j2 eTWIST) returned %s",
            c.art->createMimicJoint(*c.j1, PxArticulationAxis::eSWING1, *c.j2, PxArticulationAxis::eTWIST, 1.0f, 0.0f) ? "a mimic joint" : "NULL");
    else if (!strcmp(name, "unlocked-later"))
    {
        tendonJoint = addTendon(c, PxArticulationAxis::eSWING1);
        c.j2->setJointType(PxArticulationJointType::eSPHERICAL);
        c.j2->setMotion(PxArticulationAxis::eSWING1, PxArticulationMotion::eFREE);
        snprintf(setup, sizeof(setup), "createTendonJoint(on l2, eSWING1 (locked)) returned %s; then j2 spherical, eSWING1 unlocked",
            tendonJoint ? "a tendon joint" : "NULL");
        shown[0] = c.j2;
        shownAxis[1] = PxArticulationAxis::eSWING1;
        shownName[0] = "j2 eTWIST";
        shownName[1] = "j2 eSWING1";
    }
    else if (!strncmp(name, "tendon-", 7))
    {
        if (!strcmp(name, "tendon-axis-moved"))
        {
            c.j2->setJointType(PxArticulationJointType::eSPHERICAL);
            c.j2->setMotion(PxArticulationAxis::eSWING1, PxArticulationMotion::eFREE);
            shown[0] = c.j2;
            shownAxis[1] = PxArticulationAxis::eSWING1;
            shownName[0] = "j2 eTWIST";
            shownName[1] = "j2 eSWING1";
        }
        const PxArticulationAxis::Enum axis = !strcmp(name, "tendon-locked") ? PxArticulationAxis::eSWING1 : PxArticulationAxis::eTWIST;
        tendonJoint = addTendon(c, axis);
        snprintf(setup, sizeof(setup), "createTendonJoint(on l2, %s%s) returned %s", axisName(axis), axis == PxArticulationAxis::eSWING1 ? " (locked)" : "",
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
        snprintf(setup, sizeof(setup), "in the scene, setCoefficient(eSWING1%s); getCoefficient() reports %s%s", moved ? "" : " (locked)", axisName(axis),
            moved ? "; removed from the scene and added back" : "");
    }
    else if (added && !strcmp(name, "mimic-locked-later"))
    {
        scene->removeArticulation(*c.art);
        c.j1->setMotion(PxArticulationAxis::eTWIST, PxArticulationMotion::eLOCKED);   // the axis the mimic joint couples
        snprintf(setup, sizeof(setup), "setMotion(j1 eTWIST, eLOCKED) was %s; added back to the scene",
            c.j1->getMotion(PxArticulationAxis::eTWIST) == PxArticulationMotion::eLOCKED ? "applied" : "not applied");
        added = scene->addArticulation(*c.art);
    }
    printf("  setup: %s; %d PhysX error(s)\n", setup, gErrors.count - errorsBefore);

    PxArticulationCache* cache = added ? c.art->createCache() : NULL;
    if (!cache)
        printf("  => not simulated: addArticulation() returned false\n");
    else
    {
        c.art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::eVELOCITY);
        for (PxU32 i = 0; i < c.art->getDofs(); ++i)
            cache->jointVelocity[i] = 1.0f;
        c.art->applyCache(*cache, PxArticulationCacheFlag::eVELOCITY);

        printf("  step   %10s (rad)   %10s (rad)   %10s (rad/s)   %10s (rad/s)\n", shownName[0], shownName[1], shownName[0], shownName[1]);
        bool allFinite = true;
        for (int step = 1; step <= 60; ++step)
        {
            scene->simulate(0.02f);
            scene->fetchResults(true);
            c.art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY);
            for (PxU32 i = 0; i < c.art->getDofs(); ++i)
                allFinite = allFinite && PxIsFinite(cache->jointPosition[i]) && PxIsFinite(cache->jointVelocity[i]);
            if (step % 10 == 0)
            {
                printf("  %4d", step);
                for (int k = 0; k < 4; ++k)
                    printAxis(shown[k % 2], shownAxis[k % 2], k >= 2, k >= 2 ? 18 : 16);
                printf("\n");
            }
        }
        printf("  => %s after 60 steps\n", allFinite ? "all finite" : "NOT finite");
        cache->release();
    }
    printf("\n");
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
    printf("  addAggregate() with a box and that articulation returned %s; the scene has %u rigid dynamic actor(s)\n", firstAdded ? "true" : "false",
        scene->getNbActors(PxActorTypeFlag::eRIGID_DYNAMIC));

    // an empty aggregate in the scene, then the same kind of articulation added to it
    const Chain b = createChain(physics, *mat);
    b.art->createMimicJoint(*b.j1, PxArticulationAxis::eSWING1, *b.j2, PxArticulationAxis::eTWIST, 1.0f, 0.0f);
    PxAggregate* second = physics.createAggregate(8, 8, hint);
    scene->addAggregate(*second);
    const bool secondAdded = second->addArticulation(*b.art);
    printf("  PxAggregate::addArticulation() on an aggregate in the scene returned %s; the aggregate has %u actor(s)\n", secondAdded ? "true" : "false",
        second->getNbActors());
    printf("  => addAggregate() %s, PxAggregate::addArticulation() %s\n\n", firstAdded ? "accepted" : "refused", secondAdded ? "accepted" : "refused");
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

- The mimic joint writes out of range on the stack (`jointImpulseA[dofA]`); the tendon only reads out of range on the heap. What they read depends on the memory there, not on the scene, which is why the results vary between runs.
- We confirmed both mimic cases with a temporary `printf` after `DyArticulationMimicJoint.cpp:214` (not part of the fix). mimic-locked: `dofA` is 255 while joint 1 has 1 dof. mimic-locked-later: `dofA` is 0 while joint 1 has 0 dofs, and `dofB` is 0; both joints start at dof offset 0, so both indices point to joint 2's dof.
- Row 2 of the animation goes through the stale entry of #506. With that entry reset to `0xff`, the same case would index out of range like row 1.
- The GPU articulation code looks the dof up the same way, for mimic joints (`physx/source/gpuarticulation/src/CUDA/internalConstraints2.cu:641-642`) and for tendon joints (1056, 2420). The fix covers what reaches the GPU through the API, but not the direct GPU API: `PxGpuTendonJointCoefficientData` carries an axis (`physx/include/PxArticulationTendonData.h:90`) that `setArticulationData()` writes without a check. We build and test the CPU library only.
