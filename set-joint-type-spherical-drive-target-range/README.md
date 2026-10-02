# Articulations: the drive of a spherical joint with one unlocked axis spins the link when its target is outside [-Pi, Pi]

## Summary

A spherical joint reads its angles from the link orientation, so they are always between -Pi and Pi. With one unlocked axis, its drive pushes on the difference between target and angle. A target outside [-Pi, Pi] can therefore never be reached, and the drive spins the link without end.

Such a target is easy to get: a revolute joint accepts targets up to 2 Pi, and `setJointType(eSPHERICAL)` keeps them. Release builds also take one on a spherical joint directly; only debug and checked builds refuse it.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

A revolute joint is held at 4 rad by its drive. While the articulation is out of the scene, the joint is made spherical; then the articulation is added back. Watch the first second after that:

- Right (with the fix): the link stays where it was.
- Left (PhysX 5.9.0): the joint now reads -2.28 rad for the same orientation, the drive still aims at 4 rad, and the link spins: 4.87 turns in 2 s.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. The current `main` (`da950a3`) behaves the same.

## Cause

Line numbers are at `517a0073`.

- `setJointType()` only sets the type (`physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp:78-90`). The range checks for spherical joints are in `setDriveTarget()` (392) and `setJointPosition()` (545), and exist in debug and checked builds only.
- A spherical joint's angles are taken from its rotation the short way, so each is in [-Pi, Pi] (`physx/source/lowleveldynamics/src/DyFeatherstoneForwardDynamic.cpp:1993-2001`; TGS: 1669-1695).
- With one unlocked axis, the drive error is target minus angle (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:2391-2398`). For a target of 4 rad it is at least 0.86 rad, whatever the angle. With two or three unlocked axes, the drive takes the shortest way to the target rotation instead (2315, 2373-2376) and does not spin. The GPU code splits the same way (`physx/source/gpuarticulation/src/CUDA/internalConstraints2.cu:168-231`).

## Fix

A suggestion (4 files, +63 / -2 lines). When an articulation is added to a scene, a spherical joint with exactly one unlocked axis gets that axis's drive target and joint angle wrapped into [-Pi, Pi]. That is the same orientation, so nothing else changes.

- It runs where each joint enters the scene (`NpScene::addArticulationInternal()`, right after `addArticulationLink()`), which every way of adding an articulation passes. From there on the joint's axes cannot change, so it is known how the drive reads the target.
- Joints with two or three unlocked axes, values already in range, and values that are not finite are left alone.
- `setJointType()` is not changed, because the axes can still change after it.
- Not covered: limits beyond Pi (they have no equivalent in [-Pi, Pi]), and targets given while the articulation is in a scene (`setDriveTarget()` in release builds, `applyCache()`, the direct GPU API).

Wrapping the drive error in the solver would cover those too, but it would change how valid targets near Pi are reached (the short way through Pi can run into a limit), and it needs a CUDA change that we cannot test.

```diff
diff --git a/physx/include/PxArticulationJointReducedCoordinate.h b/physx/include/PxArticulationJointReducedCoordinate.h
index f8b5e6f4c..9e5b66fbf 100644
--- a/physx/include/PxArticulationJointReducedCoordinate.h
+++ b/physx/include/PxArticulationJointReducedCoordinate.h
@@ -225,7 +225,9 @@ namespace physx
 		\note This call is not allowed while the simulation is running.
 		\note This method should not be used after the direct GPU API has been enabled and initialized. See #PxDirectGPUAPI for the details.
 
-		\note For spherical joints, target must be in range [-Pi, Pi].
+		\note For spherical joints, target must be in range [-Pi, Pi]. When the articulation is added to a scene, a spherical joint with one unlocked
+		rotation axis that holds a target outside this range on that axis, for example one kept by setJointType() from a revolute joint, gets the
+		same angle in this range instead; getDriveTarget() then returns it.
 
 		\note The target is specified in the parent frame of the joint. If Gp, Gc are the parent and child actor poses in the world frame and Lp, Lc are the parent and child joint frames expressed in the parent and child actor frames then the joint will drive the parent and child links to poses that obey Gp * Lp * J = Gc * Lc. For joints restricted to angular motion, J has the form PxTransform(PxVec3(PxZero), PxExp(PxVec3(twistTarget, swing1Target, swing2Target))).  For joints restricted to linear motion, J has the form PxTransform(PxVec3(XTarget, YTarget, ZTarget), PxQuat(PxIdentity)).
 
@@ -431,7 +433,9 @@ namespace physx
 
 		\note This method should not be used after the direct GPU API has been enabled and initialized. See #PxDirectGPUAPI for the details.
 
-		\note For PxArticulationJointType::eSPHERICAL, jointPos must be in range [-Pi, Pi].
+		\note For PxArticulationJointType::eSPHERICAL, jointPos must be in range [-Pi, Pi]. When the articulation is added to a scene, a spherical
+		joint with one unlocked rotation axis that holds a joint position outside this range on that axis gets the same angle in this range
+		instead; getJointPosition() then returns it.
 		\note For PxArticulationJointType::eREVOLUTE, jointPos must be in range [-2*Pi, 2*Pi].
 		\note For PxArticulationJointType::eREVOLUTE_UNWRAPPED, jointPos must be in range [-PX_MAX_REAL, PX_MAX_REAL].
 		\note For PxArticulationJointType::ePRISMATIC, jointPos must be in range [-PX_MAX_REAL, PX_MAX_REAL].
diff --git a/physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp b/physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp
index ef60ba0ef..690975baf 100644
--- a/physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp
+++ b/physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp
@@ -89,6 +89,59 @@ void NpArticulationJointReducedCoordinate::setJointType(PxArticulationJointType:
 	scSetJointType(jointType);
 }
 
+// the same angle in [-Pi, Pi]; the clamp only catches rounding, which can matter for angles beyond 2 Pi
+static PxReal wrapToPi(PxReal angle)
+{
+	return PxClamp(angle - PxTwoPi * PxFloor((angle + PxPi) / PxTwoPi), -PxPi, PxPi);
+}
+
+// Called when the articulation is added to a scene. A spherical joint reads its angles from the link orientation, in [-Pi, Pi]. With one
+// unlocked rotation axis its drive works on the difference between the drive target and that angle, so a target outside [-Pi, Pi] is never
+// reached and the drive turns the link round and round. Such a target can come from a revolute joint, which accepts targets up to 2 Pi
+// and keeps them through setJointType(). An angle about one axis wrapped into [-Pi, Pi] describes the same orientation. With two or three
+// unlocked axes the drive takes the targets as one rotation and the short way to it, so they are left as they are, and so are values
+// that are not finite.
+void NpArticulationJointReducedCoordinate::wrapSphericalAnglesToPi()
+{
+	if(mCore.getJointType() != PxArticulationJointType::eSPHERICAL)
+		return;
+	PxU32 nbUnlocked = 0;
+	PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
+	for(PxU32 i = PxArticulationAxis::eTWIST; i <= PxArticulationAxis::eSWING2; i++)
+	{
+		if(mCore.getMotion(PxArticulationAxis::Enum(i)) != PxArticulationMotion::eLOCKED)
+		{
+			nbUnlocked++;
+			axis = PxArticulationAxis::Enum(i);
+		}
+	}
+	if(nbUnlocked != 1)
+		return;
+
+	const PxReal target = mCore.getTargetP(axis);
+	if(PxIsFinite(target) && PxAbs(target) > PxPi)
+	{
+		scSetDriveTarget(axis, wrapToPi(target));
+#if PX_SUPPORT_OMNI_PVD
+		PxReal targets[PxArticulationAxis::eCOUNT];
+		for (PxU32 ax = 0; ax < PxArticulationAxis::eCOUNT; ++ax)
+			targets[ax] = mCore.getTargetP(static_cast<PxArticulationAxis::Enum>(ax));
+		OMNI_PVD_SET_ARRAY(OMNI_PVD_CONTEXT_HANDLE, PxArticulationJointReducedCoordinate, driveTarget, static_cast<PxArticulationJointReducedCoordinate&>(*this), targets, PxArticulationAxis::eCOUNT);
+#endif
+	}
+	const PxReal position = mCore.getJointPosition(axis);
+	if(PxIsFinite(position) && PxAbs(position) > PxPi)
+	{
+		scSetJointPosition(axis, wrapToPi(position));
+#if PX_SUPPORT_OMNI_PVD
+		PxReal positions[PxArticulationAxis::eCOUNT];
+		for (PxU32 ax = 0; ax < PxArticulationAxis::eCOUNT; ++ax)
+			positions[ax] = mCore.getJointPosition(static_cast<PxArticulationAxis::Enum>(ax));
+		OMNI_PVD_SET_ARRAY(OMNI_PVD_CONTEXT_HANDLE, PxArticulationJointReducedCoordinate, jointPosition, static_cast<PxArticulationJointReducedCoordinate&>(*this), positions, PxArticulationAxis::eCOUNT);
+#endif
+	}
+}
+
 PxArticulationJointType::Enum NpArticulationJointReducedCoordinate::getJointType() const
 {
 	return mCore.getJointType();
diff --git a/physx/source/physx/src/NpArticulationJointReducedCoordinate.h b/physx/source/physx/src/NpArticulationJointReducedCoordinate.h
index 3b50b85a6..b3c65203f 100644
--- a/physx/source/physx/src/NpArticulationJointReducedCoordinate.h
+++ b/physx/source/physx/src/NpArticulationJointReducedCoordinate.h
@@ -107,6 +107,9 @@ namespace physx
 		PX_FORCE_INLINE	Sc::ArticulationJointCore&	getCore()		{ return mCore; }
 		static PX_FORCE_INLINE size_t				getCoreOffset()	{ return PX_OFFSET_OF_RT(NpArticulationJointReducedCoordinate, mCore); }
 
+		// for a spherical joint with one unlocked rotation axis: the drive target and joint position of that axis in [-Pi, Pi]
+		void										wrapSphericalAnglesToPi();
+
 		PX_INLINE void	scSetParentPose(const PxTransform& v)
 		{
 			PX_ASSERT(!isAPIWriteForbidden());
diff --git a/physx/source/physx/src/NpScene.cpp b/physx/source/physx/src/NpScene.cpp
index 84efd9d8b..05d0bc4a7 100644
--- a/physx/source/physx/src/NpScene.cpp
+++ b/physx/source/physx/src/NpScene.cpp
@@ -1327,6 +1327,7 @@ bool NpScene::addArticulationInternal(PxArticulationReducedCoordinate& npa)
 			linkTriggersWakeUp = linkTriggersWakeUp || (!child->scCheckSleepReadinessBesidesWakeCounter());
 
 			addArticulationLink(*child);  // Adds joint too
+			joint->wrapSphericalAnglesToPi();	// in the scene now, so its motions are final; before initializeConfiguration() loads the values
 			
 			//child->setInboundJointDof(scArtSim->getDof(child->getLinkIndex()));
 
```

## Reproduction

The program below drives a link to 4 rad for 60 steps, removes the articulation from the scene, adds it back, and counts how often the link turns in the next 2 s. It prints the drive target after adding back and the joint angle one step later.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| revolute joint, nothing changed | does not turn | the same |
| made spherical while out of the scene | 4.87 turns | does not turn |
| the same, with a second axis unlocked | does not turn | the same |
| spherical from the start, target 4 rad | 5.00 turns | does not turn |

Output with PhysX 5.9.0:

```
revolute              drive target  4.0000 rad, joint angle  4.0000 rad: the link turns 0.00 times in 2 s (expected 0)
spherical             drive target  4.0000 rad, joint angle -2.2832 rad: the link turns 4.87 times in 2 s (expected 0)
spherical-2dofs       drive target  4.0000 rad, joint angle -2.2832 rad: the link turns 0.00 times in 2 s (expected 0)
spherical-from-start  drive target  4.0000 rad, joint angle  1.4749 rad: the link turns 5.00 times in 2 s (expected 0)
```

Output with the fix:

```
revolute              drive target  4.0000 rad, joint angle  4.0000 rad: the link turns 0.00 times in 2 s (expected 0)
spherical             drive target -2.2832 rad, joint angle -2.2832 rad: the link turns 0.00 times in 2 s (expected 0)
spherical-2dofs       drive target  4.0000 rad, joint angle -2.2832 rad: the link turns 0.00 times in 2 s (expected 0)
spherical-from-start  drive target -2.2832 rad, joint angle -2.2832 rad: the link turns 0.00 times in 2 s (expected 0)
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

<details>
<summary>Source</summary>

```cpp
// A link on a joint about z is driven to 4 rad (no gravity). After 60 steps the articulation is removed from the scene and added back, and
// the program counts how far the link turns in the next 120 steps (2 s). Cases:
//   revolute              a revolute joint, nothing changed
//   spherical             made spherical while out of the scene (it keeps its one unlocked axis, about z)
//   spherical-2dofs       the same, with a second axis unlocked
//   spherical-from-start  spherical from the start, given the 4 rad target directly (release builds accept it, checked builds refuse it)
#include "PxPhysicsAPI.h"
#include <cstdio>
using namespace physx;

static PxDefaultAllocator gAllocator;
static PxDefaultErrorCallback gErrors;
static PxPhysics* gPhysics = NULL;
static PxDefaultCpuDispatcher* gDispatcher = NULL;

static PxReal angleBetween(const PxQuat& a, const PxQuat& b)
{
    const PxQuat d = a.getConjugate() * b;
    return 2.0f * PxAtan2(d.getImaginaryPart().magnitude(), PxAbs(d.w));
}

static void step(PxScene* scene)
{
    scene->simulate(1.0f / 60.0f);
    scene->fetchResults(true);
}

// The articulation at 4 rad after 60 steps, removed from the scene, changed, and added back
static PxArticulationReducedCoordinate* create(bool spherical, bool twoDofs, PxScene*& scene, PxArticulationLink*& link, bool sphericalFromStart = false)
{
    PxSceneDesc desc(gPhysics->getTolerancesScale());
    desc.gravity = PxVec3(0.0f);
    desc.cpuDispatcher = gDispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    scene = gPhysics->createScene(desc);

    PxArticulationReducedCoordinate* art = gPhysics->createArticulationReducedCoordinate();
    art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    art->setSleepThreshold(0.0f);   // never asleep: after 60 steps at rest it would sleep, and adding it back does not wake it
    PxArticulationLink* root = art->createLink(NULL, PxTransform(PxIdentity));
    link = art->createLink(root, PxTransform(PxVec3(0.5f, 0.0f, 0.0f)));
    link->setMassSpaceInertiaTensor(PxVec3(0.01f, 0.09f, 0.09f));
    link->setLinearDamping(0.0f);
    link->setAngularDamping(0.0f);
    PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
    joint->setJointType(sphericalFromStart ? PxArticulationJointType::eSPHERICAL : PxArticulationJointType::eREVOLUTE);
    joint->setMotion(PxArticulationAxis::eSWING2, PxArticulationMotion::eFREE);
    joint->setFrictionCoefficient(0.0f);   // the deprecated joint friction coefficient defaults to 0.05; 0 turns joint friction off
    joint->setParentPose(PxTransform(PxIdentity));
    joint->setChildPose(PxTransform(PxVec3(-0.5f, 0.0f, 0.0f)));
    joint->setDriveParams(PxArticulationAxis::eSWING2, PxArticulationDrive(50.0f, 10.0f, PX_MAX_F32, PxArticulationDriveType::eFORCE));
    joint->setDriveTarget(PxArticulationAxis::eSWING2, 4.0f);
    joint->setJointPosition(PxArticulationAxis::eSWING2, 4.0f);
    scene->addArticulation(*art);
    for (int s = 0; s < 60; ++s)
        step(scene);

    scene->removeArticulation(*art);
    if (spherical)
        joint->setJointType(PxArticulationJointType::eSPHERICAL);
    if (twoDofs)
        joint->setMotion(PxArticulationAxis::eSWING1, PxArticulationMotion::eFREE);
    scene->addArticulation(*art);
    return art;
}

static void run(const char* name, bool spherical, bool twoDofs, bool sphericalFromStart = false)
{
    PxScene* scene;
    PxArticulationLink* link;
    PxArticulationReducedCoordinate* art = create(spherical, twoDofs, scene, link, sphericalFromStart);
    PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
    const PxReal target = joint->getDriveTarget(PxArticulationAxis::eSWING2);

    PxQuat previous = link->getGlobalPose().q;
    PxReal turned = 0.0f, angle = 0.0f;
    for (int s = 1; s <= 120; ++s)
    {
        step(scene);
        const PxQuat q = link->getGlobalPose().q;
        turned += angleBetween(previous, q);   // a step turns the link by less than Pi
        previous = q;
        if (s == 1)
            angle = joint->getJointPosition(PxArticulationAxis::eSWING2);
    }
    printf("%-21s drive target %7.4f rad, joint angle %7.4f rad: the link turns %.2f times in 2 s (expected 0)\n", name, target, angle,
        turned / PxTwoPi);
    art->release();
    scene->release();
}

int main()
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    run("revolute", false, false);
    run("spherical", true, false);
    run("spherical-2dofs", true, true);
    run("spherical-from-start", false, false, true);
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
```

</details>

## Notes

- A spinning link does not settle at Pi: past +Pi the angle reads -Pi, and the error jumps to about 7.14 rad.
- We build and test the CPU library only.
