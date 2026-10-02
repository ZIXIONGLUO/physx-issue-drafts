# Articulations: the drive of a spherical joint with one unlocked axis turns the link round and round when its target is outside [-Pi, Pi], and setJointType(eSPHERICAL) keeps such targets from a revolute joint

## Summary

A spherical joint's positions are computed from the link orientation every step and always fall in [-Pi, Pi]. Its drive targets must be in that range too: the documentation of `setDriveTarget()` says so, and debug and checked builds refuse other values there and in `setJointPosition()`. A revolute joint takes targets up to 2 Pi (an `eREVOLUTE_UNWRAPPED` joint any value).

`setJointType()`, which is only allowed while the articulation is out of a scene, keeps the joint's drive targets and positions as they are, with no check in any build. Take a revolute joint whose drive holds it at 4 rad. Make it spherical while the articulation is out of the scene, and add the articulation back. The joint first reads 4 rad (the position saved when it was removed). After the first step it reads -2.2832 rad: the same orientation, computed from the link. With one unlocked axis, the drive works on the difference between target and position, keeps pulling towards 4 rad, which the joint never reads, and turns the link round and round: 4.87 turns in 2 s in the program below. With two or three unlocked axes the drive takes the targets as one rotation and the shortest way to it, and nothing happens.

Release builds also accept such a target given to a spherical joint directly, because `setDriveTarget()` checks the range in debug and checked builds only; the link then turns in the same way (5.00 turns in 2 s, case spherical-from-start).

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

The animation shows the spherical case of the reproduction program below. It is drawn from the link pose at every step after the articulation was added back, recorded by a separate program that includes the reproduction program. Fixed base, no gravity; a joint about z with a drive (stiffness 50 N m/rad, damping 10 N m s/rad, target 4 rad), and a link 1 m long. Left (PhysX 5.9.0): the drive target stays at 4 rad and the link keeps turning. Right (with the fix): when the articulation is added back, the target and the position are brought into [-Pi, Pi] (-2.2832 rad, the same orientation), and the link stays where it was.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28, release configuration. With the current `main` (`da950a3`) the program below prints exactly the same as with PhysX 5.9.0.

## Cause

Line numbers are at `517a0073`.

- `NpArticulationJointReducedCoordinate::setJointType()` (`physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp:78-90`) only sets the type. The range checks for the drive targets (392-393), the joint positions (545-546) and the limits (295-296) run in `setDriveTarget()`, `setJointPosition()` and `setLimitParams()` only, and only in debug and checked builds (`PX_CHECK_AND_RETURN` exists only `#if PX_CHECKED`, `physx/include/foundation/PxErrors.h:83-93`, and debug builds define `PX_CHECKED`):

  ```cpp
  PX_CHECK_AND_RETURN(getJointType() != PxArticulationJointType::eSPHERICAL || PxAbs(target) <= PxPi, "PxArticulationJointReducedCoordinate::setDriveTarget() only supports target angle in range [-Pi, Pi] for joints of type PxArticulationJointType::eSPHERICAL");
  PX_CHECK_AND_RETURN(getJointType() != PxArticulationJointType::eREVOLUTE || PxAbs(target) <= 2.0f*PxPi, "PxArticulationJointReducedCoordinate::setDriveTarget() only supports target angle in range [-2Pi, 2Pi] for joints of type PxArticulationJointType::eREVOLUTE");
  ```

- A spherical joint's positions are computed from the rotation between the joint frames, taken the shortest way (`w >= 0`), so each is in [-Pi, Pi]: in `propagateLinksDown()` for PGS (`physx/source/lowleveldynamics/src/DyFeatherstoneForwardDynamic.cpp:1993-2001`) and in `computeSphericalJointPositions()` for TGS (1669-1695, through `computeAndEnforceJointPositions()`, 2088-2096).
- The drive of a spherical joint with two or three unlocked axes turns the targets into one rotation and takes the shortest way to it (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:2315`, `2373-2376`). With one unlocked axis it uses the difference between target and position (2391-2398):

  ```cpp
  const float jPos = jointPositions[jointDatum.jointOffset];
  driveError[i] = jointTargetPositions[jointDatum.jointOffset] - jPos;
  ```

  With a target of 4 rad the error is at least 4 - Pi, about 0.86 rad, for every position the joint can read, so the drive never lets go. The GPU code makes the same split (`physx/source/gpuarticulation/src/CUDA/internalConstraints2.cu:168-231`).

## Fix

A suggestion (4 files, +63 / -2 lines). When an articulation is added to a scene, a spherical joint with exactly one unlocked rotation axis gets the drive target and the joint position of that axis brought into [-Pi, Pi] with `x - 2 Pi floor((x + Pi) / 2 Pi)`: the same angle about the same axis, so the same orientation. The result is clamped to [-Pi, Pi], which only catches rounding for angles beyond 2 Pi; values that are not finite are left alone.

- This happens in `NpScene::addArticulationInternal()`, which every way of adding an articulation goes through (`PxScene::addArticulation()`, `PxScene::addAggregate()`, `PxAggregate::addArticulation()`, and `PxScene::addCollection()` through the first two), in the loop that adds the links and joints: right after each joint is added (`addArticulationLink()`), and before `initializeConfiguration()` loads the targets and positions. From there on the joint's motions and type cannot change until the articulation leaves the scene (`setMotion()` and `setJointType()` refuse in a scene, 160-164 and 80-84), so the fix knows whether the drive reads the targets one axis at a time.
- Spherical joints with two or three unlocked axes are left alone: their drive takes the targets as one rotation and the short way to it, and wrapping one of them would change that rotation. Nothing changes for values that are already in range, or for other joint types.
- The new values go to OmniPVD as in `setDriveTarget()` and `setJointPosition()` (this part is compiled only with OmniPVD support; we compiled it in the profile configuration but did not run it). The documentation of both setters says what happens and that the getters then return the new values.

`setJointType()` itself is not changed. The motions can still change after it (case spherical-2dofs unlocks a second axis after the type change), so it cannot know how the drive will read the targets.

What the fix does not cover:

- Limits. The limit errors use the joint position as read (2471-2472), so a revolute range that reaches past Pi is cut off for a spherical joint. A range that crosses Pi has no equivalent within [-Pi, Pi], so the fix leaves limits alone.
- Targets outside [-Pi, Pi] given while the articulation is in a scene. They take effect at once: through `setDriveTarget()` in release and profile builds, and through `applyCache()` with `PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS`, which copies them without a range check in any build (`physx/source/lowleveldynamics/src/DyFeatherstoneInverseDynamic.cpp:327-337`).
- Targets written through the direct GPU API (`PxDirectGPUAPI`), which do not go through the joint cores.

A change in the solver would cover these too: for a spherical joint with one unlocked axis, wrap the drive error into [-Pi, Pi] at `DyFeatherstoneArticulation.cpp:2398` and at `internalConstraints2.cu:229`, as the multi-axis branch effectively does. It changes no stored value. But it needs a CUDA change, which we cannot test, and it changes the behaviour for valid targets more than Pi away from the position: the drive would take the short way through Pi instead of the long way, which can stop at a limit near Pi. For example, with limits [-3.1, 3.1], driving from +3 to -3 works today and would then stall. We therefore suggest the change where the articulation enters a scene.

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

The program (full source below) builds a fixed base and one link 1 m long along x (no shape, 1 kg, centre of mass in the middle), on a joint about z at its -x end; no gravity, no damping, no joint friction. The joint has a drive on that axis (stiffness 50 N m/rad, damping 10 N m s/rad) with a target of 4 rad, is created at 4 rad, and steps 60 times. Then the articulation is removed from the scene, added back, and steps 120 times (2 s). The program adds up how far the link turns in those steps.

- **revolute**: nothing changed while the articulation is out of the scene.
- **spherical**: `setJointType(eSPHERICAL)` while it is out of the scene (the joint keeps its one unlocked axis, about z).
- **spherical-2dofs**: the same, and eSWING1 unlocked too.
- **spherical-from-start**: the joint is spherical from the start, with the same one unlocked axis, and nothing changes while it is out of the scene. Release builds accept the target and position of 4 rad; debug and checked builds refuse them with an error.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| revolute | position 4 rad; the link does not turn | the same |
| spherical | position and target 4 rad right after adding back, -2.2832 rad after one step; the link turns 30.5755 rad in 2 s (4.87 turns) | position and target -2.2832 rad; the link does not turn |
| spherical-2dofs | position and target 4 rad right after adding back; the link does not turn | the same: with two unlocked axes nothing is wrapped |
| spherical-from-start | the link turns 31.4161 rad in 2 s (5.00 turns) | position and target -2.2832 rad; the link does not turn |

<details>
<summary>Output with PhysX 5.9.0</summary>

```
revolute
  right after addArticulation() the joint position reads 4.0000 rad and the drive target 4.0000 rad; after one step the position reads 4.0000 rad
  in the next 120 steps (2 s) the link turned 0.0000 rad in total (0.00 turns; expected 0); joint position at the end 4.0000 rad

spherical
  right after addArticulation() the joint position reads 4.0000 rad and the drive target 4.0000 rad; after one step the position reads -2.2832 rad
  in the next 120 steps (2 s) the link turned 30.5755 rad in total (4.87 turns; expected 0); joint position at the end -3.1237 rad

spherical-2dofs
  right after addArticulation() the joint position reads 4.0000 rad and the drive target 4.0000 rad; after one step the position reads -2.2832 rad
  in the next 120 steps (2 s) the link turned 0.0000 rad in total (0.00 turns; expected 0); joint position at the end -2.2832 rad

spherical-from-start
  right after addArticulation() the joint position reads 1.2160 rad and the drive target 4.0000 rad; after one step the position reads 1.4749 rad
  in the next 120 steps (2 s) the link turned 31.4161 rad in total (5.00 turns; expected 0); joint position at the end 1.2162 rad
```

</details>

<details>
<summary>Output with the fix</summary>

```
revolute
  right after addArticulation() the joint position reads 4.0000 rad and the drive target 4.0000 rad; after one step the position reads 4.0000 rad
  in the next 120 steps (2 s) the link turned 0.0000 rad in total (0.00 turns; expected 0); joint position at the end 4.0000 rad

spherical
  right after addArticulation() the joint position reads -2.2832 rad and the drive target -2.2832 rad; after one step the position reads -2.2832 rad
  in the next 120 steps (2 s) the link turned 0.0000 rad in total (0.00 turns; expected 0); joint position at the end -2.2832 rad

spherical-2dofs
  right after addArticulation() the joint position reads 4.0000 rad and the drive target 4.0000 rad; after one step the position reads -2.2832 rad
  in the next 120 steps (2 s) the link turned 0.0000 rad in total (0.00 turns; expected 0); joint position at the end -2.2832 rad

spherical-from-start
  right after addArticulation() the joint position reads -2.2832 rad and the drive target -2.2832 rad; after one step the position reads -2.2832 rad
  in the next 120 steps (2 s) the link turned 0.0000 rad in total (0.00 turns; expected 0); joint position at the end -2.2832 rad
```

</details>

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

<details>
<summary>Source</summary>

```cpp
// A revolute joint takes drive targets up to 2 Pi (setDriveTarget() checks [-2 Pi, 2 Pi] in debug and checked builds). A spherical joint's
// drive targets must be in [-Pi, Pi]: its joint positions are computed from the link orientation and always fall in that range, and with one
// unlocked axis its drive works on the difference between target and position. setJointType() keeps the drive targets and joint positions
// the joint had, without a check in any build.
// The articulation: a fixed base and one link 1 m long along x (no shape, 1 kg, centre of mass in the middle) on a joint about z at its -x
// end, no gravity, no damping, no joint friction; a drive on that axis (stiffness 50 N m/rad, damping 10 N m s/rad) with a target of 4 rad.
// The joint is created at 4 rad and steps 60 times; then the articulation is removed from the scene and added back, and steps 120 times (2 s).
//   revolute              nothing changed while it is out of the scene
//   spherical             setJointType(eSPHERICAL) while it is out of the scene (the joint keeps its one unlocked axis, about z)
//   spherical-2dofs       the same, and eSWING1 unlocked too
//   spherical-from-start  the joint is spherical from the start, with the same one unlocked axis, and nothing changed while it is out of the
//                         scene; release builds accept the target and position of 4 rad (debug and checked builds refuse them with an error)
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
    const PxReal readdPosition = joint->getJointPosition(PxArticulationAxis::eSWING2), readdTarget = joint->getDriveTarget(PxArticulationAxis::eSWING2);

    PxQuat previous = link->getGlobalPose().q;
    PxReal turned = 0.0f, firstPosition = 0.0f;
    for (int s = 1; s <= 120; ++s)
    {
        step(scene);
        const PxQuat q = link->getGlobalPose().q;
        turned += angleBetween(previous, q);   // a step turns the link by less than Pi
        previous = q;
        if (s == 1)
            firstPosition = joint->getJointPosition(PxArticulationAxis::eSWING2);
    }
    printf("%s\n", name);
    printf("  right after addArticulation() the joint position reads %.4f rad and the drive target %.4f rad; after one step the position reads %.4f rad\n",
        readdPosition, readdTarget, firstPosition);
    printf("  in the next 120 steps (2 s) the link turned %.4f rad in total (%.2f turns; expected 0); joint position at the end %.4f rad\n\n", turned,
        turned / PxTwoPi, joint->getJointPosition(PxArticulationAxis::eSWING2));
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

- The link does not settle at Pi: past +Pi the position reads -Pi and the error jumps to about 7.14 rad, so the drive turns it once more.
- We build and test the CPU library only.
