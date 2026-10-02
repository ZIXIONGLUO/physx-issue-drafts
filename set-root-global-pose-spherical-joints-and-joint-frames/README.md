# Articulations: setRootGlobalPose() places the links behind spherical joints differently from updateKinematic(), and uses old joint frames after a joint frame change

## Summary

`PxArticulationReducedCoordinate::setRootGlobalPose()` writes the root pose and then places the other links itself, in `FeatherstoneArticulation::teleportRootLink()`. Its documentation asks for `updateKinematic()` after state updates (`physx/include/PxArticulationReducedCoordinate.h:1159-1160`), and the documentation of `PxArticulationKinematicFlag::ePOSITION` says to raise it after changes to the root (394); `updateKinematic(ePOSITION)` places the links again from the joint positions (`teleportLinks()`). The documentation of `applyCache()` says that `applyCache(eROOT_TRANSFORM)` has the same outcome as the two calls together (797-798). `teleportRootLink()` has the same logic as `teleportLinks()` except for spherical joints, and its spherical branch is wrong in three ways:

1. it turns the link by its angular velocity times one second (`PxExp(worldAngVel)`, without a time step);
2. it does not turn the link with its parent, so the link behind a spherical joint keeps its old world orientation when the root turns;
3. when the two joint frames have different orientations, it turns the link by their relative orientation. In the reproduction below, a call with the root's current pose turns a resting link by 90 degrees.

Separately, after a joint frame change (`setParentPose()` / `setChildPose()`), `setRootGlobalPose()` places the links with the frames' orientations from before the change, until the frames are computed again by a simulation step, `updateKinematic()`, `applyCache()` or `commonInit()`. `Sc::ArticulationSim::setGlobalPose()` calls `teleportRootLink()` without computing them first; `updateKinematic()` computes them first.

When `updateKinematic(ePOSITION)` follows as documented, the links end where they belong. The poses are wrong in between, and they stay wrong when `updateKinematic()` is not called. Revolute and prismatic links are placed again from their joint positions at the end of the next step (collision detection and the dynamics of that step still see the wrong poses), but a spherical joint's link keeps the wrong pose, and the joint position is then computed from that wrong pose. The links behind a misplaced link move with it.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

The animation shows `setRootGlobalPose()` without `updateKinematic()`. It is drawn from the poses at every step, recorded by a separate program that includes the reproduction program below. Fixed base, a spherical joint (3 dofs) and a link 1 m long.

- Row 1: a pendulum under gravity; `setRootGlobalPose()` with the root's current pose before steps 31 and 61, so nothing should change. Left (PhysX 5.9.0): each call throws the link ahead by its angular velocity times one second. The grey pendulum is the same one without the calls. Right (with the fix): the calls change nothing.
- Row 2: no gravity, the link at rest; `setRootGlobalPose()` turns the root 0.3 rad further about z every 15 steps. Left: the link keeps its old orientation instead of turning with the root. The grey link is placed by `updateKinematic(ePOSITION)` after each call. Right: the link turns with the root.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28, release configuration. With the current `main` (`da950a3`) the program below prints exactly the same as with PhysX 5.9.0.

## Cause

Line numbers are at `517a0073`.

`setRootGlobalPose()` (`physx/source/physx/src/NpArticulationReducedCoordinate.cpp:449-459`) calls `NpArticulationLink::setGlobalPoseInternal()` on the root, which writes the root pose (`NpArticulationLink.cpp:365`). It then goes through `NpArticulationReducedCoordinate::setGlobalPose()` (990-1013, the call at 998) and `Sc::ArticulationCore::setGlobalPose()` (`ScArticulationCore.cpp:264-268`) to `Sc::ArticulationSim::setGlobalPose()` (`physx/source/simulationcontroller/src/ScArticulationSim.h:173`):

```cpp
// This method allows user teleport the root links and the articulation system update all other links pose
PX_FORCE_INLINE	void setGlobalPose() { teleportRootLink(); }
```

`updateKinematic()` computes the joint frames first when a joint changed (`ScArticulationSim.cpp:290-302`):

```cpp
if (mJcalcDirty)
{
    jcalc(data);
    mJcalcDirty = false;
}
if ((flags & PxArticulationKinematicFlag::ePOSITION))
{
    raiseGPUDirtyFlag(Dy::ArticulationDirtyFlag::eDIRTY_POSITIONS);
    teleportLinks(data);
}
```

`FeatherstoneArticulation::teleportRootLink()` (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:5051-5170`) starts with a commented-out `jcalc()` call (5053-5054, "make sure motionMatrix has been set"). The joint frames' orientations (`relativeQuat`) and axes are what `jcalc()` computes and keeps (`physx/source/lowleveldynamics/include/DyArticulationJointCore.h:147-149`); the frames' positions are read from the joints directly (5080-5081). Apart from leftovers (commented-out code at 5113-5121), the function places links as `teleportLinks()` (3000-3110) does, except in the spherical branch (5127-5148). `teleportLinks()` places a spherical joint's link from its joint positions, as it places revolute and prismatic links. `teleportRootLink()` does this instead:

```cpp
case PxArticulationJointType::eSPHERICAL:
{
    PxVec3 worldAngVel = motionVelocities[linkID].top;
    newWorldQ = PxExp(worldAngVel) * oldTransform.q;
    newParentToChild = (newWorldQ.getConjugate() * relativeQuat * pBody2World.q).getNormalized();
    ...
}
...
body2World.q = (pBody2World.q * newParentToChild.getConjugate()).getNormalized();
```

The angular velocity is not multiplied by a time step (item 1); the commented-out code at 5115 has `PxExp(worldAngVel*dt)`. With `newParentToChild` above, `body2World.q` comes out as `relativeQuat.getConjugate() * newWorldQ`: the parent's new orientation `pBody2World.q` cancels out (item 2), and the joint frames' relative orientation `relativeQuat` is applied to the link's world orientation (item 3).

## Fix

A suggestion (1 file, +6 / -117 lines): `teleportRootLink()` computes the joint frames first when a joint changed since they were computed, as its commented-out `jcalc()` call intended and as `initializeCommonData()` does (`physx/source/lowleveldynamics/src/DyFeatherstoneInverseDynamic.cpp:473-477`), and then calls `teleportLinks()`. `setRootGlobalPose()` thus places the links as `updateKinematic(ePOSITION)` does, and its own copy of the placement code goes. `Sc::ArticulationSim` derives from `FeatherstoneArticulation` (`ScArticulationSim.h:68`), so the `mJcalcDirty` that joint changes set in the scene (`ScArticulationJointCore.cpp:60`) is the one checked here.

Code that calls `updateKinematic(ePOSITION)` after `setRootGlobalPose()`, as documented, gets the same final poses with and without the fix: `teleportLinks()` reads only the joint positions, the joint frames, and the parent poses it has just written.

One case gets a different result from `setRootGlobalPose()` alone. The joint positions of a spherical joint with a locked axis do not hold a rotation its link has collected about that axis, as in case spherical-collected-turn below: turning +90 degrees about y, +90 about z and -90 about y leaves the link turned 90 degrees about the locked x axis, while both joint positions read 0. PhysX 5.9.0 leaves such a resting link where it is (in that case its spherical branch reduces to the old orientation); with the fix, `setRootGlobalPose()` drops that rotation, as `updateKinematic(ePOSITION)` and `applyCache(eROOT_TRANSFORM)` already do. Keeping it would need the parent's old pose for every spherical link, which `setRootGlobalPose()` has overwritten for the root's children by then (`NpArticulationLink.cpp:365`).

```diff
diff --git a/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp b/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp
index b82d8431c..743547f0c 100644
--- a/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp
+++ b/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp
@@ -5046,127 +5046,16 @@ static PX_FORCE_INLINE void fillArticConstraint(ArticulationInternalConstraint*
 	}
 
 	//This method is for user update the root link transform so we need to
-	//fix up other link's position. In this case, we should assume all joint
-	//velocity/pose is to be zero
+	//fix up other link's position. They are placed from the joint positions
+	//with the current joint frames, as updateKinematic(ePOSITION) places them.
 	void FeatherstoneArticulation::teleportRootLink()
 	{
-		//make sure motionMatrix has been set
-		//jcalc(mArticulationData);
-
-		const PxU32 linkCount = mArticulationData.getLinkCount();
-		ArticulationLink* PX_RESTRICT links = mArticulationData.getLinks();
-		PxReal* PX_RESTRICT jointPositions = mArticulationData.getJointPositions();
-		Cm::SpatialVectorF* PX_RESTRICT motionVelocities = mArticulationData.getMotionVelocities();
-		const Cm::UnAlignedSpatialVector* PX_RESTRICT motionMatrix = mArticulationData.getMotionMatrix();
-		const PxQuat* PX_RESTRICT relativeQuats = mArticulationData.getRelativeQuat();
-
-		for (PxU32 linkID = 1; linkID < linkCount; ++linkID)
+		if (mJcalcDirty)
 		{
-			const ArticulationLink& link = links[linkID];
-			const PxTransform oldTransform = link.bodyCore->body2World;
-
-			const ArticulationLink& pLink = links[link.parent];
-			const PxTransform pBody2World = pLink.bodyCore->body2World;
-
-			ArticulationJointCore* joint = link.inboundJoint;
-			ArticulationJointCoreData& jointDatum = mArticulationData.getJointData(linkID);
-
-			PxReal* jPosition = &jointPositions[jointDatum.jointOffset];
-
-			PxQuat newParentToChild;
-			PxQuat newWorldQ;
-			PxVec3 r;
-
-			const PxVec3 childOffset = -joint->childPose.p;
-			const PxVec3 parentOffset = joint->parentPose.p;
-
-			const PxQuat relativeQuat = relativeQuats[linkID];
-
-			switch (joint->jointType)
-			{
-			case PxArticulationJointType::ePRISMATIC:
-			{
-				newParentToChild = relativeQuat;
-				const PxVec3 e = newParentToChild.rotate(parentOffset);
-				const PxVec3 d = childOffset;
-
-				const PxVec3& u = motionMatrix[jointDatum.jointOffset].bottom;
-
-				r = e + d + u * jPosition[0];
-				break;
-			}
-			case PxArticulationJointType::eREVOLUTE:
-			case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
-			{
-				const PxVec3& u = motionMatrix[jointDatum.jointOffset].top;
-
-				PxQuat jointRotation = PxQuat(-jPosition[0], u);
-				if (jointRotation.w < 0)	//shortest angle.
-					jointRotation = -jointRotation;
-
-				newParentToChild = (jointRotation * relativeQuat).getNormalized();
-
-				const PxVec3 e = newParentToChild.rotate(parentOffset);
-				const PxVec3 d = childOffset;
-				r = e + d;
-
-				/*PxVec3 worldAngVel = oldTransform.rotate(link.motionVelocity.top);
-
-				newWorldQ = PxExp(worldAngVel*dt) * oldTransform.q;
-
-				PxQuat newParentToChild2 = (newWorldQ.getConjugate() * joint->relativeQuat * pBody2World.q).getNormalized();
-
-				const PxVec3 e2 = newParentToChild2.rotate(parentOffset);
-				const PxVec3 d2 = childOffset;
-				r = e2 + d2;*/
-
-				PX_ASSERT(r.isFinite());
-
-				break;
-			}
-			case PxArticulationJointType::eSPHERICAL:
-			{
-				//PxVec3 angVel(joint->jointVelocity[0], joint->jointVelocity[1], joint->jointVelocity[2]);
-				//PxVec3 worldAngVel = pLink.bodyCore->angularVelocity + oldTransform.rotate(angVel);
-
-				PxVec3 worldAngVel = motionVelocities[linkID].top;
-
-				/*const PxReal eps = 0.001f;
-				const PxVec3 dif = worldAngVel - worldAngVel2;
-				PX_ASSERT(PxAbs(dif.x) < eps && PxAbs(dif.y) < eps && PxAbs(dif.z) < eps);*/
-
-				newWorldQ = PxExp(worldAngVel) * oldTransform.q;
-
-				newParentToChild = (newWorldQ.getConjugate() * relativeQuat * pBody2World.q).getNormalized();
-
-				const PxVec3 e = newParentToChild.rotate(parentOffset);
-				const PxVec3 d = childOffset;
-				r = e + d;
-
-				PX_ASSERT(r.isFinite());
-				break;
-			}
-			case PxArticulationJointType::eFIX:
-			{
-				//this is fix joint so joint don't have velocity
-				newParentToChild = relativeQuat;
-
-				const PxVec3 e = newParentToChild.rotate(parentOffset);
-				const PxVec3 d = childOffset;
-
-				r = e + d;
-				break;
-			}
-			default:
-				break;
-			}
-
-			PxTransform& body2World = link.bodyCore->body2World;
-			body2World.q = (pBody2World.q * newParentToChild.getConjugate()).getNormalized();
-			body2World.p = pBody2World.p + body2World.q.rotate(r);
-
-			PX_ASSERT(body2World.isSane());
+			jcalc(mArticulationData);
+			mJcalcDirty = false;
 		}
+		teleportLinks(mArticulationData);
 	}
 
 	PxU8* FeatherstoneArticulation::allocateScratchSpatialData(PxcScratchAllocator* allocator,
```

## Reproduction

Each case of the program (full source below) builds a fixed-base articulation without gravity: the root, and a link 1 m long along x whose joint is at (0.5, 0, 0); no damping and no joint friction. The case calls `setRootGlobalPose()`, then `updateKinematic(ePOSITION)`, and prints how each call moved the link relative to the root, with the expected values.

- **revolute-moving**: a revolute joint about z turning at 0.5 rad/s; `setRootGlobalPose()` with the root's current pose.
- **spherical-moving**: a spherical joint (3 dofs) turning at 0.5 rad/s about z; the same call.
- **spherical-root-turned**: a spherical joint at rest; `setRootGlobalPose()` turns the root 0.6 rad about y and moves it 1 m along x.
- **spherical-frames**: a spherical joint at rest, its child frame turned 90 degrees about x against its parent frame (the link is created to match); `setRootGlobalPose()` with the root's current pose.
- **frame-changed**: a revolute joint about z at rest; `setParentPose()` turns its parent frame 0.3 rad about z, then `setRootGlobalPose()` with the root's current pose before the next step.
- **spherical-collected-turn**: a spherical joint with eTWIST (about x) locked, turned to 90 degrees about x through its two swings and at rest; `setRootGlobalPose()` with the root's current pose. This is the case described above.
- **then-step**: spherical-moving and frame-changed without the `updateKinematic()` call; after one more step, compared with the same articulation without the `setRootGlobalPose()` call.

| Case | What `setRootGlobalPose()` did to the link, PhysX 5.9.0 | With the fix |
|---|---|---|
| revolute-moving | nothing (expected) | the same |
| spherical-moving | moved it 0.2474 m and turned it 0.5000 rad | nothing (expected) |
| spherical-root-turned | moved it 0.2955 m and turned it 0.6000 rad relative to the root: it did not turn with the root | nothing (expected) |
| spherical-frames | turned the resting link by 1.5708 rad | nothing (expected) |
| frame-changed | nothing: it used the old parent frame | moved it 0.1494 m and turned it 0.3000 rad, the new frame (expected) |
| spherical-collected-turn | nothing | turned it back by 1.5708 rad, as `updateKinematic()` does in PhysX 5.9.0; `updateKinematic()` then moves it by 0 |
| then-step, spherical-moving | still 0.2474 m and 0.5000 rad off after the next step | not off |
| then-step, frame-changed | not off after the next step: the revolute link is placed again | not off |

<details>
<summary>Output with PhysX 5.9.0</summary>

```
revolute-moving
  a revolute joint turning at 0.5 rad/s about z; setRootGlobalPose() with the root's current pose
  setRootGlobalPose() moved the link relative to the root by 0.0000 m, 0.0000 rad (expected 0 m, 0 rad)
  updateKinematic(ePOSITION) then moved it by 0.000000 m, 0.000000 rad (expected 0: the first call already placed it the same way)

spherical-moving
  a spherical joint turning at 0.5 rad/s about z; setRootGlobalPose() with the root's current pose
  setRootGlobalPose() moved the link relative to the root by 0.2474 m, 0.5000 rad (expected 0 m, 0 rad)
  updateKinematic(ePOSITION) then moved it by 0.247404 m, 0.500000 rad (expected 0: the first call already placed it the same way)

spherical-root-turned
  a spherical joint at rest; setRootGlobalPose() turns the root 0.6 rad about y and moves it 1 m along x
  setRootGlobalPose() moved the link relative to the root by 0.2955 m, 0.6000 rad (expected 0 m, 0 rad: it turns with the root)
  updateKinematic(ePOSITION) then moved it by 0.295520 m, 0.600000 rad (expected 0: the first call already placed it the same way)

spherical-frames
  a spherical joint at rest, its child frame turned 90 degrees about x against its parent frame; setRootGlobalPose() with the root's current pose
  setRootGlobalPose() moved the link relative to the root by 0.0000 m, 1.5708 rad (expected 0 m, 0 rad)
  updateKinematic(ePOSITION) then moved it by 0.000000 m, 1.570796 rad (expected 0: the first call already placed it the same way)

frame-changed
  a revolute joint about z at rest; setParentPose() turned its parent frame 0.3 rad about z, then setRootGlobalPose() with the root's current pose
  setRootGlobalPose() moved the link relative to the root by 0.0000 m, 0.0000 rad (expected 0.1494 m, 0.3000 rad: placed with the new frame)
  updateKinematic(ePOSITION) then moved it by 0.149438 m, 0.300000 rad (expected 0: the first call already placed it the same way)

spherical-collected-turn
  a spherical joint with eTWIST (about x) locked, turned to 90 degrees about x through its two swings, at rest; setRootGlobalPose() with the root's current pose
  setup: the link is turned 1.5708 rad from its rest orientation, 1.5708 rad of it about x; the joint positions read -0.0000 and 0.0000 rad
  setRootGlobalPose() moved the link relative to the root by 0.0000 m, 0.0000 rad (expected the turn about the locked axis is dropped, as updateKinematic() drops it)
  updateKinematic(ePOSITION) then moved it by 0.000000 m, 1.570796 rad (expected 0: the first call already placed it the same way)

then-step
  spherical-moving: after one more step the link is 0.247404 m, 0.500000 rad from the one without the call (expected 0)
  frame-changed   : after one more step the link is 0.000000 m, 0.000000 rad from the one without the call (expected 0)
```

</details>

<details>
<summary>Output with the fix</summary>

```
revolute-moving
  a revolute joint turning at 0.5 rad/s about z; setRootGlobalPose() with the root's current pose
  setRootGlobalPose() moved the link relative to the root by 0.0000 m, 0.0000 rad (expected 0 m, 0 rad)
  updateKinematic(ePOSITION) then moved it by 0.000000 m, 0.000000 rad (expected 0: the first call already placed it the same way)

spherical-moving
  a spherical joint turning at 0.5 rad/s about z; setRootGlobalPose() with the root's current pose
  setRootGlobalPose() moved the link relative to the root by 0.0000 m, 0.0000 rad (expected 0 m, 0 rad)
  updateKinematic(ePOSITION) then moved it by 0.000000 m, 0.000000 rad (expected 0: the first call already placed it the same way)

spherical-root-turned
  a spherical joint at rest; setRootGlobalPose() turns the root 0.6 rad about y and moves it 1 m along x
  setRootGlobalPose() moved the link relative to the root by 0.0000 m, 0.0000 rad (expected 0 m, 0 rad: it turns with the root)
  updateKinematic(ePOSITION) then moved it by 0.000000 m, 0.000000 rad (expected 0: the first call already placed it the same way)

spherical-frames
  a spherical joint at rest, its child frame turned 90 degrees about x against its parent frame; setRootGlobalPose() with the root's current pose
  setRootGlobalPose() moved the link relative to the root by 0.0000 m, 0.0000 rad (expected 0 m, 0 rad)
  updateKinematic(ePOSITION) then moved it by 0.000000 m, 0.000000 rad (expected 0: the first call already placed it the same way)

frame-changed
  a revolute joint about z at rest; setParentPose() turned its parent frame 0.3 rad about z, then setRootGlobalPose() with the root's current pose
  setRootGlobalPose() moved the link relative to the root by 0.1494 m, 0.3000 rad (expected 0.1494 m, 0.3000 rad: placed with the new frame)
  updateKinematic(ePOSITION) then moved it by 0.000000 m, 0.000000 rad (expected 0: the first call already placed it the same way)

spherical-collected-turn
  a spherical joint with eTWIST (about x) locked, turned to 90 degrees about x through its two swings, at rest; setRootGlobalPose() with the root's current pose
  setup: the link is turned 1.5708 rad from its rest orientation, 1.5708 rad of it about x; the joint positions read -0.0000 and 0.0000 rad
  setRootGlobalPose() moved the link relative to the root by 0.0000 m, 1.5708 rad (expected the turn about the locked axis is dropped, as updateKinematic() drops it)
  updateKinematic(ePOSITION) then moved it by 0.000000 m, 0.000000 rad (expected 0: the first call already placed it the same way)

then-step
  spherical-moving: after one more step the link is 0.000000 m, 0.000000 rad from the one without the call (expected 0)
  frame-changed   : after one more step the link is 0.000000 m, 0.000000 rad from the one without the call (expected 0)
```

</details>

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

<details>
<summary>Source</summary>

```cpp
// setRootGlobalPose() places the other links itself, in FeatherstoneArticulation::teleportRootLink(); updateKinematic(ePOSITION) places them
// from the joint positions (teleportLinks()), and applyCache(eROOT_TRANSFORM) is documented to give the same result as the two calls together.
// For prismatic, revolute and fixed joints the two placements are the same. For spherical joints teleportRootLink() turns the link by its
// angular velocity times one second, does not turn it with the root, and mixes up the joint frames' orientations; and after a joint frame
// change it uses the frames from before the change. Each case builds a fixed-base articulation without gravity, no damping, no joint
// friction: the root, and a link 1 m long along x whose joint is at (0.5, 0, 0). It calls setRootGlobalPose(), then updateKinematic(ePOSITION),
// and prints how each call moved the link relative to the root.
//   revolute-moving             a revolute joint about z turning at 0.5 rad/s; setRootGlobalPose() with the root's current pose
//   spherical-moving            a spherical joint (3 dofs) turning at 0.5 rad/s about z; the same call
//   spherical-root-turned       a spherical joint at rest; setRootGlobalPose() turns the root 0.6 rad about y and moves it 1 m along x
//   spherical-frames            a spherical joint at rest whose child frame is turned 90 degrees about x against its parent frame (the link
//                               is created to match); setRootGlobalPose() with the root's current pose
//   frame-changed               a revolute joint about z at rest; setParentPose() turns its parent frame 0.3 rad about z; setRootGlobalPose()
//                               with the root's current pose before the next step
//   spherical-collected-turn    a spherical joint with eTWIST (about x) locked, turned +90 degrees about y, +90 about z and -90 about y,
//                               one second each: the link ends turned 90 degrees about x, the locked axis; then at rest, the same call
//   then-step                   spherical-moving and frame-changed without updateKinematic(): one more step, compared with the same
//                               articulation without the setRootGlobalPose() call
#include "PxPhysicsAPI.h"
#include <cstdio>
using namespace physx;

static PxDefaultAllocator gAllocator;
static PxDefaultErrorCallback gErrors;
static PxPhysics* gPhysics = NULL;
static PxDefaultCpuDispatcher* gDispatcher = NULL;
static const PxVec3 X(1.0f, 0.0f, 0.0f), Y(0.0f, 1.0f, 0.0f), Z(0.0f, 0.0f, 1.0f);

static PxScene* createScene()
{
    PxSceneDesc desc(gPhysics->getTolerancesScale());
    desc.gravity = PxVec3(0.0f);
    desc.cpuDispatcher = gDispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    return gPhysics->createScene(desc);
}

struct Chain
{
    PxArticulationReducedCoordinate* art;
    PxArticulationLink* root;
    PxArticulationLink* link;
    PxArticulationJointReducedCoordinate* joint;
};

// childTurn: the orientation of the joint's child frame in the link (the parent frame has none); the link is created to match it.
// A revolute joint turns about z (eSWING2); a spherical joint has eSWING1 and eSWING2 unlocked, and eTWIST unless lockTwist.
static Chain createChain(PxScene* scene, PxArticulationJointType::Enum type, const PxQuat& childTurn = PxQuat(PxIdentity), bool lockTwist = false)
{
    Chain c;
    c.art = gPhysics->createArticulationReducedCoordinate();
    c.art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    c.art->setSleepThreshold(0.0f);   // never asleep: several cases start at rest
    c.root = c.art->createLink(NULL, PxTransform(PxIdentity));
    const PxQuat linkQ = childTurn.getConjugate();   // the joint frames coincide at joint position 0
    c.link = c.art->createLink(c.root, PxTransform(PxVec3(0.5f, 0.0f, 0.0f) + linkQ.rotate(PxVec3(0.5f, 0.0f, 0.0f)), linkQ));
    c.link->setMass(1.0f);
    c.link->setMassSpaceInertiaTensor(PxVec3(0.01f, 0.09f, 0.09f));
    c.link->setLinearDamping(0.0f);
    c.link->setAngularDamping(0.0f);
    c.joint = c.link->getInboundJoint();
    c.joint->setJointType(type);
    const int first = type == PxArticulationJointType::eSPHERICAL ? (lockTwist ? 1 : 0) : 2;
    for (int axis = first; axis < 3; ++axis)
        c.joint->setMotion(PxArticulationAxis::Enum(axis), PxArticulationMotion::eFREE);
    c.joint->setFrictionCoefficient(0.0f);   // the deprecated joint friction coefficient defaults to 0.05; 0 turns joint friction off
    c.joint->setParentPose(PxTransform(PxVec3(0.5f, 0.0f, 0.0f)));
    c.joint->setChildPose(PxTransform(PxVec3(-0.5f, 0.0f, 0.0f), childTurn));
    scene->addArticulation(*c.art);
    return c;
}

static void step(PxScene* scene, int steps = 1)
{
    for (int s = 0; s < steps; ++s)
    {
        scene->simulate(1.0f / 60.0f);
        scene->fetchResults(true);
    }
}

static PxTransform relative(const Chain& c)
{
    return c.root->getGlobalPose().getInverse() * c.link->getGlobalPose();
}

static PxReal angleBetween(const PxQuat& a, const PxQuat& b)
{
    const PxQuat d = a.getConjugate() * b;
    return 2.0f * PxAtan2(d.getImaginaryPart().magnitude(), PxAbs(d.w));
}

// setRootGlobalPose(), then updateKinematic(ePOSITION); prints how each moved the link relative to the root
static void teleport(const Chain& c, const PxTransform& rootPose, const char* expected)
{
    const PxTransform before = relative(c);
    c.art->setRootGlobalPose(rootPose);
    const PxTransform afterSet = relative(c);
    c.art->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
    const PxTransform afterUpdate = relative(c);
    printf("  setRootGlobalPose() moved the link relative to the root by %.4f m, %.4f rad (expected %s)\n", (afterSet.p - before.p).magnitude(),
        angleBetween(before.q, afterSet.q), expected);
    printf("  updateKinematic(ePOSITION) then moved it by %.6f m, %.6f rad (expected 0: the first call already placed it the same way)\n\n",
        (afterUpdate.p - afterSet.p).magnitude(), angleBetween(afterSet.q, afterUpdate.q));
}

static void caseMoving(const char* name, PxArticulationJointType::Enum type)
{
    printf("%s\n  a %s joint turning at 0.5 rad/s about z; setRootGlobalPose() with the root's current pose\n", name,
        type == PxArticulationJointType::eSPHERICAL ? "spherical" : "revolute");
    PxScene* scene = createScene();
    const Chain c = createChain(scene, type);
    c.joint->setJointVelocity(PxArticulationAxis::eSWING2, 0.5f);
    step(scene);
    teleport(c, c.root->getGlobalPose(), "0 m, 0 rad");
    scene->release();
}

static void caseRootTurned()
{
    printf("spherical-root-turned\n  a spherical joint at rest; setRootGlobalPose() turns the root 0.6 rad about y and moves it 1 m along x\n");
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eSPHERICAL);
    step(scene);
    teleport(c, PxTransform(PxVec3(1.0f, 0.0f, 0.0f), PxQuat(0.6f, Y)), "0 m, 0 rad: it turns with the root");
    scene->release();
}

static void caseFrames()
{
    printf("spherical-frames\n  a spherical joint at rest, its child frame turned 90 degrees about x against its parent frame; setRootGlobalPose() with the root's current pose\n");
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eSPHERICAL, PxQuat(PxHalfPi, X));
    step(scene);
    teleport(c, c.root->getGlobalPose(), "0 m, 0 rad");
    scene->release();
}

static void caseFrameChanged()
{
    printf("frame-changed\n  a revolute joint about z at rest; setParentPose() turned its parent frame 0.3 rad about z, then setRootGlobalPose() with the root's current pose\n");
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eREVOLUTE);
    step(scene);
    c.joint->setParentPose(PxTransform(PxVec3(0.5f, 0.0f, 0.0f), PxQuat(0.3f, Z)));
    teleport(c, c.root->getGlobalPose(), "0.1494 m, 0.3000 rad: placed with the new frame");
    scene->release();
}

// +90 degrees about the link's y axis, +90 about its z axis, -90 about its y axis, one second each, then at rest
static void collectTurnAboutX(PxScene* scene, const Chain& c)
{
    const PxArticulationAxis::Enum axes[3] = { PxArticulationAxis::eSWING1, PxArticulationAxis::eSWING2, PxArticulationAxis::eSWING1 };
    const PxReal speeds[3] = { PxHalfPi, PxHalfPi, -PxHalfPi };
    for (int phase = 0; phase < 3; ++phase)
    {
        c.joint->setJointVelocity(PxArticulationAxis::eSWING1, 0.0f);
        c.joint->setJointVelocity(PxArticulationAxis::eSWING2, 0.0f);
        c.joint->setJointVelocity(axes[phase], speeds[phase]);
        step(scene, 60);
    }
    c.joint->setJointVelocity(PxArticulationAxis::eSWING1, 0.0f);
    c.joint->setJointVelocity(PxArticulationAxis::eSWING2, 0.0f);
    step(scene);
}

static void caseCollectedTurn()
{
    printf("spherical-collected-turn\n  a spherical joint with eTWIST (about x) locked, turned to 90 degrees about x through its two swings, at rest; setRootGlobalPose() with the root's current pose\n");
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eSPHERICAL, PxQuat(PxIdentity), true);
    collectTurnAboutX(scene, c);
    const PxQuat q = relative(c).q;
    printf("  setup: the link is turned %.4f rad from its rest orientation, %.4f rad of it about x; the joint positions read %.4f and %.4f rad\n",
        angleBetween(PxQuat(PxIdentity), q), 2.0f * PxAtan2(PxAbs(q.x), PxAbs(q.w)), c.joint->getJointPosition(PxArticulationAxis::eSWING1),
        c.joint->getJointPosition(PxArticulationAxis::eSWING2));
    teleport(c, c.root->getGlobalPose(), "the turn about the locked axis is dropped, as updateKinematic() drops it");
    scene->release();
}

// The same articulation twice; one gets setRootGlobalPose(its current pose) without updateKinematic(), then both take one more step.
static void caseThenStep(bool frameChanged)
{
    PxScene* scenes[2] = { createScene(), createScene() };
    Chain c[2];
    for (int k = 0; k < 2; ++k)
    {
        c[k] = createChain(scenes[k], frameChanged ? PxArticulationJointType::eREVOLUTE : PxArticulationJointType::eSPHERICAL);
        if (!frameChanged)
            c[k].joint->setJointVelocity(PxArticulationAxis::eSWING2, 0.5f);
        step(scenes[k]);
        if (frameChanged)
            c[k].joint->setParentPose(PxTransform(PxVec3(0.5f, 0.0f, 0.0f), PxQuat(0.3f, Z)));
    }
    c[0].art->setRootGlobalPose(c[0].root->getGlobalPose());
    for (int k = 0; k < 2; ++k)
        step(scenes[k]);
    const PxTransform a = relative(c[0]), b = relative(c[1]);
    printf("  %s: after one more step the link is %.6f m, %.6f rad from the one without the call (expected 0)\n",
        frameChanged ? "frame-changed   " : "spherical-moving", (a.p - b.p).magnitude(), angleBetween(a.q, b.q));
    scenes[0]->release();
    scenes[1]->release();
}

int main()
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    caseMoving("revolute-moving", PxArticulationJointType::eREVOLUTE);
    caseMoving("spherical-moving", PxArticulationJointType::eSPHERICAL);
    caseRootTurned();
    caseFrames();
    caseFrameChanged();
    caseCollectedTurn();
    printf("then-step\n");
    caseThenStep(false);
    caseThenStep(true);
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
```

</details>

## Notes

- `applyCache()` places the links with `teleportLinks()` too: `FeatherstoneArticulation::applyCache()` (`DyFeatherstoneArticulation.cpp:331-333`) calls `applyCacheToDest()` (`DyFeatherstoneInverseDynamic.cpp:270`), which computes the joint frames first if needed (389-394) and then calls `teleportLinks()` (396-400).
- A spherical joint's link collects a rotation about a locked axis because the simulation step integrates the link's rotation (`DyFeatherstoneForwardDynamic.cpp:1971`; TGS: `DyFeatherstoneArticulation.cpp:1427`) and then keeps only its parts along the unlocked axes as joint positions (`DyFeatherstoneForwardDynamic.cpp:1996-2001`). `teleportLinks()` cannot restore what the joint positions do not hold.
- We build and test the CPU library only. The fix clears `mJcalcDirty` after it computes the joint frames; no GPU code reads that flag. When the GPU code uploads joints it marks their frames for computing again itself, with the comment that the CPU might have done jcalc already (`physx/source/gpusimulationcontroller/src/PxgSimulationController.cpp:2056-2058`; for a newly added articulation, 1532).
