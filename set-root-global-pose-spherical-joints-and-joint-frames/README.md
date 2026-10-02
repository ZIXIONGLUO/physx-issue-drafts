# Articulations: setRootGlobalPose() places the links behind spherical joints differently from updateKinematic(), and uses old joint frames after a joint frame change

## Summary

`PxArticulationReducedCoordinate::setRootGlobalPose()` writes the root pose and then places the other links itself, in `FeatherstoneArticulation::teleportRootLink()`. Its documentation asks for `updateKinematic(PxArticulationKinematicFlag::ePOSITION)` afterwards, which places the links again from the joint positions (`teleportLinks()`). The documentation of `applyCache()` also says that `applyCache(eROOT_TRANSFORM)` has the same outcome as the two calls together. `teleportRootLink()` is a copy of `teleportLinks()` except for spherical joints, and its spherical branch is wrong in three ways:

1. it turns the link by its angular velocity times one second (`PxExp(worldAngVel)`, without a time step);
2. it does not turn the link with its parent, so the link behind a spherical joint keeps its old world orientation when the root turns;
3. when the two joint frames have different orientations, it turns the link by their relative orientation. In the reproduction below, a call with the root's current pose turns a resting link by 90 degrees.

Separately, `setRootGlobalPose()` places the links with old joint frames after a joint frame change (`setParentPose()` / `setChildPose()`) made since the last simulation step. `Sc::ArticulationSim::setGlobalPose()` calls `teleportRootLink()` without computing the joint frames first; `updateKinematic()` computes them first.

When `updateKinematic(ePOSITION)` follows as documented, the links end where they belong. The poses are wrong in between, and they stay wrong when `updateKinematic()` is not called. Revolute and prismatic links are placed again from their joint positions at the next step, but a spherical joint's link keeps the wrong pose, and the joint position is then computed from that wrong pose.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

The animation shows `setRootGlobalPose()` without `updateKinematic()`, drawn from the poses recorded at every step. Fixed base, a spherical joint (3 dofs) and a link 1 m long.

- Row 1: a pendulum under gravity; `setRootGlobalPose()` with the root's current pose before steps 31 and 61, so nothing should change. Left (PhysX 5.9.0): each call throws the link ahead by its angular velocity times one second. The grey pendulum is the same one without the calls. Right (with the fix): the calls change nothing.
- Row 2: no gravity, the link at rest; `setRootGlobalPose()` turns the root 0.3 rad further about z every 15 steps. Left: the link keeps its old orientation instead of turning with the root. The grey link is placed by `updateKinematic(ePOSITION)` after each call. Right: the link turns with the root.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. With the current `main` (`da950a3`) the program below prints exactly the same as with PhysX 5.9.0.

## Cause

Line numbers are at `517a0073`.

`setRootGlobalPose()` (`physx/source/physx/src/NpArticulationReducedCoordinate.cpp:449-459`) calls `NpArticulationLink::setGlobalPoseInternal()` on the root, which writes the root pose (`NpArticulationLink.cpp:365`). It then goes through `NpArticulationReducedCoordinate::setGlobalPose()` (990-998) and `Sc::ArticulationCore::setGlobalPose()` (`ScArticulationCore.cpp:264-268`) to `Sc::ArticulationSim::setGlobalPose()` (`physx/source/simulationcontroller/src/ScArticulationSim.h:173`):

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

`FeatherstoneArticulation::teleportRootLink()` (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:5051-5170`) is line for line `teleportLinks()` (3000-3110), except for the spherical branch (5127-5148). `teleportLinks()` places a spherical joint's link from its joint positions, as it places revolute and prismatic links. `teleportRootLink()` does this instead:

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

The angular velocity is not multiplied by a time step (item 1). With `newParentToChild` above, `body2World.q` comes out as `relativeQuat.getConjugate() * newWorldQ`: the parent's new orientation `pBody2World.q` cancels out (item 2), and the joint frames' relative orientation `relativeQuat` is applied to the link's world orientation (item 3).

## Fix

A suggestion (3 files, +16 / -118 lines):

- `teleportRootLink()` calls `teleportLinks()`, so `setRootGlobalPose()` places the links as `updateKinematic(ePOSITION)` does. Its own copy of the placement code is removed; its spherical branch was the only difference.
- `Sc::ArticulationSim::setGlobalPose()` computes the joint frames first when a joint changed, as `updateKinematic()` does.

```diff
diff --git a/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp b/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp
index b82d8431c..f8fb04ea0 100644
--- a/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp
+++ b/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp
@@ -5050,123 +5050,9 @@ static PX_FORCE_INLINE void fillArticConstraint(ArticulationInternalConstraint*
 	//velocity/pose is to be zero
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
-		{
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
-		}
+		// The other links are placed from the joint positions, as updateKinematic(PxArticulationKinematicFlag::ePOSITION) places them,
+		// so that setRootGlobalPose() gives the same poses with or without that call.
+		teleportLinks(mArticulationData);
 	}
 
 	PxU8* FeatherstoneArticulation::allocateScratchSpatialData(PxcScratchAllocator* allocator,
diff --git a/physx/source/simulationcontroller/src/ScArticulationSim.cpp b/physx/source/simulationcontroller/src/ScArticulationSim.cpp
index 3bbd54430..cf27f0c30 100644
--- a/physx/source/simulationcontroller/src/ScArticulationSim.cpp
+++ b/physx/source/simulationcontroller/src/ScArticulationSim.cpp
@@ -287,6 +287,18 @@ void Sc::ArticulationSim::initializeConfiguration()
 	initPathToRoot();
 }
 
+void Sc::ArticulationSim::setGlobalPose()
+{
+	// The other links are placed with the joint frames: compute them first if a joint changed since they were computed
+	// (setParentPose(), setChildPose(), ...), as updateKinematic() does.
+	if (mJcalcDirty)
+	{
+		jcalc(getArticulationData());
+		mJcalcDirty = false;
+	}
+	teleportRootLink();
+}
+
 void Sc::ArticulationSim::updateKinematic(PxArticulationKinematicFlags flags)
 {
 	Dy::ArticulationData& data = getArticulationData();
diff --git a/physx/source/simulationcontroller/src/ScArticulationSim.h b/physx/source/simulationcontroller/src/ScArticulationSim.h
index 1becbb493..dc39fd697 100644
--- a/physx/source/simulationcontroller/src/ScArticulationSim.h
+++ b/physx/source/simulationcontroller/src/ScArticulationSim.h
@@ -170,7 +170,7 @@ namespace Sc
 	PX_FORCE_INLINE	PxVec3					computeArticulationCOM(const bool rootFrame)									{ return getArticulationCOM(rootFrame);		}
 	PX_FORCE_INLINE	void					computeCentroidalMomentumMatrix(PxArticulationCache& cache)						{ getCentroidalMomentumMatrix(cache);		}
 	// This method allows user teleport the root links and the articulation system update all other links pose
-	PX_FORCE_INLINE	void					setGlobalPose()																	{ teleportRootLink();	}
+					void					setGlobalPose();
 
 	private:
 					Scene&										mScene;
```

## Reproduction

Each case of the program (full source below) builds a fixed-base articulation without gravity: the root, and a link 1 m long along x whose joint is at (0.5, 0, 0). The links have no shapes, mass 1 kg, no damping and no joint friction. The case calls `setRootGlobalPose()`, then compares the link pose relative to the root right after that call with the pose after the `updateKinematic(ePOSITION)` that follows. The two should be the same.

- **revolute-moving**: a revolute joint about z turning at 0.5 rad/s; `setRootGlobalPose()` with the root's current pose.
- **spherical-moving**: a spherical joint (3 dofs) turning at 0.5 rad/s about z; `setRootGlobalPose()` with the root's current pose.
- **spherical-root-turned**: a spherical joint at rest; `setRootGlobalPose()` turns the root 0.6 rad about y and moves it 1 m along x.
- **spherical-frames**: a spherical joint at rest, its child frame turned 90 degrees about x against its parent frame (the link is created to match); `setRootGlobalPose()` with the root's current pose.
- **frame-changed**: a revolute joint about z at rest; `setParentPose()` turns its parent frame 0.3 rad about z, then `setRootGlobalPose()` with the root's current pose before the next step.
- **then-step**: revolute-moving and spherical-moving without the `updateKinematic()` call; after one more simulation step, compared with the same articulation that was not teleported.

| Case | PhysX 5.9.0: `setRootGlobalPose()` alone vs followed by `updateKinematic()` | With the fix |
|---|---|---|
| revolute-moving | 0 m, 0 rad apart | the same |
| spherical-moving | 0.2474 m, 0.5000 rad apart: the call turned the link by 0.5 rad | 0 m, 0 rad apart |
| spherical-root-turned | 0.2955 m, 0.6000 rad apart: the link did not turn with the root | 0 m, 0 rad apart |
| spherical-frames | 0 m, 1.5708 rad apart: the call turned the resting link by 90 degrees | 0 m, 0 rad apart |
| frame-changed | 0.1494 m, 0.3000 rad apart: placed with the old parent frame | 0 m, 0 rad apart |
| then-step | after the next step the spherical link is still 0.2474 m, 0.5000 rad off; the revolute link is not off | 0 for both |

Output with PhysX 5.9.0:

```
revolute-moving
  a revolute joint about z turning at 0.5 rad/s; setRootGlobalPose() with the root's current pose
  setRootGlobalPose() alone vs followed by updateKinematic(ePOSITION): 0.000000 m, 0.000000 rad apart (expected 0)
  the call itself moved the link relative to the root by 0.000000 m, 0.000000 rad

spherical-moving
  a spherical joint turning at 0.5 rad/s about z; setRootGlobalPose() with the root's current pose
  setRootGlobalPose() alone vs followed by updateKinematic(ePOSITION): 0.247404 m, 0.500000 rad apart (expected 0)
  the call itself moved the link relative to the root by 0.247404 m, 0.500000 rad

spherical-root-turned
  a spherical joint at rest; setRootGlobalPose() turns the root 0.6 rad about y and moves it 1 m along x
  setRootGlobalPose() alone vs followed by updateKinematic(ePOSITION): 0.295520 m, 0.600000 rad apart (expected 0)
  the call itself moved the link relative to the root by 0.295520 m, 0.600000 rad

spherical-frames
  a spherical joint at rest, its child frame turned 90 degrees about x against its parent frame; setRootGlobalPose() with the root's current pose
  setRootGlobalPose() alone vs followed by updateKinematic(ePOSITION): 0.000000 m, 1.570796 rad apart (expected 0)
  the call itself moved the link relative to the root by 0.000000 m, 1.570796 rad

frame-changed
  a revolute joint about z at rest; setParentPose() turned its parent frame 0.3 rad about z, then setRootGlobalPose()
  setRootGlobalPose() alone vs followed by updateKinematic(ePOSITION): 0.149438 m, 0.300000 rad apart (expected 0)
  the call itself moved the link relative to the root by 0.000000 m, 0.000000 rad

then-step
  revolute joint : after one more step the teleported link is 0.000000 m, 0.000000 rad from the one that was not teleported (expected 0)
  spherical joint: after one more step the teleported link is 0.247404 m, 0.500000 rad from the one that was not teleported (expected 0)

0 PhysX error(s)
```

Output with the fix:

```
revolute-moving
  a revolute joint about z turning at 0.5 rad/s; setRootGlobalPose() with the root's current pose
  setRootGlobalPose() alone vs followed by updateKinematic(ePOSITION): 0.000000 m, 0.000000 rad apart (expected 0)
  the call itself moved the link relative to the root by 0.000000 m, 0.000000 rad

spherical-moving
  a spherical joint turning at 0.5 rad/s about z; setRootGlobalPose() with the root's current pose
  setRootGlobalPose() alone vs followed by updateKinematic(ePOSITION): 0.000000 m, 0.000000 rad apart (expected 0)
  the call itself moved the link relative to the root by 0.000000 m, 0.000000 rad

spherical-root-turned
  a spherical joint at rest; setRootGlobalPose() turns the root 0.6 rad about y and moves it 1 m along x
  setRootGlobalPose() alone vs followed by updateKinematic(ePOSITION): 0.000000 m, 0.000000 rad apart (expected 0)
  the call itself moved the link relative to the root by 0.000000 m, 0.000000 rad

spherical-frames
  a spherical joint at rest, its child frame turned 90 degrees about x against its parent frame; setRootGlobalPose() with the root's current pose
  setRootGlobalPose() alone vs followed by updateKinematic(ePOSITION): 0.000000 m, 0.000000 rad apart (expected 0)
  the call itself moved the link relative to the root by 0.000000 m, 0.000000 rad

frame-changed
  a revolute joint about z at rest; setParentPose() turned its parent frame 0.3 rad about z, then setRootGlobalPose()
  setRootGlobalPose() alone vs followed by updateKinematic(ePOSITION): 0.000000 m, 0.000000 rad apart (expected 0)
  the call itself moved the link relative to the root by 0.149438 m, 0.300000 rad

then-step
  revolute joint : after one more step the teleported link is 0.000000 m, 0.000000 rad from the one that was not teleported (expected 0)
  spherical joint: after one more step the teleported link is 0.000000 m, 0.000000 rad from the one that was not teleported (expected 0)

0 PhysX error(s)
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64`, `PhysXPvdSDK_static_64`, `PhysXCooking_static_64` and `PhysXCharacterKinematic_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

```cpp
// setRootGlobalPose() places the other links itself, in FeatherstoneArticulation::teleportRootLink(). Its documentation asks for
// updateKinematic(PxArticulationKinematicFlag::ePOSITION) afterwards, which places them again from the joint positions (teleportLinks()),
// and applyCache(eROOT_TRANSFORM) is documented to have the same outcome as the two calls together. For prismatic, revolute and fixed joints
// the two placements are the same. They differ
//   - for spherical joints: teleportRootLink() turns the link by its angular velocity times one second and does not turn it with the root;
//   - after a joint frame change (setParentPose() / setChildPose()) before the next simulation step: teleportRootLink() uses the joint
//     frames from before the change, updateKinematic() computes them again first.
// Each case builds a fixed-base articulation without gravity: the root, and a link 1 m long along x whose joint is at (0.5, 0, 0). It calls
// setRootGlobalPose() and compares the link pose relative to the root right after it with the one after the updateKinematic(ePOSITION) that
// follows (expected: the same). The links have no shapes; mass 1 kg; no damping, no joint friction.
//   revolute-moving        a revolute joint about z turning at 0.5 rad/s; setRootGlobalPose() with the root's current pose
//   spherical-moving       a spherical joint (3 dofs) turning at 0.5 rad/s about z; setRootGlobalPose() with the root's current pose
//   spherical-root-turned  a spherical joint at rest; setRootGlobalPose() turns the root 0.6 rad about y and moves it 1 m along x
//   spherical-frames       a spherical joint at rest whose child frame is turned 90 degrees about x against its parent frame (the link is
//                          created to match); setRootGlobalPose() with the root's current pose
//   frame-changed          a revolute joint about z at rest; setParentPose() turns its parent frame 0.3 rad about z; setRootGlobalPose()
//                          with the root's current pose before the next step
//   then-step              spherical-moving and revolute-moving without the updateKinematic() call: one more simulation step, compared
//                          with the same articulation that was not teleported
// "<program> --csv 1|2 <file>" writes an animation recording instead (see record()).
#include "PxPhysicsAPI.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
using namespace physx;

static PxDefaultAllocator gAllocator;
struct CountingErrorCallback : PxErrorCallback
{
    int count = 0;
    void reportError(PxErrorCode::Enum code, const char* message, const char*, int) override
    {
        ++count;
        printf("  PhysX error %d: %s\n", int(code), message);
    }
};
static CountingErrorCallback gErrors;
static PxPhysics* gPhysics = NULL;
static PxDefaultCpuDispatcher* gDispatcher = NULL;
static const PxVec3 X(1.0f, 0.0f, 0.0f), Y(0.0f, 1.0f, 0.0f), Z(0.0f, 0.0f, 1.0f);
static const PxReal kDt = 1.0f / 60.0f;

static PxScene* createScene(const PxVec3& gravity)
{
    PxSceneDesc desc(gPhysics->getTolerancesScale());
    desc.gravity = gravity;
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

// childTurn: the orientation of the joint's child frame in the link (the parent frame has none); the link is created to match it
static Chain createChain(PxScene* scene, PxArticulationJointType::Enum type, const PxQuat& childTurn = PxQuat(PxIdentity))
{
    Chain c;
    c.art = gPhysics->createArticulationReducedCoordinate();
    c.art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    c.art->setSleepThreshold(0.0f);
    c.root = c.art->createLink(NULL, PxTransform(PxIdentity));
    c.root->setMass(1.0f);
    c.root->setMassSpaceInertiaTensor(PxVec3(0.1f));
    const PxQuat linkQ = childTurn.getConjugate();   // the joint frames coincide at joint position 0
    c.link = c.art->createLink(c.root, PxTransform(PxVec3(0.5f, 0.0f, 0.0f) + linkQ.rotate(PxVec3(0.5f, 0.0f, 0.0f)), linkQ));
    c.link->setMass(1.0f);
    c.link->setMassSpaceInertiaTensor(PxVec3(0.01f, 0.09f, 0.09f));
    c.link->setLinearDamping(0.0f);
    c.link->setAngularDamping(0.0f);
    c.joint = c.link->getInboundJoint();
    c.joint->setJointType(type);
    const int first = type == PxArticulationJointType::eSPHERICAL ? 0 : 2;   // revolute: eSWING2 (about z); spherical: all three
    for (int axis = first; axis < 3; ++axis)
    {
        c.joint->setMotion(PxArticulationAxis::Enum(axis), PxArticulationMotion::eFREE);
        c.joint->setFrictionParams(PxArticulationAxis::Enum(axis), PxJointFrictionParams(0.0f, 0.0f, 0.0f));
    }
    c.joint->setFrictionCoefficient(0.0f);
    c.joint->setParentPose(PxTransform(PxVec3(0.5f, 0.0f, 0.0f)));
    c.joint->setChildPose(PxTransform(PxVec3(-0.5f, 0.0f, 0.0f), childTurn));
    scene->addArticulation(*c.art);
    return c;
}

static void step(PxScene* scene)
{
    scene->simulate(kDt);
    scene->fetchResults(true);
}

// the joint velocity about z: the revolute joint's only dof, or the spherical joint's eSWING2 dof (its third)
static void setSpeedAboutZ(const Chain& c, PxReal speed)
{
    PxArticulationCache* cache = c.art->createCache();
    c.art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::eVELOCITY);
    cache->jointVelocity[c.art->getDofs() - 1] = speed;
    c.art->applyCache(*cache, PxArticulationCacheFlag::eVELOCITY);
    cache->release();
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

static void report(const char* name, const char* what, const PxTransform& before, const PxTransform& afterSet, const PxTransform& afterUpdate)
{
    const PxReal dp = (afterSet.p - afterUpdate.p).magnitude(), dq = angleBetween(afterSet.q, afterUpdate.q);
    const PxReal mp = (afterSet.p - before.p).magnitude(), mq = angleBetween(afterSet.q, before.q);
    printf("%s\n  %s\n  setRootGlobalPose() alone vs followed by updateKinematic(ePOSITION): %.6f m, %.6f rad apart (expected 0)\n"
           "  the call itself moved the link relative to the root by %.6f m, %.6f rad\n\n", name, what, dp, dq, mp, mq);
}

static void caseTeleport(const char* name, PxArticulationJointType::Enum type, PxReal speed, const PxTransform* newRootPose, const PxQuat& childTurn,
    const char* what)
{
    PxScene* scene = createScene(PxVec3(0.0f));
    const Chain c = createChain(scene, type, childTurn);
    if (speed != 0.0f)
        setSpeedAboutZ(c, speed);
    step(scene);
    const PxTransform before = relative(c);
    c.art->setRootGlobalPose(newRootPose ? *newRootPose : c.root->getGlobalPose());
    const PxTransform afterSet = relative(c);
    c.art->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
    report(name, what, before, afterSet, relative(c));
    scene->release();
}

static void caseFrameChanged()
{
    PxScene* scene = createScene(PxVec3(0.0f));
    const Chain c = createChain(scene, PxArticulationJointType::eREVOLUTE);
    step(scene);
    c.joint->setParentPose(PxTransform(PxVec3(0.5f, 0.0f, 0.0f), PxQuat(0.3f, Z)));
    const PxTransform before = relative(c);
    c.art->setRootGlobalPose(c.root->getGlobalPose());
    const PxTransform afterSet = relative(c);
    c.art->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
    report("frame-changed", "a revolute joint about z at rest; setParentPose() turned its parent frame 0.3 rad about z, then setRootGlobalPose()", before, afterSet, relative(c));
    scene->release();
}

// The same articulation twice, turning at 0.5 rad/s about z: one gets setRootGlobalPose(its current pose) without updateKinematic(), then
// both take one more step.
static void caseThenStep(PxArticulationJointType::Enum type, const char* label)
{
    PxScene* scenes[2] = { createScene(PxVec3(0.0f)), createScene(PxVec3(0.0f)) };
    Chain c[2];
    for (int k = 0; k < 2; ++k)
    {
        c[k] = createChain(scenes[k], type);
        setSpeedAboutZ(c[k], 0.5f);
        step(scenes[k]);
    }
    c[0].art->setRootGlobalPose(c[0].root->getGlobalPose());
    for (int k = 0; k < 2; ++k)
        step(scenes[k]);
    const PxTransform a = relative(c[0]), b = relative(c[1]);
    printf("  %s: after one more step the teleported link is %.6f m, %.6f rad from the one that was not teleported (expected 0)\n", label,
        (a.p - b.p).magnitude(), angleBetween(a.q, b.q));
    scenes[0]->release();
    scenes[1]->release();
}

// The animation, two recordings of a spherical joint (3 dofs) without updateKinematic() after setRootGlobalPose(), each next to a reference:
//   1  under gravity, the link starting horizontal; setRootGlobalPose() with the root's current pose before steps 31 and 61. Reference: the
//      same pendulum without the calls.
//   2  no gravity, the link at rest; before steps 16, 31, 46, 61 and 76 setRootGlobalPose() turns the root 0.3 rad further about z.
//      Reference: the same, with updateKinematic(ePOSITION) after each call.
// Each row: the step, the root's angle about z, the link (centre and half axis in the xy plane), the reference link.
static void record(FILE* f, int which)
{
    const PxVec3 gravity = which == 1 ? PxVec3(0.0f, -9.81f, 0.0f) : PxVec3(0.0f);
    PxScene* scenes[2] = { createScene(gravity), createScene(gravity) };
    Chain c[2];
    for (int k = 0; k < 2; ++k)
        c[k] = createChain(scenes[k], PxArticulationJointType::eSPHERICAL);
    fprintf(f, "step,root,x,y,hx,hy,rx,ry,rhx,rhy\n");
    int turns = 0;
    for (int s = 1; s <= 90; ++s)
    {
        if (which == 1 && (s == 31 || s == 61))
            c[0].art->setRootGlobalPose(c[0].root->getGlobalPose());
        if (which == 2 && s % 15 == 1 && s > 1)
        {
            ++turns;
            for (int k = 0; k < 2; ++k)
                c[k].art->setRootGlobalPose(PxTransform(PxQuat(0.3f * PxReal(turns), Z)));
            c[1].art->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
        }
        for (int k = 0; k < 2; ++k)
            step(scenes[k]);
        const PxTransform p = c[0].link->getGlobalPose(), r = c[1].link->getGlobalPose();
        const PxVec3 a = p.q.rotate(PxVec3(0.5f, 0.0f, 0.0f)), ra = r.q.rotate(PxVec3(0.5f, 0.0f, 0.0f));
        fprintf(f, "%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", s, 0.3f * PxReal(turns), p.p.x, p.p.y, a.x, a.y, r.p.x, r.p.y, ra.x, ra.y);
    }
    scenes[0]->release();
    scenes[1]->release();
}

int main(int argc, char** argv)
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    if (argc == 4 && !strcmp(argv[1], "--csv"))
    {
        FILE* f = fopen(argv[3], "w");
        record(f, atoi(argv[2]));
        fclose(f);
    }
    else
    {
        const PxTransform turned(PxVec3(1.0f, 0.0f, 0.0f), PxQuat(0.6f, Y));
        caseTeleport("revolute-moving", PxArticulationJointType::eREVOLUTE, 0.5f, NULL, PxQuat(PxIdentity),
            "a revolute joint about z turning at 0.5 rad/s; setRootGlobalPose() with the root's current pose");
        caseTeleport("spherical-moving", PxArticulationJointType::eSPHERICAL, 0.5f, NULL, PxQuat(PxIdentity),
            "a spherical joint turning at 0.5 rad/s about z; setRootGlobalPose() with the root's current pose");
        caseTeleport("spherical-root-turned", PxArticulationJointType::eSPHERICAL, 0.0f, &turned, PxQuat(PxIdentity),
            "a spherical joint at rest; setRootGlobalPose() turns the root 0.6 rad about y and moves it 1 m along x");
        caseTeleport("spherical-frames", PxArticulationJointType::eSPHERICAL, 0.0f, NULL, PxQuat(PxHalfPi, X),
            "a spherical joint at rest, its child frame turned 90 degrees about x against its parent frame; setRootGlobalPose() with the root's current pose");
        caseFrameChanged();
        printf("then-step\n");
        caseThenStep(PxArticulationJointType::eREVOLUTE, "revolute joint ");
        caseThenStep(PxArticulationJointType::eSPHERICAL, "spherical joint");
        printf("\n%d PhysX error(s)\n", gErrors.count);
    }
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
```

## Notes

- With `updateKinematic(ePOSITION)` after `setRootGlobalPose()`, every case above ends with the right poses in PhysX 5.9.0 too; the problem is the placement `setRootGlobalPose()` does itself. The documentation of `applyCache()` says that `applyCache(eROOT_TRANSFORM)` has the same outcome as `setRootGlobalPose()` followed by `updateKinematic(ePOSITION)` (`physx/include/PxArticulationReducedCoordinate.h:797-798`), and `applyCache()` places the links with `teleportLinks()` as well (`physx/source/lowleveldynamics/src/DyFeatherstoneInverseDynamic.cpp:396-400`).
- The joint positions of a spherical joint with a locked axis do not hold a rotation its link may have collected about that axis. `teleportLinks()` places such a link without that rotation; `updateKinematic()` does this today, and with the fix `setRootGlobalPose()` does it too. That is a separate problem of `teleportLinks()`.
- We build and test the CPU library only; the GPU code was not checked.
