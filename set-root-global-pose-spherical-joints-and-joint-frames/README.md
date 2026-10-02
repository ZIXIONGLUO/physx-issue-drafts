# Articulations: setRootGlobalPose() misplaces the links behind spherical joints, and uses old joint frames after a frame change

## Summary

`setRootGlobalPose()` moves the root and then places the other links itself, in `teleportRootLink()`. That should give the same result as `updateKinematic(ePOSITION)`, which places them from the joint positions. For a link behind a spherical joint it does not:

1. it turns the link by its angular velocity times one second (there is no time step);
2. it does not turn the link with the root;
3. if the two joint frames have different orientations, it turns the link by that difference: a call with the root's current pose turns a resting link 90 degrees.

Also, after `setParentPose()` or `setChildPose()`, it places the links with the old frames until the next step computes the new ones.

The documentation asks for `updateKinematic()` afterwards, which puts the links right. Without it, a spherical joint's link stays where it was misplaced, and its joint position is then computed from that wrong pose.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

A link on a spherical joint, and `setRootGlobalPose()` without `updateKinematic()`. The grey links behind are placed correctly.

- Row 1, a pendulum; before steps 31 and 61, `setRootGlobalPose()` with the root's current pose, which should change nothing. Left (PhysX 5.9.0): each call throws the link ahead. Right (with the fix): nothing changes.
- Row 2, no gravity; every 15 steps the root turns 0.3 rad further about z. Left: the link keeps its old orientation. Right: it turns with the root.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. The current `main` (`da950a3`) behaves the same.

## Cause

Line numbers are at `517a0073`.

- `setRootGlobalPose()` ends in `Sc::ArticulationSim::setGlobalPose()`, which calls `teleportRootLink()` (`physx/source/simulationcontroller/src/ScArticulationSim.h:173`) without computing the joint frames first. `updateKinematic()` computes them first when a joint changed (`physx/source/simulationcontroller/src/ScArticulationSim.cpp:290-302`). `teleportRootLink()` has that call too, commented out (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:5053-5054`).
- `teleportRootLink()` (`DyFeatherstoneArticulation.cpp:5051-5170`) is a copy of `teleportLinks()` (3000-3110), except for the spherical branch (5127-5148):

  ```cpp
  newWorldQ = PxExp(worldAngVel) * oldTransform.q;
  newParentToChild = (newWorldQ.getConjugate() * relativeQuat * pBody2World.q).getNormalized();
  ```

  The angular velocity has no time step (the commented-out code at 5115 has `PxExp(worldAngVel*dt)`). When the link's orientation is built from `newParentToChild`, the parent's new orientation `pBody2World.q` cancels out, and the frames' relative orientation `relativeQuat` is left in.

## Fix

A suggestion (1 file, +6 / -117 lines): `teleportRootLink()` computes the joint frames first if a joint changed, as its commented-out call intended, and then calls `teleportLinks()`. Its own copy of the placement code goes.

- Code that calls `updateKinematic(ePOSITION)` afterwards, as documented, ends with the same poses as before.
- One result changes. A spherical joint with a locked axis can hold a turn about that axis that its joint positions do not show (case spherical-collected-turn; we report that separately). PhysX 5.9.0 leaves such a resting link alone; with the fix, `setRootGlobalPose()` drops the turn, as `updateKinematic()` and `applyCache(eROOT_TRANSFORM)` already do.
- The flag checked here is the one that joint changes set in the scene: `Sc::ArticulationSim` derives from `FeatherstoneArticulation` (`ScArticulationSim.h:68`). No GPU code reads it.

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

The program below calls `setRootGlobalPose()`, then `updateKinematic(ePOSITION)`, and prints how far each call moved the link relative to the root. When the two calls agree, the second one moves nothing.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| revolute joint, moving | right | right |
| spherical joint, moving | the link is thrown 0.25 m and 0.50 rad | right |
| spherical joint, root turned 0.6 rad | the link does not turn with the root | right |
| spherical joint, frames 90 degrees apart | a resting link is turned 1.57 rad | right |
| revolute joint, frame changed just before | the old frame is used | the new frame is used |
| spherical joint with a turn about its locked axis | the turn is kept | the turn is dropped, as by `updateKinematic()` |
| no `updateKinematic()`, one step later | the spherical link is still 0.25 m off | right |

Output with PhysX 5.9.0:

```
                           setRootGlobalPose() moved the link   expected               updateKinematic() then moved it
revolute-moving            0.0000 m  0.0000 rad                 0.0000 m  0.0000 rad   0.0000 m  0.0000 rad
spherical-moving           0.2474 m  0.5000 rad                 0.0000 m  0.0000 rad   0.2474 m  0.5000 rad
spherical-root-turned      0.2955 m  0.6000 rad                 0.0000 m  0.0000 rad   0.2955 m  0.6000 rad
spherical-frames           0.0000 m  1.5708 rad                 0.0000 m  0.0000 rad   0.0000 m  1.5708 rad
frame-changed              0.0000 m  0.0000 rad                 0.1494 m  0.3000 rad   0.1494 m  0.3000 rad
spherical-collected-turn   0.0000 m  0.0000 rad                 0.0000 m  1.5708 rad   0.0000 m  1.5708 rad
(before the call that link was turned 1.5708 rad about x, its locked axis, while its joint positions were at most 0.0000 rad)

Without updateKinematic(), after one more step: how far the link is from the same chain without the call (expected 0)
spherical-moving           0.2474 m  0.5000 rad
frame-changed              0.0000 m  0.0000 rad
```

Output with the fix:

```
                           setRootGlobalPose() moved the link   expected               updateKinematic() then moved it
revolute-moving            0.0000 m  0.0000 rad                 0.0000 m  0.0000 rad   0.0000 m  0.0000 rad
spherical-moving           0.0000 m  0.0000 rad                 0.0000 m  0.0000 rad   0.0000 m  0.0000 rad
spherical-root-turned      0.0000 m  0.0000 rad                 0.0000 m  0.0000 rad   0.0000 m  0.0000 rad
spherical-frames           0.0000 m  0.0000 rad                 0.0000 m  0.0000 rad   0.0000 m  0.0000 rad
frame-changed              0.1494 m  0.3000 rad                 0.1494 m  0.3000 rad   0.0000 m  0.0000 rad
spherical-collected-turn   0.0000 m  1.5708 rad                 0.0000 m  1.5708 rad   0.0000 m  0.0000 rad
(before the call that link was turned 1.5708 rad about x, its locked axis, while its joint positions were at most 0.0000 rad)

Without updateKinematic(), after one more step: how far the link is from the same chain without the call (expected 0)
spherical-moving           0.0000 m  0.0000 rad
frame-changed              0.0000 m  0.0000 rad
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

<details>
<summary>Source</summary>

```cpp
// setRootGlobalPose() places the other links itself, in FeatherstoneArticulation::teleportRootLink(), while updateKinematic(ePOSITION)
// places them from the joint positions (teleportLinks()). The two should agree. Each case calls setRootGlobalPose(), then
// updateKinematic(ePOSITION), and prints how each call moved the link relative to the root. Fixed base, no gravity, no damping; the root,
// and a link 1 m long along x whose joint is at (0.5, 0, 0). Cases:
//   revolute-moving            a revolute joint about z turning at 0.5 rad/s; the root's current pose
//   spherical-moving           a spherical joint (3 dofs) turning at 0.5 rad/s about z; the root's current pose
//   spherical-root-turned      a spherical joint at rest; the root turned 0.6 rad about y and moved 1 m along x
//   spherical-frames           a spherical joint at rest, its child frame turned 90 degrees about x against its parent frame; the root's
//                              current pose
//   frame-changed              a revolute joint about z at rest, its parent frame turned 0.3 rad about z by setParentPose() just before; the
//                              root's current pose
//   spherical-collected-turn   a spherical joint with eTWIST (x) locked, turned 90 degrees about x through its two swings, at rest; the
//                              root's current pose
// Then spherical-moving and frame-changed again without updateKinematic(): one more step, compared with the same chain without the call.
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

// "0.2474 m  0.5000 rad": how far the link is from where it was
static const char* distance(char* text, const PxTransform& a, const PxTransform& b)
{
    snprintf(text, 32, "%.4f m  %.4f rad", (b.p - a.p).magnitude(), angleBetween(a.q, b.q));
    return text;
}

// setRootGlobalPose(), then updateKinematic(ePOSITION): one row of the table, with how far setRootGlobalPose() should move the link
static void teleport(const char* name, const Chain& c, const PxTransform& rootPose, PxReal expectedM, PxReal expectedRad)
{
    const PxTransform before = relative(c);
    c.art->setRootGlobalPose(rootPose);
    const PxTransform afterSet = relative(c);
    c.art->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
    const PxTransform afterUpdate = relative(c);
    char set[32], expected[32], update[32];
    snprintf(expected, 32, "%.4f m  %.4f rad", expectedM, expectedRad);
    printf("%-26s %-37s%-23s%s\n", name, distance(set, before, afterSet), expected, distance(update, afterSet, afterUpdate));
}

static void caseMoving(const char* name, PxArticulationJointType::Enum type)
{
    PxScene* scene = createScene();
    const Chain c = createChain(scene, type);
    c.joint->setJointVelocity(PxArticulationAxis::eSWING2, 0.5f);
    step(scene);
    teleport(name, c, c.root->getGlobalPose(), 0.0f, 0.0f);
    scene->release();
}

static void caseRootTurned()
{
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eSPHERICAL);
    step(scene);
    teleport("spherical-root-turned", c, PxTransform(PxVec3(1.0f, 0.0f, 0.0f), PxQuat(0.6f, Y)), 0.0f, 0.0f);   // it turns with the root
    scene->release();
}

static void caseFrames()
{
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eSPHERICAL, PxQuat(PxHalfPi, X));
    step(scene);
    teleport("spherical-frames", c, c.root->getGlobalPose(), 0.0f, 0.0f);
    scene->release();
}

static void caseFrameChanged()
{
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eREVOLUTE);
    step(scene);
    c.joint->setParentPose(PxTransform(PxVec3(0.5f, 0.0f, 0.0f), PxQuat(0.3f, Z)));
    teleport("frame-changed", c, c.root->getGlobalPose(), 2.0f * 0.5f * PxSin(0.15f), 0.3f);   // placed with the new frame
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

// the turn about the locked axis is dropped, as updateKinematic() drops it
static void caseCollectedTurn()
{
    PxScene* scene = createScene();
    const Chain c = createChain(scene, PxArticulationJointType::eSPHERICAL, PxQuat(PxIdentity), true);
    collectTurnAboutX(scene, c);
    const PxQuat q = relative(c).q;
    const PxReal aboutX = 2.0f * PxAtan2(PxAbs(q.x), PxAbs(q.w));
    const PxReal positions = PxMax(PxAbs(c.joint->getJointPosition(PxArticulationAxis::eSWING1)), PxAbs(c.joint->getJointPosition(PxArticulationAxis::eSWING2)));
    teleport("spherical-collected-turn", c, c.root->getGlobalPose(), 0.0f, aboutX);
    printf("(before the call that link was turned %.4f rad about x, its locked axis, while its joint positions were at most %.4f rad)\n", aboutX, positions);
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
    char text[32];
    printf("%-26s %s\n", frameChanged ? "frame-changed" : "spherical-moving", distance(text, relative(c[1]), relative(c[0])));
    scenes[0]->release();
    scenes[1]->release();
}

int main()
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    printf("%-26s %-37s%-23s%s\n", "", "setRootGlobalPose() moved the link", "expected", "updateKinematic() then moved it");
    caseMoving("revolute-moving", PxArticulationJointType::eREVOLUTE);
    caseMoving("spherical-moving", PxArticulationJointType::eSPHERICAL);
    caseRootTurned();
    caseFrames();
    caseFrameChanged();
    caseCollectedTurn();
    printf("\nWithout updateKinematic(), after one more step: how far the link is from the same chain without the call (expected 0)\n");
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

- `applyCache()` places the links with `teleportLinks()` too, after computing the joint frames if needed (`physx/source/lowleveldynamics/src/DyFeatherstoneInverseDynamic.cpp:389-400`).
- We build and test the CPU library only. When the GPU code uploads joints, it marks their frames for computing again itself (`physx/source/gpusimulationcontroller/src/PxgSimulationController.cpp:2056-2058`).
