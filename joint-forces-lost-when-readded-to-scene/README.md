# Articulations: joint forces and drive targets written through a cache are lost when an articulation is removed from the scene and added back, while joint positions and velocities are kept

## Summary

The documentation of `PxArticulationCache::jointForce` says: "Applied joint forces persist and are applied each frame until changed." (`physx/include/PxArticulationReducedCoordinate.h:266`) Removing the articulation from the scene and adding it back sets them to zero. Joint positions and velocities survive the same round trip: when the articulation is removed, `Sc::ArticulationSim::copyJointStatus()` saves them into each link's inbound joint core, and `Sc::ArticulationSim::initializeConfiguration()` loads them back when the articulation is added again. The joint core has no field for the joint forces, and the per-dof force array is allocated anew and zeroed when the articulation is added again.

Drive targets written through a cache are lost the same way. `applyCache()` writes them into the low-level arrays only; `setDriveTarget()` / `setDriveVelocity()` write the joint core as well. `copyJointStatus()` does not save them, and `initializeConfiguration()` loads the joint core's values, so after the round trip they are the last values set with `setDriveTarget()` / `setDriveVelocity()`, or 0.

The round trip is how an application changes an articulation's structure: "In order to add a link, remove and then re-add the articulation to the scene" (`createLink()`, `PxArticulationReducedCoordinate.h:605-606`; the same for tendons, 1307-1308), and `setJointType()` and `setMotion()` refuse while the articulation is in a scene (`physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp:78-84`, `158-164`). Such an application loses its joint forces and cache-written drive targets every time.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

The animation shows the hold case of the reproduction program below. It is drawn from the link pose at every step, recorded by a separate program that includes the reproduction program. A fixed base, gravity, and a revolute joint about z with a link 1 m long (1 kg). A joint force of 4.905 N m (1 kg x 9.81 m/s^2 x 0.5 m) holds the link horizontal. Before step 31 the articulation is removed from the scene and added back, with nothing changed. Left (PhysX 5.9.0): the joint force reads 0 afterwards and the link falls. Right (with the fix): the joint force is kept and still holds the link.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28, release configuration. With the current `main` (`da950a3`, version 5.11.0) the program below prints exactly the same as with PhysX 5.9.0.

## Cause

Line numbers are at `517a0073`.

- When the articulation leaves the scene, `NpScene::removeArticulationLink()` calls `Sc::ArticulationSim::copyJointStatus()` for each link's inbound joint (`physx/source/physx/src/NpScene.cpp:1848-1849`), which saves the joint positions and velocities into the joint core by axis (`physx/source/simulationcontroller/src/ScArticulationSim.cpp:313-335`):

  ```cpp
  for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
  {
      const PxU32 dofId = joint->dofIds[i];
      joint->jointPos[dofId] = jPositions[i];
      joint->jointVel[dofId] = jVelocities[i];
  }
  ```

- When the articulation is added again, `NpScene` calls `initializeConfiguration()` (`NpScene.cpp:1381`), which loads the positions, velocities and drive targets back by axis from the joint core (`ScArticulationSim.cpp:270-277`).
- `Dy::ArticulationJointCore` (`physx/source/lowleveldynamics/include/DyArticulationJointCore.h`) has `jointPos` and `jointVel` for each axis but nothing for the joint force, and the per-dof force array is allocated anew and zeroed (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:157`, `173`).
- `applyCache()` writes drive targets into the low-level arrays only (`physx/source/lowleveldynamics/src/DyFeatherstoneInverseDynamic.cpp:327-349`).

## Fix

A suggestion (2 files, +15 / -2 lines):

- `Dy::ArticulationJointCore` gets `jointForce[PxArticulationAxis::eCOUNT]` in place of the `padding[2]` at its end. It starts at zero and is copied with `jointPos` and `jointVel`.
- `copyJointStatus()` saves the joint forces and the drive targets with the positions and velocities, and `initializeConfiguration()` loads the forces back with the rest and raises `eDIRTY_FORCES` with the other flags.

What applications can see change: `getDriveTarget()` and `getDriveVelocity()` read the joint core (`physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp:446-458`). While the articulation is in the scene they still return the last values given to `setDriveTarget()` / `setDriveVelocity()`, also after a cache has written other targets. From the moment the articulation is removed they return the targets the cache wrote, which `copyJointStatus()` now saves. The documentation of `PxArticulationCache::jointTargetPositions` does not say that targets written through a cache persist, as that of `jointForce` does (`PxArticulationReducedCoordinate.h:266`, against 270-276), so an application may rely on a remove and add bringing its drives back to the targets set with `setDriveTarget()`. With the fix they keep driving to the targets the cache wrote. We keep them because a round trip with nothing changed should not change what the drives do, just as it does not change the positions and velocities.

`initializeConfiguration()` and `copyJointStatus()` each have one call site (`NpScene.cpp:1381`, `1849`), on every path that adds an articulation to a scene or removes it: `PxScene::addArticulation()` and `removeArticulation()`, aggregates added to or removed from a scene, and the release of a scene. Moving an articulation between scenes is covered too.

The struct grows from 544 to 560 bytes (16 bytes, still a multiple of 16). The offset totals in its comments are out of date: `PxArticulationDrive` is 32 bytes now (`physx/include/solver/PxSolverDefs.h:476`), so `drives[6]` takes 192 bytes, not the 96 noted. The GPU code uses the same definition. It copies the struct whole: with its `operator=` into a staging pool (`physx/source/gpusimulationcontroller/src/PxgSimulationController.cpp:1533`, `2060`), and on the device as `sizeof(Dy::ArticulationJointCore) * nbLinks` bytes (`physx/source/gpusimulationcontroller/src/CUDA/updateBodiesAndShapes.cu:377`, `653`), which only needs the size to be a multiple of 16 (`physx/source/gpucommon/src/CUDA/copy.cuh:42`). For a newly added articulation it uploads the per-dof forces when `eDIRTY_FORCES` is raised (`PxgSimulationController.cpp:1347-1348`, `1557-1561`; `updateBodiesAndShapes.cu:538-544`), which is why `initializeConfiguration()` raises it. The class layout of the joint core changes, which breaks the binary serialization format of a build that keeps the old `PX_BINARY_SERIAL_VERSION` (`physx/include/extensions/PxSerialization.h:44`; see `physx/source/physx/src/NpActorTemplate.h:49-50`), and PhysXGpu has to be built from the same header. With the direct GPU API enabled, the simulation state is not read back from the GPU (`physx/include/PxSceneDesc.h:303-306`), so forces and targets written through `PxDirectGPUAPI` are not saved with or without the fix, just as positions and velocities are not (see the comment at `updateBodiesAndShapes.cu:643-644`). We did not build or run the GPU library.

```diff
diff --git a/physx/source/lowleveldynamics/include/DyArticulationJointCore.h b/physx/source/lowleveldynamics/include/DyArticulationJointCore.h
index 3800d985c..737417d79 100644
--- a/physx/source/lowleveldynamics/include/DyArticulationJointCore.h
+++ b/physx/source/lowleveldynamics/include/DyArticulationJointCore.h
@@ -130,6 +130,7 @@ namespace physx
 					armature[i] = 0.0f;
 					jointPos[i] = 0.0f;
 					jointVel[i] = 0.0f;
+					jointForce[i] = 0.0f;
 
 					dofIds[i] = 0xff;
 					invDofIds[i] = 0xff;
@@ -229,6 +230,7 @@ namespace physx
 
 					jointPos[i] = other.jointPos[i];
 					jointVel[i] = other.jointVel[i];
+					jointForce[i] = other.jointForce[i];
 
 					dofIds[i] = other.dofIds[i];
 					invDofIds[i] = other.invDofIds[i];
@@ -271,7 +273,8 @@ namespace physx
 
 			bool							jCalcUpdateFrames;						//1			439
 			PxU8							jointType;								//1			440
-			PxReal							padding[2];								//8			448
+			// the joint forces (PxArticulationCache::jointForce), kept while the articulation is out of a scene like jointPos and jointVel
+			PxReal							jointForce[PxArticulationAxis::eCOUNT];	//24
 		}PX_ALIGN_SUFFIX(16);
 	}
 }
diff --git a/physx/source/simulationcontroller/src/ScArticulationSim.cpp b/physx/source/simulationcontroller/src/ScArticulationSim.cpp
index 3bbd54430..f8d8244cc 100644
--- a/physx/source/simulationcontroller/src/ScArticulationSim.cpp
+++ b/physx/source/simulationcontroller/src/ScArticulationSim.cpp
@@ -254,6 +254,7 @@ void Sc::ArticulationSim::initializeConfiguration()
 	PxReal* PX_RESTRICT jointPositions = data.getJointPositions();
 	PxReal* PX_RESTRICT jointTargetPositions = data.getJointTargetPositions();
 	PxReal* PX_RESTRICT jointTargetVelocities = data.getJointTargetVelocities();
+	PxReal* PX_RESTRICT jointForces = data.getJointForces();
 	
 	for (PxU32 linkID = 1; linkID < linkCount; ++linkID)
 	{
@@ -266,6 +267,7 @@ void Sc::ArticulationSim::initializeConfiguration()
 		PxReal* jVelocites = &jointVelocites[jointDatum.jointOffset];
 		PxReal* jTargetPositions = &jointTargetPositions[jointDatum.jointOffset];
 		PxReal* jTargetVelocities = &jointTargetVelocities[jointDatum.jointOffset];
+		PxReal* jForces = &jointForces[jointDatum.jointOffset];
 
 		for (PxU8 i = 0; i < jointDatum.nbDof; ++i)
 		{
@@ -274,13 +276,15 @@ void Sc::ArticulationSim::initializeConfiguration()
 			jVelocites[i] = joint->jointVel[dofId];
 			jTargetPositions[i] = joint->targetP[dofId];
 			jTargetVelocities[i] = joint->targetV[dofId];
+			jForces[i] = joint->jointForce[dofId];
 		}
 	}
 
 	PxU32 flags = (Dy::ArticulationDirtyFlag::eDIRTY_POSITIONS |
 				  Dy::ArticulationDirtyFlag::eDIRTY_VELOCITIES |
 				  Dy::ArticulationDirtyFlag::eDIRTY_JOINT_TARGET_POS |
-				  Dy::ArticulationDirtyFlag::eDIRTY_JOINT_TARGET_VEL);
+				  Dy::ArticulationDirtyFlag::eDIRTY_JOINT_TARGET_VEL |
+				  Dy::ArticulationDirtyFlag::eDIRTY_FORCES);
 
 	raiseGPUDirtyFlag(Dy::ArticulationDirtyFlag::Enum(flags));
 
@@ -325,12 +329,18 @@ void Sc::ArticulationSim::copyJointStatus(const PxU32 linkID)
 	
 	const PxReal* PX_RESTRICT jVelocities = &jointVelocites[jointDatum.jointOffset];
 	const PxReal* PX_RESTRICT jPositions = &jointPositions[jointDatum.jointOffset];
+	const PxReal* PX_RESTRICT jForces = &data.getJointForces()[jointDatum.jointOffset];
+	const PxReal* PX_RESTRICT jTargetPositions = &data.getJointTargetPositions()[jointDatum.jointOffset];
+	const PxReal* PX_RESTRICT jTargetVelocities = &data.getJointTargetVelocities()[jointDatum.jointOffset];
 
 	for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
 	{
 		const PxU32 dofId = joint->dofIds[i];
 		joint->jointPos[dofId] = jPositions[i];
 		joint->jointVel[dofId] = jVelocities[i];
+		joint->jointForce[dofId] = jForces[i];
+		joint->targetP[dofId] = jTargetPositions[i];	// applyCache() may have changed them in the low-level arrays only
+		joint->targetV[dofId] = jTargetVelocities[i];
 	}
 }
 
```

## Reproduction

The program (full source below) uses fixed-base chains of links 1 m long along x, each on a revolute joint about z at its -x end. The links have no shapes, 1 kg each, with the centre of mass in the middle; no damping and no joint friction.

- **readd**: three joints, no gravity; joint forces of 1.5, 2.5 and -3.5 N m and drive target positions of 0.1, 0.2 and 0.3 rad written through a cache (the drives have no stiffness, so the targets do not act); 10 steps; then the articulation is removed from the scene and added back. Positions, velocities, forces and targets are read before and after.
- **hold**: one joint, gravity; the joint force of 4.905 N m holds the link horizontal. The articulation is removed and added back before step 31; the joint angle is read after 60 steps.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| readd | positions and velocities are kept; the forces read 0 / 0 / 0 N m and the targets 0 / 0 / 0 rad | the forces read 1.5 / 2.5 / -3.5 N m and the targets 0.1 / 0.2 / 0.3 rad |
| hold | the link falls: -1.6792 rad after 60 steps | 0.0000 rad |

<details>
<summary>Output with PhysX 5.9.0</summary>

```
readd
  after 10 steps, before removeArticulation():
    joint 1:  -0.1597 rad  -1.0664 rad/s, force   1.5000 N m, drive target   0.1000 rad
    joint 2:   0.5760 rad   4.1733 rad/s, force   2.5000 N m, drive target   0.2000 rad
    joint 3:  -0.9127 rad  -7.0844 rad/s, force  -3.5000 N m, drive target   0.3000 rad
  after addArticulation() (expected: the same):
    joint 1:  -0.1597 rad  -1.0664 rad/s, force   0.0000 N m, drive target   0.0000 rad
    joint 2:   0.5760 rad   4.1733 rad/s, force   0.0000 N m, drive target   0.0000 rad
    joint 3:  -0.9127 rad  -7.0844 rad/s, force   0.0000 N m, drive target   0.0000 rad

hold
  a joint force of 4.905 N m holds the link horizontal; removed and added back before step 31; joint angle after 60 steps: -1.6792 rad (expected 0)
```

</details>

<details>
<summary>Output with the fix</summary>

```
readd
  after 10 steps, before removeArticulation():
    joint 1:  -0.1597 rad  -1.0664 rad/s, force   1.5000 N m, drive target   0.1000 rad
    joint 2:   0.5760 rad   4.1733 rad/s, force   2.5000 N m, drive target   0.2000 rad
    joint 3:  -0.9127 rad  -7.0844 rad/s, force  -3.5000 N m, drive target   0.3000 rad
  after addArticulation() (expected: the same):
    joint 1:  -0.1597 rad  -1.0664 rad/s, force   1.5000 N m, drive target   0.1000 rad
    joint 2:   0.5760 rad   4.1733 rad/s, force   2.5000 N m, drive target   0.2000 rad
    joint 3:  -0.9127 rad  -7.0844 rad/s, force  -3.5000 N m, drive target   0.3000 rad

hold
  a joint force of 4.905 N m holds the link horizontal; removed and added back before step 31; joint angle after 60 steps: 0.0000 rad (expected 0)
```

</details>

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

<details>
<summary>Source</summary>

```cpp
// Joint forces written through PxArticulationCache "persist and are applied each frame until changed" (PxArticulationCache::jointForce),
// but removing the articulation from the scene and adding it back sets them to zero, and drive targets written through a cache go back to
// the values set with setDriveTarget() / setDriveVelocity(). Joint positions and velocities survive the same round trip: removeArticulation()
// saves them into the joint cores, and adding the articulation back loads them again.
// The cases (fixed base; links without shapes, 1 kg, centre of mass in the middle of the link; no damping, no joint friction):
//   readd   three revolute joints about z (links 1 m long along x, no gravity), joint forces 1.5, 2.5 and -3.5 N m and drive target positions
//           0.1, 0.2 and 0.3 rad written through a cache (the drives have no stiffness, so the targets do not act); 10 steps; then the
//           articulation is removed from the scene and added back
//   hold    one revolute joint about z, gravity -9.81 m/s^2 along y; a joint force of 4.905 N m (1 kg x 9.81 m/s^2 x 0.5 m) holds the link
//           horizontal. The articulation is removed and added back before step 31; the joint angle after 60 steps
#include "PxPhysicsAPI.h"
#include <cstdio>
using namespace physx;

static PxDefaultAllocator gAllocator;
static PxDefaultErrorCallback gErrors;
static PxPhysics* gPhysics = NULL;
static PxDefaultCpuDispatcher* gDispatcher = NULL;

static PxScene* createScene(const PxVec3& gravity)
{
    PxSceneDesc desc(gPhysics->getTolerancesScale());
    desc.gravity = gravity;
    desc.cpuDispatcher = gDispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    return gPhysics->createScene(desc);
}

// a fixed base and n links 1 m long along x, each on a revolute joint about z at its -x end
static PxArticulationReducedCoordinate* createChain(PxU32 n, PxArticulationLink** links)
{
    PxArticulationReducedCoordinate* art = gPhysics->createArticulationReducedCoordinate();
    art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    art->setSleepThreshold(0.0f);   // never asleep: in hold, the link rests until the round trip, and a sleeping articulation would not fall
    PxArticulationLink* parent = art->createLink(NULL, PxTransform(PxIdentity));
    for (PxU32 k = 0; k < n; ++k)
    {
        PxArticulationLink* link = art->createLink(parent, PxTransform(PxVec3(PxReal(k) + 0.5f, 0.0f, 0.0f)));
        link->setMass(1.0f);
        link->setMassSpaceInertiaTensor(PxVec3(0.01f, 0.09f, 0.09f));
        link->setLinearDamping(0.0f);
        link->setAngularDamping(0.0f);
        PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
        joint->setJointType(PxArticulationJointType::eREVOLUTE);
        joint->setMotion(PxArticulationAxis::eSWING2, PxArticulationMotion::eFREE);
        joint->setFrictionCoefficient(0.0f);   // the deprecated joint friction coefficient defaults to 0.05; 0 turns joint friction off
        joint->setParentPose(PxTransform(PxVec3(k == 0 ? 0.0f : 0.5f, 0.0f, 0.0f)));
        joint->setChildPose(PxTransform(PxVec3(-0.5f, 0.0f, 0.0f)));
        links[k] = link;
        parent = link;
    }
    return art;
}

static void step(PxScene* scene)
{
    scene->simulate(1.0f / 60.0f);
    scene->fetchResults(true);
}

// joint forces, and drive target positions if given, through a cache
static void write(PxArticulationReducedCoordinate* art, const PxReal* forces, const PxReal* targets)
{
    PxArticulationCache* cache = art->createCache();
    PxArticulationCacheFlags flags = PxArticulationCacheFlag::eFORCE;
    for (PxU32 i = 0; i < art->getDofs(); ++i)
        cache->jointForce[i] = forces[i];
    if (targets)
    {
        for (PxU32 i = 0; i < art->getDofs(); ++i)
            cache->jointTargetPositions[i] = targets[i];
        flags |= PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS;
    }
    art->applyCache(*cache, flags);
    cache->release();
}

static void printState(PxArticulationReducedCoordinate* art, const char* when)
{
    PxArticulationCache* cache = art->createCache();
    art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY | PxArticulationCacheFlag::eFORCE |
        PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS);
    printf("  %s\n", when);
    for (PxU32 i = 0; i < art->getDofs(); ++i)
        printf("    joint %u: %8.4f rad %8.4f rad/s, force %8.4f N m, drive target %8.4f rad\n", i + 1, cache->jointPosition[i], cache->jointVelocity[i],
            cache->jointForce[i], cache->jointTargetPositions[i]);
    cache->release();
}

static void caseReadd()
{
    printf("readd\n");
    PxScene* scene = createScene(PxVec3(0.0f));
    PxArticulationLink* links[3];
    PxArticulationReducedCoordinate* art = createChain(3, links);
    scene->addArticulation(*art);
    const PxReal forces[3] = { 1.5f, 2.5f, -3.5f }, targets[3] = { 0.1f, 0.2f, 0.3f };
    write(art, forces, targets);
    for (int s = 0; s < 10; ++s)
        step(scene);
    printState(art, "after 10 steps, before removeArticulation():");
    scene->removeArticulation(*art);
    scene->addArticulation(*art);
    printState(art, "after addArticulation() (expected: the same):");
    printf("\n");
    art->release();
    scene->release();
}

// the joint angle after 60 steps
static PxReal hold()
{
    PxScene* scene = createScene(PxVec3(0.0f, -9.81f, 0.0f));
    PxArticulationLink* link;
    PxArticulationReducedCoordinate* art = createChain(1, &link);
    scene->addArticulation(*art);
    const PxReal force = 1.0f * 9.81f * 0.5f;
    write(art, &force, NULL);
    for (int s = 1; s <= 60; ++s)
    {
        if (s == 31)
        {
            scene->removeArticulation(*art);
            scene->addArticulation(*art);
        }
        step(scene);
    }
    const PxReal angle = link->getInboundJoint()->getJointPosition(PxArticulationAxis::eSWING2);
    art->release();
    scene->release();
    return angle;
}

int main()
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    caseReadd();
    printf("hold\n  a joint force of 4.905 N m holds the link horizontal; removed and added back before step 31; joint angle after 60 steps: %.4f rad (expected 0)\n",
        hold());
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
```

</details>

## Notes

- An axis that has no dof when the articulation is added back does not load its saved values, and an axis locked while the articulation was out of the scene keeps what was saved for it before. When such an axis is unlocked at a later round trip, its old position, velocity, force and target come back. This is the existing rule for the positions and velocities, and the fix follows it.
- Storing the forces in `Sc::ArticulationJointCore` instead would not be smaller: that struct has no spare room either, and both functions only have the low-level joint core at hand.
