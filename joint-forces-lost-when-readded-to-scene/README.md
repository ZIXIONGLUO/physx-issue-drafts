# Articulations: joint forces are lost when an articulation is removed from the scene and added back, while joint positions and velocities are kept

## Summary

The documentation of `PxArticulationCache::jointForce` says: "Applied joint forces persist and are applied each frame until changed." Removing the articulation from the scene and adding it back sets them to zero. Joint positions and velocities survive the same round trip. When a link is removed, `Sc::ArticulationSim::copyJointStatus()` saves them into the joint core, and `Sc::ArticulationSim::initializeConfiguration()` loads them back when the articulation is added again. The joint core has no field for the joint forces, and the per-dof force array is reallocated and zeroed when the articulation is added again.

In PhysX 5.9.0, `setJointType()` and `setMotion()` refuse while the articulation is in a scene. An application that changes an articulation's structure at run time therefore takes it out of the scene and adds it back, and loses its joint forces every time.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

The animation shows the hold case of the reproduction program below, drawn from the link pose recorded at every step. A fixed base, gravity, and a revolute joint about z with a link 1 m long (1 kg). A joint force of 4.905 N m (1 kg x 9.81 m/s^2 x 0.5 m) holds the link horizontal. Before step 31 the articulation is removed from the scene and added back, with nothing changed. Left (PhysX 5.9.0): the joint force reads 0 afterwards and the link falls. Right (with the fix): the joint force is kept and still holds the link.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. With the current `main` (`da950a3`) the program below prints exactly the same as with PhysX 5.9.0.

## Cause

Line numbers are at `517a0073`.

- `NpScene::removeArticulationLink()` calls `Sc::ArticulationSim::copyJointStatus()` for each link (`physx/source/physx/src/NpScene.cpp:1848-1849`), which saves the joint positions and velocities into the joint core by axis (`physx/source/simulationcontroller/src/ScArticulationSim.cpp:313-335`):

  ```cpp
  for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
  {
      const PxU32 dofId = joint->dofIds[i];
      joint->jointPos[dofId] = jPositions[i];
      joint->jointVel[dofId] = jVelocities[i];
  }
  ```

- When the articulation is added again, `NpScene` calls `initializeConfiguration()` (`NpScene.cpp:1381`), which loads the positions, velocities and drive targets back by axis (`ScArticulationSim.cpp:243-288`).
- `Dy::ArticulationJointCore` (`physx/source/lowleveldynamics/include/DyArticulationJointCore.h`) has `jointPos` and `jointVel` for each axis but nothing for the joint force, and the per-dof force array is allocated anew and zeroed (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:157`, `173`).

## Fix

A suggestion (2 files, +11 / -2 lines):

- `Dy::ArticulationJointCore` gets `jointForce[PxArticulationAxis::eCOUNT]` in place of the `padding[2]` at its end. It starts at zero and is copied with `jointPos` and `jointVel`.
- `copyJointStatus()` saves the joint forces with the positions and velocities, and `initializeConfiguration()` loads them back and raises `eDIRTY_FORCES` with the other flags.

The struct grows by 16 bytes (from 448 to 464 bytes by the offsets noted in it; still a multiple of 16). It is copied to the GPU by its size (`physx/source/gpusimulationcontroller/src/PxgSimulationCore.cpp:772`, `959-960`), with the same definition on both sides. We build and test the CPU library only.

```diff
diff --git a/physx/source/lowleveldynamics/include/DyArticulationJointCore.h b/physx/source/lowleveldynamics/include/DyArticulationJointCore.h
index 3800d985c..13b6dddc5 100644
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
+			// the joint forces (PxArticulationCache::jointForce) while the articulation is out of a scene, as jointPos and jointVel
+			PxReal							jointForce[PxArticulationAxis::eCOUNT];	//24			464
 		}PX_ALIGN_SUFFIX(16);
 	}
 }
diff --git a/physx/source/simulationcontroller/src/ScArticulationSim.cpp b/physx/source/simulationcontroller/src/ScArticulationSim.cpp
index 3bbd54430..b95cb3f1a 100644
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
 
@@ -325,12 +329,14 @@ void Sc::ArticulationSim::copyJointStatus(const PxU32 linkID)
 	
 	const PxReal* PX_RESTRICT jVelocities = &jointVelocites[jointDatum.jointOffset];
 	const PxReal* PX_RESTRICT jPositions = &jointPositions[jointDatum.jointOffset];
+	const PxReal* PX_RESTRICT jForces = &data.getJointForces()[jointDatum.jointOffset];
 
 	for(PxU8 i = 0; i < jointDatum.nbDof; ++i)
 	{
 		const PxU32 dofId = joint->dofIds[i];
 		joint->jointPos[dofId] = jPositions[i];
 		joint->jointVel[dofId] = jVelocities[i];
+		joint->jointForce[dofId] = jForces[i];
 	}
 }
 
```

## Reproduction

The program (full source below) uses fixed-base chains of links 1 m long along x, each on a revolute joint about z at its -x end. The links have no shapes, 1 kg each, with the centre of mass in the middle; no damping and no joint friction.

- **persist**: three joints, no gravity; joint forces of 1.5, 2.5 and -3.5 N m written through a cache, read back after 10 steps.
- **readd**: the same articulation removed from the scene and added back; positions, velocities and forces read back before and after.
- **hold**: one joint, gravity; the joint force of 4.905 N m holds the link horizontal. The articulation is removed and added back before step 31; the joint angle is read after 60 steps.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| persist | the forces are still 1.5 / 2.5 / -3.5 N m after 10 steps | the same |
| readd | positions and velocities are kept; the forces read 0 / 0 / 0 N m | the forces read 1.5 / 2.5 / -3.5 N m |
| hold | the link falls: -1.6792 rad after 60 steps | 0.0000 rad |

Output with PhysX 5.9.0:

```
persist
  right after the write:        joint 1:   0.0000 rad   0.0000 rad/s   1.5000 N m  joint 2:   0.0000 rad   0.0000 rad/s   2.5000 N m  joint 3:   0.0000 rad   0.0000 rad/s  -3.5000 N m
  after 10 steps:               joint 1:  -0.1597 rad  -1.0664 rad/s   1.5000 N m  joint 2:   0.5760 rad   4.1733 rad/s   2.5000 N m  joint 3:  -0.9127 rad  -7.0844 rad/s  -3.5000 N m

readd
  before removeArticulation():  joint 1:  -0.1597 rad  -1.0664 rad/s   1.5000 N m  joint 2:   0.5760 rad   4.1733 rad/s   2.5000 N m  joint 3:  -0.9127 rad  -7.0844 rad/s  -3.5000 N m
  after addArticulation():      joint 1:  -0.1597 rad  -1.0664 rad/s   0.0000 N m  joint 2:   0.5760 rad   4.1733 rad/s   0.0000 N m  joint 3:  -0.9127 rad  -7.0844 rad/s   0.0000 N m

hold
  a joint force of 4.905 N m holds the link horizontal; removed and added back before step 31; joint angle after 60 steps: -1.6792 rad (expected 0)
```

Output with the fix:

```
persist
  right after the write:        joint 1:   0.0000 rad   0.0000 rad/s   1.5000 N m  joint 2:   0.0000 rad   0.0000 rad/s   2.5000 N m  joint 3:   0.0000 rad   0.0000 rad/s  -3.5000 N m
  after 10 steps:               joint 1:  -0.1597 rad  -1.0664 rad/s   1.5000 N m  joint 2:   0.5760 rad   4.1733 rad/s   2.5000 N m  joint 3:  -0.9127 rad  -7.0844 rad/s  -3.5000 N m

readd
  before removeArticulation():  joint 1:  -0.1597 rad  -1.0664 rad/s   1.5000 N m  joint 2:   0.5760 rad   4.1733 rad/s   2.5000 N m  joint 3:  -0.9127 rad  -7.0844 rad/s  -3.5000 N m
  after addArticulation():      joint 1:  -0.1597 rad  -1.0664 rad/s   1.5000 N m  joint 2:   0.5760 rad   4.1733 rad/s   2.5000 N m  joint 3:  -0.9127 rad  -7.0844 rad/s  -3.5000 N m

hold
  a joint force of 4.905 N m holds the link horizontal; removed and added back before step 31; joint angle after 60 steps: 0.0000 rad (expected 0)
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64`, `PhysXPvdSDK_static_64`, `PhysXCooking_static_64` and `PhysXCharacterKinematic_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

```cpp
// Joint forces written through PxArticulationCache "persist and are applied each frame until changed" (PxArticulationCache::jointForce),
// but removing the articulation from the scene and adding it back sets them to zero. Joint positions and velocities survive the same round
// trip: removeArticulation() saves them into the joint cores, and adding the articulation back loads them again; the joint cores have no
// place for the forces.
// The cases (fixed base; links without shapes, 1 kg, centre of mass in the middle of the link; no damping, no joint friction):
//   persist   three revolute joints about z (links 1 m long along x, no gravity) with joint forces 1.5, 2.5 and -3.5 N m written through a cache;
//             the forces read back after 10 steps
//   readd     the same articulation removed from the scene and added back: positions, velocities and forces read back before and after
//   hold      one revolute joint about z, gravity -9.81 m/s^2 along y; a joint force of 4.905 N m (1 kg x 9.81 m/s^2 x 0.5 m) holds the link
//             horizontal. The articulation is removed and added back before step 31; the joint angle after 60 steps
// "<program> --csv <file>" writes the hold case at every step instead (for the animation).
#include "PxPhysicsAPI.h"
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace physx;

static PxDefaultAllocator gAllocator;
static PxDefaultErrorCallback gErrors;
static PxPhysics* gPhysics = NULL;
static PxDefaultCpuDispatcher* gDispatcher = NULL;
static const PxReal kDt = 1.0f / 60.0f;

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
    art->setSleepThreshold(0.0f);
    PxArticulationLink* parent = art->createLink(NULL, PxTransform(PxIdentity));
    parent->setMass(1.0f);
    parent->setMassSpaceInertiaTensor(PxVec3(0.1f));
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
        joint->setFrictionParams(PxArticulationAxis::eSWING2, PxJointFrictionParams(0.0f, 0.0f, 0.0f));
        joint->setFrictionCoefficient(0.0f);
        joint->setParentPose(PxTransform(PxVec3(k == 0 ? 0.0f : 0.5f, 0.0f, 0.0f)));
        joint->setChildPose(PxTransform(PxVec3(-0.5f, 0.0f, 0.0f)));
        links[k] = link;
        parent = link;
    }
    return art;
}

static void step(PxScene* scene)
{
    scene->simulate(kDt);
    scene->fetchResults(true);
}

static void writeForces(PxArticulationReducedCoordinate* art, const PxReal* forces)
{
    PxArticulationCache* cache = art->createCache();
    art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::eFORCE);
    for (PxU32 i = 0; i < art->getDofs(); ++i)
        cache->jointForce[i] = forces[i];
    art->applyCache(*cache, PxArticulationCacheFlag::eFORCE);
    cache->release();
}

static void printState(PxArticulationReducedCoordinate* art, const char* when)
{
    PxArticulationCache* cache = art->createCache();
    art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY | PxArticulationCacheFlag::eFORCE);
    printf("  %-28s", when);
    for (PxU32 i = 0; i < art->getDofs(); ++i)
        printf("  joint %u: %8.4f rad %8.4f rad/s %8.4f N m", i + 1, cache->jointPosition[i], cache->jointVelocity[i], cache->jointForce[i]);
    printf("\n");
    cache->release();
}

static void casePersistAndReadd()
{
    PxScene* scene = createScene(PxVec3(0.0f));
    PxArticulationLink* links[3];
    PxArticulationReducedCoordinate* art = createChain(3, links);
    scene->addArticulation(*art);
    step(scene);
    const PxReal forces[3] = { 1.5f, 2.5f, -3.5f };
    writeForces(art, forces);
    printf("persist\n");
    printState(art, "right after the write:");
    for (int s = 0; s < 10; ++s)
        step(scene);
    printState(art, "after 10 steps:");
    printf("\nreadd\n");
    printState(art, "before removeArticulation():");
    scene->removeArticulation(*art);
    scene->addArticulation(*art);
    printState(art, "after addArticulation():");
    printf("\n");
    art->release();
    scene->release();
}

// The hold case: returns the joint angle after 60 steps; with a file, writes every step.
static PxReal hold(FILE* csv)
{
    PxScene* scene = createScene(PxVec3(0.0f, -9.81f, 0.0f));
    PxArticulationLink* link;
    PxArticulationReducedCoordinate* art = createChain(1, &link);
    scene->addArticulation(*art);
    const PxReal force = 1.0f * 9.81f * 0.5f;
    writeForces(art, &force);
    if (csv)
        fprintf(csv, "step,x,y,hx,hy,q,f\n");
    PxArticulationCache* cache = art->createCache();
    PxReal angle = 0.0f;
    for (int s = 1; s <= 60; ++s)
    {
        if (s == 31)
        {
            scene->removeArticulation(*art);
            scene->addArticulation(*art);
            cache->release();
            cache = art->createCache();
        }
        step(scene);
        art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eFORCE);
        angle = cache->jointPosition[0];
        if (csv)
        {
            const PxTransform p = link->getGlobalPose();
            const PxVec3 a = p.q.rotate(PxVec3(0.5f, 0.0f, 0.0f));
            fprintf(csv, "%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", s, p.p.x, p.p.y, a.x, a.y, angle, cache->jointForce[0]);
        }
    }
    cache->release();
    art->release();
    scene->release();
    return angle;
}

int main(int argc, char** argv)
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    if (argc == 3 && !strcmp(argv[1], "--csv"))
    {
        FILE* f = fopen(argv[2], "w");
        hold(f);
        fclose(f);
    }
    else
    {
        casePersistAndReadd();
        printf("hold\n  a joint force of 4.905 N m holds the link horizontal; removed and added back before step 31; joint angle after 60 steps: %.4f rad (expected 0)\n",
            hold(NULL));
    }
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
```

## Notes

- `setJointType()` and `setMotion()` refuse while the articulation is in a scene (`physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp:78-84`, `158-164`).
- An axis that has no dof when the articulation is added back does not load its saved force; this is the existing rule for the positions and velocities, and the fix follows it.
- We build and test the CPU library only; the GPU code was not checked.
