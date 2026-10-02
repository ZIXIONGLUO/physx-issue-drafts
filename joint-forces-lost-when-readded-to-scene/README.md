# Articulations: joint forces and cache-written drive targets are lost when an articulation is removed from the scene and added back

## Summary

Joint forces written through `PxArticulationCache::jointForce` are documented to "persist and are applied each frame until changed". Removing the articulation from the scene and adding it back sets them to zero, while joint positions and velocities survive. Drive targets written through a cache are lost the same way: they fall back to the last values set with `setDriveTarget()`, or 0.

Removing and adding back is how an application changes an articulation's structure (to add a link, or to change a joint's type or motion), so it loses its joint forces every time.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

A link is held horizontal against gravity by a joint force of 4.905 N m. Before step 31 the articulation is removed from the scene and added back; nothing else changes. Watch step 31:

- Right (with the fix): the link stays horizontal.
- Left (PhysX 5.9.0): the joint force is gone, and the link falls.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. The current `main` (`da950a3`) behaves the same.

## Cause

Line numbers are at `517a0073`.

- Removing an articulation saves each joint's positions and velocities into its joint core (`Sc::ArticulationSim::copyJointStatus()`, `physx/source/simulationcontroller/src/ScArticulationSim.cpp:313-335`, called at `physx/source/physx/src/NpScene.cpp:1849`). Adding it back loads them, together with the drive targets the joint cores hold (`initializeConfiguration()`, `ScArticulationSim.cpp:270-277`).
- The joint core has no field for the joint forces (`physx/source/lowleveldynamics/include/DyArticulationJointCore.h`), and the per-dof force array is allocated anew and zeroed (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:157`, `173`).
- `applyCache()` writes drive targets into the per-dof arrays only, not into the joint cores (`physx/source/lowleveldynamics/src/DyFeatherstoneInverseDynamic.cpp:327-349`).

## Fix

A suggestion (2 files, +15 / -2 lines). The joint core keeps the joint forces in place of its padding at the end. Removing an articulation saves the forces and the drive targets with the positions and velocities; adding it back loads the forces and raises `eDIRTY_FORCES`.

- Both functions have one call site each, on every path that adds or removes an articulation: `addArticulation()` and `removeArticulation()`, aggregates, and the release of a scene.
- The joint core grows from 544 to 560 bytes (measured with `sizeof`; the offsets in its comments are out of date). The GPU code copies it by `sizeof` and only needs a multiple of 16 bytes (`physx/source/gpucommon/src/CUDA/copy.cuh:42`). It uploads the forces of a newly added articulation when `eDIRTY_FORCES` is raised (`physx/source/gpusimulationcontroller/src/PxgSimulationController.cpp:1557-1561`). The binary serialization format changes with the layout.
- One change applications can see: after a removal, `getDriveTarget()` returns the target the cache wrote, not the last value given to `setDriveTarget()`. The documentation does not say whether cache-written targets persist, as it does for forces; we keep them because a round trip with nothing changed should not change what the drives do.
- Not changed: with the direct GPU API the simulation state is not read back from the GPU (`physx/include/PxSceneDesc.h:303-306`), so forces and targets written through it are still not saved, just as positions and velocities are not.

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

The program below writes joint forces and drive targets through a cache, removes the articulation from the scene, adds it back, and reads them again.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| readd: forces and drive targets after adding back | 0 | kept |
| readd: positions and velocities after adding back | kept | kept |
| hold: joint angle after 60 steps | -1.68 rad, the link fell | 0 rad |

Output with PhysX 5.9.0:

```
readd   joint forces   1.50  2.50 -3.50 N m, after adding back  0.00  0.00  0.00 N m (expected the same)
        drive targets  0.10  0.20  0.30 rad, after adding back  0.00  0.00  0.00 rad (expected the same)
        joint positions and velocities after adding back: the same
hold    joint angle after 60 steps -1.6792 rad (expected 0)
```

Output with the fix:

```
readd   joint forces   1.50  2.50 -3.50 N m, after adding back  1.50  2.50 -3.50 N m (expected the same)
        drive targets  0.10  0.20  0.30 rad, after adding back  0.10  0.20  0.30 rad (expected the same)
        joint positions and velocities after adding back: the same
hold    joint angle after 60 steps 0.0000 rad (expected 0)
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

<details>
<summary>Source</summary>

```cpp
// Joint forces and drive targets written through a cache, read again after the articulation is removed from the scene and added back.
// Fixed base; links 1 m long on revolute joints about z, 1 kg each, no damping.
//   readd   three joints, no gravity; forces 1.5, 2.5 and -3.5 N m and drive targets 0.1, 0.2 and 0.3 rad written through a cache (the
//           drives have no stiffness, so the targets do not act); 10 steps, then the round trip
//   hold    one joint under gravity, held horizontal by a joint force of 4.905 N m; the round trip before step 31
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

// the joint positions, velocities, forces and drive targets of the three dofs
struct State
{
    PxReal position[3], velocity[3], force[3], target[3];
};

static State readState(PxArticulationReducedCoordinate* art)
{
    PxArticulationCache* cache = art->createCache();
    art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY | PxArticulationCacheFlag::eFORCE |
        PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS);
    State s;
    for (PxU32 i = 0; i < 3; ++i)
    {
        s.position[i] = cache->jointPosition[i];
        s.velocity[i] = cache->jointVelocity[i];
        s.force[i] = cache->jointForce[i];
        s.target[i] = cache->jointTargetPositions[i];
    }
    cache->release();
    return s;
}

static void caseReadd()
{
    PxScene* scene = createScene(PxVec3(0.0f));
    PxArticulationLink* links[3];
    PxArticulationReducedCoordinate* art = createChain(3, links);
    scene->addArticulation(*art);
    const PxReal forces[3] = { 1.5f, 2.5f, -3.5f }, targets[3] = { 0.1f, 0.2f, 0.3f };
    write(art, forces, targets);
    for (int s = 0; s < 10; ++s)
        step(scene);
    const State a = readState(art);
    scene->removeArticulation(*art);
    scene->addArticulation(*art);
    const State b = readState(art);
    bool kept = true;
    for (PxU32 i = 0; i < 3; ++i)
        kept = kept && b.position[i] == a.position[i] && b.velocity[i] == a.velocity[i];
    printf("readd   joint forces  %5.2f %5.2f %5.2f N m, after adding back %5.2f %5.2f %5.2f N m (expected the same)\n", a.force[0], a.force[1], a.force[2],
        b.force[0], b.force[1], b.force[2]);
    printf("        drive targets %5.2f %5.2f %5.2f rad, after adding back %5.2f %5.2f %5.2f rad (expected the same)\n", a.target[0], a.target[1],
        a.target[2], b.target[0], b.target[1], b.target[2]);
    printf("        joint positions and velocities after adding back: %s\n", kept ? "the same" : "changed");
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
    printf("hold    joint angle after 60 steps %.4f rad (expected 0)\n", hold());
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
```

</details>

## Notes

- An axis that has no dof when the articulation is added back keeps what was saved for it, and gets it back when it is unlocked at a later round trip. That is the existing rule for positions and velocities, and the fix follows it.
- We build and test the CPU library only.
