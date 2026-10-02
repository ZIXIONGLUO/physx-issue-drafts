# Articulations: setJointType(eSPHERICAL) keeps drive targets outside [-Pi, Pi], and the drive then turns the link round and round

## Summary

A spherical joint's positions are read from the link orientation every step and always fall in [-Pi, Pi]. Its drive targets must be in that range too: the documentation of `setDriveTarget()` says so, and checked builds refuse other values there. A revolute joint takes targets up to 2 Pi.

`setJointType()`, which is only allowed while the articulation is out of a scene, keeps the joint's drive targets and positions as they are, with no check in any build. Take a revolute joint that its drive holds at 4 rad. Make it spherical while the articulation is out of the scene, and add the articulation back. The joint first reads 4 rad (the position saved when it was removed). After the first step it reads -2.2832 rad: the same orientation, read from the link. Its drive keeps pulling towards 4 rad, which a spherical joint never reads, and turns the link round and round.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

The animation shows the spherical case of the reproduction program below, drawn from the link pose recorded at every step after the articulation was added back. Fixed base, no gravity; a joint about z with a drive (stiffness 50 N m/rad, damping 10 N m s/rad, target 4 rad), and a link 1 m long. Left (PhysX 5.9.0): the drive target stays at 4 rad and the link keeps turning. Right (with the fix): the target is brought into [-Pi, Pi] together with the position (-2.2832 rad, the same orientation), and the link stays where it was.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. With the current `main` (`da950a3`) the program below prints exactly the same as with PhysX 5.9.0.

## Cause

Line numbers are at `517a0073`.

- `NpArticulationJointReducedCoordinate::setJointType()` (`physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp:78-90`) only sets the type. The range checks for the drive targets (392-393) and the limits (295-296) run in `setDriveTarget()` and `setLimitParams()` only, and only in checked builds (`PX_CHECK_AND_RETURN`):

  ```cpp
  PX_CHECK_AND_RETURN(getJointType() != PxArticulationJointType::eSPHERICAL || PxAbs(target) <= PxPi, "PxArticulationJointReducedCoordinate::setDriveTarget() only supports target angle in range [-Pi, Pi] for joints of type PxArticulationJointType::eSPHERICAL");
  PX_CHECK_AND_RETURN(getJointType() != PxArticulationJointType::eREVOLUTE || PxAbs(target) <= 2.0f*PxPi, "PxArticulationJointReducedCoordinate::setDriveTarget() only supports target angle in range [-2Pi, 2Pi] for joints of type PxArticulationJointType::eREVOLUTE");
  ```

- A spherical joint's positions come from `computeSphericalJointPositions()` (`physx/source/lowleveldynamics/src/DyFeatherstoneForwardDynamic.cpp:1669-1695`). It takes the shortest-path rotation between the joint frames (`w >= 0`), so the angle is at most Pi and each position is in [-Pi, Pi]. `computeAndEnforceJointPositions()` calls it at every step (1714, 1738).
- The drive works on the difference between the target and the position. With a target of 4 rad, a spherical joint is always at least 0.86 rad away from it, so the drive never lets go.

## Fix

A suggestion (1 file, +17 lines): when `setJointType()` makes a joint spherical, it brings the stored drive targets and joint positions of the three angular axes into [-Pi, Pi]. The new value is `x - 2 Pi floor((x + Pi) / 2 Pi)`, which means the same orientation about that axis. Limits are left as they are: they are settings, and a spherical joint never reaches a limit beyond Pi.

```diff
diff --git a/physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp b/physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp
index ef60ba0ef..065fe99a7 100644
--- a/physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp
+++ b/physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp
@@ -87,6 +87,23 @@ void NpArticulationJointReducedCoordinate::setJointType(PxArticulationJointType:
 	OMNI_PVD_SET(OMNI_PVD_CONTEXT_HANDLE, PxArticulationJointReducedCoordinate, type, static_cast<PxArticulationJointReducedCoordinate&>(*this), jointType)
 
 	scSetJointType(jointType);
+
+	// A spherical joint reads its angles from the link orientation, in [-Pi, Pi], and its drive targets must be in that range (see
+	// setDriveTarget()). Drive targets and joint positions set while the joint had another type (up to 2 Pi for a revolute joint) are
+	// brought into that range here, which keeps the orientation each of them means about its axis.
+	if(jointType == PxArticulationJointType::eSPHERICAL)
+	{
+		for(PxU32 i = PxArticulationAxis::eTWIST; i <= PxArticulationAxis::eSWING2; i++)
+		{
+			const PxArticulationAxis::Enum axis = PxArticulationAxis::Enum(i);
+			const PxReal target = mCore.getTargetP(axis);
+			if(PxAbs(target) > PxPi)
+				scSetDriveTarget(axis, target - PxTwoPi * PxFloor((target + PxPi) / PxTwoPi));
+			const PxReal position = mCore.getJointPosition(axis);
+			if(PxAbs(position) > PxPi)
+				scSetJointPosition(axis, position - PxTwoPi * PxFloor((position + PxPi) / PxTwoPi));
+		}
+	}
 }
 
 PxArticulationJointType::Enum NpArticulationJointReducedCoordinate::getJointType() const
```

## Reproduction

The program (full source below) builds a fixed base and one link 1 m long along x (no shape, 1 kg, centre of mass in the middle), on a joint about z at its -x end; no gravity, no damping, no joint friction. The joint has a drive on that axis (stiffness 50 N m/rad, damping 10 N m s/rad) with a target of 4 rad. It is put at 4 rad through a cache and steps 60 times. Then the articulation is removed from the scene, added back, and steps 120 times (2 s).

- **revolute**: nothing changed while the articulation is out of the scene.
- **spherical**: `setJointType(eSPHERICAL)` while it is out of the scene (the joint keeps its one free axis, about z).

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| revolute | the link stays (0 rad) | the same |
| spherical | position 4 rad and target 4 rad after adding back; the link turns up to 3.0690 rad away from where it was and keeps turning (-3.1237 rad at the end) | position and target -2.2832 rad; the link stays (0 rad) |

Output with PhysX 5.9.0:

```
revolute
  type revolute; right after addArticulation() the joint position reads 4.0000 rad and the drive target 4.0000 rad; 0 PhysX error(s)
  in the next 120 steps the link turned up to 0.0000 rad away from its orientation before the round trip (expected 0); joint position at the end 4.0000 rad

spherical
  type spherical; right after addArticulation() the joint position reads 4.0000 rad and the drive target 4.0000 rad; 0 PhysX error(s)
  in the next 120 steps the link turned up to 3.0690 rad away from its orientation before the round trip (expected 0); joint position at the end -3.1237 rad
```

Output with the fix:

```
revolute
  type revolute; right after addArticulation() the joint position reads 4.0000 rad and the drive target 4.0000 rad; 0 PhysX error(s)
  in the next 120 steps the link turned up to 0.0000 rad away from its orientation before the round trip (expected 0); joint position at the end 4.0000 rad

spherical
  type spherical; right after addArticulation() the joint position reads -2.2832 rad and the drive target -2.2832 rad; 0 PhysX error(s)
  in the next 120 steps the link turned up to 0.0000 rad away from its orientation before the round trip (expected 0); joint position at the end -2.2832 rad
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64`, `PhysXPvdSDK_static_64`, `PhysXCooking_static_64` and `PhysXCharacterKinematic_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

```cpp
// A revolute joint takes drive targets up to 2 Pi (setDriveTarget() checks [-2 Pi, 2 Pi] in checked builds). A spherical joint's drive targets
// must be in [-Pi, Pi]: its joint positions are read from the link orientation and always fall in that range. setJointType() keeps the drive
// targets and the joint positions the joint had, without a check in any build. A revolute joint held at 4 rad by its drive, then made spherical
// while the articulation is out of the scene, reads -2.2832 rad (the same orientation) once it moves again, and its drive pulls it a full
// turn towards 4 rad.
// The articulation: a fixed base and one link 1 m long along x (no shape, 1 kg, centre of mass in the middle) on a joint about z at its -x end,
// no gravity, no damping, no joint friction; a drive on that axis (stiffness 50 N m/rad, damping 10 N m s/rad) with a target of 4 rad. The
// joint is put at 4 rad through a cache and steps 60 times; then the articulation is removed from the scene and added back, and steps 120
// times (2 s).
//   revolute   nothing changed while it is out of the scene
//   spherical  setJointType(eSPHERICAL) while it is out of the scene (the joint keeps its one free axis, about z)
// "<program> --csv <case> <file>" writes the link pose at every step after the round trip instead (for the animation).
#include "PxPhysicsAPI.h"
#include <cmath>
#include <cstdio>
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
static const PxReal kDt = 1.0f / 60.0f;

static PxReal angleBetween(const PxQuat& a, const PxQuat& b)
{
    const PxQuat d = a.getConjugate() * b;
    return 2.0f * PxAtan2(d.getImaginaryPart().magnitude(), PxAbs(d.w));
}

static void step(PxScene* scene)
{
    scene->simulate(kDt);
    scene->fetchResults(true);
}

static void run(const char* name, FILE* csv)
{
    PxSceneDesc desc(gPhysics->getTolerancesScale());
    desc.gravity = PxVec3(0.0f);
    desc.cpuDispatcher = gDispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    PxScene* scene = gPhysics->createScene(desc);

    PxArticulationReducedCoordinate* art = gPhysics->createArticulationReducedCoordinate();
    art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    art->setSleepThreshold(0.0f);
    PxArticulationLink* root = art->createLink(NULL, PxTransform(PxIdentity));
    root->setMass(1.0f);
    root->setMassSpaceInertiaTensor(PxVec3(0.1f));
    PxArticulationLink* link = art->createLink(root, PxTransform(PxVec3(0.5f, 0.0f, 0.0f)));
    link->setMass(1.0f);
    link->setMassSpaceInertiaTensor(PxVec3(0.01f, 0.09f, 0.09f));
    link->setLinearDamping(0.0f);
    link->setAngularDamping(0.0f);
    PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
    joint->setJointType(PxArticulationJointType::eREVOLUTE);
    joint->setMotion(PxArticulationAxis::eSWING2, PxArticulationMotion::eFREE);
    joint->setFrictionParams(PxArticulationAxis::eSWING2, PxJointFrictionParams(0.0f, 0.0f, 0.0f));
    joint->setFrictionCoefficient(0.0f);
    joint->setParentPose(PxTransform(PxIdentity));
    joint->setChildPose(PxTransform(PxVec3(-0.5f, 0.0f, 0.0f)));
    joint->setDriveParams(PxArticulationAxis::eSWING2, PxArticulationDrive(50.0f, 10.0f, PX_MAX_F32, PxArticulationDriveType::eFORCE));
    joint->setDriveTarget(PxArticulationAxis::eSWING2, 4.0f);
    scene->addArticulation(*art);

    PxArticulationCache* cache = art->createCache();
    art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION);
    cache->jointPosition[0] = 4.0f;
    art->applyCache(*cache, PxArticulationCacheFlag::ePOSITION);
    for (int s = 0; s < 60; ++s)
        step(scene);
    const PxQuat before = link->getGlobalPose().q;

    const int errorsBefore = gErrors.count;
    scene->removeArticulation(*art);
    if (!strcmp(name, "spherical"))
        joint->setJointType(PxArticulationJointType::eSPHERICAL);
    scene->addArticulation(*art);
    cache->release();
    cache = art->createCache();
    art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION);
    const PxReal readdPosition = cache->jointPosition[0], readdTarget = joint->getDriveTarget(PxArticulationAxis::eSWING2);

    PxReal largest = 0.0f, position = 0.0f;
    if (csv)
        fprintf(csv, "step,x,y,hx,hy,q,target\n");
    for (int s = 1; s <= 120; ++s)
    {
        step(scene);
        art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION);
        position = cache->jointPosition[0];
        largest = PxMax(largest, angleBetween(before, link->getGlobalPose().q));
        if (csv)
        {
            const PxTransform p = link->getGlobalPose();
            const PxVec3 a = p.q.rotate(PxVec3(0.5f, 0.0f, 0.0f));
            fprintf(csv, "%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", s, p.p.x, p.p.y, a.x, a.y, position, readdTarget);
        }
    }
    if (!csv)
    {
        printf("%s\n", name);
        printf("  type %s; right after addArticulation() the joint position reads %.4f rad and the drive target %.4f rad; %d PhysX error(s)\n",
            joint->getJointType() == PxArticulationJointType::eSPHERICAL ? "spherical" : "revolute", readdPosition, readdTarget, gErrors.count - errorsBefore);
        printf("  in the next 120 steps the link turned up to %.4f rad away from its orientation before the round trip (expected 0); joint position at the end %.4f rad\n\n",
            largest, position);
    }
    cache->release();
    art->release();
    scene->release();
}

int main(int argc, char** argv)
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    if (argc == 4 && !strcmp(argv[1], "--csv"))
    {
        FILE* f = fopen(argv[3], "w");
        run(argv[2], f);
        fclose(f);
    }
    else
    {
        run("revolute", NULL);
        run("spherical", NULL);
    }
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
```

## Notes

- The same happens when a spherical joint is given a target outside [-Pi, Pi] directly. `setDriveTarget()` refuses that only in checked builds, and `applyCache()` with `PxArticulationCacheFlag::eJOINT_TARGET_POSITIONS` copies the targets without a range check in any build (`physx/source/lowleveldynamics/src/DyFeatherstoneInverseDynamic.cpp:326-336`). Those values are outside the documented range; the type change is different, because the target was valid when it was set.
- With several free angular axes, each stored target is brought into range on its own axis. This matches the per-axis range of `setDriveTarget()`; the documented note on targets that together describe a rotation of more than Pi still applies.
- We build and test the CPU library only.
