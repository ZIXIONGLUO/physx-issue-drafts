# Articulations: a spherical joint with one locked axis can turn about that axis, and placing the links from the joint positions makes the link jump

## Summary

A spherical joint with one locked axis (say eSWING2) has two unlocked axes, and they turn with the link. A turn about one of them followed by a turn about the other also turns the link about the locked axis, because rotations do not commute. The joint positions only hold the parts along the unlocked axes, so this extra turn is in the link's pose but not in the joint positions.

Everything that places the links from the joint positions drops the extra turn, and the link jumps: adding the articulation to a scene again, `applyCache()` with `ePOSITION`, and `updateKinematic(ePOSITION)`. Even writing back the joint positions that were just read, unchanged, moves the link.

![Animation. Both panels: PhysX 5.9.0.](animation.gif)

The joint turns 1 rad about the link's x axis, then 1 rad about the link's own long axis. Before step 76 its joint positions are read and written back unchanged. Watch step 76:

- Left (eSWING2 locked): the link jumps 0.20 m and turns 0.46 rad.
- Right (all three axes free, as a control): nothing moves.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. The current `main` (`da950a3`) behaves the same.

We do not attach a fix; see "Possible fixes".

## Cause

Line numbers are at `517a0073`.

- Each step integrates the link's orientation from its angular velocity (`physx/source/lowleveldynamics/src/DyFeatherstoneForwardDynamic.cpp:1971`; TGS: `physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:1424-1429`). Nothing keeps it from turning about the locked axis.
- The joint positions are the parts of the joint rotation along the unlocked axes (`DyFeatherstoneForwardDynamic.cpp:1993-2001`; TGS: 1669-1695).
- `teleportLinks()` builds the joint rotation from those parts only (`DyFeatherstoneArticulation.cpp:3066-3088`). It runs when an articulation is added to a scene (`physx/source/physx/src/NpScene.cpp:1381-1383`), in `applyCache()` (`physx/source/lowleveldynamics/src/DyFeatherstoneInverseDynamic.cpp:396-400`) and in `updateKinematic()` (`physx/source/simulationcontroller/src/ScArticulationSim.cpp:302`). The direct GPU API has a copy of it (`physx/source/gpuarticulation/src/CUDA/articulationDirectGpuApi.cu:146-167`), which we did not run.

## Possible fixes

Which one fits is a design decision, so we do not attach a diff.

1. Keep the turn: `teleportLinks()` measures how far each such joint is turned about its locked axis and keeps that. Writing back unchanged positions then changes nothing. But the joint positions no longer decide the pose: writing all of them as 0 would leave this link turned 0.50 rad, which breaks resets such as those used in reinforcement learning. It also contradicts the documentation of `setJointPosition()` (`physx/include/PxArticulationJointReducedCoordinate.h:439-441`).
2. Do not let the joint turn about its locked axis: after each step, replace the joint rotation with the one built from the joint positions. Round trips are then exact, but the pose no longer follows the angular velocity, energy is not conserved, and the motion of every such joint changes at every step (PGS, TGS and GPU).
3. Make the velocity model match the joint positions, with a motion matrix that changes with the configuration, or as a universal joint with one axis on each side. This is the consistent form of option 2, and the largest change.

Short of a fix, the documentation could say that the joint positions do not determine the pose of a spherical joint with one locked axis. A workaround: make the axis `eLIMITED` with a tiny range instead of `eLOCKED`. The joint then has a third dof that holds the turn, so nothing jumps; but the limit pushes the turn back, so the motion differs from a locked axis.

## Reproduction

The program below runs the motion of the animation and then applies each of the three operations once. The locked joint is run as above, and twice as a control: with all three axes free, and with eSWING2 limited to [-0.001, 0.001] rad.

| Joint | Result (PhysX 5.9.0) |
|---|---|
| eSWING2 locked | the link jumps 0.20 m and 0.46 rad, with each operation |
| all three axes free | nothing moves; the third joint position holds the 0.50 rad turn |
| eSWING2 limited | nothing moves, but the motion is different (joint positions 0.86 / 1.18 rad instead of 0.91 / 0.91 rad) |

Output:

```
eSWING2 locked   joint positions  0.9125  0.9125    none rad, joint rotation about z 0.4985 rad
  readd           the link jumped 0.2041 m and 0.4645 rad (expected 0)
  applycache      the link jumped 0.2041 m and 0.4645 rad (expected 0)
  updatekinematic the link jumped 0.2041 m and 0.4645 rad (expected 0)
all axes free    joint positions  0.9125  0.9125  0.4985 rad, joint rotation about z 0.4985 rad
  readd           the link jumped 0.0000 m and 0.0000 rad (expected 0)
  applycache      the link jumped 0.0000 m and 0.0000 rad (expected 0)
  updatekinematic the link jumped 0.0000 m and 0.0000 rad (expected 0)
eSWING2 limited  joint positions  0.8618  1.1809  0.0004 rad, joint rotation about z 0.0004 rad
  readd           the link jumped 0.0000 m and 0.0000 rad (expected 0)
  applycache      the link jumped 0.0000 m and 0.0000 rad (expected 0)
  updatekinematic the link jumped 0.0000 m and 0.0000 rad (expected 0)
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

<details>
<summary>Source</summary>

```cpp
// A spherical joint with eSWING2 (z) locked turns 1 rad about the link's x axis, then 1 rad about the link's own long axis. That also turns
// it about the locked z axis, which its joint positions do not hold. Three operations place the link from the joint positions, drop that
// turn, and the link jumps:
//   readd             the articulation removed from the scene and added back, nothing changed
//   applycache        the joint positions read with copyInternalStateToCache() and written back unchanged with applyCache(ePOSITION)
//   updatekinematic   updateKinematic(ePOSITION)
// Controls: all three axes free, and eSWING2 limited to [-0.001, 0.001] rad instead of locked.
// Fixed base, no gravity; a link 1 m long hanging from the joint (the joint's axes are the link's own axes); joint velocities of 2 rad/s
// written through a cache, 30 steps about each axis.
#include "PxPhysicsAPI.h"
#include <cstdio>
#include <cstring>
using namespace physx;

static PxDefaultAllocator gAllocator;
static PxDefaultErrorCallback gErrors;
static PxPhysics* gPhysics = NULL;
static PxDefaultCpuDispatcher* gDispatcher = NULL;

struct Chain
{
    PxScene* scene;
    PxArticulationReducedCoordinate* art;
    PxArticulationLink* root;
    PxArticulationLink* link;
};

static void step(const Chain& c)
{
    c.scene->simulate(1.0f / 60.0f);
    c.scene->fetchResults(true);
}

// eTWIST and eSWING1 are the first two dofs
static void setVelocities(const Chain& c, PxReal twist, PxReal swing1)
{
    PxArticulationCache* cache = c.art->createCache();
    for (PxU32 i = 0; i < c.art->getDofs(); ++i)
        cache->jointVelocity[i] = 0.0f;
    cache->jointVelocity[0] = twist;
    cache->jointVelocity[1] = swing1;
    c.art->applyCache(*cache, PxArticulationCacheFlag::eVELOCITY);
    cache->release();
}

// the articulation with the given motion of eSWING2, in a new scene
static Chain create(PxArticulationMotion::Enum swing2)
{
    Chain c;
    PxSceneDesc desc(gPhysics->getTolerancesScale());
    desc.gravity = PxVec3(0.0f);
    desc.cpuDispatcher = gDispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    c.scene = gPhysics->createScene(desc);
    c.art = gPhysics->createArticulationReducedCoordinate();
    c.art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    c.art->setSleepThreshold(0.0f);
    c.root = c.art->createLink(NULL, PxTransform(PxIdentity));
    c.link = c.art->createLink(c.root, PxTransform(PxVec3(0.0f, -0.5f, 0.0f)));
    c.link->setMassSpaceInertiaTensor(PxVec3(0.09f, 0.01f, 0.09f));
    c.link->setLinearDamping(0.0f);
    c.link->setAngularDamping(0.0f);
    PxArticulationJointReducedCoordinate* joint = c.link->getInboundJoint();
    joint->setJointType(PxArticulationJointType::eSPHERICAL);
    joint->setMotion(PxArticulationAxis::eTWIST, PxArticulationMotion::eFREE);
    joint->setMotion(PxArticulationAxis::eSWING1, PxArticulationMotion::eFREE);
    joint->setMotion(PxArticulationAxis::eSWING2, swing2);
    if (swing2 == PxArticulationMotion::eLIMITED)
        joint->setLimitParams(PxArticulationAxis::eSWING2, PxArticulationLimit(-0.001f, 0.001f));
    joint->setFrictionCoefficient(0.0f);   // the deprecated joint friction coefficient defaults to 0.05; 0 turns joint friction off
    joint->setParentPose(PxTransform(PxIdentity));
    joint->setChildPose(PxTransform(PxVec3(0.0f, 0.5f, 0.0f)));
    c.scene->addArticulation(*c.art);
    return c;
}

// the joint velocities before step s of the motion: 30 steps about x, 30 about y, stop, 15 steps (75 steps)
static void setVelocitiesBefore(const Chain& c, int s)
{
    if (s == 1)
        setVelocities(c, 2.0f, 0.0f);
    else if (s == 31)
        setVelocities(c, 0.0f, 2.0f);
    else if (s == 61)
        setVelocities(c, 0.0f, 0.0f);
}

static Chain build(PxArticulationMotion::Enum swing2)
{
    Chain c = create(swing2);
    for (int s = 1; s <= 75; ++s)
    {
        setVelocitiesBefore(c, s);
        step(c);
    }
    return c;
}

// the joint rotation (link relative to the root, both joint frames being the identity) as a rotation vector
static PxVec3 rotationVector(const Chain& c)
{
    PxQuat q = (c.root->getGlobalPose().q.getConjugate() * c.link->getGlobalPose().q).getNormalized();
    if (q.w < 0.0f)
        q = -q;
    PxReal angle;
    PxVec3 axis;
    q.toRadiansAndUnitAxis(angle, axis);
    return axis * angle;
}

// one operation; the header line with the joint positions comes before the first operation of each configuration
static void runCase(const char* name, PxArticulationMotion::Enum swing2, bool header)
{
    Chain c = build(swing2);
    PxArticulationCache* cache = c.art->createCache();
    c.art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION);
    const PxVec3 v = rotationVector(c);
    const PxTransform before = c.link->getGlobalPose();
    if (!strcmp(name, "readd"))
    {
        c.scene->removeArticulation(*c.art);
        c.scene->addArticulation(*c.art);
    }
    else if (!strcmp(name, "applycache"))
        c.art->applyCache(*cache, PxArticulationCacheFlag::ePOSITION);
    else
        c.art->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
    const PxTransform after = c.link->getGlobalPose();
    const PxQuat d = before.q.getConjugate() * after.q;
    if (header)
    {
        const char* label = swing2 == PxArticulationMotion::eLOCKED ? "eSWING2 locked" : swing2 == PxArticulationMotion::eFREE ? "all axes free" : "eSWING2 limited";
        printf("%-16s joint positions", label);
        for (PxU32 i = 0; i < 3; ++i)
        {
            if (i < c.art->getDofs())
                printf(" %7.4f", cache->jointPosition[i]);
            else
                printf("    none");
        }
        printf(" rad, joint rotation about z %.4f rad\n", v.z);
    }
    printf("  %-15s the link jumped %.4f m and %.4f rad (expected 0)\n", name, (after.p - before.p).magnitude(),
        2.0f * PxAtan2(d.getImaginaryPart().magnitude(), PxAbs(d.w)));
    cache->release();
    c.art->release();
    c.scene->release();
}

int main()
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    const char* cases[] = { "readd", "applycache", "updatekinematic" };
    const PxArticulationMotion::Enum swing2[] = { PxArticulationMotion::eLOCKED, PxArticulationMotion::eFREE, PxArticulationMotion::eLIMITED };
    for (PxArticulationMotion::Enum motion : swing2)
    {
        for (int i = 0; i < 3; ++i)
            runCase(cases[i], motion, i == 0);
    }
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
```

</details>

## Notes

- `setRootGlobalPose()` has its own problems with spherical joints, which we report separately. Its documentation asks for `updateKinematic()` afterwards (`physx/include/PxArticulationReducedCoordinate.h:1159-1160`), and that goes through `teleportLinks()`.
- We build and test the CPU library only.
