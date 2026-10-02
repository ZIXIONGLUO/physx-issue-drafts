# Articulations: a spherical joint with one locked axis reaches orientations its joint positions cannot describe, and placing the links from the joint positions drops the difference

## Summary

A spherical joint with one locked angular axis (for example eSWING2 locked, two dofs) has its link orientation integrated from the angular velocity at every step. Its unlocked axes are fixed in the child joint frame and turn with the link, so the lock is a lock on the angular velocity about an axis of the link, not on an orientation: a turn about one unlocked axis followed by a turn about the other also turns the joint about the locked axis, because rotations do not commute. In the reproduction below, 1 rad about the link's x axis and then 1 rad about its own y axis (the link's long axis, tilted by the first turn, so the link spins in place) leave the joint turned 0.50 rad about the locked z axis.

The joint positions are the parts of the joint rotation along the unlocked axes, so they do not hold that turn. On the CPU, every function that places the links from the joint positions, `FeatherstoneArticulation::teleportLinks()`, drops it, and the link jumps. `teleportLinks()` runs:

- when the articulation is added to a scene again;
- in `applyCache()` with `ePOSITION` or `eROOT_TRANSFORM`;
- in `updateKinematic(ePOSITION)`.

Writing back the joint positions that were just read, with nothing changed, moves the link by 0.2041 m and turns it by 0.4645 rad. With all three axes free, the same motion keeps the 0.50 rad in the eSWING2 position, and nothing moves. A joint with only one unlocked axis is not affected: rotations about one axis commute.

![Animation. Both panels: PhysX 5.9.0.](animation.gif)

The animation shows the applyCache case of the reproduction program below. It is drawn from the link pose at every step, recorded by a separate program that includes the reproduction program. Each panel shows a front view (x right, y up) and a side view (z right, y up); the short bar marks the link's own x axis. Fixed base, no gravity; a spherical joint at the origin and a link 1 m long hanging along -y. The joint turns 1 rad about the link's x axis, then 1 rad about the link's own long axis. Before step 76 its positions are read with `copyInternalStateToCache()` and written back unchanged with `applyCache(ePOSITION)`. Left: eSWING2 (z) locked; the link jumps at the write. Right, as a control: all three axes free; nothing moves.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28, release configuration. With the current `main` (`da950a3`) the program below prints exactly the same as with PhysX 5.9.0.

We do not attach a fix for this one; see "Possible fixes" below.

## Cause

Line numbers are at `517a0073`.

- At every step, `propagateLinksDown()` integrates a spherical joint's link orientation from its angular velocity (`physx/source/lowleveldynamics/src/DyFeatherstoneForwardDynamic.cpp:1971`; TGS: `propagateTransform()`, `physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:1424-1429`):

  ```cpp
  newWorldQ = PxExp(worldAngVel*dt) * oldTransform.q;
  ```

  The joint's angular velocity has components along the unlocked axes only, but these axes are fixed in the child frame; in the parent frame the velocity also turns about the locked direction, and the orientation integrated from it is not limited to what the unlocked axes can describe.
- The joint positions are the rotation vector of the joint rotation, taken along the unlocked axes: for PGS in `propagateLinksDown()` (`DyFeatherstoneForwardDynamic.cpp:1993-2001`), for TGS in `computeSphericalJointPositions()` (same file, 1669-1695):

  ```cpp
  jointRotation.toRadiansAndUnitAxis(radians, axis);
  axis *= radians;
  for (PxU32 d = 0; d < dofs; ++d)
  {
      jPositions[d] = -motionMatrix[d].top.dot(axis);
  }
  ```

- `teleportLinks()` builds the joint rotation back from the unlocked axes only (`DyFeatherstoneArticulation.cpp:3066-3088`):

  ```cpp
  PxVec3 axis(0.f);
  for (PxU32 d = 0; d < jointDatum.nbDof; ++d)
  {
      axis += motionMatrix[jointDatum.jointOffset + d].top * -jPosition[d];
  }
  ```

  It is called when an articulation is added to a scene (`physx/source/physx/src/NpScene.cpp:1381-1383`, `initializeConfiguration()` then `updateKinematicInternal(ePOSITION | eVELOCITY)`), by `applyCache()` (`physx/source/lowleveldynamics/src/DyFeatherstoneInverseDynamic.cpp:396-400`) and by `updateKinematic()` (`physx/source/simulationcontroller/src/ScArticulationSim.cpp:302`). The direct GPU API has a copy of the same reconstruction (`physx/source/gpuarticulation/src/CUDA/articulationDirectGpuApi.cu:146-167`), which we did not run.

## Possible fixes

Which of these is intended is a design decision, so we do not attach a diff.

1. Keep the integrated orientation. `teleportLinks()` measures, before it moves any link, how far each such joint is turned about its locked axis (the rotation vector minus its parts along the unlocked axes), and adds that back when it places the link. Writing back unchanged joint positions then changes nothing. But the positions no longer decide the pose, and nothing can reset the hidden angle: writing all positions as 0 with `applyCache(ePOSITION)` would leave this link turned 0.50 rad about z, which breaks resets such as those of a reinforcement learning setup. It also goes against the documentation of `setJointPosition()`, which says the joint pose is the outcome of setting and applying the joint positions (`physx/include/PxArticulationJointReducedCoordinate.h:439-441`). It has to go into the GPU copy as well, and when an articulation is added to a scene the measurement has to be skipped for links that are new, or whose joint changed its axes, type or frames while the articulation was out of the scene.
2. Do not let the joint turn about its locked axis. After a step integrates such a link, its joint rotation is replaced by the one built from its positions along the unlocked axes, which is what `teleportLinks()` builds, so a round trip is exact by construction. This has to go into PGS (`propagateLinksDown()`), TGS (`propagateTransform()`, `computeAndEnforceJointPositions()`) and the GPU (`physx/source/gpuarticulation/src/CUDA/forwardDynamic2.cu:2396`, `2439`, `2612`). The cost: the pose no longer follows the angular velocity, and the correction turns the link without a matching velocity, so energy is not conserved. It changes how every spherical joint with a locked axis moves at every step.
3. Make the velocity model match the positions: a motion matrix that depends on the configuration, recomputed in `jcalc()` with the extra bias term, or a two-dof spherical joint treated as a universal joint (one axis in the parent frame, one in the child). This is the physically consistent form of option 2, and the largest change.

Short of a fix, the documentation could say that the joint positions do not determine the pose of a spherical joint with one locked axis. A workaround for users: make the axis `eLIMITED` with a tiny range instead of `eLOCKED`. The joint then keeps a third dof, the limit holds it near 0, and the positions describe the pose (case "eSWING2 limited" below); the motion is not the same as with a locked axis, because the limit pushes back where the locked joint let the turn through.

## Reproduction

The program (full source below) builds a fixed base and one link 1 m long (no shape, 1 kg, centre of mass in the middle), hanging along -y from a spherical joint at the origin. Both joint frames have the identity orientation, so the joint's axes are the link's own axes; no gravity, no damping, no joint friction. Joint velocities are written through a cache: 2 rad/s about the link's x axis (eTWIST) for 30 steps, then 2 rad/s about its own y axis (eSWING1) for 30 steps, then 0; then 15 more steps. Then one of three operations, each run with eSWING2 (z) locked, as a control with all three axes free, and with eSWING2 limited to [-0.001, 0.001] rad instead of locked:

- **readd**: the articulation is removed from the scene and added back, with nothing changed.
- **applycache**: the joint positions read with `copyInternalStateToCache()` are written back unchanged with `applyCache(ePOSITION)`.
- **updatekinematic**: `updateKinematic(ePOSITION)`.

Each line gives the joint positions, the joint rotation about z (the z component of its rotation vector), and how far the link moved in the operation. 0.4985 rad is what the two turns give: the z component of the rotation vector of a turn of 1 rad about x followed by 1 rad about the turned y axis.

```
  readd           eSWING2 locked:  joint positions  0.9125  0.9125    none rad, rotation about z  0.4985 rad -> the link moved 0.204114 m and turned 0.464512 rad
  readd           all free:        joint positions  0.9125  0.9125  0.4985 rad, rotation about z  0.4985 rad -> the link moved 0.000000 m and turned 0.000000 rad
  readd           eSWING2 limited: joint positions  0.8618  1.1809  0.0004 rad, rotation about z  0.0004 rad -> the link moved 0.000000 m and turned 0.000000 rad
  applycache      eSWING2 locked:  joint positions  0.9125  0.9125    none rad, rotation about z  0.4985 rad -> the link moved 0.204114 m and turned 0.464512 rad
  applycache      all free:        joint positions  0.9125  0.9125  0.4985 rad, rotation about z  0.4985 rad -> the link moved 0.000000 m and turned 0.000000 rad
  applycache      eSWING2 limited: joint positions  0.8618  1.1809  0.0004 rad, rotation about z  0.0004 rad -> the link moved 0.000000 m and turned 0.000000 rad
  updatekinematic eSWING2 locked:  joint positions  0.9125  0.9125    none rad, rotation about z  0.4985 rad -> the link moved 0.204114 m and turned 0.464512 rad
  updatekinematic all free:        joint positions  0.9125  0.9125  0.4985 rad, rotation about z  0.4985 rad -> the link moved 0.000000 m and turned 0.000000 rad
  updatekinematic eSWING2 limited: joint positions  0.8618  1.1809  0.0004 rad, rotation about z  0.0004 rad -> the link moved 0.000000 m and turned 0.000000 rad
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64` and `PhysXPvdSDK_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

<details>
<summary>Source</summary>

```cpp
// A spherical joint with one locked angular axis (two unlocked). Its link orientation is integrated from the angular velocity, and the
// unlocked axes turn with the link: a turn about one of them followed by a turn about the other leaves the link turned about the locked axis
// as well (rotations do not commute). The joint positions are the parts of the joint rotation along the unlocked axes, so they do not hold
// that turn. Everything on the CPU that places the links from the joint positions (FeatherstoneArticulation::teleportLinks()) drops it, and
// the link jumps:
//   readd             the articulation removed from the scene and added back, nothing changed
//   applycache        the joint positions read with copyInternalStateToCache() written back unchanged with applyCache(ePOSITION)
//   updatekinematic   updateKinematic(ePOSITION)
// The articulation: a fixed base and one link 1 m long (no shape, 1 kg, centre of mass in the middle) hanging along -y from a spherical joint
// at the origin; both joint frames have the identity orientation, so the joint's axes are the link's own axes; no gravity, no damping, no
// joint friction. The joint turns at 2 rad/s about the link's x axis (eTWIST) for 30 steps, then at 2 rad/s about the link's own y axis
// (eSWING1, the link's long axis, tilted by the first turn, so the link spins in place) for 30 steps, then stops (joint velocities written
// through a cache), and steps 15 more times. Each case is run with eSWING2 (the link's z axis) locked; with all three axes free, as a
// control; and with eSWING2 limited to [-0.001, 0.001] rad instead of locked.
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

static void runCase(const char* name, PxArticulationMotion::Enum swing2)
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
    const char* label = swing2 == PxArticulationMotion::eLOCKED ? "eSWING2 locked:" : swing2 == PxArticulationMotion::eFREE ? "all free:" : "eSWING2 limited:";
    printf("  %-15s %-16s joint positions", name, label);
    for (PxU32 i = 0; i < 3; ++i)
    {
        if (i < c.art->getDofs())
            printf(" %7.4f", cache->jointPosition[i]);
        else
            printf("    none");
    }
    printf(" rad, rotation about z %7.4f rad -> the link moved %.6f m and turned %.6f rad\n", v.z, (after.p - before.p).magnitude(),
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
    for (const char* name : cases)
    {
        runCase(name, PxArticulationMotion::eLOCKED);
        runCase(name, PxArticulationMotion::eFREE);
        runCase(name, PxArticulationMotion::eLIMITED);
    }
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
```

</details>

## Notes

- `setRootGlobalPose()` places the links its own way, which has separate problems for spherical joints; we report those separately. Its documentation asks for `updateKinematic()` afterwards (`physx/include/PxArticulationReducedCoordinate.h:1159-1160`), and `updateKinematic(ePOSITION)` goes through `teleportLinks()`.
- We build and test the CPU library only.
