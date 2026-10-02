# Articulations: a spherical joint with a locked axis also turns about that axis, and placing the links from the joint positions drops that turn

## Summary

A spherical joint with a locked angular axis (for example eSWING2 locked, two dofs) has its link orientation integrated from the angular velocity at every step. A turn about one free axis followed by a turn about the other also turns the joint about the locked axis, because rotations do not commute. In the reproduction below, 1 rad about x and then 1 rad about y leave the joint turned 0.50 rad about the locked z axis.

The joint positions are the projection of the joint rotation onto the free axes, so they do not hold that turn. Every function that places the links from the joint positions, `FeatherstoneArticulation::teleportLinks()`, drops it, and the link jumps. `teleportLinks()` runs:

- when the articulation is added to a scene again;
- in `applyCache()` with `ePOSITION` or `eROOT_TRANSFORM`;
- in `updateKinematic(ePOSITION)`.

Writing back the joint positions that were just read, with nothing changed, moves the link by 0.2041 m and turns it by 0.4645 rad. With all three axes free, the same motion keeps the 0.50 rad in the eSWING2 position, and nothing moves.

![Animation. Both panels: PhysX 5.9.0.](animation.gif)

The animation shows the applyCache case of the reproduction program below, drawn from the link pose recorded at every step. Each panel shows a front view (x right, y up) and a side view (z right, y up); the short bar marks the link's own x axis. Fixed base, no gravity; a spherical joint at the origin and a link 1 m long hanging along -y. The joint turns 1 rad about x, then 1 rad about y. Before step 76 its positions are read with `copyInternalStateToCache()` and written back unchanged with `applyCache(ePOSITION)`. Left: eSWING2 (z) locked; the link jumps at the write. Right, as a control: all three axes free; nothing moves.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. With the current `main` (`da950a3`) the program below prints exactly the same as with PhysX 5.9.0.

We do not attach a fix for this one; see "Possible fixes" below.

## Cause

Line numbers are at `517a0073`.

- At every step, `propagateLinksDown()` integrates a spherical joint's link orientation from its angular velocity (`physx/source/lowleveldynamics/src/DyFeatherstoneForwardDynamic.cpp:1971`):

  ```cpp
  newWorldQ = PxExp(worldAngVel*dt) * oldTransform.q;
  ```

  The joint's own angular velocity has components on the free axes only, but the orientation integrated from it is not limited to rotations about them.
- The joint positions are the rotation vector of the joint rotation projected onto the free axes (`computeSphericalJointPositions()`, same file, 1669-1695):

  ```cpp
  jointRotation.toRadiansAndUnitAxis(radians, axis);
  axis *= radians;
  for (PxU32 d = 0; d < dofs; ++d)
  {
      jPositions[d] = -motionMatrix[d].top.dot(axis);
  }
  ```

- `teleportLinks()` builds the joint rotation back from the free axes only (`physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:3066-3088`):

  ```cpp
  PxVec3 axis(0.f);
  for (PxU32 d = 0; d < jointDatum.nbDof; ++d)
  {
      axis += motionMatrix[jointDatum.jointOffset + d].top * -jPosition[d];
  }
  ```

  It is called when an articulation is added to a scene (`physx/source/physx/src/NpScene.cpp:1381-1383`, `initializeConfiguration()` then `updateKinematicInternal(ePOSITION | eVELOCITY)`), by `applyCache()` (`physx/source/lowleveldynamics/src/DyFeatherstoneInverseDynamic.cpp:396-400`) and by `updateKinematic()` (`physx/source/simulationcontroller/src/ScArticulationSim.cpp:302`).

## Possible fixes

Which of these is intended is a design decision, so we do not attach a diff.

1. Keep the integrated orientation. `teleportLinks()` measures, before it moves any link, how far each such joint is turned about its locked axes (the rotation vector as in `computeSphericalJointPositions()`, minus its projection onto the free axes), and adds that back when it places the link. Writing back unchanged joint positions then changes nothing. The locked axis keeps an angle that no API reports. When an articulation is added to a scene, the measurement has to be skipped for links that are new, or whose joint changed its free axes while the articulation was out of the scene, because their current poses do not belong to the current joint layout.
2. Do not let the joint turn about a locked axis. After `propagateLinksDown()` integrates such a link, the rotation about the locked axes is taken out of the joint rotation, so that the joint positions always describe the pose. This keeps the joint positions complete, but it changes how every spherical joint with a locked axis moves at every step.

## Reproduction

The program (full source below) builds a fixed base and one link 1 m long (no shape, 1 kg, centre of mass in the middle), hanging along -y from a spherical joint at the origin. Both joint frames have the identity orientation; no gravity, no damping, no joint friction. Joint velocities are written through a cache: 2 rad/s about x (eTWIST) for 30 steps, then 2 rad/s about y (eSWING1) for 30 steps, then 0; then 15 more steps. Then one of three operations, each run with eSWING2 (z) locked and, as a control, with all three axes free:

- **readd**: the articulation is removed from the scene and added back, with nothing changed.
- **applycache**: the joint positions read with `copyInternalStateToCache()` are written back unchanged with `applyCache(ePOSITION)`.
- **updatekinematic**: `updateKinematic(ePOSITION)`.

Each line gives the first two joint positions, the joint rotation about z (the z component of its rotation vector), and how far the link moved in the operation.

```
  readd           (eSWING2 locked, 2 dofs):    joint positions  0.9125  0.9125 rad, rotation about z  0.4985 rad -> the link moved 0.204114 m and turned 0.464512 rad
  readd           (all axes free, 3 dofs):     joint positions  0.9125  0.9125 rad, rotation about z  0.4985 rad -> the link moved 0.000000 m and turned 0.000000 rad
  applycache      (eSWING2 locked, 2 dofs):    joint positions  0.9125  0.9125 rad, rotation about z  0.4985 rad -> the link moved 0.204114 m and turned 0.464512 rad
  applycache      (all axes free, 3 dofs):     joint positions  0.9125  0.9125 rad, rotation about z  0.4985 rad -> the link moved 0.000000 m and turned 0.000000 rad
  updatekinematic (eSWING2 locked, 2 dofs):    joint positions  0.9125  0.9125 rad, rotation about z  0.4985 rad -> the link moved 0.204114 m and turned 0.464512 rad
  updatekinematic (all axes free, 3 dofs):     joint positions  0.9125  0.9125 rad, rotation about z  0.4985 rad -> the link moved 0.000000 m and turned 0.000000 rad
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64`, `PhysXPvdSDK_static_64`, `PhysXCooking_static_64` and `PhysXCharacterKinematic_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

```cpp
// A spherical joint with a locked angular axis. Its link orientation is integrated from the angular velocity, and a turn about one free axis
// followed by a turn about the other leaves the link turned about the locked axis as well (rotations do not commute). The joint positions
// are the projection of the joint rotation onto the free axes, so they do not hold that part. Everything that places the links from the
// joint positions (FeatherstoneArticulation::teleportLinks()) drops it, and the link jumps:
//   readd             the articulation removed from the scene and added back, nothing changed
//   applycache        the joint positions read with copyInternalStateToCache() written back unchanged with applyCache(ePOSITION)
//   updatekinematic   updateKinematic(ePOSITION)
// The articulation: a fixed base and one link 1 m long (no shape, 1 kg, centre of mass in the middle) hanging along -y from a spherical joint
// at the origin; both joint frames have the identity orientation; no gravity, no damping, no joint friction. The joint turns at 2 rad/s about
// x (eTWIST) for 30 steps, then at 2 rad/s about y (eSWING1) for 30 steps, then stops (joint velocities written through a cache), and steps
// 15 more times. Each case is run with eSWING2 (z) locked, and as a control with all three axes free.
// "<program> --csv <locked|free> <file>" writes the applycache case at every step instead (the write happens before step 76).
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

struct Chain
{
    PxScene* scene;
    PxArticulationReducedCoordinate* art;
    PxArticulationLink* root;
    PxArticulationLink* link;
};

// For the animation: the link centre, its half axis (along its own y) and its own x axis (0.15 m long) at one step.
static void writeRow(FILE* f, int s, PxArticulationLink* link)
{
    const PxTransform p = link->getGlobalPose();
    const PxVec3 a = p.q.rotate(PxVec3(0.0f, 0.5f, 0.0f)), b = p.q.rotate(PxVec3(0.15f, 0.0f, 0.0f));
    fprintf(f, "%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", s, p.p.x, p.p.y, p.p.z, a.x, a.y, a.z, b.x, b.y, b.z);
}

static void step(const Chain& c)
{
    c.scene->simulate(kDt);
    c.scene->fetchResults(true);
}

static void setVelocities(const Chain& c, PxReal twist, PxReal swing1)
{
    PxArticulationCache* cache = c.art->createCache();
    c.art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::eVELOCITY);
    for (PxU32 i = 0; i < c.art->getDofs(); ++i)
        cache->jointVelocity[i] = 0.0f;
    cache->jointVelocity[0] = twist;
    cache->jointVelocity[1] = swing1;
    c.art->applyCache(*cache, PxArticulationCacheFlag::eVELOCITY);
    cache->release();
}

// builds the articulation and runs the motion: 30 steps about x, 30 about y, stop, 15 steps (75 steps)
static Chain build(bool locked, FILE* csv)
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
    c.root->setMass(1.0f);
    c.root->setMassSpaceInertiaTensor(PxVec3(0.1f));
    c.link = c.art->createLink(c.root, PxTransform(PxVec3(0.0f, -0.5f, 0.0f)));
    c.link->setMass(1.0f);
    c.link->setMassSpaceInertiaTensor(PxVec3(0.09f, 0.01f, 0.09f));
    c.link->setLinearDamping(0.0f);
    c.link->setAngularDamping(0.0f);
    PxArticulationJointReducedCoordinate* joint = c.link->getInboundJoint();
    joint->setJointType(PxArticulationJointType::eSPHERICAL);
    for (int axis = 0; axis < 3; ++axis)
    {
        const bool free = !(locked && axis == PxArticulationAxis::eSWING2);
        joint->setMotion(PxArticulationAxis::Enum(axis), free ? PxArticulationMotion::eFREE : PxArticulationMotion::eLOCKED);
        joint->setFrictionParams(PxArticulationAxis::Enum(axis), PxJointFrictionParams(0.0f, 0.0f, 0.0f));
    }
    joint->setFrictionCoefficient(0.0f);
    joint->setParentPose(PxTransform(PxIdentity));
    joint->setChildPose(PxTransform(PxVec3(0.0f, 0.5f, 0.0f)));
    c.scene->addArticulation(*c.art);
    for (int s = 1; s <= 75; ++s)
    {
        if (s == 1)
            setVelocities(c, 2.0f, 0.0f);
        else if (s == 31)
            setVelocities(c, 0.0f, 2.0f);
        else if (s == 61)
            setVelocities(c, 0.0f, 0.0f);
        step(c);
        if (csv)
            writeRow(csv, s, c.link);
    }
    return c;
}

// the joint rotation (link relative to the root, both joint frames being the identity) as a rotation vector, and its z component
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

static void runCase(const char* name, bool locked)
{
    Chain c = build(locked, NULL);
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
    printf("  %-15s %-28s joint positions %7.4f %7.4f rad, rotation about z %7.4f rad -> the link moved %.6f m and turned %.6f rad\n", name,
        locked ? "(eSWING2 locked, 2 dofs):" : "(all axes free, 3 dofs):", cache->jointPosition[0], cache->jointPosition[1], v.z,
        (after.p - before.p).magnitude(), 2.0f * PxAtan2(d.getImaginaryPart().magnitude(), PxAbs(d.w)));
    cache->release();
    c.art->release();
    c.scene->release();
}

int main(int argc, char** argv)
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    gDispatcher = PxDefaultCpuDispatcherCreate(0);
    if (argc == 4 && !strcmp(argv[1], "--csv"))
    {
        FILE* f = fopen(argv[3], "w");
        fprintf(f, "step,x,y,z,hx,hy,hz,fx,fy,fz\n");
        Chain c = build(!strcmp(argv[2], "locked"), f);
        PxArticulationCache* cache = c.art->createCache();
        c.art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION);
        c.art->applyCache(*cache, PxArticulationCacheFlag::ePOSITION);   // before step 76
        cache->release();
        for (int s = 76; s <= 105; ++s)
        {
            step(c);
            writeRow(f, s, c.link);
        }
        c.art->release();
        c.scene->release();
        fclose(f);
    }
    else
    {
        const char* cases[] = { "readd", "applycache", "updatekinematic" };
        for (const char* name : cases)
        {
            runCase(name, true);
            runCase(name, false);
        }
    }
    gDispatcher->release();
    gPhysics->release();
    foundation->release();
    return 0;
}
```

## Notes

- `setRootGlobalPose()` places the links with its own copy of this code, which has separate problems for spherical joints; we report those separately. Its documentation asks for `updateKinematic(ePOSITION)` afterwards, which goes through `teleportLinks()`.
- We build and test the CPU library only.
