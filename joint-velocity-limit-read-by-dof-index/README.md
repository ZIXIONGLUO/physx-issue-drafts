# Articulations: the maximum joint velocity is stored per axis but read by dof index in two places, so a joint can get another axis's limit

## Summary

`setMaxJointVelocity(axis, maxJointV)` stores one limit per axis (`eTWIST` to `eZ`), and the velocity limit in the solver reads it per axis. Two other places read it by dof index instead: `computeLinkStates()`, which runs at every simulation step, and `computeLinkVelocities()` with scratch data, which the inverse dynamics queries use. A joint's dofs are numbered from 0 over its free axes, so there the first dof gets the eTWIST axis's limit, the second dof the eSWING1 axis's limit, and so on, whatever axes the dofs are. This is only right when a joint's free axes are eTWIST, eSWING1, ... in this order. A revolute joint about eSWING2, a spherical joint with eTWIST locked and every prismatic joint get another axis's limit there.

Both functions find the largest factor by which a joint velocity exceeds its limit, then scale every joint velocity of the articulation by it and write the result back. One joint's wrong limit therefore slows down the whole articulation.

Immediate mode has a related problem: `PxArticulationJointDataRC::maxJointVelocity[]` is per axis, but the articulation is created with the last axis's (`eZ`) value on every axis.

![Animation. Left: PhysX 5.9.0. Right: with the fix.](animation.gif)

The animation shows the reproduction program below, drawn from the link poses recorded at every step. Fixed base, gravity, no damping, no joint friction. Every joint is a revolute joint about eSWING2 (rotation about Z), and every link is 1 m long and starts horizontal.

- Row 1: a pendulum after `setMaxJointVelocity(eTWIST, 0.5f)`. The eTWIST axis is locked; the joint turns about eSWING2, whose limit stays at the default 100 rad/s. Left (PhysX 5.9.0): it creeps and never gets faster than 0.75 rad/s. The grey pendulum behind it is the same articulation without that call. Right (with the fix): it swings exactly like the grey one.
- Row 2: two such joints in a row, with `setMaxJointVelocity(eTWIST, 0.5f)` on joint 2 only. Left: both joints are slowed down, joint 1 too, although nothing was set on it. Right: the chain moves exactly like the grey one.

PhysX 5.9.0 (`517a0073`), CPU, Windows x64, MSVC 14.28. With the current `main` (`da950a3`) the program below prints the same as with PhysX 5.9.0, except the last row of chain-control, which differs in the fourth decimal place (0.1408 instead of 0.1409 rad, -7.3237 instead of -7.3236 rad/s).

## Cause

Line numbers are at `517a0073`.

The limit is stored per axis (`physx/source/lowleveldynamics/include/DyArticulationJointCore.h:266`):

```cpp
PxReal maxJointVelocity[PxArticulationAxis::eCOUNT];
```

The velocity limit rows of the solver read it per axis (`j.maxJointVelocity[i]`, `physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp:2445` and `:2522`). `computeLinkStates()` in the same file reads it by dof index, then scales every joint velocity of the articulation and writes it back (lines 3711-3716 and 3779-3781):

```cpp
for (PxU32 ind = 0; ind < jointDatum.nbDof; ++ind)
{
    const PxReal maxJVelocity = link.inboundJoint->maxJointVelocity[ind];
    const PxReal jVel = jVelocity[ind];
    ratio = (jVel != 0.0f) ? PxMin(ratio, maxJVelocity / PxAbs(jVel)) : ratio;
}
...
const PxReal jVel = jVelocity[ind] * ratio;
deltaV += jointDofMotionMatricesW[jointDatum.jointOffset + ind] * jVel;
jVelocity[ind] = jVel;
```

`computeLinkVelocities(ArticulationData&, ScratchData&)` does the same (lines 3927 and 3959-3962). The axis of dof `ind` is the joint's `dofIds[ind]`.

In immediate mode, `immArticulation::initJointCore()` calls the setter for all axes once per axis (`physx/source/immediatemode/src/NpImmediateMode.cpp:892`), so the last axis's value is left on every axis:

```cpp
for(PxU32 i=0; i<PxArticulationAxis::eCOUNT; i++)
{
    core.setLimit(PxArticulationAxis::Enum(i), inboundJoint.limits[i]);
    core.setDrive(PxArticulationAxis::Enum(i), inboundJoint.drives[i]);
    core.setMaxJointVelocity(inboundJoint.maxJointVelocity[i]);
```

`PxSetJointData()` copies the limits per axis (`NpImmediateMode.cpp:1336`), so only the creation is affected.

## Fix

A suggestion (2 files, 3 lines): read the limit of dof `ind` at the axis `dofIds[ind]`, and use the per-axis setter in immediate mode.

```diff
diff --git a/physx/source/immediatemode/src/NpImmediateMode.cpp b/physx/source/immediatemode/src/NpImmediateMode.cpp
index 829e6d4ed..8b9fb9e68 100644
--- a/physx/source/immediatemode/src/NpImmediateMode.cpp
+++ b/physx/source/immediatemode/src/NpImmediateMode.cpp
@@ -889,7 +889,7 @@ void immArticulation::initJointCore(Dy::ArticulationJointCore& core, const PxArt
 	{
 		core.setLimit(PxArticulationAxis::Enum(i), inboundJoint.limits[i]);
 		core.setDrive(PxArticulationAxis::Enum(i), inboundJoint.drives[i]);
-		core.setMaxJointVelocity(inboundJoint.maxJointVelocity[i]);
+		core.setMaxJointVelocity(PxArticulationAxis::Enum(i), inboundJoint.maxJointVelocity[i]);
 
 		// See Sc::ArticulationJointCore::setTargetP and Sc::ArticulationJointCore::setTargetV
 		if(binP[i]!=0xffffffff)
diff --git a/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp b/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp
index b82d8431c..2801e610b 100644
--- a/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp
+++ b/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp
@@ -3710,7 +3710,7 @@ static PX_FORCE_INLINE void fillArticConstraint(ArticulationInternalConstraint*
 				const PxReal* jVelocity = &jointDofVelocities[jointDatum.jointOffset];
 				for (PxU32 ind = 0; ind < jointDatum.nbDof; ++ind)
 				{
-					const PxReal maxJVelocity = link.inboundJoint->maxJointVelocity[ind];
+					const PxReal maxJVelocity = link.inboundJoint->maxJointVelocity[link.inboundJoint->dofIds[ind]];
 					const PxReal jVel = jVelocity[ind];
 					ratio = (jVel != 0.0f) ? PxMin(ratio, maxJVelocity / PxAbs(jVel)) : ratio;
 				}
@@ -3924,7 +3924,7 @@ static PX_FORCE_INLINE void fillArticConstraint(ArticulationInternalConstraint*
 				PxReal* jVelocity = &jointVelocities[jointDatum.jointOffset];
 				for (PxU32 ind = 0; ind < jointDatum.nbDof; ++ind)
 				{
-					const PxReal maxJVelocity = link.inboundJoint->maxJointVelocity[ind];
+					const PxReal maxJVelocity = link.inboundJoint->maxJointVelocity[link.inboundJoint->dofIds[ind]];
 					PxReal absJvel = PxAbs(jVelocity[ind]);
 					ratio = ratio * absJvel > maxJVelocity ? (maxJVelocity / absJvel) : ratio;
 				}
```

## Reproduction

The program (full source below) builds articulations with a fixed base, gravity -9.81 m/s^2 along Y, no damping and no joint friction. Every joint is a revolute joint about eSWING2 (rotation about Z), and every link is 1 m long and starts horizontal. The scene cases step 150 times (1/60 s each) and print the joint angles and speeds every 15 steps:

- **control**: a pendulum with the default limits (100 rad/s on every axis).
- **twist-limited**: the same after `setMaxJointVelocity(eTWIST, 0.5f)`. eTWIST is locked; it has no dof.
- **swing2-limited**: the same after `setMaxJointVelocity(eSWING2, 0.5f)`, the axis the joint turns about.
- **twist-limited-tgs**: twist-limited with the TGS solver.
- **chain-control**: two such joints in a row, default limits.
- **chain-twist-limited**: the same after `setMaxJointVelocity(eTWIST, 0.5f)` on joint 2 only.
- **inverse-dynamics**: the pendulum with eTWIST at 0.5 rad/s and eSWING2 at 100 rad/s; 150 rad/s in a cache, then `computeCoriolisCompensation()`.
- **immediate-mode**: a joint created with the limits 1, 2, 3, 4, 5 and 6 rad/s on the six axes, read back with `PxGetJointData()`.

| Case | PhysX 5.9.0 | With the fix |
|---|---|---|
| twist-limited | highest speed 0.74 rad/s (control: 5.42 rad/s) | same as control |
| swing2-limited | held at 0.5 rad/s | held at 0.5 rad/s |
| twist-limited-tgs | same as twist-limited | same as control |
| chain-twist-limited | highest speeds 1.88 rad/s (joint 1) and 0.78 rad/s (joint 2); chain-control: 5.01 and 16.90 rad/s | same as chain-control |
| inverse-dynamics | the cache holds 0.5 rad/s afterwards (the eTWIST limit) | 100 rad/s (the eSWING2 limit) |
| immediate-mode | reads back 6 rad/s on every axis | reads back 1 to 6 rad/s |

These cases print the same in both builds:

```
control
  limits of joint 1: eTWIST 100 rad/s, eSWING2 100 rad/s; 1 dof(s); PGS solver, 4 position iterations; 0 PhysX error(s)
  step   time (s)   angle (rad)   speed (rad/s)
    15       0.25       -0.4855         -3.5942
    30       0.50       -1.7029         -5.4098
    45       0.75       -2.8209         -3.1600
    60       1.00       -3.1301          0.4715
    75       1.25       -2.5306          4.0045
    90       1.50       -1.2668          5.3284
   105       1.75       -0.2301          2.7093
   120       2.00       -0.0382         -0.9430
   135       2.25       -0.7489         -4.3815
   150       2.50       -2.0422         -5.1692
  => highest speed in 150 steps: 5.4200 rad/s

swing2-limited
  limits of joint 1: eTWIST 100 rad/s, eSWING2 0.5 rad/s; 1 dof(s); PGS solver, 4 position iterations; 0 PhysX error(s)
  step   time (s)   angle (rad)   speed (rad/s)
    15       0.25       -0.1206         -0.5000
    30       0.50       -0.2456         -0.5000
    45       0.75       -0.3706         -0.5000
    60       1.00       -0.4956         -0.5000
    75       1.25       -0.6206         -0.5000
    90       1.50       -0.7456         -0.5000
   105       1.75       -0.8706         -0.5000
   120       2.00       -0.9956         -0.5000
   135       2.25       -1.1206         -0.5000
   150       2.50       -1.2456         -0.5000
  => highest speed in 150 steps: 0.5000 rad/s

chain-control
  limits of joint 2: eTWIST 100 rad/s, eSWING2 100 rad/s; 2 dof(s); PGS solver, 4 position iterations; 0 PhysX error(s)
  step   time (s)   joint 1 (rad)   joint 2 (rad)   joint 1 (rad/s)   joint 2 (rad/s)
    15       0.25         -0.3985          0.4859           -2.7695            2.8866
    30       0.50         -1.1540          0.5915           -2.5210           -3.3620
    45       0.75         -1.7173         -0.6043           -3.9213           -0.0441
    60       1.00         -2.8436          0.4075           -3.4600            2.8192
    75       1.25         -3.1846          0.1663            0.3341           -3.5593
    90       1.50         -2.7603         -1.0435            2.4825           -4.6129
   105       1.75         -1.9191         -1.6852            3.9933            0.3230
   120       2.00         -1.5630          0.3219           -2.1698           16.5066
   135       2.25         -0.9033          1.4518            4.2181           -1.6916
   150       2.50          0.0166          0.1409            3.2330           -7.3236
  => highest speed in 150 steps: joint 1 5.0147 rad/s, joint 2 16.9018 rad/s
```

Output with PhysX 5.9.0:

```
twist-limited
  limits of joint 1: eTWIST 0.5 rad/s, eSWING2 100 rad/s; 1 dof(s); PGS solver, 4 position iterations; 0 PhysX error(s)
  step   time (s)   angle (rad)   speed (rad/s)
    15       0.25       -0.1731         -0.7415
    30       0.50       -0.3572         -0.7302
    45       0.75       -0.5374         -0.7116
    60       1.00       -0.7121         -0.6870
    75       1.25       -0.8801         -0.6579
    90       1.50       -1.0403         -0.6260
   105       1.75       -1.1924         -0.5926
   120       2.00       -1.3361         -0.5591
   135       2.25       -1.4715         -0.5264
   150       2.50       -1.5988         -0.4916
  => highest speed in 150 steps: 0.7446 rad/s

twist-limited-tgs
  limits of joint 1: eTWIST 0.5 rad/s, eSWING2 100 rad/s; 1 dof(s); TGS solver, 4 position iterations; 0 PhysX error(s)
  step   time (s)   angle (rad)   speed (rad/s)
    15       0.25       -0.1731         -0.7415
    30       0.50       -0.3572         -0.7302
    45       0.75       -0.5374         -0.7116
    60       1.00       -0.7121         -0.6870
    75       1.25       -0.8801         -0.6579
    90       1.50       -1.0403         -0.6260
   105       1.75       -1.1924         -0.5926
   120       2.00       -1.3361         -0.5591
   135       2.25       -1.4715         -0.5264
   150       2.50       -1.5988         -0.4916
  => highest speed in 150 steps: 0.7446 rad/s

chain-twist-limited
  limits of joint 2: eTWIST 0.5 rad/s, eSWING2 100 rad/s; 2 dof(s); PGS solver, 4 position iterations; 0 PhysX error(s)
  step   time (s)   joint 1 (rad)   joint 2 (rad)   joint 1 (rad/s)   joint 2 (rad/s)
    15       0.25         -0.1377          0.1806           -0.5910            0.7542
    30       0.50         -0.2902          0.3604           -0.6363            0.6836
    45       0.75         -0.4673          0.5190           -0.8079            0.5867
    60       1.00         -0.7747          0.6252           -1.7650           -0.0339
    75       1.25         -1.0063          0.4796           -0.3680           -0.6062
    90       1.50         -1.0819          0.3314           -0.2947           -0.5776
   105       1.75         -1.1701          0.1928           -0.4333           -0.5328
   120       2.00         -1.3273          0.0657           -0.8573           -0.4803
   135       2.25         -1.5946         -0.0207           -1.1765           -0.2161
   150       2.50         -1.8598         -0.0726           -0.8548           -0.2821
  => highest speed in 150 steps: joint 1 1.8816 rad/s, joint 2 0.7787 rad/s

inverse-dynamics
  limits of joint 1: eTWIST 0.5 rad/s, eSWING2 100 rad/s; 1 dof(s); PGS solver, 4 position iterations; 0 PhysX error(s)
  joint velocity in the cache: 150 rad/s before computeCoriolisCompensation(), 0.5000 rad/s after

immediate-mode
  given:      1 2 3 4 5 6   (eTWIST eSWING1 eSWING2 eX eY eZ, rad/s)
  read back:  6 6 6 6 6 6
```

Output with the fix:

```
twist-limited
  limits of joint 1: eTWIST 0.5 rad/s, eSWING2 100 rad/s; 1 dof(s); PGS solver, 4 position iterations; 0 PhysX error(s)
  step   time (s)   angle (rad)   speed (rad/s)
    15       0.25       -0.4855         -3.5942
    30       0.50       -1.7029         -5.4098
    45       0.75       -2.8209         -3.1600
    60       1.00       -3.1301          0.4715
    75       1.25       -2.5306          4.0045
    90       1.50       -1.2668          5.3284
   105       1.75       -0.2301          2.7093
   120       2.00       -0.0382         -0.9430
   135       2.25       -0.7489         -4.3815
   150       2.50       -2.0422         -5.1692
  => highest speed in 150 steps: 5.4200 rad/s

twist-limited-tgs
  limits of joint 1: eTWIST 0.5 rad/s, eSWING2 100 rad/s; 1 dof(s); TGS solver, 4 position iterations; 0 PhysX error(s)
  step   time (s)   angle (rad)   speed (rad/s)
    15       0.25       -0.4855         -3.5942
    30       0.50       -1.7029         -5.4098
    45       0.75       -2.8209         -3.1600
    60       1.00       -3.1301          0.4715
    75       1.25       -2.5306          4.0045
    90       1.50       -1.2668          5.3284
   105       1.75       -0.2301          2.7093
   120       2.00       -0.0382         -0.9430
   135       2.25       -0.7489         -4.3815
   150       2.50       -2.0422         -5.1692
  => highest speed in 150 steps: 5.4200 rad/s

chain-twist-limited
  limits of joint 2: eTWIST 0.5 rad/s, eSWING2 100 rad/s; 2 dof(s); PGS solver, 4 position iterations; 0 PhysX error(s)
  step   time (s)   joint 1 (rad)   joint 2 (rad)   joint 1 (rad/s)   joint 2 (rad/s)
    15       0.25         -0.3985          0.4859           -2.7695            2.8866
    30       0.50         -1.1540          0.5915           -2.5210           -3.3620
    45       0.75         -1.7173         -0.6043           -3.9213           -0.0441
    60       1.00         -2.8436          0.4075           -3.4600            2.8192
    75       1.25         -3.1846          0.1663            0.3341           -3.5593
    90       1.50         -2.7603         -1.0435            2.4825           -4.6129
   105       1.75         -1.9191         -1.6852            3.9933            0.3230
   120       2.00         -1.5630          0.3219           -2.1698           16.5066
   135       2.25         -0.9033          1.4518            4.2181           -1.6916
   150       2.50          0.0166          0.1409            3.2330           -7.3236
  => highest speed in 150 steps: joint 1 5.0147 rad/s, joint 2 16.9018 rad/s

inverse-dynamics
  limits of joint 1: eTWIST 0.5 rad/s, eSWING2 100 rad/s; 1 dof(s); PGS solver, 4 position iterations; 0 PhysX error(s)
  joint velocity in the cache: 150 rad/s before computeCoriolisCompensation(), 100.0000 rad/s after

immediate-mode
  given:      1 2 3 4 5 6   (eTWIST eSWING1 eSWING2 eX eY eZ, rad/s)
  read back:  1 2 3 4 5 6
```

## Reproduction program

Build: link against `PhysX_static_64`, `PhysXCommon_static_64`, `PhysXFoundation_static_64`, `PhysXExtensions_static_64`, `PhysXPvdSDK_static_64`, `PhysXCooking_static_64` and `PhysXCharacterKinematic_static_64`, define `PX_PHYSX_STATIC_LIB`, and use the static runtime (`/MT`).

```cpp
// A joint's maximum velocity is stored per axis, but two functions look it up by dof index.
// setMaxJointVelocity(axis, v) stores one limit per axis (eTWIST .. eZ), and the solver's velocity limit reads it per axis. computeLinkStates()
// (every simulation step) and computeLinkVelocities() with scratch data (the inverse dynamics queries) read maxJointVelocity[dof] instead,
// where dof counts the joint's free axes from 0. A joint whose free axes are not eTWIST, eSWING1, ... from the first one on gets another
// axis's limit there, and both functions scale every joint velocity of the articulation by the ratio they find.
// Immediate mode: PxArticulationJointDataRC::maxJointVelocity[] is per axis too, but the articulation is created with the last axis's value
// on every axis.
// Cases (fixed base, gravity -9.81 m/s^2 along Y, no damping, no joint friction; every revolute joint below rotates about Z, i.e. its only
// free axis is eSWING2, and its link starts horizontal):
//   control                       a 1 m pendulum, default limits
//   twist-limited                 the same, after setMaxJointVelocity(eTWIST, 0.5): eTWIST is locked, it has no dof
//   swing2-limited                the same, after setMaxJointVelocity(eSWING2, 0.5): the axis the joint turns about
//   twist-limited-tgs             twist-limited with the TGS solver
//   chain-control                 two such joints in a row (two 1 m links), default limits
//   chain-twist-limited           the same, after setMaxJointVelocity(eTWIST, 0.5) on joint 2 only
//   inverse-dynamics              the pendulum with eTWIST at 0.5 rad/s and eSWING2 at 100 rad/s; 150 rad/s in a cache, then computeCoriolisCompensation()
//   immediate-mode                a joint created with the limits 1, 2, 3, 4, 5, 6 rad/s on the six axes, read back with PxGetJointData()
// The scene cases step 150 times (1/60 s each) and print the joint angles and speeds every 15 steps.
// "<program> --csv <case> <file>" writes the case's link poses at every step instead (for the animation).
#include "PxPhysicsAPI.h"
#include "PxImmediateMode.h"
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

static const PxReal kDt = 1.0f / 60.0f;
static const int kSteps = 150;

// A 1 m link along X, pivoting about Z at its -X end.
static PxArticulationLink* addLink(PxArticulationReducedCoordinate* art, PxArticulationLink* parent, const PxVec3& pos, PxMaterial& mat)
{
    PxArticulationLink* link = art->createLink(parent, PxTransform(pos));
    PxRigidActorExt::createExclusiveShape(*link, parent ? PxBoxGeometry(0.5f, 0.05f, 0.05f) : PxBoxGeometry(0.05f, 0.05f, 0.05f), mat);
    PxRigidBodyExt::setMassAndUpdateInertia(*link, 1.0f);
    link->setLinearDamping(0.0f);
    link->setAngularDamping(0.0f);
    if (parent)
    {
        PxArticulationJointReducedCoordinate* j = link->getInboundJoint();
        j->setJointType(PxArticulationJointType::eREVOLUTE);
        j->setMotion(PxArticulationAxis::eSWING2, PxArticulationMotion::eFREE);                       // about Z
        j->setFrictionParams(PxArticulationAxis::eSWING2, PxJointFrictionParams(0.0f, 0.0f, 0.0f));  // no joint friction
        j->setFrictionCoefficient(0.0f);                                                              // and the deprecated coefficient (default 0.05)
        j->setParentPose(PxTransform(PxVec3(parent->getInboundJoint() ? 0.5f : 0.0f, 0.0f, 0.0f)));
        j->setChildPose(PxTransform(PxVec3(-0.5f, 0.0f, 0.0f)));
    }
    return link;
}

static void runScene(PxPhysics& physics, const char* name, FILE* csv)
{
    const bool chain = !strncmp(name, "chain-", 6);
    if (!csv)
        printf("%s\n", name);
    PxSceneDesc desc(physics.getTolerancesScale());
    desc.gravity = PxVec3(0.0f, -9.81f, 0.0f);
    PxDefaultCpuDispatcher* dispatcher = PxDefaultCpuDispatcherCreate(0);
    desc.cpuDispatcher = dispatcher;
    desc.filterShader = PxDefaultSimulationFilterShader;
    if (!strcmp(name, "twist-limited-tgs"))
        desc.solverType = PxSolverType::eTGS;
    PxScene* scene = physics.createScene(desc);
    PxMaterial* mat = physics.createMaterial(0.5f, 0.5f, 0.0f);

    PxArticulationReducedCoordinate* art = physics.createArticulationReducedCoordinate();
    art->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    art->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, true);
    art->setSleepThreshold(0.0f);
    PxArticulationLink* root = addLink(art, NULL, PxVec3(0.0f, 3.0f, 0.0f), *mat);
    PxArticulationLink* l1 = addLink(art, root, PxVec3(0.5f, 3.0f, 0.0f), *mat);
    PxArticulationLink* l2 = chain ? addLink(art, l1, PxVec3(1.5f, 3.0f, 0.0f), *mat) : NULL;
    PxArticulationJointReducedCoordinate* j1 = l1->getInboundJoint();
    PxArticulationJointReducedCoordinate* limited = chain ? l2->getInboundJoint() : j1;

    const int errorsBefore = gErrors.count;
    if (!strcmp(name, "twist-limited") || !strcmp(name, "twist-limited-tgs") || !strcmp(name, "chain-twist-limited"))
        limited->setMaxJointVelocity(PxArticulationAxis::eTWIST, 0.5f);
    else if (!strcmp(name, "swing2-limited"))
        limited->setMaxJointVelocity(PxArticulationAxis::eSWING2, 0.5f);
    else if (!strcmp(name, "inverse-dynamics"))
    {
        limited->setMaxJointVelocity(PxArticulationAxis::eTWIST, 0.5f);
        limited->setMaxJointVelocity(PxArticulationAxis::eSWING2, 100.0f);
    }
    scene->addArticulation(*art);
    PxU32 positionIterations, velocityIterations;
    art->getSolverIterationCounts(positionIterations, velocityIterations);
    if (!csv)
        printf("  limits of joint %d: eTWIST %g rad/s, eSWING2 %g rad/s; %u dof(s); %s solver, %u position iterations; %d PhysX error(s)\n", chain ? 2 : 1,
            limited->getMaxJointVelocity(PxArticulationAxis::eTWIST), limited->getMaxJointVelocity(PxArticulationAxis::eSWING2), art->getDofs(),
            scene->getSolverType() == PxSolverType::eTGS ? "TGS" : "PGS", positionIterations, gErrors.count - errorsBefore);

    PxArticulationCache* cache = art->createCache();
    if (!strcmp(name, "inverse-dynamics"))
    {
        // The query runs computeLinkVelocities() with scratch data on the cache's joint velocities, which scales them to the limits in the cache.
        art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::eALL);
        cache->jointVelocity[0] = 150.0f;
        art->commonInit();
        art->computeCoriolisCompensation(*cache);
        printf("  joint velocity in the cache: 150 rad/s before computeCoriolisCompensation(), %.4f rad/s after\n\n", cache->jointVelocity[0]);
        cache->release();
        scene->release();
        dispatcher->release();
        return;
    }

    if (!csv)
        printf(chain ? "  step   time (s)   joint 1 (rad)   joint 2 (rad)   joint 1 (rad/s)   joint 2 (rad/s)\n"
                     : "  step   time (s)   angle (rad)   speed (rad/s)\n");
    PxReal maxSpeed[2] = { 0.0f, 0.0f };
    for (int step = 1; step <= kSteps; ++step)
    {
        scene->simulate(kDt);
        scene->fetchResults(true);
        art->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY);
        const PxU32 dofs = art->getDofs();
        for (PxU32 i = 0; i < dofs; ++i)
            maxSpeed[i] = PxMax(maxSpeed[i], PxAbs(cache->jointVelocity[i]));
        if (csv)
        {
            const PxTransform p1 = l1->getGlobalPose(), p2 = l2 ? l2->getGlobalPose() : PxTransform(PxIdentity);
            const PxVec3 a1 = p1.q.rotate(PxVec3(0.5f, 0.0f, 0.0f)), a2 = l2 ? p2.q.rotate(PxVec3(0.5f, 0.0f, 0.0f)) : PxVec3(0.0f);
            fprintf(csv, "%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", step, p1.p.x, p1.p.y, a1.x, a1.y, p2.p.x, p2.p.y, a2.x, a2.y,
                cache->jointVelocity[0], dofs > 1 ? cache->jointVelocity[1] : 0.0f);
        }
        else if (step % 15 == 0)
        {
            if (chain)
                printf("  %4d   %8.2f   %13.4f   %13.4f   %15.4f   %15.4f\n", step, step * kDt, cache->jointPosition[0], cache->jointPosition[1],
                    cache->jointVelocity[0], cache->jointVelocity[1]);
            else
                printf("  %4d   %8.2f   %11.4f   %13.4f\n", step, step * kDt, cache->jointPosition[0], cache->jointVelocity[0]);
        }
    }
    if (!csv)
    {
        if (chain)
            printf("  => highest speed in %d steps: joint 1 %.4f rad/s, joint 2 %.4f rad/s\n\n", kSteps, maxSpeed[0], maxSpeed[1]);
        else
            printf("  => highest speed in %d steps: %.4f rad/s\n\n", kSteps, maxSpeed[0]);
    }
    cache->release();
    scene->release();
    dispatcher->release();
}

static void runImmediate()
{
    using namespace immediate;
    printf("immediate-mode\n");
    PxArticulationDataRC data;
    data.flags = PxArticulationFlag::eFIX_BASE;
    PxArticulationCookie cookie = immediate::PxBeginCreateArticulationRC(data);
    PxArticulationLinkDataRC rootData;
    PxArticulationLinkCookie rootCookie = immediate::PxAddArticulationLink(cookie, NULL, rootData);
    PxArticulationLinkDataRC linkData;
    linkData.pose = PxTransform(PxVec3(1.0f, 0.0f, 0.0f));
    PxArticulationJointDataRC& joint = linkData.inboundJoint;
    joint.type = PxArticulationJointType::eREVOLUTE;
    joint.parentPose = PxTransform(PxVec3(0.5f, 0.0f, 0.0f));
    joint.childPose = PxTransform(PxVec3(-0.5f, 0.0f, 0.0f));
    for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; ++i)
    {
        joint.motion[i] = PxArticulationMotion::eLOCKED;
        joint.targetPos[i] = 0.0f;
        joint.targetVel[i] = 0.0f;
        joint.maxJointVelocity[i] = PxReal(i + 1);
    }
    joint.motion[PxArticulationAxis::eSWING2] = PxArticulationMotion::eFREE;
    immediate::PxAddArticulationLink(cookie, &rootCookie, linkData);
    PxArticulationLinkHandle handles[2];
    const PxArticulationHandle articulation = immediate::PxEndCreateArticulationRC(cookie, handles, 2);
    PxArticulationJointDataRC read;
    if (articulation && immediate::PxGetJointData(handles[1], read))
    {
        printf("  given:     ");
        for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; ++i)
            printf(" %g", joint.maxJointVelocity[i]);
        printf("   (eTWIST eSWING1 eSWING2 eX eY eZ, rad/s)\n  read back: ");
        for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; ++i)
            printf(" %g", read.maxJointVelocity[i]);
        printf("\n\n");
    }
    else
        printf("  the articulation was not created\n\n");
    if (articulation)
        immediate::PxReleaseArticulation(articulation);
}

int main(int argc, char** argv)
{
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrors);
    PxPhysics* physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    if (argc == 4 && !strcmp(argv[1], "--csv"))
    {
        FILE* f = fopen(argv[3], "w");
        fprintf(f, "step,x1,y1,hx1,hy1,x2,y2,hx2,hy2,v1,v2\n");
        runScene(*physics, argv[2], f);
        fclose(f);
    }
    else
    {
        const char* cases[] = { "control", "twist-limited", "swing2-limited", "twist-limited-tgs", "chain-control", "chain-twist-limited", "inverse-dynamics" };
        for (const char* name : cases)
            runScene(*physics, name, NULL);
        runImmediate();
    }
    physics->release();
    foundation->release();
    return 0;
}
```

## Notes

- In twist-limited the printed speed is above 0.5 rad/s: `computeLinkStates()` scales the joint velocity down at the start of the step, and gravity adds to it within the step.
- A limit on the dof's own axis works in both builds (swing2-limited), because the solver's velocity limit reads it per axis. With PhysX 5.9.0 a joint is therefore held by two limits: its own axis's in the solver, and another axis's in `computeLinkStates()`.
- The TGS case prints exactly the same numbers as the PGS case in this scene, which has no contacts and no other constraints. The program prints the solver type of each scene.
- The GPU articulation code reads the limit by dof index too (`physx/source/gpuarticulation/src/CUDA/inverseDynamic.cu:707`). We build and test the CPU library only.
- The deprecated `getMaxJointVelocity()` is documented as the limit "enforced for all axes" (`physx/include/PxArticulationJointReducedCoordinate.h:384`), but it returns the eTWIST axis's value (`physx/source/simulationcontroller/include/ScArticulationJointCore.h:92`). Once the axes have different limits, that is the eTWIST axis's limit only. The fix does not change this.
